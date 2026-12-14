#include "lw_runtime_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
constexpr size_t kNumDofs = 10;
constexpr size_t kLegToWheelHistoryFrames = 10;

void require(bool condition, const std::string& message)
{
    if (!condition)
    {
        throw std::runtime_error(message);
    }
}

class ReplayState : public RLFSMState
{
public:
    ReplayState(RL& rl, std::string name, float offset)
        : RLFSMState(rl, std::move(name)), offset(offset)
    {
    }

    void Enter() override {}

    void Run() override
    {
        observed_keyboard = rl.control.current_keyboard;
        observed_gamepad = rl.control.current_gamepad;
        observed_velocity = {rl.control.x, rl.control.y, rl.control.yaw};
        for (size_t index = 0; index < kNumDofs; ++index)
        {
            fsm_command->motor_command.q[index] =
                fsm_state->motor_state.q[index] + offset;
            fsm_command->motor_command.dq[index] = 0.0f;
            fsm_command->motor_command.tau[index] = 0.1f * offset;
            fsm_command->motor_command.kp[index] = 20.0f;
            fsm_command->motor_command.kd[index] = 0.5f;
        }
    }

    void Exit() override {}

    Input::Keyboard observed_keyboard = Input::Keyboard::None;
    Input::Gamepad observed_gamepad = Input::Gamepad::None;
    std::vector<float> observed_velocity{0.0f, 0.0f, 0.0f};
    float offset;
};

class ReplayRL : public RL
{
public:
    ReplayRL()
    {
        params.config_node["num_of_dofs"] = static_cast<int>(kNumDofs);
        LWBaseRuntimeConfiguration runtime_configuration;
        runtime_configuration.num_dofs = kNumDofs;
        runtime_configuration.dt = 0.005f;
        runtime_configuration.decimation = 4;
        runtime_configuration.joint_mapping =
            {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
        runtime_configuration.wheel_indices = {2, 3};
        runtime_configuration.wheel_mask.assign(kNumDofs, 0);
        runtime_configuration.wheel_mask[2] = 1;
        runtime_configuration.wheel_mask[3] = 1;
        runtime_configuration.rl_kp.assign(kNumDofs, 20.0f);
        runtime_configuration.rl_kd.assign(kNumDofs, 0.5f);
        runtime_configuration.fixed_kp.assign(kNumDofs, 20.0f);
        runtime_configuration.fixed_kd.assign(kNumDofs, 0.5f);
        SetLWBaseRuntimeConfiguration(std::move(runtime_configuration));
        source.motor_state.resize(kNumDofs);
        robot_state.motor_state.resize(kNumDofs);
        robot_command.motor_command.resize(kNumDofs);
        for (size_t index = 0; index < kNumDofs; ++index)
        {
            source.motor_state.q[index] = 0.05f * static_cast<float>(index);
            source.motor_state.dq[index] = -0.01f * static_cast<float>(index);
            source.motor_state.tau_est[index] = 0.0f;
        }

        nominal = std::make_shared<ReplayState>(
            *this, "ReplayNominal", 0.25f);
        passive = std::make_shared<ReplayState>(
            *this, "RLFSMStatePassive", 0.0f);
        fsm.AddState(nominal);
        fsm.AddState(passive);
        fsm.SetInitialState("ReplayNominal");
    }

    std::vector<float> Forward() override
    {
        return {};
    }

    void GetState(RobotState<float>* state) override
    {
        *state = source;
    }

    void SetCommand(const RobotCommand<float>* command) override
    {
        delivered.push_back(*command);
    }

    RobotState<float> source;
    std::vector<RobotCommand<float>> delivered;
    std::shared_ptr<ReplayState> nominal;
    std::shared_ptr<ReplayState> passive;
};

class CountingModel : public InferenceRuntime::Model
{
public:
    bool load(const std::string&) override
    {
        return true;
    }

    bool is_loaded() const override
    {
        return true;
    }

    void forwardInto(
        const InferenceRuntime::TensorView* inputs,
        std::size_t input_count,
        InferenceRuntime::MutableTensorView output) override
    {
        require(input_count == 1, "counting model input count differs");
        require(output.size == kNumDofs, "counting model output differs");
        ++forward_calls;
        last_input.assign(inputs[0].data, inputs[0].data + inputs[0].size);
        std::copy(actions.begin(), actions.end(), output.data);
    }

    std::string get_model_type() const override
    {
        return "test";
    }

    std::size_t forward_calls = 0;
    std::vector<float> last_input;
    std::vector<float> actions = std::vector<float>(kNumDofs, 0.0f);
};

struct AdapterTrace
{
    std::vector<LWSafetyAction> actions;
    std::vector<float> actuator_effort = std::vector<float>(kNumDofs, 1.0f);
    bool shutdown_requested = false;

    void execute(const LWSafetyDecision& decision)
    {
        actions.push_back(decision.action);
        if (decision.action == LWSafetyAction::HardDisable
            || decision.action == LWSafetyAction::HardDisableAndShutdown
            || decision.action == LWSafetyAction::AbortStartup)
        {
            std::fill(actuator_effort.begin(), actuator_effort.end(), 0.0f);
        }
        if (decision.action == LWSafetyAction::HardDisableAndShutdown
            || decision.action == LWSafetyAction::AbortStartup)
        {
            shutdown_requested = true;
        }
    }
};

struct Harness
{
    Harness()
    {
        core.bind(
            rl,
            [this](const LWSafetyDecision& decision, const std::string&)
            {
                adapter.execute(decision);
            });
        core.publishInitialPolicyInput();
    }

    void cycle(
        float x = 0.6f,
        Input::Keyboard keyboard = Input::Keyboard::None,
        Input::Gamepad gamepad = Input::Gamepad::None)
    {
        core.runControlCycle(
            LWControlCycleHooks{
                [this, x, gamepad]()
                {
                    rl.control.x = x;
                    rl.control.y = -0.2f;
                    rl.control.yaw = 0.3f;
                    rl.control.SetGamepad(gamepad);
                },
                [this, keyboard]()
                {
                    rl.control.SetKeyboard(keyboard);
                },
                []() { return true; },
                []() { return true; },
                {},
                {}});
    }

    ReplayRL rl;
    LWRuntimeCore core;
    AdapterTrace adapter;
};

void requireVectorEqual(
    const std::vector<float>& left,
    const std::vector<float>& right,
    const std::string& field)
{
    require(left.size() == right.size(), field + " size differs");
    for (size_t index = 0; index < left.size(); ++index)
    {
        require(
            std::fabs(left[index] - right[index]) <= 1.0e-6f,
            field + " differs at index " + std::to_string(index));
    }
}

void requireCommandEqual(
    const RobotCommand<float>& left,
    const RobotCommand<float>& right)
{
    requireVectorEqual(left.motor_command.q, right.motor_command.q, "q");
    requireVectorEqual(left.motor_command.dq, right.motor_command.dq, "dq");
    requireVectorEqual(left.motor_command.tau, right.motor_command.tau, "tau");
    requireVectorEqual(left.motor_command.kp, right.motor_command.kp, "kp");
    requireVectorEqual(left.motor_command.kd, right.motor_command.kd, "kd");
}

void requireObservationEqual(
    const Observations<float>& left,
    const Observations<float>& right)
{
    requireVectorEqual(left.lin_vel, right.lin_vel, "observation lin_vel");
    requireVectorEqual(left.ang_vel, right.ang_vel, "observation ang_vel");
    requireVectorEqual(left.gravity_vec, right.gravity_vec, "observation gravity");
    requireVectorEqual(left.commands, right.commands, "observation commands");
    requireVectorEqual(left.base_quat, right.base_quat, "observation quaternion");
    requireVectorEqual(left.dof_pos, right.dof_pos, "observation dof_pos");
    requireVectorEqual(left.dof_vel, right.dof_vel, "observation dof_vel");
    requireVectorEqual(left.actions, right.actions, "observation actions");
    requireVectorEqual(left.gait_phase, right.gait_phase, "observation gait phase");
}

void requireSafetyEqual(const Harness& real, const Harness& sim)
{
    const auto real_snapshot = real.core.safetySnapshot();
    const auto sim_snapshot = sim.core.safetySnapshot();
    require(
        real_snapshot.decision.latest_event
            == sim_snapshot.decision.latest_event,
        "latest safety event differs");
    require(
        real_snapshot.decision.highest_severity
            == sim_snapshot.decision.highest_severity,
        "highest safety severity differs");
    require(
        real_snapshot.decision.controlled_fallback_latched
            == sim_snapshot.decision.controlled_fallback_latched,
        "fallback latch differs");
    require(
        real_snapshot.terminal_latched == sim_snapshot.terminal_latched,
        "terminal latch differs");
    require(
        real_snapshot.shutdown_requested == sim_snapshot.shutdown_requested,
        "shutdown request differs");
    require(real.adapter.actions == sim.adapter.actions, "adapter actions differ");
    requireVectorEqual(
        real.adapter.actuator_effort,
        sim.adapter.actuator_effort,
        "adapter effort");
}

void prepareInferenceHarness(Harness& harness)
{
    constexpr const char* policy = "LW/robot_lab/leg_loco";
    harness.rl.SetPolicyRoot(POLICY_DIR);
    harness.rl.ReadYaml("LW", "base.yaml");
    harness.rl.PreloadModel(policy);
    harness.rl.PreloadLWPolicyContext(policy);
    harness.rl.ActivateLWPolicy(policy);
    harness.rl.control.gait_frequency = 1.5f;

    // Publish a nonzero command first so a subsequently latched fault exercises
    // the inference-frame boundary rather than relying on control-loop timing.
    harness.cycle(0.4f);
}

struct MotionInferenceSetup
{
    std::shared_ptr<CountingModel> model;
    std::uint64_t generation = 0;
};

MotionInferenceSetup prepareMotionInferenceHarness(
    Harness& harness,
    const std::vector<std::string>& observations,
    int observation_dimension,
    const char* policy = "LW/robot_lab/leg_to_wheel")
{
    harness.rl.SetPolicyRoot(POLICY_DIR);
    harness.rl.ReadYaml("LW", "base.yaml");
    YAML::Node policy_config = YAML::LoadFile(
        std::string(POLICY_DIR) + "/" + policy + "/config.yaml")[policy];
    policy_config["observations"] = observations;
    policy_config["num_observations"] = observation_dimension;
    harness.rl.preloaded_lw_policy_configs_[policy] =
        ValidateLWPolicyConfiguration(
            harness.rl.params.config_node,
            policy_config,
            "runtime-motion-contract");
    auto model = std::make_shared<CountingModel>();
    harness.rl.preloaded_models_[policy] = model;
    harness.rl.PreloadLWPolicyContext(policy);
    const std::uint64_t generation =
        harness.rl.ActivateLWPolicy(policy);
    harness.cycle(0.4f);
    return {std::move(model), generation};
}

void testTorqueWarningPrintingDoesNotChangeDetection()
{
    LWInferenceTraceSnapshot printed_trace;
    for (const bool silent : {false, true})
    {
        Harness harness;
        const auto setup = prepareMotionInferenceHarness(harness, {"ang_vel"}, 3);
        setup.model->actions[4] = 20.0f;
        LWInferenceCycleHooks hooks;
        if (silent)
        {
            hooks.print_torque_warnings = false;
        }
        std::ostringstream captured;
        auto* previous = std::cout.rdbuf(captured.rdbuf());
        try
        {
            harness.core.runInferenceCycle(false, hooks);
        }
        catch (...)
        {
            std::cout.rdbuf(previous);
            throw;
        }
        std::cout.rdbuf(previous);
        require((captured.str().find("Torque(") == std::string::npos) == silent,
            "torque warning printing does not match the requested mode");
        require(harness.core.safetySnapshot().decision.latest_event
                    == LWSafetyEvent::TorqueLimitWarning,
            "silent torque warning lost the diagnostic safety event");
        require(!harness.core.controlledFallbackLatched(),
            "torque diagnostic unexpectedly changed control safety");
        LWInferenceTraceSnapshot trace;
        require(harness.core.readInferenceTrace(trace), "torque diagnostic blocked publication");
        require(trace.observations.actions[4] == 20.0f
                    && trace.output_dof_tau[4] > 120.0f,
            "torque logging mode changed the action or hid the exceedance");
        if (!silent)
        {
            printed_trace = trace;
        }
        else
        {
            requireVectorEqual(trace.output_dof_pos, printed_trace.output_dof_pos,
                "silent mode position targets");
            requireVectorEqual(trace.output_dof_vel, printed_trace.output_dof_vel,
                "silent mode velocity targets");
            requireVectorEqual(trace.output_dof_tau, printed_trace.output_dof_tau,
                "silent mode calculated torques");
        }
    }
}

void testLegLocoArchiveObservationHistory()
{
    constexpr const char* policy = "LW/robot_lab/leg_loco";
    constexpr std::size_t frame_width = 39;
    constexpr std::size_t history_length = 10;
    Harness harness;
    auto& rl = harness.rl;
    rl.SetPolicyRoot(POLICY_DIR);
    rl.ReadYaml("LW", "base.yaml");
    rl.PreloadModel(policy);
    auto model = std::make_shared<CountingModel>();
    rl.preloaded_models_[policy] = model;
    rl.PreloadLWPolicyContext(policy);
    rl.ActivateLWPolicy(policy);
    rl.source.motor_state.q = rl.GetLWPolicyDefinition(policy)->runtime.default_dof_pos;
    std::fill(rl.source.motor_state.dq.begin(), rl.source.motor_state.dq.end(), 0.0f);
    rl.control.gait_frequency = 1.25f;

    const std::vector<float> stick = {0.0f, 1.0f, 0.5f, -1.0f, -0.5f,
                                      0.25f, -0.125f, 0.75f, -0.75f, 0.0f, 0.5f, 0.0f};
    std::vector<std::vector<float>> expected_frames;
    for (std::size_t step = 0; step < stick.size(); ++step)
    {
        const float sample = static_cast<float>(step + 1);
        rl.source.imu.gyroscope = {125.0f, -125.0f, sample};
        rl.source.motor_state.q[0] = 0.01f * sample;
        rl.source.motor_state.q[8] = sample;
        rl.source.motor_state.dq[8] = -140.0f;
        rl.source.motor_state.dq[9] = sample;
        model->actions[0] = sample;
        model->actions[9] = -sample;
        rl.SetLWJoystickYaw(stick[step] * rl.GetLWBaseRuntimeConfiguration().vel_command[2]);
        harness.core.runControlCycle({});
        harness.core.runInferenceCycle(false);
        const auto& input = model->last_input;
        require(model->forward_calls == step + 1 && input.size() == frame_width * history_length,
                "leg policy missed a control sample");

        // Archive offsets are relative to one complete actor observation.
        const float yaw = 0.35f * stick[step];
        std::vector<float> expected(frame_width, 0.0f);
        expected[0] = 25.0f;
        expected[1] = -25.0f;
        expected[2] = 0.25f * sample;
        expected[5] = -1.0f;  // projected gravity, z
        expected[8] = yaw;
        expected[9] = 0.01f * sample;
        expected[27] = -5.0f;  // wheel velocities follow the eight leg velocities
        expected[28] = 0.05f * sample;
        expected[29] = static_cast<float>(step);  // previous action, zero on entry
        expected[38] = -static_cast<float>(step);  // last action ends the frame
        expected_frames.push_back(std::move(expected));

        for (std::size_t frame = 0; frame < history_length; ++frame)
        {
            const std::size_t age = history_length - 1 - frame;
            const std::size_t sample_index = step >= age ? step - age : 0;
            const float* begin = input.data() + frame * frame_width;
            requireVectorEqual(
                std::vector<float>(begin, begin + frame_width), expected_frames[sample_index],
                "leg observation history, step " + std::to_string(step)
                    + ", frame " + std::to_string(frame));
        }
    }
}

void testTargetClippingAndInvalidModelOutputs()
{
    for (const char* policy : {"LW/robot_lab/leg_loco",
                               "LW/robot_lab/wheel_loco",
                               "LW/robot_lab/leg_to_wheel",
                               "LW/robot_lab/wheel_to_leg"})
    {
        for (const float requested_target : {-101.0f, -100.0f, 0.0f, 3.0f, 100.0f, 101.0f})
        {
            Harness harness;
            const auto setup = prepareMotionInferenceHarness(
                harness, {"actions"}, kNumDofs, policy);
            const auto definition = harness.rl.GetLWPolicyDefinition(policy);
            const auto& config = definition->runtime;
            std::vector<float> expected_pos(kNumDofs), expected_vel(kNumDofs);
            std::vector<float> expected_previous(kNumDofs);
            for (std::size_t i = 0; i < kNumDofs; ++i)
            {
                const bool wheel = config.wheel_mask[i] != 0;
                const float offset = wheel ? 0.0f : config.default_dof_pos[i];
                setup.model->actions[i] = (requested_target - offset) / config.action_scale[i];
                const float bounded = std::max(config.clip_actions_lower[i],
                    std::min(requested_target, config.clip_actions_upper[i]));
                expected_pos[i] = wheel ? config.default_dof_pos[i] : bounded;
                expected_vel[i] = wheel ? bounded : 0.0f;
                expected_previous[i] = std::max(-config.clip_obs,
                    std::min(setup.model->actions[i], config.clip_obs));
            }
            harness.core.runInferenceCycle(false);
            LWInferenceTraceSnapshot trace;
            require(harness.core.readInferenceTrace(trace), "target-clipped inference was not published");
            requireVectorEqual(trace.observations.actions, setup.model->actions,
                "raw model actions must remain unmodified");
            requireVectorEqual(trace.output_dof_pos, expected_pos, "bounded position target");
            requireVectorEqual(trace.output_dof_vel, expected_vel, "bounded velocity target");
            std::vector<float> expected_tau(kNumDofs);
            for (std::size_t i = 0; i < kNumDofs; ++i)
            {
                expected_tau[i] = config.rl_kp[i] * (trace.output_dof_pos[i] - trace.observations.dof_pos[i])
                    + config.rl_kd[i] * (trace.output_dof_vel[i] - trace.observations.dof_vel[i]);
            }
            requireVectorEqual(trace.output_dof_tau, expected_tau, "PD must use bounded targets");
            require(std::all_of(setup.model->last_input.begin(), setup.model->last_input.end(),
                    [](float value) { return value == 0.0f; }),
                "initial previous-action history must be zero");
            harness.core.runInferenceCycle(false);
            require(setup.model->forward_calls == 1, "duplicate input advanced inference");

            harness.cycle(0.4f);
            harness.core.runInferenceCycle(false);
            require(setup.model->forward_calls == 2, "next input did not infer exactly once");
            const auto& input = setup.model->last_input;
            require(input.size() >= kNumDofs, "previous-action input is missing");
            requireVectorEqual(std::vector<float>(input.end() - kNumDofs, input.end()),
                expected_previous, "previous action must be raw action with observation clipping");
            require(std::all_of(input.begin(), input.end() - kNumDofs,
                    [](float value) { return value == 0.0f; }),
                "history must advance by only one frame");

            harness.rl.ActivateLWPolicy(policy);
            harness.cycle(0.4f);
            harness.core.runInferenceCycle(false);
            require(setup.model->forward_calls == 3, "reactivation inference is missing");
            require(std::all_of(setup.model->last_input.begin(), setup.model->last_input.end(),
                    [](float value) { return value == 0.0f; }),
                "reactivation must clear previous action and history");
        }
    }
    for (const float invalid : {std::numeric_limits<float>::quiet_NaN(),
                                std::numeric_limits<float>::infinity(),
                                -std::numeric_limits<float>::infinity()})
    {
        Harness harness;
        const auto setup = prepareMotionInferenceHarness(harness, {"ang_vel"}, 3);
        setup.model->actions[2] = invalid;
        harness.core.runInferenceCycle(false);
        require(setup.model->forward_calls == 1, "invalid-action model was not exercised");
        require(harness.core.safetySnapshot().decision.latest_event
                    == LWSafetyEvent::PolicyActionInvalid,
                "invalid model action was clipped or classified incorrectly");
        require(harness.core.controlledFallbackLatched(), "invalid action did not latch fallback");
        require(harness.adapter.actions.back() == LWSafetyAction::PassiveDamping,
                "invalid action did not request passive damping");
        require(harness.rl.LoadLWPolicyOutput() == nullptr, "invalid action output was published");
    }
    // A finite model output can overflow during scaling. Target clipping must
    // not hide that failure, including on the wheel velocity path.
    for (const std::size_t joint : {0U, 8U})
    {
        Harness harness;
        prepareMotionInferenceHarness(harness, {"ang_vel"}, 3);
        auto config = harness.rl.GetLWPolicyDefinition(
            "LW/robot_lab/leg_to_wheel")->runtime;
        config.action_scale[joint] = 2.0f;
        Observations<float> obs;
        obs.dof_pos.assign(kNumDofs, 0.0f);
        obs.dof_vel.assign(kNumDofs, 0.0f);
        std::vector<float> actions(kNumDofs, 0.0f);
        actions[joint] = std::numeric_limits<float>::max();
        std::vector<float> pos(kNumDofs), vel(kNumDofs), tau(kNumDofs);
        require(harness.core.acceptPolicyActions(actions, kNumDofs),
            "finite raw action was rejected before processing");
        harness.rl.ComputeLWOutput(config, obs, actions, pos, vel, tau);
        require(!harness.core.acceptPolicyOutputs(pos, vel, tau, kNumDofs),
            "target clipping concealed arithmetic overflow");
        require(harness.core.safetySnapshot().decision.latest_event
                    == LWSafetyEvent::PolicyOutputInvalid,
            "overflow did not retain output-invalid safety handling");
    }
}

LWMotionReferenceSnapshot makeMotionReference(
    std::uint64_t generation)
{
    LWMotionReferenceSnapshot reference;
    reference.generation = generation;
    reference.joint_pos.resize(kNumDofs);
    reference.joint_vel.resize(kNumDofs);
    for (std::size_t index = 0; index < kNumDofs; ++index)
    {
        reference.joint_pos[index] =
            0.1f * static_cast<float>(index + 1);
        reference.joint_vel[index] =
            -0.05f * static_cast<float>(index + 1);
    }
    reference.anchor_quat = {1.0f, 0.0f, 0.0f, 0.0f};
    reference.init_quat = {1.0f, 0.0f, 0.0f, 0.0f};
    return reference;
}

void testMotionReferenceRuntimeGating()
{
    {
        Harness harness;
        auto setup = prepareMotionInferenceHarness(
            harness,
            {"whole_body_tracking/motion_anchor_ori_b"},
            6);

        harness.core.runInferenceCycle(false);
        LWInferenceTraceSnapshot trace;
        require(
            setup.model->forward_calls == 0
                && !harness.core.readInferenceTrace(trace),
            "anchor-only inference ran without a motion reference");

        auto incomplete = makeMotionReference(setup.generation);
        incomplete.init_quat.clear();
        harness.rl.PublishLWMotionReference(std::move(incomplete));
        harness.core.runInferenceCycle(false);
        require(
            setup.model->forward_calls == 0,
            "anchor-only inference accepted an incomplete reference");

        harness.rl.PublishLWMotionReference(
            makeMotionReference(setup.generation));
        harness.core.runInferenceCycle(false);
        require(
            setup.model->forward_calls == 1
                && setup.model->last_input.size() == 6 * kLegToWheelHistoryFrames
                && harness.core.readInferenceTrace(trace)
                && trace.frame == 1,
            "anchor-only inference did not use the matching reference");
        std::vector<float> expected_anchor;
        for (size_t frame = 0; frame < kLegToWheelHistoryFrames; ++frame)
        {
            expected_anchor.insert(
                expected_anchor.end(),
                {1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f});
        }
        requireVectorEqual(
            setup.model->last_input,
            expected_anchor,
            "anchor-only observation");

        const std::uint64_t next_generation =
            harness.rl.ActivateLWPolicy("LW/robot_lab/leg_to_wheel");
        harness.cycle(0.4f);
        harness.core.runInferenceCycle(false);
        require(
            next_generation != setup.generation
                && setup.model->forward_calls == 1,
            "anchor-only inference accepted a prior-generation reference");
        harness.rl.PublishLWMotionReference(
            makeMotionReference(next_generation));
        harness.core.runInferenceCycle(false);
        require(
            setup.model->forward_calls == 2
                && harness.core.readInferenceTrace(trace)
                && trace.generation == next_generation
                && trace.frame == 1,
            "anchor-only inference did not recover with a matching generation");
    }

    {
        Harness harness;
        auto setup = prepareMotionInferenceHarness(
            harness,
            {"whole_body_tracking/motion_command"},
            20);
        harness.core.runInferenceCycle(false);
        require(
            setup.model->forward_calls == 0,
            "command-only inference ran without a motion reference");

        auto incomplete = makeMotionReference(setup.generation);
        incomplete.joint_vel.pop_back();
        harness.rl.PublishLWMotionReference(std::move(incomplete));
        harness.core.runInferenceCycle(false);
        require(
            setup.model->forward_calls == 0,
            "command-only inference accepted an incomplete reference");

        harness.rl.PublishLWMotionReference(
            makeMotionReference(setup.generation));
        harness.core.runInferenceCycle(false);
        require(
            setup.model->forward_calls == 1
                && setup.model->last_input.size() == 20 * kLegToWheelHistoryFrames,
            "command-only inference did not use the matching reference");
        std::vector<float> expected_command;
        const auto reference = makeMotionReference(setup.generation);
        for (size_t frame = 0; frame < kLegToWheelHistoryFrames; ++frame)
        {
            expected_command.insert(
                expected_command.end(),
                reference.joint_pos.begin(),
                reference.joint_pos.end());
            expected_command.insert(
                expected_command.end(),
                reference.joint_vel.begin(),
                reference.joint_vel.end());
        }
        requireVectorEqual(
            setup.model->last_input,
            expected_command,
            "command-only observation");
    }

    {
        Harness harness;
        auto setup = prepareMotionInferenceHarness(
            harness,
            {"ang_vel"},
            3);
        harness.core.runInferenceCycle(false);
        require(
            setup.model->forward_calls == 1
                && setup.model->last_input.size() == 3 * kLegToWheelHistoryFrames,
            "non-motion inference unnecessarily required a reference");
    }
}

void prepareGaitInferenceHarness(Harness& harness)
{
    // Exercise the phase clock independently of the deployed leg model's inputs.
    harness.rl.control.gait_frequency = 1.5f;
    prepareMotionInferenceHarness(
        harness, {"commands", "gait_phase"}, 5, "LW/robot_lab/leg_loco");
}

LWInferenceTraceSnapshot runInferenceObservationScenario(
    bool external_input_fault,
    LWSafetyEvent event = LWSafetyEvent::Count)
{
    Harness harness;
    prepareGaitInferenceHarness(harness);
    if (event != LWSafetyEvent::Count)
    {
        harness.core.reportSafetyEvent(event);
    }
    harness.core.runInferenceCycle(external_input_fault);

    LWInferenceTraceSnapshot trace;
    require(
        harness.core.readInferenceTrace(trace),
        "inference observation scenario did not publish a trace");
    return trace;
}

void requireStationaryCommandObservation(
    const LWInferenceTraceSnapshot& trace,
    const std::string& scenario)
{
    requireVectorEqual(
        trace.observations.commands,
        {0.0f, 0.0f, 0.0f},
        scenario + " commands");
    requireVectorEqual(
        trace.observations.gait_phase,
        {0.0f, 0.0f},
        scenario + " gait phase");
}

void testEffectiveCommandKeepsGaitObservationCoherent()
{
    const LWInferenceTraceSnapshot nominal =
        runInferenceObservationScenario(false);
    requireVectorEqual(
        nominal.observations.commands,
        {0.4f, -0.2f, 0.3f},
        "nominal commands");
    constexpr float pi = 3.14159265358979323846f;
    constexpr float expected_phase_time = 0.0f;
    requireVectorEqual(
        nominal.observations.gait_phase,
        {std::sin(2.0f * pi * expected_phase_time),
         std::cos(2.0f * pi * expected_phase_time)},
        "nominal gait phase");

    requireStationaryCommandObservation(
        runInferenceObservationScenario(
            false, LWSafetyEvent::JoystickUnavailable),
        "joystick fault");
    requireStationaryCommandObservation(
        runInferenceObservationScenario(
            false, LWSafetyEvent::ControlTimingDegraded),
        "control timing degradation");
    requireStationaryCommandObservation(
        runInferenceObservationScenario(true),
        "external input fault");
}

void testTemporaryInhibitionPreservesPhaseClock()
{
    Harness harness;
    prepareGaitInferenceHarness(harness);

    harness.core.runInferenceCycle(false);
    harness.cycle(0.4f);
    harness.core.runInferenceCycle(true);
    LWInferenceTraceSnapshot inhibited;
    require(
        harness.core.readInferenceTrace(inhibited),
        "temporary inhibition did not publish a trace");
    requireStationaryCommandObservation(inhibited, "temporary inhibition");

    harness.cycle(0.4f);
    harness.core.runInferenceCycle(false);
    LWInferenceTraceSnapshot recovered;
    require(
        harness.core.readInferenceTrace(recovered),
        "temporary inhibition recovery did not publish a trace");
    constexpr float pi = 3.14159265358979323846f;
    constexpr float expected_phase_time = 2.0f * 0.005f * 4.0f * 1.5f;
    requireVectorEqual(
        recovered.observations.gait_phase,
        {std::sin(2.0f * pi * expected_phase_time),
         std::cos(2.0f * pi * expected_phase_time)},
        "temporary inhibition recovery gait phase");
}

void testGaitClockCommitAndActivationBoundaries()
{
    Harness harness;
    prepareGaitInferenceHarness(harness);
    require(harness.core.gaitPhaseTime() == 0.0f, "initial gait clock not zero");
    harness.core.runInferenceCycle(false);
    LWInferenceTraceSnapshot first;
    require(harness.core.readInferenceTrace(first), "missing phase trace");
    const float delta = 0.005f * 4.0f * 1.5f;
    require(first.gait_phase_before == 0.0f && first.gait_phase_used == 0.0f
        && first.gait_phase_after == delta, "first phase commit boundary differs");
    for (int i = 0; i < 3; ++i)
    {
        harness.core.runInferenceCycle(false);
        require(harness.core.gaitPhaseTime() == delta,
                "duplicate/read advanced gait clock");
    }
    harness.rl.ActivateLWPolicy("LW/robot_lab/leg_loco");
    harness.cycle(0.4f);
    harness.core.runInferenceCycle(false);
    LWInferenceTraceSnapshot reactivated;
    require(harness.core.readInferenceTrace(reactivated)
        && reactivated.generation != first.generation
        && reactivated.frame == 1 && reactivated.gait_phase_used == 0.0f,
        "activation did not restart phase at episode zero");

    Harness failed;
    prepareGaitInferenceHarness(failed);
    LWInferenceCycleHooks hooks;
    hooks.after_forward = [](){throw std::runtime_error("injected pre-publication failure");};
    bool caught = false;
    try { failed.core.runInferenceCycle(false, hooks); }
    catch (const std::runtime_error&) { caught = true; }
    require(caught && failed.core.gaitPhaseTime() == 0.0f,
            "failed inference advanced phase");
    failed.core.runInferenceCycle(false);
    require(failed.core.gaitPhaseTime() == 0.0f,
            "retry of consumed failed input advanced phase");
}

void testNoGaitPoliciesRetainLegacyClock()
{
    Harness harness;
    const auto setup = prepareMotionInferenceHarness(harness, {"ang_vel"}, 3);
    harness.rl.control.gait_frequency = 1.25f;
    harness.cycle(0.4f);
    harness.core.runInferenceCycle(false);
    LWInferenceTraceSnapshot trace;
    require(harness.core.readInferenceTrace(trace), "missing non-gait trace");
    const float delta = 0.005f * 4.0f * 1.25f;
    require(trace.gait_phase_before == 0.0f && trace.gait_phase_used == delta
        && trace.gait_phase_after == delta
        && setup.model->last_input.size() == 3 * kLegToWheelHistoryFrames,
        "non-gait policy phase bookkeeping changed");
}

void testInputIsConsumedOnceAndHeldOutputRemainsUsable()
{
    Harness harness;
    prepareInferenceHarness(harness);

    harness.core.runInferenceCycle(false);
    LWInferenceTraceSnapshot first_trace;
    require(
        harness.core.readInferenceTrace(first_trace),
        "first input did not publish an inference trace");
    const auto first_output = harness.rl.LoadLWPolicyOutput();
    require(
        static_cast<bool>(first_output),
        "first input did not publish policy output");

    harness.core.runInferenceCycle(false);
    LWInferenceTraceSnapshot duplicate_trace;
    require(
        harness.core.readInferenceTrace(duplicate_trace),
        "duplicate input unexpectedly cleared the last trace");
    const auto duplicate_output = harness.rl.LoadLWPolicyOutput();
    require(
        duplicate_trace.frame == first_trace.frame
            && duplicate_trace.source_input_sequence
                == first_trace.source_input_sequence
            && duplicate_output
            && duplicate_output->sequence == first_output->sequence,
        "duplicate input advanced inference output");

    harness.rl.nominal->RLControlLW();
    const auto first_command = harness.rl.robot_command;
    std::fill(
        harness.rl.robot_command.motor_command.q.begin(),
        harness.rl.robot_command.motor_command.q.end(),
        -999.0f);
    harness.rl.nominal->RLControlLW();
    requireCommandEqual(first_command, harness.rl.robot_command);

    harness.cycle(0.4f);
    harness.core.runInferenceCycle(false);
    LWInferenceTraceSnapshot recovered_trace;
    require(
        harness.core.readInferenceTrace(recovered_trace)
            && recovered_trace.frame == first_trace.frame + 1
            && recovered_trace.source_input_sequence
                > first_trace.source_input_sequence
            && recovered_trace.source_state_time
                > first_trace.source_state_time,
        "fresh control input did not recover inference progress");
    require(
        !harness.core.safetySnapshot().decision.controlled_fallback_latched,
        "duplicate input incorrectly latched controlled fallback");
}

void testStalledControlInputTriggersS2Parity()
{
    Harness real;
    Harness sim;
    prepareInferenceHarness(real);
    prepareInferenceHarness(sim);
    real.core.runInferenceCycle(false);
    sim.core.runInferenceCycle(false);
    const auto real_output = real.rl.LoadLWPolicyOutput();
    const auto sim_output = sim.rl.LoadLWPolicyOutput();
    require(
        real_output && sim_output,
        "active inference consumer did not publish its first output");

    std::this_thread::sleep_for(std::chrono::milliseconds(70));
    real.core.runInferenceCycle(false);
    sim.core.runInferenceCycle(false);

    requireSafetyEqual(real, sim);
    const auto snapshot = real.core.safetySnapshot();
    require(
        snapshot.decision.latest_event
            == LWSafetyEvent::PolicyInputUnavailable
            && snapshot.decision.highest_severity
                == LWSafetySeverity::ControlledFallback
            && snapshot.decision.controlled_fallback_latched,
        "stalled control input did not latch S2 policy-input fallback");
    require(
        real.rl.LoadLWPolicyOutput()->sequence == real_output->sequence
            && sim.rl.LoadLWPolicyOutput()->sequence
                == sim_output->sequence,
        "stalled control producer allowed repeated output publication");
}

void testPolicyGenerationSwitchWaitsForMatchingInput()
{
    Harness harness;
    prepareInferenceHarness(harness);
    const std::uint64_t old_generation =
        harness.rl.LoadLWPolicyActivation()->generation;
    const std::uint64_t new_generation = harness.rl.ActivateLWPolicy(
        "LW/robot_lab/leg_loco");
    require(new_generation != old_generation, "policy generation did not change");

    harness.core.runInferenceCycle(false);
    LWInferenceTraceSnapshot trace;
    require(
        !harness.core.readInferenceTrace(trace)
            && !harness.rl.LoadLWPolicyOutput(),
        "new policy generation consumed an old-generation input");
    require(
        !harness.core.safetySnapshot().decision.controlled_fallback_latched,
        "expected generation transition latched fallback");

    harness.cycle(0.4f);
    harness.core.runInferenceCycle(false);
    require(
        harness.core.readInferenceTrace(trace)
            && trace.generation == new_generation
            && trace.frame == 1,
        "matching input did not start the new policy generation");
}

void testPolicyGenerationSwitchBindsTypedRuntimeConfiguration()
{
    Harness harness;
    constexpr const char* leg_policy = "LW/robot_lab/leg_loco";
    constexpr const char* wheel_policy = "LW/robot_lab/wheel_loco";
    harness.rl.SetPolicyRoot(POLICY_DIR);
    harness.rl.ReadYaml("LW", "base.yaml");
    harness.rl.PreloadModel(leg_policy);
    harness.rl.PreloadModel(wheel_policy);
    harness.rl.PreloadLWPolicyContext(leg_policy);
    harness.rl.PreloadLWPolicyContext(wheel_policy);

    const auto leg_definition =
        harness.rl.GetLWPolicyDefinition(leg_policy);
    const auto wheel_definition =
        harness.rl.GetLWPolicyDefinition(wheel_policy);
    require(
        leg_definition && wheel_definition,
        "typed policy definitions were not retained");
    require(
        leg_definition->runtime.action_scale != wheel_definition->runtime.action_scale
            && leg_definition->runtime.default_dof_pos != wheel_definition->runtime.default_dof_pos,
        "test policies do not expose distinct typed configurations");

    const std::uint64_t leg_generation =
        harness.rl.ActivateLWPolicy(leg_policy);
    const auto leg_activation = harness.rl.LoadLWPolicyActivation();
    require(
        leg_activation
            && leg_activation->generation == leg_generation
            && leg_activation->definition == leg_definition.get(),
        "leg generation was not bound to its typed definition");

    const std::uint64_t wheel_generation =
        harness.rl.ActivateLWPolicy(wheel_policy);
    const auto wheel_activation = harness.rl.LoadLWPolicyActivation();
    require(
        wheel_activation
            && wheel_activation->generation == wheel_generation
            && wheel_generation != leg_generation
            && wheel_activation->definition == wheel_definition.get(),
        "wheel generation did not atomically replace the typed definition");
}

void testNominalReplayParity()
{
    Harness real;
    Harness sim;
    real.cycle();
    sim.cycle();
    require(real.rl.delivered.size() == 1, "real replay did not deliver");
    require(sim.rl.delivered.size() == 1, "sim replay did not deliver");
    requireCommandEqual(real.rl.delivered.back(), sim.rl.delivered.back());
    require(
        real.rl.fsm.current_state_->GetStateName()
            == sim.rl.fsm.current_state_->GetStateName(),
        "FSM state differs");
    requireSafetyEqual(real, sim);
}

void testExactPolicyInferenceReplayParity()
{
    Harness real;
    Harness sim;
    constexpr const char* policy = "LW/robot_lab/leg_loco";
    for (Harness* harness : {&real, &sim})
    {
        harness->rl.SetPolicyRoot(POLICY_DIR);
        harness->rl.ReadYaml("LW", "base.yaml");
        harness->rl.PreloadModel(policy);
        harness->rl.PreloadLWPolicyContext(policy);
        harness->rl.ActivateLWPolicy(policy);
        harness->rl.control.gait_frequency = 1.5f;
        harness->cycle(0.4f);
        harness->core.runInferenceCycle(false);
    }

    LWInferenceTraceSnapshot real_trace;
    LWInferenceTraceSnapshot sim_trace;
    require(real.core.readInferenceTrace(real_trace),
            "real inference trace was not published");
    require(sim.core.readInferenceTrace(sim_trace),
            "sim inference trace was not published");
    require(real_trace.generation == sim_trace.generation,
            "policy generation differs");
    require(real_trace.frame == sim_trace.frame, "policy frame differs");
    require(
        real_trace.source_input_sequence
            == sim_trace.source_input_sequence,
        "policy input sequence differs");
    requireObservationEqual(real_trace.observations, sim_trace.observations);
    requireVectorEqual(
        real_trace.output_dof_pos,
        sim_trace.output_dof_pos,
        "policy output q");
    requireVectorEqual(
        real_trace.output_dof_vel,
        sim_trace.output_dof_vel,
        "policy output dq");
    requireVectorEqual(
        real_trace.output_dof_tau,
        sim_trace.output_dof_tau,
        "policy output tau");
    requireSafetyEqual(real, sim);
}

void testExactTransitionPolicyInferenceReplayParity()
{
    for (const std::string policy : {
             "LW/robot_lab/leg_to_wheel",
             "LW/robot_lab/wheel_to_leg"})
    {
        Harness real;
        Harness sim;
        for (Harness* harness : {&real, &sim})
        {
            harness->rl.SetPolicyRoot(POLICY_DIR);
            harness->rl.ReadYaml("LW", "base.yaml");
            harness->rl.PreloadModel(policy);
            harness->rl.PreloadLWPolicyContext(policy);
            MotionLoaderLW* player =
                harness->rl.GetPreloadedLWMotionPlayer(policy);
            require(player != nullptr, policy + " motion was not preloaded");
            harness->rl.motion_loader_lw = player;
            const std::uint64_t generation =
                harness->rl.ActivateLWPolicy(
                    policy, player->GetDuration());
            harness->rl.PublishCurrentLWMotionReference(generation);
            harness->cycle(0.0f);
            harness->core.runInferenceCycle(false);
        }

        LWInferenceTraceSnapshot real_trace;
        LWInferenceTraceSnapshot sim_trace;
        require(
            real.core.readInferenceTrace(real_trace)
                && sim.core.readInferenceTrace(sim_trace),
            policy + " did not publish an inference trace");
        require(
            real_trace.generation == sim_trace.generation
                && real_trace.frame == sim_trace.frame,
            policy + " inference identity differs");
        requireVectorEqual(
            real_trace.output_dof_pos,
            sim_trace.output_dof_pos,
            policy + " output q");
        requireVectorEqual(
            real_trace.output_dof_vel,
            sim_trace.output_dof_vel,
            policy + " output dq");
        requireVectorEqual(
            real_trace.output_dof_tau,
            sim_trace.output_dof_tau,
            policy + " output tau");
        requireSafetyEqual(real, sim);
    }
}

void testS1PreservesRecoveryInputAndZerosVelocity()
{
    Harness real;
    Harness sim;
    real.core.reportSafetyEvent(LWSafetyEvent::ControlTimingDegraded);
    sim.core.reportSafetyEvent(LWSafetyEvent::ControlTimingDegraded);
    real.cycle(0.8f, Input::Keyboard::Num9, Input::Gamepad::B);
    sim.cycle(0.8f, Input::Keyboard::Num9, Input::Gamepad::B);

    for (Harness* harness : {&real, &sim})
    {
        require(
            harness->rl.nominal->observed_keyboard == Input::Keyboard::Num9,
            "S1 cleared the keyboard recovery input");
        require(
            harness->rl.nominal->observed_gamepad == Input::Gamepad::B,
            "S1 cleared the gamepad recovery input");
        requireVectorEqual(
            harness->rl.nominal->observed_velocity,
            {0.0f, 0.0f, 0.0f},
            "S1 velocity");
    }
    requireSafetyEqual(real, sim);
}

void testLWKeyboardVelocityCommandsAreIgnored()
{
    for (const auto keyboard : {
             Input::Keyboard::W,
             Input::Keyboard::S,
             Input::Keyboard::A,
             Input::Keyboard::D,
             Input::Keyboard::Q,
             Input::Keyboard::E,
             Input::Keyboard::Space})
    {
        Harness real;
        Harness sim;
        real.cycle(0.6f, keyboard);
        sim.cycle(0.6f, keyboard);

        for (Harness* harness : {&real, &sim})
        {
            require(
                harness->rl.nominal->observed_keyboard == keyboard,
                "LW FSM did not observe the keyboard event");
            requireVectorEqual(
                {harness->rl.control.x,
                 harness->rl.control.y,
                 harness->rl.control.yaw},
                {0.6f, -0.2f, 0.3f},
                "LW keyboard changed joystick velocity");
        }
        requireSafetyEqual(real, sim);
    }
}

void testNonLWStateControllerRetainsLegacyKeyboardVelocity()
{
    ReplayRL rl;
    rl.control.x = 0.6f;
    rl.control.SetKeyboard(Input::Keyboard::W);
    rl.StateController(&rl.robot_state, &rl.robot_command);
    require(
        std::fabs(rl.control.x - 0.7f) <= 1.0e-6f,
        "non-LW StateController lost its legacy keyboard velocity behavior");
}

void testS2ExecutesPassiveDamping()
{
    Harness real;
    Harness sim;
    real.core.reportSafetyEvent(LWSafetyEvent::InferenceLoopException);
    sim.core.reportSafetyEvent(LWSafetyEvent::InferenceLoopException);
    real.cycle();
    sim.cycle();

    for (Harness* harness : {&real, &sim})
    {
        require(harness->rl.delivered.size() == 1, "S2 command was not delivered");
        require(
            harness->rl.fsm.current_state_->GetStateName()
                == "RLFSMStatePassive",
            "S2 did not enter Passive");
        const auto& command = harness->rl.delivered.back().motor_command;
        for (size_t index = 0; index < kNumDofs; ++index)
        {
            require(command.q[index] == harness->rl.source.motor_state.q[index],
                    "S2 did not retain current q");
            require(command.dq[index] == 0.0f, "S2 dq was not zero");
            require(command.tau[index] == 0.0f, "S2 tau was not zero");
            require(command.kp[index] == 0.0f, "S2 Kp was not zero");
            require(command.kd[index] == 5.0f, "S2 Kd was not five");
        }
    }
    requireCommandEqual(real.rl.delivered.back(), sim.rl.delivered.back());
    requireSafetyEqual(real, sim);
}

void testAttitudeFallbackIsDeliveredInTheTriggeringCycle()
{
    constexpr float half_angle = 76.0f * 0.017453292519943295f / 2.0f;
    for (const std::string state_name : {
             "RLFSMStateRLLocomotion_Leg",
             "RLFSMStateRLLocomotion_Wheel",
             "RLFSMStateRL_LegToWheel",
             "RLFSMStateRL_WheelToLeg"})
    {
        for (const bool entering_state : {false, true})
        {
            for (const int axis : {1, 2})
            {
                for (const float sign : {-1.0f, 1.0f})
                {
                    Harness real;
                    Harness sim;
                    for (Harness* harness : {&real, &sim})
                    {
                        auto active = std::make_shared<ReplayState>(
                            harness->rl, state_name, 0.25f);
                        auto getup = std::make_shared<ReplayState>(
                            harness->rl, "RLFSMStateGetUp_Leg", 0.25f);
                        harness->rl.fsm.AddState(active);
                        harness->rl.fsm.AddState(getup);
                        harness->rl.fsm.SetInitialState(
                            entering_state ? getup->GetStateName() : state_name);
                        harness->cycle();
                        require(harness->rl.delivered.size() == 1,
                                "nominal command was not delivered");
                        harness->rl.source.imu.quaternion =
                            {std::cos(half_angle), 0.0f, 0.0f, 0.0f};
                        harness->rl.source.imu.quaternion[axis] =
                            sign * std::sin(half_angle);
                        if (entering_state)
                        {
                            harness->rl.fsm.RequestStateChange(state_name);
                        }
                        harness->cycle();
                        require(harness->rl.delivered.size() == 2,
                                "attitude fault retained the previous command");
                        require(harness->rl.fsm.current_state_->GetStateName()
                                    == "RLFSMStatePassive",
                                "attitude fault did not enter Passive this cycle");
                        require(harness->core.controlledFallbackLatched()
                                    && !harness->core.terminalLatched()
                                    && !harness->core.safetySnapshot().shutdown_requested
                                    && !harness->adapter.shutdown_requested,
                                "attitude fault did not remain in running S2");
                        require(harness->adapter.actions.size() == 1
                                    && harness->adapter.actions.back()
                                        == LWSafetyAction::PassiveDamping,
                                "attitude fault requested a terminal action");
                        RobotCommand<float> expected;
                        expected.motor_command.resize(kNumDofs);
                        expected.motor_command.q = harness->rl.source.motor_state.q;
                        expected.motor_command.dq.assign(kNumDofs, 0.0f);
                        expected.motor_command.tau.assign(kNumDofs, 0.0f);
                        expected.motor_command.kp.assign(kNumDofs, 0.0f);
                        expected.motor_command.kd.assign(kNumDofs, 5.0f);
                        requireCommandEqual(harness->rl.delivered.back(), expected);

                        // Restoring attitude and pressing GetUp must not clear S2.
                        harness->rl.source.imu.quaternion = {1.0f, 0.0f, 0.0f, 0.0f};
                        harness->cycle(0.6f, Input::Keyboard::Num0, Input::Gamepad::A);
                        require(harness->rl.delivered.size() == 3
                                    && harness->rl.fsm.current_state_->GetStateName()
                                        == "RLFSMStatePassive"
                                    && harness->rl.control.x == 0.0f
                                    && harness->rl.control.y == 0.0f
                                    && harness->rl.control.yaw == 0.0f
                                    && harness->rl.control.current_keyboard
                                        == Input::Keyboard::None
                                    && harness->rl.control.current_gamepad
                                        == Input::Gamepad::None
                                    && harness->core.controlledFallbackLatched(),
                                "attitude fallback recovered without a restart");
                        requireCommandEqual(harness->rl.delivered.back(), expected);
                        require(harness->adapter.actions.size() == 1,
                                "latched attitude fault was repeatedly reported");
                    }
                    requireSafetyEqual(real, sim);
                    requireCommandEqual(real.rl.delivered.back(), sim.rl.delivered.back());
                }
            }
        }
    }
}

void testGetDownIgnoresAngleButRejectsInvalidFeedback()
{
    Harness real;
    Harness sim;
    for (Harness* harness : {&real, &sim})
    {
        auto getdown = std::make_shared<ReplayState>(
            harness->rl, "RLFSMStateGetDown", 0.25f);
        harness->rl.fsm.AddState(getdown);
        harness->rl.fsm.SetInitialState(getdown->GetStateName());
        // 180-degree roll is valid feedback despite exceeding the angle limit.
        harness->rl.source.imu.quaternion = {0.0f, 1.0f, 0.0f, 0.0f};
        harness->cycle();
        require(harness->rl.delivered.size() == 1
                    && harness->rl.fsm.current_state_ == getdown
                    && harness->adapter.actions.empty(),
                "GetDown incorrectly applied attitude protection");
        require(harness->rl.delivered.back().motor_command.kp[0] == 20.0f,
                "GetDown command was replaced with damping");

        harness->rl.source.imu.quaternion[0] =
            std::numeric_limits<float>::quiet_NaN();
        harness->cycle();
        require(harness->rl.delivered.size() == 1
                    && harness->core.terminalLatched()
                    && harness->adapter.shutdown_requested
                    && harness->adapter.actions.back()
                        == LWSafetyAction::HardDisableAndShutdown,
                "GetDown bypassed invalid-feedback protection");
    }
    requireSafetyEqual(real, sim);
}

void testInvalidFinalCommandRemainsTerminalDuringDamping()
{
    Harness harness;
    harness.core.reportSafetyEvent(LWSafetyEvent::AttitudeLimitExceeded);
    LWControlCycleHooks hooks;
    hooks.adapter_controls = [&harness]()
    {
        harness.rl.robot_command.motor_command.kd[0] =
            std::numeric_limits<float>::quiet_NaN();
    };
    harness.core.runControlCycle(hooks);
    require(harness.rl.delivered.empty()
                && harness.core.terminalLatched()
                && harness.adapter.shutdown_requested,
            "S2 bypassed invalid final command protection");
}

void testS3AndS4LatchAndZeroActuators()
{
    for (const auto event : {
             LWSafetyEvent::MotorHardwareFault,
             LWSafetyEvent::ControlLoopException})
    {
        Harness real;
        Harness sim;
        real.core.reportSafetyEvent(event);
        sim.core.reportSafetyEvent(event);
        real.cycle();
        sim.cycle();
        require(real.rl.delivered.empty(), "terminal real command was delivered");
        require(sim.rl.delivered.empty(), "terminal sim command was delivered");
        requireSafetyEqual(real, sim);
        for (float effort : sim.adapter.actuator_effort)
        {
            require(effort == 0.0f, "terminal sim actuator was not zero");
        }
        const bool expect_shutdown =
            event == LWSafetyEvent::ControlLoopException;
        require(
            sim.adapter.shutdown_requested == expect_shutdown,
            "S3/S4 shutdown recording differs");
    }
}

void testInjectedFaultDecisionParity()
{
    const auto compare_event = [](LWSafetyEvent event)
    {
        Harness real;
        Harness sim;
        real.core.reportSafetyEvent(event);
        sim.core.reportSafetyEvent(event);
        requireSafetyEqual(real, sim);
    };

    compare_event(LWSafetyEvent::PolicyOutputUnavailable);
    compare_event(LWSafetyEvent::PolicyInputUnavailable);

    {
        Harness real;
        Harness sim;
        real.core.handleControlTiming(false, 3);
        sim.core.handleControlTiming(false, 3);
        requireSafetyEqual(real, sim);
    }
    {
        for (const auto status : {
                 LWPolicyOutputStatus::Incomplete,
                 LWPolicyOutputStatus::Stale,
                 LWPolicyOutputStatus::GenerationMismatch})
        {
            Harness real;
            Harness sim;
            real.core.handlePolicyOutputFault(status);
            sim.core.handlePolicyOutputFault(status);
            requireSafetyEqual(real, sim);
        }
    }
    {
        for (const std::string loop_name : {
                 "loop_rl", "loop_control", "unexpected_loop"})
        {
            Harness real;
            Harness sim;
            const auto error = std::make_exception_ptr(
                std::runtime_error("injected callback failure"));
            real.core.handleLoopError(loop_name, error);
            sim.core.handleLoopError(loop_name, error);
            requireSafetyEqual(real, sim);
        }
    }
    {
        Harness real;
        Harness sim;
        real.core.handleControlTiming(true, 7);
        sim.core.handleControlTiming(true, 7);
        requireSafetyEqual(real, sim);
        require(real.core.terminalLatched(), "fatal timing did not latch terminal");
    }
    {
        Harness real;
        Harness sim;
        std::vector<float> actions(kNumDofs, 0.0f);
        actions[2] = std::numeric_limits<float>::quiet_NaN();
        require(!real.core.acceptPolicyActions(actions, kNumDofs),
                "real accepted NaN action");
        require(!sim.core.acceptPolicyActions(actions, kNumDofs),
                "sim accepted NaN action");
        requireSafetyEqual(real, sim);
    }
    {
        Harness real;
        Harness sim;
        std::vector<float> q(kNumDofs, 0.0f);
        std::vector<float> dq(kNumDofs, 0.0f);
        std::vector<float> tau(kNumDofs, 0.0f);
        tau[4] = std::numeric_limits<float>::infinity();
        require(!real.core.acceptPolicyOutputs(q, dq, tau, kNumDofs),
                "real accepted Inf output");
        require(!sim.core.acceptPolicyOutputs(q, dq, tau, kNumDofs),
                "sim accepted Inf output");
        requireSafetyEqual(real, sim);
    }
    {
        Harness real;
        Harness sim;
        real.rl.source.imu.gyroscope[0] =
            std::numeric_limits<float>::quiet_NaN();
        sim.rl.source.imu.gyroscope[0] =
            std::numeric_limits<float>::quiet_NaN();
        real.cycle();
        sim.cycle();
        requireSafetyEqual(real, sim);
        require(real.core.terminalLatched(), "NaN feedback did not latch terminal");
    }
    {
        Harness real;
        Harness sim;
        real.rl.nominal->offset = std::numeric_limits<float>::quiet_NaN();
        sim.rl.nominal->offset = std::numeric_limits<float>::quiet_NaN();
        real.cycle();
        sim.cycle();
        requireSafetyEqual(real, sim);
        require(real.rl.delivered.empty(), "invalid real command was delivered");
        require(sim.rl.delivered.empty(), "invalid sim command was delivered");
        require(real.core.terminalLatched(), "invalid command did not latch terminal");
    }
}
} // namespace

int main()
{
    try
    {
        testNominalReplayParity();
        testExactPolicyInferenceReplayParity();
        testLegLocoArchiveObservationHistory();
        testExactTransitionPolicyInferenceReplayParity();
        testEffectiveCommandKeepsGaitObservationCoherent();
        testTemporaryInhibitionPreservesPhaseClock();
        testInputIsConsumedOnceAndHeldOutputRemainsUsable();
        testGaitClockCommitAndActivationBoundaries();
        testNoGaitPoliciesRetainLegacyClock();
        testMotionReferenceRuntimeGating();
        testTorqueWarningPrintingDoesNotChangeDetection();
        testTargetClippingAndInvalidModelOutputs();
        testStalledControlInputTriggersS2Parity();
        testPolicyGenerationSwitchWaitsForMatchingInput();
        testPolicyGenerationSwitchBindsTypedRuntimeConfiguration();
        testS1PreservesRecoveryInputAndZerosVelocity();
        testLWKeyboardVelocityCommandsAreIgnored();
        testNonLWStateControllerRetainsLegacyKeyboardVelocity();
        testS2ExecutesPassiveDamping();
        testAttitudeFallbackIsDeliveredInTheTriggeringCycle();
        testGetDownIgnoresAngleButRejectsInvalidFeedback();
        testInvalidFinalCommandRemainsTerminalDuringDamping();
        testS3AndS4LatchAndZeroActuators();
        testInjectedFaultDecisionParity();
        std::cout << "LW runtime parity tests passed" << std::endl;
        return EXIT_SUCCESS;
    }
    catch (const std::exception& exception)
    {
        std::cerr << "LW runtime parity tests failed: "
                  << exception.what() << std::endl;
        return EXIT_FAILURE;
    }
}
