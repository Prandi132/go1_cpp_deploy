#include "FSM/State_RLBase.h"
#include "isaaclab/envs/mdp/terminations.h"
#include <cmath>
#include <ctime>
#include <iostream>
#include <utility>

using go1::Clock;

namespace
{
std::string time_string(std::chrono::system_clock::time_point now, const char* format)
{
    const auto calendar = std::chrono::system_clock::to_time_t(now);
    std::ostringstream stream;
    stream << std::put_time(std::localtime(&calendar), format);
    return stream.str();
}

struct JointPosPacket
{
    uint32_t magic = 0x4a504f53;  // JPOS
    uint32_t sequence = 0;
    uint64_t time_ns = 0;
    go1::Joints q{};
};
static_assert(sizeof(JointPosPacket) == 64);

std::int64_t elapsed_ns(Clock::time_point start)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
}
}

State_RLBase::State_RLBase(go1::ControlContext& control, std::size_t slot,
                           std::shared_ptr<go1::PolicyExport> policy, go1::FixedCommand fixed_command,
                           const std::array<bool, go1::slot_names.size()>& enabled,
                           const std::filesystem::path& policy_dir, const YAML::Node& config)
    : FSMState(go1::policy_state(slot), go1::slot_names[slot], control), slot_(slot),
      policy_(std::move(policy)), fixed_command_(fixed_command)
{
    registered_checks.emplace_back([this] { return control_.pose_pressed(); }, go1::FixSquat);
    register_stop();
    register_policies(enabled);
    register_timeout();
    registered_checks.emplace_back([this] {
        const auto tilted = isaaclab::mdp::bad_orientation(control_.feedback.gravity[2], 2.0f);
        if (tilted) std::clog << "Bad orientation during policy. Returning to Passive.\n";
        return tilted;
    }, go1::Passive);

    const auto logging = config["logging"];
    if (logging && logging["enabled"].as<bool>(false)) {
        logging_period_ = std::chrono::duration<double>(logging["dt"].as<double>(logging_period_.count()));
        const auto stamp = time_string(std::chrono::system_clock::now(), "%Y-%m-%d_%H-%M-%S");
        logger_ = std::make_unique<DataLogger>(
            (policy_dir / "logs" / ("run_data_" + stamp + "_" + go1::slot_names[slot_] + ".csv")).string());
    }

    const auto inference_logging = config["inference_logging"];
    const bool default_inference_logging = getState() == go1::Velocity_Down || getState() == go1::Velocity_Right;
    const bool log_inference = inference_logging && inference_logging.IsMap()
        ? inference_logging["enabled"].as<bool>(default_inference_logging)
        : default_inference_logging;
    if (log_inference) {
        const auto now = std::chrono::system_clock::now();
        const auto stamp = time_string(now, "%Y-%m-%d_%H-%M-%S");
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        const auto path = policy_dir / "logs" /
            ("inference_" + stamp + "_" + std::to_string(ns % 1000000000) + "_" + go1::slot_names[slot_] + ".csv");
        try {
            inference_log_ = std::make_unique<go1::InferenceLog>(path);
            std::clog << "Inference CSV: " << path << '\n';
        } catch (const std::exception& error) {
            std::clog << "Inference CSV disabled: " << error.what() << '\n';
        }
    }

    const auto udp = config["joint_pos_udp"];
    if (udp && udp["enabled"].as<bool>(false)) {
        try {
            udp_period_ = std::chrono::duration<double>(udp["dt"].as<double>(udp_period_.count()));
            if (!std::isfinite(udp_period_.count()) || udp_period_.count() <= 0) {
                throw std::runtime_error("joint_pos_udp.dt must be positive");
            }
            joint_udp_ = std::make_unique<UdpSocket>(udp["host"].as<std::string>("127.0.0.1"),
                                                     udp["port"].as<uint16_t>(15000));
        } catch (const std::exception& error) {
            std::clog << "Joint position UDP disabled: " << error.what() << '\n';
        }
    }
    logging_start_ = Clock::now();
    last_log_ = last_udp_ = logging_start_;
}

State_RLBase::~State_RLBase()
{
    exit();
}

void State_RLBase::enter()
{
    const auto initial = Input{control_.feedback, fixed_started_.has_value()};
    const auto& data = policy_->environment().robot->data;
    std::copy(data.joint_stiffness.begin(), data.joint_stiffness.end(), control_.targets->kp.begin());
    std::copy(data.joint_damping.begin(), data.joint_damping.end(), control_.targets->kd.begin());
    if (inference_log_) ++inference_episode_;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        input_ = initial;
        result_.reset();
        error_ = nullptr;
        stop_ = false;
    }
    std::clog << "Velocity (" << go1::slot_names[slot_] << ")\n";
    policy_thread_ = std::thread([this, initial] {
        try {
            run_policy(initial);
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            error_ = std::current_exception();
        }
    });
}

void State_RLBase::run()
{
    update_fixed_command();
    std::optional<Result> result;
    std::exception_ptr error;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        input_ = {control_.feedback, fixed_started_.has_value()};
        result = result_;
        if (result && result->inference && result->inference->first_send_ns < 0) {
            publishing_inference_ = result->inference;
        }
        error = error_;
    }
    if (error) std::rethrow_exception(error);
    if (result) {
        control_.targets->q = result->targets;
    }
    if (logger_ || joint_udp_) record_feedback(result ? &*result : nullptr);
}

void State_RLBase::post_run()
{
    FSMState::post_run();
    if (!publishing_inference_) return;

    std::shared_ptr<go1::InferenceFrame> completed;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        publishing_inference_->first_send_ns = elapsed_ns(logging_start_);
        if (!result_ || result_->inference != publishing_inference_) {
            completed = std::move(publishing_inference_);
        } else {
            publishing_inference_.reset();
        }
    }
    if (completed) inference_log_->finalize(completed);
}

void State_RLBase::exit()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_.notify_one();
    if (policy_thread_.joinable()) policy_thread_.join();
    if (publishing_inference_ && (!result_ || result_->inference != publishing_inference_)) {
        inference_log_->finalize(publishing_inference_);
    }
    publishing_inference_.reset();
    if (result_ && result_->inference) {
        inference_log_->finalize(result_->inference);
        result_->inference.reset();
    }
}

void State_RLBase::update_fixed_command()
{
    if (fixed_command_.enabled && control_.fixed_pressed()) {
        if (fixed_started_) {
            fixed_started_.reset();
            std::clog << "Fixed command stopped\n";
        } else {
            fixed_started_ = control_.now;
            std::clog << "Fixed command started\n";
        }
    }
    if (fixed_started_ && fixed_command_.duration_seconds > 0 &&
        control_.now - *fixed_started_ >= std::chrono::duration<float>(fixed_command_.duration_seconds)) {
        fixed_started_.reset();
        std::clog << "Fixed command completed\n";
    }
}

void State_RLBase::run_policy(const Input& initial)
{
    using Duration = Clock::duration;
    auto next = Clock::now();
    auto& env = policy_->reset(initial.feedback, fixed_command_, initial.fixed_active);
    const auto period = std::chrono::duration_cast<Duration>(std::chrono::duration<double>(env.step_dt));
    while (true) {
        Input sample;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (wake_.wait_until(lock, next, [this] { return stop_; })) return;
            sample = input_;
        }

        policy_->update_feedback(sample.feedback);
        env.fixed_command_active = sample.fixed_active;
        Result result;
        if (inference_log_) {
            result.inference = std::make_shared<go1::InferenceFrame>();
            result.inference->episode = inference_episode_;
            result.inference->inference_start_ns = elapsed_ns(logging_start_);
        }
        env.step(result.inference ? &result.inference->observations : nullptr);

        const auto targets = env.action_manager->processed_actions();
        const auto& ids = env.robot->data.joint_ids_map;
        for (std::size_t i = 0; i < ids.size(); ++i) result.targets[ids[i]] = targets[i];
        if (result.inference) {
            result.inference->step = env.episode_length;
            const auto& command = env.velocity_command();
            const auto& actions = env.last_inference_results.at("actions");
            std::copy(command.begin(), command.end(), result.inference->command.begin());
            std::copy(actions.begin(), actions.end(), result.inference->actions.begin());
            std::copy(targets.begin(), targets.end(), result.inference->targets.begin());
        }
        if (logger_) {
            if (env.last_inference_results.count("weights")) result.weights = env.last_inference_results.at("weights");
            if (env.last_inference_results.count("latent")) result.latent = env.last_inference_results.at("latent");
        }
        next += period;

        std::shared_ptr<go1::InferenceFrame> completed;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // post_run() closes an older frame if it is still being published.
            if (result_ && result_->inference != publishing_inference_) {
                completed = std::move(result_->inference);
            }
            result_ = std::move(result);
            if (result_->inference) inference_log_->enqueue(result_->inference);
        }
        if (completed) inference_log_->finalize(completed);
    }
}

void State_RLBase::record_feedback(const Result* result)
{
    const bool send = joint_udp_ && control_.now - last_udp_ >= udp_period_;
    const bool log = logger_ && result && control_.now - last_log_ >= logging_period_;
    if (!send && !log) return;
    const auto wall = std::chrono::system_clock::now();
    const auto epoch = wall.time_since_epoch();
    const auto& feedback = control_.feedback;
    const auto q = go1::sdk_order(feedback.q);
    if (send) {
        last_udp_ = control_.now;
        JointPosPacket packet;
        packet.sequence = udp_sequence_++;
        packet.time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(epoch).count();
        packet.q = q;
        joint_udp_->send(&packet, sizeof(packet));
    }
    if (!log) return;

    last_log_ = control_.now;
    const auto vector = [](const auto& array) { return std::vector<float>(array.begin(), array.end()); };
    const auto elapsed = std::chrono::duration<float>(control_.now - logging_start_).count();
    std::ostringstream unix_time;
    unix_time << std::fixed << std::setprecision(2) << std::chrono::duration<double>(epoch).count();
    const auto centiseconds = std::chrono::duration_cast<std::chrono::milliseconds>(epoch).count() % 1000 / 10;
    std::ostringstream wall_time;
    wall_time << time_string(wall, "%H:%M:%S") << '.' << std::setw(2) << std::setfill('0') << centiseconds;
    logger_->add("time", elapsed);
    logger_->add("unix_time", unix_time.str());
    logger_->add("wall_time", wall_time.str());

    std::vector<float> desired;
    for (const auto id : go1::motor_ids) desired.push_back(control_.targets->q[id]);
    logger_->add("q_des", desired);
    logger_->add("q", vector(q));
    logger_->add("dq", vector(go1::sdk_order(feedback.dq)));
    logger_->add("tau", vector(go1::sdk_order(feedback.torque)));
    logger_->add("temp", vector(go1::sdk_order(feedback.temperature)));
    logger_->add("imu_rpy", vector(feedback.rpy));
    logger_->add("imu_acc", vector(feedback.acc));
    logger_->add("ang_vel", vector(feedback.gyro));
    logger_->add("foot_force", vector(feedback.foot_force));
    auto contacts = vector(feedback.foot_force);
    for (auto& contact : contacts) contact = contact > 10.0f ? 1.0f : 0.0f;
    logger_->add("foot_contact", contacts);
    logger_->add("weight", result->weights);
    logger_->add("latent", result->latent);
    const auto fixed = fixed_started_ ? fixed_command_.velocity : go1::Vector3{};
    for (std::size_t i = 0; i < fixed.size(); ++i) {
        logger_->add("cmd_ns_" + std::to_string(i), feedback.remote.axes[i]);
        logger_->add("cmd_fixed_" + std::to_string(i), fixed[i]);
    }
    logger_->write();
}
