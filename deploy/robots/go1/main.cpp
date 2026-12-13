#include "FSM/CtrlFSM.h"
#include "FSM/State_Fix.h"
#include "FSM/State_Passive.h"
#include "FSM/State_RLBase.h"
#include "Go1Transport.h"

#include <arpa/inet.h>
#include <boost/program_options.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

namespace
{
namespace cli = boost::program_options;
namespace fs = std::filesystem;
using namespace std::chrono_literals;
using go1::Clock;

constexpr auto feedback_timeout = 1s;  // SDK2 LowState subscription default
volatile std::sig_atomic_t stop_requested = 0;

void request_stop(int)
{
    stop_requested = 1;
}

struct Settings
{
    std::string robot_ip;
    uint16_t robot_port;
    uint16_t local_port;
    go1::Vector3 velocity_limits{};
    go1::FixedCommand fixed_command;
    go1::PoseControl pose_control;
    std::array<fs::path, go1::slot_names.size()> policy_dirs;
    std::array<YAML::Node, go1::slot_names.size()> policy_options;
    std::array<YAML::Node, go1::slot_names.size()> policy_commands;
    std::array<go1::FixedCommand, go1::slot_names.size()> policy_fixed_commands;
};

go1::FixedCommand load_fixed_command(const YAML::Node& fixed)
{
    if (!fixed || fixed.IsNull() || !fixed["enabled"].as<bool>(false)) return {};
    go1::FixedCommand command;
    command.enabled = true;
    command.velocity = {fixed["lin_vel_x"].as<float>(), fixed["lin_vel_y"].as<float>(),
                        fixed["ang_vel_z"].as<float>()};
    command.duration_seconds = fixed["duration"].as<float>(0.0f);
    if (!std::all_of(command.velocity.begin(), command.velocity.end(), [](float v) { return std::isfinite(v); }) ||
        !std::isfinite(command.duration_seconds) || command.duration_seconds < 0.0f) {
        throw std::runtime_error("Configure finite fixed-command velocities and a nonnegative duration");
    }
    return command;
}

Settings load_settings(const fs::path& path)
{
    const auto config = YAML::LoadFile(path.string());
    Settings settings{};
    settings.robot_ip = config["robot_ip"].as<std::string>();
    settings.robot_port = config["robot_port"].as<uint16_t>();
    settings.local_port = config["local_port"].as<uint16_t>();
    const auto limits = config["velocity_limits"].as<std::vector<float>>();
    in_addr address{};
    if (::inet_pton(AF_INET, settings.robot_ip.c_str(), &address) != 1 ||
        settings.robot_port == 0 || settings.local_port == 0) {
        throw std::runtime_error("Configure an IPv4 robot_ip and nonzero UDP ports");
    }
    if (limits.size() != settings.velocity_limits.size() ||
        !std::all_of(limits.begin(), limits.end(), [](float v) { return std::isfinite(v) && v >= 0.0f; })) {
        throw std::runtime_error("Configure three finite nonnegative velocity_limits");
    }
    std::copy(limits.begin(), limits.end(), settings.velocity_limits.begin());
    settings.fixed_command = load_fixed_command(config["fixed_command"]);
    const auto pose = config["pose_control"];
    if (pose && !pose.IsNull()) {
        auto& control = settings.pose_control;
        control.kp = pose["kp"].as<float>(control.kp);
        control.kd = pose["kd"].as<float>(control.kd);
        const float duration = pose["duration"].as<float>(control.duration.count());
        if (!std::isfinite(control.kp) || control.kp <= 0.0f ||
            !std::isfinite(control.kd) || control.kd < 0.0f ||
            !std::isfinite(duration) || duration <= 0.0f) {
            throw std::runtime_error("pose_control requires positive kp and duration, and nonnegative kd");
        }
        control.duration = std::chrono::duration<float>(duration);
    }
    const auto config_dir = fs::absolute(path).parent_path();
    const auto velocity_file = config_dir / "velocity_commands.yaml";
    const bool use_slot_commands = fs::exists(velocity_file);
    const auto velocity_config = use_slot_commands ? YAML::LoadFile(velocity_file.string()) : YAML::Node{};
    if (use_slot_commands && !velocity_config.IsMap()) {
        throw std::runtime_error("Expected slot mappings in " + velocity_file.string());
    }

    const auto policies = config["policies"];
    const auto fsm = config["FSM"];
    constexpr std::array names{"Velocity_Up", "Velocity_Down", "Velocity_Left", "Velocity_Right"};
    for (std::size_t i = 0; i < go1::slot_names.size(); ++i) {
        const auto name = go1::slot_names[i];
        if (use_slot_commands) {
            const auto commands = velocity_config[name];
            const auto ranges = commands && commands.IsMap() ? commands["ranges"] : YAML::Node{};
            if (!ranges || !ranges.IsMap()) {
                throw std::runtime_error(velocity_file.string() + ": expected " + name + ".ranges");
            }
            settings.policy_commands[i] = commands;
        }
        auto& options = settings.policy_options[i];
        const auto slot_config = fsm ? fsm[names[i]] : YAML::Node{};
        options = slot_config && !slot_config.IsNull() ? slot_config : YAML::Node(YAML::NodeType::Map);
        settings.policy_fixed_commands[i] = options["fixed_command"]
            ? load_fixed_command(options["fixed_command"]) : settings.fixed_command;
        const auto entry = options["policy_dir"] ? options["policy_dir"] : (policies ? policies[name] : YAML::Node{});
        if (entry && !entry.IsNull()) {
            const auto dir = entry.as<std::string>();
            if (dir.empty()) {
                throw std::runtime_error("Empty policy directory for slot " + std::string(go1::slot_names[i]));
            }
            settings.policy_dirs[i] = (config_dir / dir).lexically_normal();
        }
    }
    return settings;
}

void print_policy_check(const go1::PolicyExport& policy)
{
    const auto commands = policy.environment().policy_cfg["commands"]["base_velocity"];
    const auto print_ranges = [](const YAML::Node& ranges) {
        for (const auto name : go1::velocity_names) {
            const auto bounds = ranges[name].as<std::vector<float>>();
            std::cout << ' ' << name << "=[" << bounds[0] << ", " << bounds[1] << ']';
        }
        std::cout << '\n';
    };
    std::cout << "Go1 policy verified on CPU: float32 obs [1, 225], 12 finite actions, 50 Hz.\n"
              << "Normal ranges:";
    print_ranges(commands["ranges"]);
    std::cout << "RT boost: " << (policy.boost_ranges() ? "configured" : "not configured") << '\n';
    if (policy.boost_ranges()) {
        std::cout << "Boost ranges:";
        print_ranges(commands["boost"]["ranges"]);
    }
}

void update_remote(go1::Remote& remote, go1::Vector3& axes, float& right_trigger)
{
    // Unitree SDK2 Axis defaults, applied on the platform's 2 ms tick.
    constexpr float smooth = 0.03f;
    constexpr float deadzone = 0.01f;
    for (std::size_t i = 0; i < axes.size(); ++i) {
        const auto axis = std::abs(remote.axes[i]) < deadzone ? 0.0f : remote.axes[i];
        axes[i] = axes[i] * (1.0f - smooth) + axis * smooth;
    }
    right_trigger = right_trigger * (1.0f - smooth) + float(remote.boost) * smooth;
    remote.axes = axes;
    remote.boost = right_trigger > 0.5f;
}

void run_hardware(const Settings& settings, go1::Policies policies)
{
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);

    go1::ControlContext control;
    CtrlFSM fsm;
    std::array<bool, go1::slot_names.size()> enabled{};
    std::transform(policies.begin(), policies.end(), enabled.begin(),
                   [](const auto& policy) { return bool(policy); });
    fsm.add(std::make_shared<State_Passive>(control));
    fsm.add(std::make_shared<State_Fix>(go1::FixStand, control, settings.pose_control, enabled));
    fsm.add(std::make_shared<State_Fix>(go1::FixSquat, control, settings.pose_control, enabled));
    for (std::size_t i = 0; i < policies.size(); ++i) {
        if (enabled[i]) {
            fsm.add(std::make_shared<State_RLBase>(control, i, std::move(policies[i]),
                settings.policy_fixed_commands[i], enabled, settings.policy_dirs[i], settings.policy_options[i]));
        }
    }

    go1::Go1Transport link(settings.robot_ip, settings.robot_port, settings.local_port);
    control.publish = [&] { link.send(control.targets); };
    std::clog << "Waiting for Go1 LowState on UDP port " << settings.local_port << '\n';

    auto next = Clock::now();
    auto last_feedback = next;
    std::optional<go1::Feedback> latest;
    bool started = false;
    go1::Vector3 axes{};
    float right_trigger = 0.0f;
    while (!stop_requested) {
        control.now = Clock::now();
        if (link.receive()) {
            if (const auto sample = go1::decode_feedback(link.state())) {
                latest = *sample;
                last_feedback = control.now;
            }
        }
        if (!started && latest) {
            fsm.start();
            started = true;
            std::clog << "Go1 LowState ready. A: stand/squat. B: Passive. Start+direction: policy.\n"
                      << "Y: fixed command. Hold RT: model boost if configured.\n"
                      << "Go1 FSM started in Passive (2 ms control, 20 ms policy worker).\n";
        }

        if (started) {
            const bool timed_out = control.now - last_feedback > feedback_timeout;
            if (timed_out && !control.timed_out) {
                std::clog << "Go1 LowState timed out. Returning to Passive.\n";
            }
            control.timed_out = timed_out;
            control.feedback = *latest;
            if (timed_out) control.feedback.remote = {};
            update_remote(control.feedback.remote, axes, right_trigger);
            fsm.run();
            control.previous = control.feedback.remote;
        } else {
            // The UDP board may require the host to send before it reports LowState.
            link.send(std::nullopt);
        }

        next += go1::udp_period;
        if (next <= Clock::now()) next = Clock::now() + go1::udp_period;
        std::this_thread::sleep_until(next);
    }
}
}  // namespace

int main(int argc, char** argv)
{
    try {
        cli::options_description options("Go1 RL controller");
        options.add_options()
            ("help,h", "List options")
            ("check-policy", cli::value<std::string>(), "Validate a Go1 export and run CPU inference offline")
            ("check-slot", cli::value<std::string>(), "Check the configured up, down, left, or right slot offline")
            ("hardware", "Open the Go1 LowLevel UDP connection")
            ("config,c", cli::value<std::string>()->default_value(GO1_DEFAULT_CONFIG), "Hardware configuration YAML")
            ("policy-dir,p", cli::value<std::string>(), "Set the Up slot. A single configured export fills vacant slots.");
        cli::variables_map args;
        cli::store(cli::parse_command_line(argc, argv, options), args);
        cli::notify(args);
        if (args.count("help") || argc == 1) {
            std::cout << options << '\n';
            return 0;
        }

        const bool hardware = args.count("hardware") != 0;
        const bool check_export = args.count("check-policy") != 0;
        const bool check_slot = args.count("check-slot") != 0;
        if (int(hardware) + int(check_export) + int(check_slot) != 1 ||
            (!hardware && args.count("policy-dir"))) {
            throw std::runtime_error("Select --check-policy DIR, --check-slot SLOT or --hardware. "
                                     "--policy-dir applies to --hardware.");
        }
        const Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "go1");
        if (check_export) {
            const go1::PolicyExport policy(env, args["check-policy"].as<std::string>());
            print_policy_check(policy);
            return 0;
        }

        auto settings = load_settings(args["config"].as<std::string>());
        auto& directories = settings.policy_dirs;
        if (args.count("policy-dir")) {
            directories.front() = fs::absolute(args["policy-dir"].as<std::string>()).lexically_normal();
        }

        const auto configured = std::find_if(directories.begin(), directories.end(),
                                             [](const auto& dir) { return !dir.empty(); });
        if (configured == directories.end()) {
            throw std::runtime_error("No Go1 policy configured. Set --policy-dir or a policy slot in the YAML.");
        }
        const auto default_dir = *configured;
        if (std::all_of(directories.begin(), directories.end(), [&default_dir](const auto& dir) {
                return dir.empty() || dir == default_dir;
            })) {
            std::replace(directories.begin(), directories.end(), fs::path{}, default_dir);
        }

        const auto load_policy = [&](std::size_t i) {
            return std::make_shared<go1::PolicyExport>(
                env, directories[i], settings.velocity_limits, settings.policy_options[i], settings.policy_commands[i]);
        };
        if (check_slot) {
            const auto slot_name = args["check-slot"].as<std::string>();
            const auto slot = std::find(go1::slot_names.begin(), go1::slot_names.end(), slot_name);
            if (slot == go1::slot_names.end()) {
                throw std::runtime_error("Unknown policy slot " + slot_name);
            }
            const auto i = static_cast<std::size_t>(slot - go1::slot_names.begin());
            if (directories[i].empty()) {
                throw std::runtime_error("No Go1 policy configured for slot " + slot_name);
            }
            print_policy_check(*load_policy(i));
            return 0;
        }

        go1::Policies policies{};
        for (std::size_t i = 0; i < policies.size(); ++i) {
            const auto& dir = directories[i];
            if (dir.empty()) {
                continue;
            }
            policies[i] = load_policy(i);
            std::clog << "Start+" << go1::slot_names[i] << ": " << dir << '\n';
        }
        run_hardware(settings, std::move(policies));
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Go1: " << error.what() << '\n';
        return 1;
    }
}
