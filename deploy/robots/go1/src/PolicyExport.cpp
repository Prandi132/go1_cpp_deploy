#include "PolicyExport.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "isaaclab/envs/mdp/observations/observations.h"

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace go1
{
namespace
{
constexpr Vector3 command_scale{0.5f, 1.0f, 1.0f};
constexpr float action_scale = 0.25f;
const std::vector<std::string> joint_names{
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
};

void require(bool condition, const std::string& message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::filesystem::path validate_export(const YAML::Node& config, const std::filesystem::path& export_dir)
{
    const auto metadata = config["metadata"];
    const auto task = metadata["task"].as<std::string>();
    require(metadata["format_version"].as<int>() == 1 &&
            (task == "go1-flat" || task == "go1-mixed" || task == "go1-mixed-moe-cts"),
            "Expected a version-1 Go1 RL Lab export, got task " + task);

    const auto model = config["deployment_model"];
    require(model["single_observation_size"].as<std::size_t>() == frame_size &&
            model["actor_observation_size"].as<std::size_t>() == history_size &&
            model["observation_history_length"].as<std::size_t>() == history_length &&
            model["action_size"].as<std::size_t>() == joint_count &&
            std::abs(model["control_dt"].as<double>() - policy_period_ms / 1000.0) < 1e-7,
            "Expected a 45 x 5 observation history, 12 actions and a 20 ms policy period");
    require(model["command_kind"].as<std::string>() == "command/body/velocity" &&
            model["command_elements"].as<std::vector<std::string>>() ==
                std::vector<std::string>{"lin_vel_x", "lin_vel_y", "ang_vel_z"} &&
            model["command_observation_scale"].as<std::vector<float>>() ==
                std::vector<float>(command_scale.begin(), command_scale.end()),
            "Unexpected Go1 body velocity command interface");

    const auto training = config["training_parameters"];
    if (training && training["environment"] && !training["environment"].IsNull()) {
        const auto environment = training["environment"];
        const auto action = environment["actions"]["joint_pos"];
        require(action["joint_names"].as<std::vector<std::string>>() == joint_names &&
                action["preserve_order"].as<bool>() && action["use_default_offset"].as<bool>(),
                "Go1 policy joint order or action offsets differ from the controller");
        const auto scale = action["scale"];
        const bool scale_matches = scale.IsScalar() ? scale.as<float>() == action_scale :
            scale.IsMap() && scale.size() != 0 && std::all_of(scale.begin(), scale.end(), [](const auto& item) {
                return item.second.template as<float>() == action_scale;
            });
        require(scale_matches, "Expected a Go1 joint-position action scale of 0.25");
        const auto policy = environment["observations"]["policy"];
        require(policy["history_order"].as<std::string>("term") == "term" &&
                policy["flatten_history_dim"].as<bool>() && policy["concatenate_terms"].as<bool>(),
                "Expected concatenated Go1 observation history in term order");
    }
    if (training && training["agent"] && !training["agent"].IsNull()) {
        const auto clip = training["agent"]["clip_actions"];
        require(!clip || clip.IsNull(), "This Go1 controller expects no raw action clipping");
    }

    const auto filename = model["onnx_file"].as<std::string>();
    require(filename == "policy.onnx", "Expected policy.onnx in the export directory");
    return export_dir / filename;
}

std::optional<VelocityRanges> load_boost_ranges(const YAML::Node& base)
{
    const auto boost = base && !base.IsNull() ? base["boost"] : YAML::Node{};
    if (!boost || boost.IsNull() || !boost["enabled"].as<bool>(true)) {
        return std::nullopt;
    }

    const auto ranges = boost["ranges"] ? boost["ranges"] : boost;
    VelocityRanges result{};
    for (std::size_t i = 0; i < velocity_names.size(); ++i) {
        const auto values = ranges[velocity_names[i]].as<std::vector<float>>();
        require(values.size() == 2 && std::isfinite(values[0]) && std::isfinite(values[1]) &&
                values[0] <= 0.0f && values[1] >= 0.0f,
                std::string("Boost range must contain two finite bounds spanning zero: ") + velocity_names[i]);
        result[i] = {values[0], values[1]};
    }
    return result;
}
YAML::Node deploy_config(const YAML::Node& base_velocity, const Vector3& limits,
                         const std::optional<VelocityRanges>& boost)
{
    YAML::Node cfg;
    cfg["step_dt"] = policy_period_ms / 1000.0f;
    cfg["joint_ids_map"] = std::vector<int>(motor_ids.begin(), motor_ids.end());
    const std::vector<float> offsets(nominal_pose.begin(), nominal_pose.end());
    cfg["default_joint_pos"] = offsets;
    cfg["stiffness"] = std::vector<float>(joint_count, stiffness);
    cfg["damping"] = std::vector<float>(joint_count, damping);

    auto action = cfg["actions"]["JointPositionAction"];
    action["joint_ids"] = YAML::Null;
    action["scale"] = std::vector<float>(joint_count, action_scale);
    action["offset"] = offsets;
    action["clip"] = std::vector<std::vector<float>>(joint_count, {-100.0f, 100.0f});

    auto obs = cfg["observations"];
    const auto term = [&](const char* name, const std::vector<float>& scale) {
        auto node = obs[name];
        node["params"]["asset_cfg"] = YAML::Node(YAML::NodeType::Map);
        node["scale"] = scale;
        node["clip"] = std::vector<float>{-100.0f, 100.0f};
        node["history_length"] = history_length;
    };
    term("base_ang_vel", std::vector<float>(3, 0.25f));
    term("projected_gravity", std::vector<float>(3, 1.0f));
    term("velocity_commands", {command_scale.begin(), command_scale.end()});
    term("joint_pos_rel", std::vector<float>(joint_count, 1.0f));
    term("joint_vel_rel", std::vector<float>(joint_count, 0.05f));
    term("last_action", std::vector<float>(joint_count, 1.0f));

    auto commands = cfg["commands"]["base_velocity"];
    const auto ranges = base_velocity && !base_velocity.IsNull() ? base_velocity["ranges"] : YAML::Node{};
    for (std::size_t i = 0; i < velocity_names.size(); ++i) {
        const auto name = velocity_names[i];
        commands["ranges"][name] = ranges && !ranges.IsNull()
            ? ranges[name].as<std::vector<float>>() : std::vector<float>{-limits[i], limits[i]};
        if (boost) {
            commands["boost"]["ranges"][name] = std::vector<float>{(*boost)[i][0], (*boost)[i][1]};
        }
    }
    return cfg;
}
}  // namespace

class PolicyExport::Go1Articulation : public isaaclab::Articulation
{
public:
    void update() override
    {
        data.root_ang_vel_b = Eigen::Vector3f::Map(feedback.gyro.data());
        data.projected_gravity_b = Eigen::Vector3f::Map(feedback.gravity.data());
        data.joint_pos = Eigen::VectorXf::Map(feedback.q.data(), feedback.q.size());
        data.joint_vel = Eigen::VectorXf::Map(feedback.dq.data(), feedback.dq.size());
        data.velocity_axes = feedback.remote.axes;
        data.boost_pressed = feedback.remote.boost;
    }

    Feedback feedback;
};

PolicyExport::PolicyExport(const Ort::Env& ort, const std::filesystem::path& export_dir,
                           const Vector3& velocity_limits, const YAML::Node& fsm_cfg,
                           const YAML::Node& slot_commands)
{
    const auto config = YAML::LoadFile((export_dir / "config.yaml").string());
    const auto path = validate_export(config, export_dir);
    const auto export_commands = config["commands"];
    const auto base_velocity = slot_commands && !slot_commands.IsNull() ? slot_commands :
        (export_commands && !export_commands.IsNull() ? export_commands["base_velocity"] : YAML::Node{});
    boost_ranges_ = load_boost_ranges(base_velocity);
    robot_ = std::make_shared<Go1Articulation>();

    env_ = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        deploy_config(base_velocity, velocity_limits, boost_ranges_), robot_, fsm_cfg);
    env_->alg = std::make_unique<isaaclab::OrtRunner>(ort, path.string(), history_size, joint_count);

    // Run the real deployment pipeline once on CPU before opening UDP.
    env_->reset();
    env_->step();
}

isaaclab::ManagerBasedRLEnv& PolicyExport::reset(const Feedback& feedback, const FixedCommand& fixed, bool fixed_active)
{
    robot_->feedback = feedback;
    env_->fixed_command_enabled = fixed.enabled;
    env_->fixed_command_active = fixed_active;
    env_->fixed_lin_vel_x = fixed.velocity[0];
    env_->fixed_lin_vel_y = fixed.velocity[1];
    env_->fixed_ang_vel_z = fixed.velocity[2];
    env_->reset();
    return *env_;
}

isaaclab::ManagerBasedRLEnv& PolicyExport::update_feedback(const Feedback& feedback)
{
    robot_->feedback = feedback;
    return *env_;
}
}  // namespace go1
