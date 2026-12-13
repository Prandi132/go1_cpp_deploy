#pragma once

#include "Types.h"
#include "isaaclab/envs/manager_based_rl_env.h"
#include <filesystem>
#include <memory>
#include <optional>

namespace go1
{
// Translate the Go1 RL Lab export into the deployment schema used by the Go2 managers.
class PolicyExport
{
public:
    PolicyExport(const Ort::Env& env, const std::filesystem::path& export_dir,
                 const Vector3& velocity_limits = {0.5f, 0.3f, 1.0f},
                 const YAML::Node& fsm_cfg = YAML::Node(YAML::NodeType::Map),
                 const YAML::Node& slot_commands = YAML::Node());

    const std::optional<VelocityRanges>& boost_ranges() const { return boost_ranges_; }
    const isaaclab::ManagerBasedRLEnv& environment() const { return *env_; }
    isaaclab::ManagerBasedRLEnv& reset(const Feedback& feedback, const FixedCommand& fixed = {}, bool fixed_active = false);
    isaaclab::ManagerBasedRLEnv& update_feedback(const Feedback& feedback);

private:
    class Go1Articulation;
    std::optional<VelocityRanges> boost_ranges_;
    std::shared_ptr<Go1Articulation> robot_;
    std::unique_ptr<isaaclab::ManagerBasedRLEnv> env_;
};

using Policies = std::array<std::shared_ptr<PolicyExport>, slot_names.size()>;
}  // namespace go1
