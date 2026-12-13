#pragma once

#include "BaseState.h"
#include "Types.h"
#include <functional>
#include <optional>
#include <string>

namespace go1
{
enum StateId { Passive = 1, FixStand, FixSquat, Velocity_Up, Velocity_Down, Velocity_Left, Velocity_Right };

constexpr int policy_state(std::size_t slot) { return Velocity_Up + static_cast<int>(slot); }

struct ControlContext
{
    Feedback feedback;
    Remote previous;
    Clock::time_point now;
    bool timed_out = false;
    std::optional<MotorTargets> targets;  // Last LowCmd payload, in SDK order.
    std::function<void()> publish;

    bool pose_pressed() const { return feedback.remote.pose && !previous.pose; }
    bool stop_pressed() const { return feedback.remote.stop && !previous.stop; }
    bool fixed_pressed() const { return feedback.remote.fixed && !previous.fixed; }
};

inline Joints sdk_order(const Joints& values)
{
    Joints ordered;
    for (std::size_t joint = 0; joint < joint_count; ++joint) {
        ordered[motor_ids[joint]] = values[joint];
    }
    return ordered;
}
}  // namespace go1

class FSMState : public BaseState
{
public:
    FSMState(int id, std::string name, go1::ControlContext& control)
        : BaseState(id, std::move(name)), control_(control) {}

    void post_run() override { control_.publish(); }

protected:
    void register_stop()
    {
        registered_checks.emplace_back([this] { return control_.stop_pressed(); }, go1::Passive);
    }

    void register_timeout()
    {
        registered_checks.emplace_back([this] { return control_.timed_out; }, go1::Passive);
    }

    void register_policies(const std::array<bool, go1::slot_names.size()>& enabled)
    {
        // The upstream transition map is ordered by target state name.
        constexpr std::array order{1u, 2u, 3u, 0u};
        for (const auto slot : order) {
            const auto id = go1::policy_state(slot);
            if (enabled[slot] && id != getState()) {
                registered_checks.emplace_back([this, slot] { return control_.feedback.remote.select[slot]; }, id);
            }
        }
    }

    go1::ControlContext& control_;
};
