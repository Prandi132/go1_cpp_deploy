#include "FSM/State_Fix.h"
#include "LinearInterpolator.h"
#include <algorithm>
#include <iostream>

namespace
{
constexpr go1::Joints squat_pose{
    0.1f, 1.35f, -2.6f, -0.1f, 1.35f, -2.6f,
    0.1f, 1.35f, -2.6f, -0.1f, 1.35f, -2.6f,
};
}

State_Fix::State_Fix(go1::StateId id, go1::ControlContext& control, go1::PoseControl pose,
                     const std::array<bool, go1::slot_names.size()>& policies)
    : FSMState(id, id == go1::FixStand ? "FixStand" : "FixSquat", control),
      stand_(id == go1::FixStand), pose_(pose),
      times_{0.0f, pose.duration.count() / 2, pose.duration.count()},
      positions_(3, std::vector<float>(go1::joint_count))
{
    const auto stand = go1::sdk_order(go1::nominal_pose);
    const auto squat = go1::sdk_order(squat_pose);
    const auto& midpoint = stand_ ? squat : stand;
    const auto& goal = stand_ ? stand : squat;
    std::copy(midpoint.begin(), midpoint.end(), positions_[1].begin());
    std::copy(goal.begin(), goal.end(), positions_[2].begin());

    registered_checks.emplace_back([this] { return control_.pose_pressed(); },
                                   stand_ ? go1::FixSquat : go1::FixStand);
    register_stop();
    if (stand_) {
        register_policies(policies);
    }
    register_timeout();
    if (!stand_) {
        registered_checks.emplace_back([this] { return control_.now - started_ >= pose_.duration; }, go1::Passive);
    }
}

void State_Fix::enter()
{
    auto& motor = *control_.targets;
    motor.kp.fill(pose_.kp);
    motor.kd.fill(pose_.kd);
    std::copy(motor.q.begin(), motor.q.end(), positions_[0].begin());
    started_ = control_.now;
    std::clog << (stand_ ? "Standing up (A pressed)\n" : "Squatting (A pressed)\n");
}

void State_Fix::run()
{
    const auto elapsed = std::chrono::duration<float>(control_.now - started_).count();
    const auto q = linear_interpolate(elapsed, times_, positions_);
    std::copy(q.begin(), q.end(), control_.targets->q.begin());
}
