#include "Go1Transport.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <unitree_legged_sdk/joystick.h>

namespace go1
{
namespace
{
static_assert([] {
    constexpr std::array sdk_ids{sdk::FL_0, sdk::FL_1, sdk::FL_2, sdk::FR_0, sdk::FR_1, sdk::FR_2,
                                 sdk::RL_0, sdk::RL_1, sdk::RL_2, sdk::RR_0, sdk::RR_1, sdk::RR_2};
    for (std::size_t i = 0; i < motor_ids.size(); ++i) {
        if (motor_ids[i] != sdk_ids[i]) return false;
    }
    return true;
}());
}

std::optional<Feedback> decode_feedback(const sdk::LowState& state)
{
    Feedback feedback;
    // LowState is a packed wire structure. Copy float arrays to aligned storage.
    std::array<float, 4> wxyz{};
    std::memcpy(wxyz.data(), &state.imu.quaternion, sizeof(wxyz));
    std::memcpy(feedback.gyro.data(), &state.imu.gyroscope, sizeof(feedback.gyro));
    std::memcpy(feedback.acc.data(), &state.imu.accelerometer, sizeof(feedback.acc));
    std::memcpy(feedback.rpy.data(), &state.imu.rpy, sizeof(feedback.rpy));
    for (std::size_t foot = 0; foot < feedback.foot_force.size(); ++foot) {
        feedback.foot_force[foot] = state.footForce[foot];
    }
    const Eigen::Quaternionf rotation(wxyz[0], wxyz[1], wxyz[2], wxyz[3]);
    const float norm_squared = rotation.squaredNorm();
    if (!std::isfinite(norm_squared) || norm_squared < 0.25f || norm_squared > 2.25f ||
        !std::all_of(feedback.gyro.begin(), feedback.gyro.end(), [](float v) { return std::isfinite(v); })) {
        return std::nullopt;
    }
    const Eigen::Vector3f gravity = rotation.normalized().conjugate() * -Eigen::Vector3f::UnitZ();
    feedback.gravity = {gravity.x(), gravity.y(), gravity.z()};
    for (std::size_t joint = 0; joint < joint_count; ++joint) {
        const auto& motor = state.motorState[motor_ids[joint]];
        feedback.q[joint] = motor.q;
        feedback.dq[joint] = motor.dq;
        feedback.torque[joint] = motor.tauEst;
        feedback.temperature[joint] = motor.temperature;
        if (!std::isfinite(feedback.q[joint]) || !std::isfinite(feedback.dq[joint])) {
            return std::nullopt;
        }
    }

    xRockerBtnDataStruct remote{};
    static_assert(sizeof(remote) == sizeof(state.wirelessRemote));
    std::memcpy(&remote, &state.wirelessRemote, sizeof(remote));
    const auto buttons = remote.btn.components;
    feedback.remote.pose = buttons.A;
    feedback.remote.stop = buttons.B;
    feedback.remote.fixed = buttons.Y;
    feedback.remote.boost = buttons.R2;
    feedback.remote.select = {bool(buttons.start && buttons.up), bool(buttons.start && buttons.down),
                              bool(buttons.start && buttons.left), bool(buttons.start && buttons.right)};
    feedback.remote.axes = {remote.ly, -remote.lx, -remote.rx};
    if (!std::all_of(feedback.remote.axes.begin(), feedback.remote.axes.end(), [](float v) {
            return std::isfinite(v);
        })) {
        return std::nullopt;
    }
    return feedback;
}

static void write_motor_commands(sdk::LowCmd& command, const std::optional<MotorTargets>& targets)
{
    for (std::size_t joint = 0; joint < joint_count; ++joint) {
        auto& motor = command.motorCmd[joint];
        motor.mode = 0x0A;
        motor.q = targets ? targets->q[joint] : static_cast<float>(sdk::PosStopF);
        motor.dq = 0.0f;
        motor.Kp = targets ? targets->kp[joint] : 0.0f;
        motor.Kd = targets ? targets->kd[joint] : passive_damping;
        motor.tau = 0.0f;
    }
}

Go1Transport::Go1Transport(const std::string& robot_ip, uint16_t robot_port, uint16_t local_port)
    : udp_(sdk::LOWLEVEL, local_port, robot_ip.c_str(), robot_port)
{
    udp_.InitCmdData(command_);
}

bool Go1Transport::receive()
{
    const auto count = udp_.udpState.RecvCount;
    udp_.Recv();
    if (udp_.udpState.RecvCount == count) {
        return false;
    }
    udp_.GetRecv(state_);
    const uint32_t tick = state_.tick;
    if (last_tick_ == tick) {
        return false;
    }
    last_tick_ = tick;
    return true;
}

void Go1Transport::send(const std::optional<MotorTargets>& targets)
{
    write_motor_commands(command_, targets);
    if (udp_.SetSend(command_) < 0 || udp_.Send() < 0) {
        throw std::runtime_error("Go1 SDK UDP send failed");
    }
}
}  // namespace go1
