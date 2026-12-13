#pragma once

#include <array>
#include <chrono>
#include <cstddef>

namespace go1
{
constexpr std::size_t joint_count = 12;
constexpr std::size_t frame_size = 45;
constexpr std::size_t history_length = 5;
constexpr std::size_t history_size = frame_size * history_length;
constexpr int policy_period_ms = 20;

using Clock = std::chrono::steady_clock;
using Joints = std::array<float, joint_count>;
using Vector3 = std::array<float, 3>;
using VelocityRanges = std::array<std::array<float, 2>, 3>;

// Training order FL, FR, RL, RR to Go1 SDK order FR, FL, RR, RL.
constexpr std::array motor_ids{3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8};
constexpr std::array slot_names{"up", "down", "left", "right"};
constexpr std::array velocity_names{"lin_vel_x", "lin_vel_y", "ang_vel_z"};
constexpr Joints nominal_pose{
    0.1f, 0.8f, -1.5f, -0.1f, 0.8f, -1.5f,
    0.1f, 1.0f, -1.5f, -0.1f, 1.0f, -1.5f,
};
constexpr float stiffness = 20.0f;
constexpr float damping = 0.5f;
constexpr float passive_damping = 3.0f;

struct Remote
{
    bool pose = false;
    bool stop = false;
    bool fixed = false;
    bool boost = false;
    std::array<bool, slot_names.size()> select{};
    Vector3 axes{};
};

struct Feedback
{
    Vector3 gyro{};
    Vector3 gravity{0.0f, 0.0f, -1.0f};
    Joints q = nominal_pose;
    Joints dq{};
    Joints torque{};
    Joints temperature{};
    Vector3 rpy{};
    Vector3 acc{};
    std::array<float, 4> foot_force{};
    Remote remote;
};

struct MotorTargets
{
    Joints q;  // SDK order
    Joints kp;
    Joints kd;
};

struct PoseControl
{
    float kp = 30.0f;
    float kd = 0.9f;
    std::chrono::duration<float> duration{2.0f};
};

struct FixedCommand
{
    bool enabled = false;
    Vector3 velocity{};
    float duration_seconds = 0.0f;
};
}  // namespace go1
