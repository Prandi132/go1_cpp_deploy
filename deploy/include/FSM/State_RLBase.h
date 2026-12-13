// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "FSMState.h"
#include "PolicyExport.h"
#include "InferenceLog.h"
#include "DataLogger.h"
#include "UdpSocket.h"
#include <condition_variable>
#include <exception>
#include <mutex>
#include <thread>

class State_RLBase : public FSMState
{
public:
    State_RLBase(go1::ControlContext& control, std::size_t slot,
                 std::shared_ptr<go1::PolicyExport> policy, go1::FixedCommand fixed_command,
                 const std::array<bool, go1::slot_names.size()>& enabled,
                 const std::filesystem::path& policy_dir, const YAML::Node& config);
    ~State_RLBase() override;

    void enter() override;
    void run() override;
    void post_run() override;
    void exit() override;

private:
    struct Input
    {
        go1::Feedback feedback;
        bool fixed_active = false;
    };

    struct Result
    {
        go1::Joints targets{};
        std::vector<float> weights;
        std::vector<float> latent;
        std::shared_ptr<go1::InferenceFrame> inference;
    };

    void update_fixed_command();
    void run_policy(const Input& initial);
    void record_feedback(const Result* result);

    std::size_t slot_;
    std::shared_ptr<go1::PolicyExport> policy_;
    go1::FixedCommand fixed_command_;
    std::optional<go1::Clock::time_point> fixed_started_;

    std::mutex mutex_;
    std::condition_variable wake_;
    Input input_;
    std::optional<Result> result_;
    // Protected by mutex_ while a target may be sent by post_run().
    std::shared_ptr<go1::InferenceFrame> publishing_inference_;
    std::exception_ptr error_;
    bool stop_ = false;
    std::thread policy_thread_;

    std::unique_ptr<go1::InferenceLog> inference_log_;
    std::uint64_t inference_episode_ = 0;
    std::unique_ptr<DataLogger> logger_;
    std::unique_ptr<UdpSocket> joint_udp_;
    std::chrono::duration<double> logging_period_{0.01};
    std::chrono::duration<double> udp_period_{0.1};
    go1::Clock::time_point logging_start_;
    go1::Clock::time_point last_log_;
    go1::Clock::time_point last_udp_;
    uint32_t udp_sequence_ = 0;
};
