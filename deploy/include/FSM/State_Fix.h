// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "FSMState.h"
#include <vector>

class State_Fix : public FSMState
{
public:
    State_Fix(go1::StateId id, go1::ControlContext& control, go1::PoseControl pose,
              const std::array<bool, go1::slot_names.size()>& policies);

    void enter() override;
    void run() override;

private:
    bool stand_;
    go1::PoseControl pose_;
    go1::Clock::time_point started_{};
    std::vector<float> times_;
    std::vector<std::vector<float>> positions_;
};
