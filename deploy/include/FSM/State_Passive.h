// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "FSMState.h"
#include <iostream>

class State_Passive : public FSMState
{
public:
    explicit State_Passive(go1::ControlContext& control)
        : FSMState(go1::Passive, "Passive", control)
    {
        registered_checks.emplace_back([this] { return control_.pose_pressed(); }, go1::FixStand);
    }

    void enter() override
    {
        control_.targets.emplace();
        control_.targets->kp.fill(0.0f);
        control_.targets->kd.fill(go1::passive_damping);
        std::clog << "Passive\n";
    }

    void run() override
    {
        control_.targets->q = go1::sdk_order(control_.feedback.q);
    }
};
