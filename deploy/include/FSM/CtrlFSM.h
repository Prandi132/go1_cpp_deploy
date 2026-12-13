// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "BaseState.h"
#include <stdexcept>

class CtrlFSM
{
public:
    void add(std::shared_ptr<BaseState> state)
    {
        for (const auto& existing : states_) {
            if (existing->isState(state->getState())) {
                throw std::runtime_error("Duplicate FSM state " + state->getStateString());
            }
        }
        states_.push_back(std::move(state));
    }

    void start()
    {
        currentState_ = states_.at(0);  // Passive
        currentState_->enter();
    }

    // The platform's recurrent I/O loop owns the clock and calls this once per tick.
    void run()
    {
        currentState_->pre_run();
        currentState_->run();
        currentState_->post_run();

        for (const auto& [check, id] : currentState_->registered_checks) {
            if (check()) {
                change_state(id);
                break;
            }
        }
    }

    void change_state(int id)
    {
        if (currentState_->isState(id)) {
            return;
        }
        for (const auto& state : states_) {
            if (state->isState(id)) {
                currentState_->exit();
                currentState_ = state;
                currentState_->enter();
                return;
            }
        }
        throw std::runtime_error("Unknown FSM state " + std::to_string(id));
    }

    bool is_state(int id) const { return currentState_->isState(id); }

private:
    std::vector<std::shared_ptr<BaseState>> states_;
    std::shared_ptr<BaseState> currentState_;
};
