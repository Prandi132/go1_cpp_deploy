// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

class BaseState
{
public:
    BaseState(int state, std::string state_string)
        : state_(state), state_string_(std::move(state_string)) {}
    virtual ~BaseState() = default;

    virtual void enter() {}
    virtual void pre_run() {}
    virtual void run() {}
    virtual void post_run() {}
    virtual void exit() {}

    const std::string& getStateString() const { return state_string_; }
    int getState() const { return state_; }
    bool isState(int state) const { return state_ == state; }
    std::vector<std::pair<std::function<bool()>, int>> registered_checks;

private:
    int state_;
    std::string state_string_;
};
