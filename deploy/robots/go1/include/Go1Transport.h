#pragma once

#include "Types.h"
#include <optional>
#include <string>
#include <unitree_legged_sdk/udp.h>

namespace go1
{
namespace sdk = UNITREE_LEGGED_SDK;

inline constexpr auto udp_period = std::chrono::milliseconds(2);
std::optional<Feedback> decode_feedback(const sdk::LowState& state);

class Go1Transport
{
public:
    Go1Transport(const std::string& robot_ip, uint16_t robot_port, uint16_t local_port);

    bool receive();
    const sdk::LowState& state() const { return state_; }
    void send(const std::optional<MotorTargets>& targets);

private:
    sdk::UDP udp_;
    sdk::LowCmd command_{};
    sdk::LowState state_{};
    std::optional<uint32_t> last_tick_;
};
}  // namespace go1
