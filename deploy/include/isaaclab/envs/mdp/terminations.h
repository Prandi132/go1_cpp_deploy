#pragma once

#include <algorithm>
#include <cmath>

namespace isaaclab::mdp
{

inline bool bad_orientation(float projected_gravity_z, float limit_angle = 1.0f)
{
    return std::acos(std::clamp(-projected_gravity_z, -1.0f, 1.0f)) > limit_angle;
}

}  // namespace isaaclab::mdp
