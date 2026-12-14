#pragma once
#include <Eigen/Core>
#include <cmath>

// Apply pitch/forward and roll/right gains in the yaw-aligned horizontal frame,
// then return NED. Full roll/pitch rotation would mix vertical motion into XY.
inline Eigen::Vector2f applyHorizontalGains(const Eigen::Vector2f& ned, float yaw,
                                          const Eigen::Vector2f& pitch_roll_gains)
{
    const float c = std::cos(yaw), s = std::sin(yaw);
    const float forward = pitch_roll_gains.x() * (c*ned.x() + s*ned.y());
    const float right = pitch_roll_gains.y() * (-s*ned.x() + c*ned.y());
    return {c*forward - s*right, s*forward + c*right};
}
