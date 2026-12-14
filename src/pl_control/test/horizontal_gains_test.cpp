#include "../HorizontalGains.hpp"
#include <gtest/gtest.h>

TEST(HorizontalGains, DifferentGainsFollowVehicleHeadingRatherThanNorthEast)
{
    constexpr float pi = 3.14159265358979323846f;
    const Eigen::Vector2f gains(.6f, .3f);
    EXPECT_TRUE(applyHorizontalGains({1, 1}, 0, gains).isApprox(Eigen::Vector2f(.6f, .3f)));
    EXPECT_TRUE(applyHorizontalGains({1, 1}, pi/2, gains).isApprox(Eigen::Vector2f(.3f, .6f)));
    // With a diagonal heading, pure forward/right errors remain independent.
    const Eigen::Vector2f forward(std::cos(pi/4), std::sin(pi/4));
    const Eigen::Vector2f right(-forward.y(), forward.x());
    EXPECT_TRUE(applyHorizontalGains(2*forward, pi/4, gains).isApprox(1.2f*forward));
    EXPECT_TRUE(applyHorizontalGains(2*right, pi/4, gains).isApprox(.6f*right));
}

TEST(HorizontalGains, EqualGainsPreserveTheOriginalWorldFrameController)
{
    for (float yaw : {0.f, .4f, 1.57f, -2.2f}) {
        const Eigen::Vector2f error(2.f, -3.f);
        EXPECT_TRUE(applyHorizontalGains(error, yaw, {.7f, .7f}).isApprox(.7f*error));
        EXPECT_TRUE(applyHorizontalGains(error, yaw, {0, 0}).isZero());
    }
}
