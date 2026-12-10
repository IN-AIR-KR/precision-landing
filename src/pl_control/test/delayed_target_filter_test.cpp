#include "../DelayedTargetFilter.hpp"
#include <gtest/gtest.h>

constexpr int64_t ms = 1'000'000;

TEST(DelayedTargetFilter, ReplaysAllLaterMeasurementsAndPredictionTicks)
{
    DelayedTargetFilter live, delayed;
    live.configure(1., .1, 2'000*ms); delayed.configure(1., .1, 2'000*ms);
    live.observe(0, Eigen::Vector3d::Zero(), 0);
    delayed.observe(0, Eigen::Vector3d::Zero(), 0);
    for (int t=20; t<=3200; t+=20) {
        live.advanceTo(t*ms); delayed.advanceTo(t*ms);
        const auto measurement = [](int sample) {
            const double s=sample*.001;
            return Eigen::Vector3d(8.3*s, .2*std::sin(s), 0.);
        };
        if (t%100==0 && t<=3000) { ASSERT_TRUE(live.observe(t*ms, measurement(t), t*ms)); }
        if (t%100==0 && t>200) { ASSERT_TRUE(delayed.observe((t-200)*ms, measurement(t-200), t*ms)); }
    }
    EXPECT_TRUE(live.state().x.isApprox(delayed.state().x, 1e-9));
    EXPECT_TRUE(live.state().P.isApprox(delayed.state().P, 1e-9));
    EXPECT_NEAR(delayed.state().x(0), 8.3*3.2, .03);
    EXPECT_NEAR(delayed.state().x(3), 8.3, .03);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> eig(delayed.state().P);
    EXPECT_GE(eig.eigenvalues().minCoeff(), -1e-12);
}

TEST(DelayedTargetFilter, OutOfOrderDuplicateFutureAndExpiredMeasurements)
{
    DelayedTargetFilter ordered, unordered;
    ordered.observe(0, Eigen::Vector3d::Zero(), 0);
    unordered.observe(0, Eigen::Vector3d::Zero(), 0);
    for (int t=20; t<=1000; t+=20) { ordered.advanceTo(t*ms); unordered.advanceTo(t*ms); }
    const Eigen::Vector3d a(4.,0.,0.), b(5.,0.,0.);
    EXPECT_TRUE(ordered.observe(500*ms,a,1000*ms));
    EXPECT_TRUE(ordered.observe(600*ms,b,1000*ms));
    EXPECT_TRUE(unordered.observe(600*ms,b,1000*ms));
    EXPECT_TRUE(unordered.observe(500*ms,a,1000*ms));
    EXPECT_TRUE(ordered.state().x.isApprox(unordered.state().x,1e-12));
    EXPECT_TRUE(ordered.state().P.isApprox(unordered.state().P,1e-12));
    EXPECT_FALSE(unordered.observe(500*ms,a,1000*ms));
    EXPECT_FALSE(unordered.observe(1100*ms,a,1000*ms));
    unordered.advanceTo(4000*ms);
    const auto before=unordered.state().x;
    EXPECT_FALSE(unordered.observe(700*ms,a,4000*ms));
    EXPECT_TRUE(unordered.state().x.isApprox(before));
    unordered.reset(); EXPECT_FALSE(unordered.initialized());
    EXPECT_TRUE(unordered.observe(100*ms,b,200*ms));
    EXPECT_TRUE(unordered.state().x.head<3>().isApprox(b));
}

TEST(DelayedTargetFilter, OrdinaryAndDelayedModesAgreeWithoutMeasurementDelay)
{
    DelayedTargetFilter replay, ordinary;
    replay.configure(1., .1, 2000*ms, true);
    ordinary.configure(1., .1, 2000*ms, false);
    replay.observe(0, Eigen::Vector3d::Zero(), 0);
    ordinary.observe(0, Eigen::Vector3d::Zero(), 0);
    for (int t=20; t<=2000; t+=20) {
        replay.advanceTo(t*ms); ordinary.advanceTo(t*ms);
        if (t%100==0) {
            const Eigen::Vector3d z(8.3*t*.001, 0., 0.);
            ASSERT_TRUE(replay.observe(t*ms,z,t*ms));
            ASSERT_TRUE(ordinary.observe(t*ms,z,t*ms));
        }
        EXPECT_TRUE(replay.state().x.isApprox(ordinary.state().x,1e-12));
        EXPECT_TRUE(replay.state().P.isApprox(ordinary.state().P,1e-12));
    }
}

TEST(DelayedTargetFilter, OrdinaryModeActuallyUsesCurrentTimeRatherThanReplaying)
{
    DelayedTargetFilter replay, ordinary;
    replay.configure(1., .1, 2000*ms, true);
    ordinary.configure(1., .1, 2000*ms, false);
    replay.observe(0, Eigen::Vector3d::Zero(), 0);
    ordinary.observe(0, Eigen::Vector3d::Zero(), 0);
    for (int t=20; t<=3200; t+=20) {
        replay.advanceTo(t*ms); ordinary.advanceTo(t*ms);
        if (t>200 && t%100==0) {
            const Eigen::Vector3d z(8.3*(t-200)*.001,0.,0.);
            ASSERT_TRUE(replay.observe((t-200)*ms,z,t*ms));
            ASSERT_TRUE(ordinary.observe((t-200)*ms,z,t*ms));
        }
    }
    EXPECT_NEAR(replay.state().x(0),8.3*3.2,.03);
    EXPECT_GT(replay.state().x(0)-ordinary.state().x(0),1.5);
    EXPECT_LT(replay.state().x(0)-ordinary.state().x(0),1.8);
    EXPECT_FALSE(ordinary.observe(3000*ms,Eigen::Vector3d::Zero(),3200*ms));
    ordinary.reset(); EXPECT_FALSE(ordinary.initialized());
}
