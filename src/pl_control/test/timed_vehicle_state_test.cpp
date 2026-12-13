#include "../TimedVehicleState.hpp"
#include "../CameraExtrinsics.hpp"
#include <gtest/gtest.h>

constexpr int64_t ms = 1'000'000;

TEST(SimulationSampleClock, PreservesCommonEpochAndRejectsWrongEpochOrStaleSamples)
{
    // Variable real-time factor and pauses must not remap this capture time.
    EXPECT_EQ(rosSampleStamp(12'345'000,12'400*ms,2'000*ms).value(),12'345*ms);
    EXPECT_EQ(rosSampleStamp(12'345'000,12'345*ms,2'000*ms).value(),12'345*ms);
    EXPECT_FALSE(rosSampleStamp(1'700'000'000'000'000,12'400*ms,2'000*ms));
    EXPECT_FALSE(rosSampleStamp(10'000'000,12'400*ms,2'000*ms));
    EXPECT_FALSE(rosSampleStamp(12'700'000,12'400*ms,2'000*ms));
    EXPECT_FALSE(rosSampleStamp(0,12'400*ms,2'000*ms));
}

TEST(SampleClock, MapsEpochAndVariableSimulationRateWithoutExtrapolation)
{
    SampleClock clock;
    EXPECT_FALSE(clock.record(1000*ms,10*ms));
    clock.record(1100*ms,60*ms);
    EXPECT_EQ(clock.toRos(1050*ms).value(),35*ms);
    clock.record(1200*ms,60*ms); // paused simulation
    EXPECT_EQ(clock.toRos(1150*ms).value(),60*ms);
    EXPECT_FALSE(clock.toRos(999*ms));
    EXPECT_FALSE(clock.toRos(1201*ms));
    EXPECT_TRUE(clock.record(1300*ms,0)); // clock reset invalidates the old epoch
    EXPECT_FALSE(clock.toRos(1100*ms));
}

TEST(VehicleStateHistory, InterpolatesTranslationAndShortestQuaternionArc)
{
    VehicleStateHistory h;
    h.position(100*ms,{0,0,0}); h.position(200*ms,{2,0,0});
    h.attitude(100*ms,Eigen::Quaterniond::Identity());
    h.attitude(200*ms,Eigen::Quaterniond(Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitZ())));
    const auto middle=h.at(150*ms); ASSERT_TRUE(middle);
    EXPECT_TRUE(middle->position.isApprox(Eigen::Vector3d(1,0,0)));
    EXPECT_TRUE((middle->attitude*Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d(std::sqrt(.5),std::sqrt(.5),0)));
    EXPECT_FALSE(h.at(99*ms)); EXPECT_FALSE(h.at(201*ms));
    h.clear(); EXPECT_FALSE(h.at(150*ms));
}

TEST(VehicleStateHistory, CapturePosePreservesWorldTargetDuringTranslationAndRotation)
{
    VehicleStateHistory h;
    const Eigen::Quaterniond a(Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitY()));
    const Eigen::Quaterniond b(Eigen::AngleAxisd(.6,Eigen::Vector3d::UnitY()));
    h.position(100*ms,{0,0,-15}); h.position(200*ms,{2,0,-15});
    h.attitude(100*ms,a); h.attitude(200*ms,b);
    const auto capture=h.at(150*ms); ASSERT_TRUE(capture);
    const auto mount=cameraExtrinsics({0,0,.1},{0,0,0,1});
    const Eigen::Affine3d at_capture=Eigen::Translation3d(capture->position)*capture->attitude*mount;
    const Eigen::Vector3d truth(4,0,0);
    const Eigen::Vector3d optical=at_capture.inverse()*truth;
    EXPECT_TRUE((at_capture*optical).isApprox(truth,1e-10));
    const Eigen::Affine3d at_receipt=Eigen::Translation3d(Eigen::Vector3d(2,0,-15))*b*mount;
    EXPECT_GT((at_receipt*optical-truth).norm(),1.);
    h.position(500*ms,{5,0,-15}); h.attitude(500*ms,b);
    EXPECT_FALSE(h.at(350*ms)); // don't interpolate across a telemetry outage
}
