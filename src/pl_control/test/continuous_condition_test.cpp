#include "../ContinuousCondition.hpp"
#include <gtest/gtest.h>

static constexpr int64_t ms = 1'000'000;

TEST(ContinuousCondition, RequiresTheEntireUninterruptedInterval)
{
    ContinuousCondition gate;
    for (int t = 0; t < 800; t += 20) {
        EXPECT_FALSE(gate.update(true, t * ms, 800 * ms));
    }
    EXPECT_TRUE(gate.update(true, 800 * ms, 800 * ms));
}

TEST(ContinuousCondition, AFailedCheckResetsAllAccumulatedTime)
{
    ContinuousCondition gate;
    for (int t = 0; t <= 600; t += 100) gate.update(true, t * ms, 800 * ms);
    EXPECT_FALSE(gate.update(false, 700 * ms, 800 * ms));
    for (int t = 800; t < 1600; t += 100) {
        EXPECT_FALSE(gate.update(true, t * ms, 800 * ms));
    }
    EXPECT_TRUE(gate.update(true, 1600 * ms, 800 * ms));
}

TEST(ContinuousCondition, GapsClockReversalAndModeResetCannotCompleteTheInterval)
{
    ContinuousCondition gate;
    gate.update(true, 0, 800 * ms);
    EXPECT_FALSE(gate.update(true, 1000 * ms, 800 * ms));
    EXPECT_FALSE(gate.update(true, 0, 800 * ms));
    for (int t = 100; t <= 700; t += 100) gate.update(true, t * ms, 800 * ms);
    gate.reset();
    EXPECT_FALSE(gate.update(true, 800 * ms, 800 * ms));
}
