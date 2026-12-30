#include <gtest/gtest.h>

#include "SensorLayer/Sensors/Body/Spo2Scheduler.hpp"

using Sensor::Spo2Scheduler;

namespace
{

constexpr uint32_t kT0 = 100000;

Spo2Scheduler measuring()
{
    Spo2Scheduler s;
    EXPECT_TRUE(s.update(kT0, true, true, true));
    return s;
}

} // namespace

TEST(Spo2Scheduler, StartsOnlyWhenWantedWornAndWithAHeartRate)
{
    Spo2Scheduler s;
    EXPECT_FALSE(s.update(kT0, false, true, true));
    EXPECT_FALSE(s.update(kT0, true, false, true));
    EXPECT_FALSE(s.update(kT0, true, true, false));
    EXPECT_TRUE(s.update(kT0, true, true, true));
}

TEST(Spo2Scheduler, ReportsTheLastReadingThenWaitsForTheInterval)
{
    Spo2Scheduler s = measuring();
    for (uint8_t i = 1; i < Spo2Scheduler::kReadings; ++i) {
        EXPECT_FALSE(s.onReading(kT0 + i));
    }
    EXPECT_TRUE(s.onReading(kT0 + 1000));
    EXPECT_FALSE(s.isMeasuring());

    const uint32_t due = kT0 + 1000 + Spo2Scheduler::kIntervalMs;
    EXPECT_FALSE(s.update(due - 1, true, true, true));
    EXPECT_TRUE(s.update(due, true, true, true));
}

TEST(Spo2Scheduler, MovementAbandonsAndHoldsOffUntilStill)
{
    Spo2Scheduler s = measuring();
    s.onMotion(kT0 + 1000);
    EXPECT_FALSE(s.isMeasuring());
    EXPECT_FALSE(s.onReading(kT0 + 1001));

    const uint32_t retry = kT0 + 1000 + Spo2Scheduler::kRetryMs;
    s.onMotion(retry - 1);
    EXPECT_FALSE(s.update(retry, true, true, true));
    EXPECT_TRUE(s.update(retry - 1 + Spo2Scheduler::kStillMs, true, true, true));
}

TEST(Spo2Scheduler, GivesUpAfterTheTimeout)
{
    Spo2Scheduler s = measuring();
    EXPECT_TRUE(s.update(kT0 + Spo2Scheduler::kTimeoutMs - 1, true, true, false));
    EXPECT_FALSE(s.update(kT0 + Spo2Scheduler::kTimeoutMs, true, true, false));
}

TEST(Spo2Scheduler, ToleratesABriefLossOfContactOnly)
{
    Spo2Scheduler s = measuring();
    EXPECT_TRUE(s.update(kT0 + Spo2Scheduler::kUntouchedGraceMs, true, false, true));
    EXPECT_FALSE(s.update(kT0 + Spo2Scheduler::kUntouchedGraceMs + 1, true, false, true));
}

TEST(Spo2Scheduler, StopsWhenNoLongerWanted)
{
    Spo2Scheduler s = measuring();
    EXPECT_FALSE(s.update(kT0 + 1, false, true, true));
}

TEST(Spo2Scheduler, SurvivesTheTickWrapping)
{
    Spo2Scheduler s;
    const uint32_t start = UINT32_MAX - 5;
    EXPECT_TRUE(s.update(start, true, true, true));
    EXPECT_TRUE(s.update(start + 100, true, true, true));
}
