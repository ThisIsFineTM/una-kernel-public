#include <gtest/gtest.h>

#include "SensorLayer/Sensors/Body/Spo2Scheduler.hpp"

using Sensor::Spo2Scheduler;

namespace
{

constexpr uint32_t kT0 = 100000;

Spo2Scheduler measuring()
{
    Spo2Scheduler s;
    s.onAccel(kT0 - Spo2Scheduler::kStillMs);
    EXPECT_TRUE(s.update(kT0, true, true, true));
    return s;
}

} // namespace

TEST(Spo2Scheduler, StartsOnlyWhenWantedWornAndWithAHeartRate)
{
    Spo2Scheduler s;
    s.onAccel(kT0 - Spo2Scheduler::kStillMs);
    EXPECT_FALSE(s.update(kT0, false, true, true));
    EXPECT_FALSE(s.update(kT0, true, false, true));
    EXPECT_FALSE(s.update(kT0, true, true, false));
    EXPECT_TRUE(s.update(kT0, true, true, true));
}

TEST(Spo2Scheduler, ReportsTheLastReadingThenWaitsForTheInterval)
{
    Spo2Scheduler s = measuring();
    for (uint8_t i = 1; i < Spo2Scheduler::kReadings; ++i) {
        EXPECT_FALSE(s.onReading(kT0 + i, 97.0f));
    }
    EXPECT_TRUE(s.onReading(kT0 + 1000, 97.0f));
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
    EXPECT_FALSE(s.onReading(kT0 + 1001, 97.0f));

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
    s.onAccel(start - Spo2Scheduler::kStillMs);
    EXPECT_TRUE(s.update(start, true, true, true));
    EXPECT_TRUE(s.update(start + 100, true, true, true));
}

TEST(Spo2Scheduler, NeedsStillnessToHaveBeenObserved)
{
    Spo2Scheduler s;
    EXPECT_FALSE(s.update(kT0, true, true, true));

    s.onAccel(kT0);
    EXPECT_FALSE(s.update(kT0 + Spo2Scheduler::kStillMs - 1, true, true, true));
    EXPECT_TRUE(s.update(kT0 + Spo2Scheduler::kStillMs, true, true, true));

    s.abort(kT0 + Spo2Scheduler::kStillMs);
    s.resetStillness();
    EXPECT_FALSE(s.update(kT0 + Spo2Scheduler::kRetryMs * 2, true, true, true));
}

TEST(Spo2Scheduler, IgnoresImplausibleReadings)
{
    Spo2Scheduler s = measuring();
    for (int i = 0; i < 2 * Spo2Scheduler::kReadings; ++i) {
        EXPECT_FALSE(s.onReading(kT0 + i, 0.0f));
        EXPECT_FALSE(s.onReading(kT0 + i, 101.0f));
    }
    EXPECT_TRUE(s.isMeasuring());
}

TEST(Spo2Scheduler, BacksOffAfterEachTimeoutUpToALimit)
{
    Spo2Scheduler s = measuring();
    uint32_t start = kT0;
    uint32_t wait  = Spo2Scheduler::kRetryMs;

    for (int i = 0; i < 8; ++i) {
        const uint32_t end = start + Spo2Scheduler::kTimeoutMs;
        EXPECT_FALSE(s.update(end, true, true, true));
        EXPECT_FALSE(s.update(end + wait - 1, true, true, true));
        start = end + wait;
        EXPECT_TRUE(s.update(start, true, true, true));
        wait = (wait * 2 > Spo2Scheduler::kMaxRetryMs) ? Spo2Scheduler::kMaxRetryMs : wait * 2;
    }
    EXPECT_EQ(wait, Spo2Scheduler::kMaxRetryMs);
}
