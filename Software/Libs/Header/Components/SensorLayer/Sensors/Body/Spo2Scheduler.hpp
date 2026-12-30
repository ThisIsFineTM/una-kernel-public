/**
 ******************************************************************************
 * @file    Spo2Scheduler.hpp
 * @brief   Decides when the optical sensor takes an SpO2 spot measurement.
 *
 * The sensor runs one register profile at a time, so heart rate stops while
 * SpO2 is measured. A measurement therefore runs only while the watch is worn
 * and still, ends as soon as it has enough readings, and is rationed.
 *
 * No hardware access and no clock of its own, so it can be tested on a PC.
 * Not thread safe: the owner serialises the calls.
 ******************************************************************************
 */

#ifndef SPO2_SCHEDULER_HPP
#define SPO2_SCHEDULER_HPP

#include <cstdint>

namespace Sensor
{

class Spo2Scheduler
{
public:
    static constexpr uint32_t kIntervalMs       = 10u * 60u * 1000u; ///< After a result
    static constexpr uint32_t kRetryMs          = 2u * 60u * 1000u;  ///< After a failure
    static constexpr uint32_t kTimeoutMs        = 40u * 1000u;
    static constexpr uint32_t kStillMs          = 10u * 1000u;       ///< Quiet time before a start
    static constexpr uint32_t kUntouchedGraceMs = 5u * 1000u;        ///< Covers the profile switch
    static constexpr uint8_t  kReadings         = 5;                 ///< The last one is reported

    /**
     * @brief   Advance the schedule. Call about once a second.
     * @param   wanted   An app is subscribed to SpO2
     * @param   touched  The sensor reports skin contact
     * @param   hasHr    A recent heart rate is available for the algorithm
     * @return  true while the sensor should run its SpO2 profile
     */
    bool update(uint32_t now, bool wanted, bool touched, bool hasHr)
    {
        if (touched) {
            mTouchedAt = now;
        }

        if (mMeasuring) {
            const bool lost = !touched && (now - mTouchedAt) > kUntouchedGraceMs;
            if (!wanted || lost || (now - mStartedAt) >= kTimeoutMs) {
                finish(now, kRetryMs);
            }
        } else if (wanted && touched && hasHr && isStill(now) && isDue(now)) {
            mMeasuring = true;
            mStartedAt = now;
            mCount     = 0;
        }

        return mMeasuring;
    }

    /// The wearer moved: a running measurement is abandoned
    void onMotion(uint32_t now)
    {
        mMovedAt  = now;
        mHasMoved = true;
        if (mMeasuring) {
            finish(now, kRetryMs);
        }
    }

    /**
     * @brief   The algorithm produced a reading.
     * @return  true if this is the reading to report; the measurement is over
     */
    bool onReading(uint32_t now)
    {
        if (!mMeasuring || ++mCount < kReadings) {
            return false;
        }
        finish(now, kIntervalMs);
        return true;
    }

    /// The sensor was switched off. The wait between measurements still applies.
    void abort(uint32_t now)
    {
        if (mMeasuring) {
            finish(now, kRetryMs);
        }
    }

    bool isMeasuring() const { return mMeasuring; }

private:
    bool isStill(uint32_t now) const { return !mHasMoved || (now - mMovedAt) >= kStillMs; }
    bool isDue(uint32_t now) const { return mWaitMs == 0 || (now - mFinishedAt) >= mWaitMs; }

    void finish(uint32_t now, uint32_t waitMs)
    {
        mMeasuring  = false;
        mFinishedAt = now;
        mWaitMs     = waitMs;
    }

    bool     mMeasuring  = false;
    bool     mHasMoved   = false;
    uint8_t  mCount      = 0;
    uint32_t mStartedAt  = 0;
    uint32_t mFinishedAt = 0;
    uint32_t mWaitMs     = 0;
    uint32_t mMovedAt    = 0;
    uint32_t mTouchedAt  = 0;
};

} // namespace Sensor

#endif // SPO2_SCHEDULER_HPP
