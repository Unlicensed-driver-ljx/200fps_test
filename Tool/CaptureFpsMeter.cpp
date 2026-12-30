#include "Tool/CaptureFpsMeter.h"

#include <algorithm>
#include <ctime>

CaptureFpsMeter& CaptureFpsMeter::instance()
{
    static CaptureFpsMeter meter;
    return meter;
}

int64_t CaptureFpsMeter::nowNs()
{
    timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL +
           static_cast<int64_t>(ts.tv_nsec);
}

void CaptureFpsMeter::pruneLocked(int64_t now)
{
    while (!ts_.empty() && (now - ts_.front()) > kWindowNs) {
        ts_.pop_front();
    }
}

void CaptureFpsMeter::reset()
{
    std::lock_guard<std::mutex> lock(mu_);
    ts_.clear();
    ema_ = 0.0;
    emaInit_ = false;
    lastEmaNs_ = 0;
}

void CaptureFpsMeter::onFrame()
{
    const int64_t now = nowNs();
    std::lock_guard<std::mutex> lock(mu_);
    if (!ts_.empty() && (now - ts_.back()) > kGapResetNs) {
        ts_.clear();
        emaInit_ = false;
        ema_ = 0.0;
        lastEmaNs_ = 0;
    }
    ts_.push_back(now);
    pruneLocked(now);
}

double CaptureFpsMeter::fpsRawLocked(int64_t now) const
{
    if (ts_.size() < kMinSamples) {
        return 0.0;
    }
    /* 用墙钟 now，不要用 ts_.back()：突发后空档必须算进分母 */
    const int64_t span = now - ts_.front();
    if (span < kMinWindowNs) {
        return 0.0;
    }
    const double sec = static_cast<double>(span) * 1e-9;
    return static_cast<double>(ts_.size()) / sec;
}

double CaptureFpsMeter::fpsRaw()
{
    const int64_t now = nowNs();
    std::lock_guard<std::mutex> lock(mu_);
    pruneLocked(now);
    return fpsRawLocked(now);
}

double CaptureFpsMeter::fps()
{
    const int64_t now = nowNs();
    std::lock_guard<std::mutex> lock(mu_);
    pruneLocked(now);
    const double raw = fpsRawLocked(now);
    if (raw <= 0.05) {
        ema_ = 0.0;
        emaInit_ = false;
        lastEmaNs_ = 0;
        return 0.0;
    }

    if (!emaInit_) {
        ema_ = raw;
        emaInit_ = true;
        lastEmaNs_ = now;
        return ema_;
    }
    if ((now - lastEmaNs_) < kEmaPeriodNs) {
        return ema_;
    }
    lastEmaNs_ = now;
    double next = kEmaAlpha * raw + (1.0 - kEmaAlpha) * ema_;
    if (next > ema_ + kMaxStep) {
        next = ema_ + kMaxStep;
    } else if (next < ema_ - kMaxStep) {
        next = ema_ - kMaxStep;
    }
    ema_ = next;
    return ema_;
}
