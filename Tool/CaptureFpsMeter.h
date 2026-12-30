#pragma once

#include <cstdint>
#include <deque>
#include <mutex>

/**
 * 采集帧率计：FPGA 每成功入 FIFO 一帧打点。
 *
 * 显示用「墙钟窗口内帧数 / 墙钟时长」，把造数突发后的空档也算进去，
 * 否则 (末帧−首帧) 会把空档剔掉，平均 100fps 的突发流会显示成 110~150 并乱跳。
 * EMA 按固定节拍更新，与采集线程调用频率无关。
 */
class CaptureFpsMeter {
public:
    static CaptureFpsMeter& instance();

    void reset();
    void onFrame();

    /** 原始墙钟窗口帧率（诊断用，不改 EMA）。 */
    double fpsRaw();

    /** UI 显示用：平滑后的墙钟平均帧率。 */
    double fps();

private:
    CaptureFpsMeter() = default;

    static int64_t nowNs();
    void pruneLocked(int64_t now);
    double fpsRawLocked(int64_t now) const;

    std::mutex mu_;
    std::deque<int64_t> ts_;
    double ema_ = 0.0;
    bool emaInit_ = false;
    int64_t lastEmaNs_ = 0;

    static constexpr int64_t kWindowNs = 3000000000LL;   // 3 秒墙钟窗口，更稳
    static constexpr int64_t kGapResetNs = 2500000000LL; // 停流清空
    static constexpr int64_t kMinWindowNs = 2000000000LL; // 至少 2s，避开开场突发虚高
    static constexpr size_t kMinSamples = 8;
    static constexpr int64_t kEmaPeriodNs = 500000000LL; // 2Hz 更新显示
    static constexpr double kEmaAlpha = 0.08;
    static constexpr double kMaxStep = 0.5;              // 每次最多偏 0.5fps
};
