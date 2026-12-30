#include "ClPreviewMapping.h"
#include "IO/DataSave/ClImageSequence.h"
#include "g400camera.h"
#include "xdma_app_external.h"
#include "Tool/CaptureFpsMeter.h"
#ifdef ENABLE_RGA
#include "Tool/RgaConvert.h"
#endif

#ifdef ENABLE_MODULE_DATASAVE
#include "IO/DataSave/DataSaveModule.h"
#endif
#ifdef ENABLE_MODULE_RTSP
#include "IO/Rtsp/RtspModule.h"
#endif
#ifdef ENABLE_ALGO_KIT
#include "Track/AlgoKitSession.h"
#endif

#include <QDebug>
#include <QDir>
#include <QFile>
#include <QMutexLocker>
#include <QTextStream>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <vector>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

namespace {
void ensureMatSize(cv::Mat& mat, int rows, int cols, int type)
{
    if (mat.rows != rows || mat.cols != cols || mat.type() != type) {
        mat = cv::Mat::zeros(rows, cols, type);
    }
}

/** 审计：造数无帧序号，只有行号=test_cnt；用行连续性 + 到达间隔 + kfifo drop 判丢帧 */
struct FrameAudit {
    uint64_t consumed = 0;
    uint64_t rowOk = 0;
    uint64_t rowBad = 0;
    uint64_t timingGap = 0;  // 到达间隔异常大（相对中位）
    int64_t lastNs = 0;
    std::vector<int64_t> intervals;
    uint32_t in0 = 0;
    uint32_t drop0 = 0;
    bool dumped = false;
    bool started = false;

    static int64_t nowNs()
    {
        timespec ts {};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
    }

    void begin()
    {
        in0 = xdma_cl_fifo_in_total();
        drop0 = xdma_cl_fifo_drop_total();
        started = true;
        qInfo() << "[FRAME-AUDIT] start：检查行号连续 + 到达间隔 + kfifo drop"
                << "(造数像素=行号，无帧序号字段)";
    }

    void onFrame16(const cv::Mat& m16, const uint8_t* raw, int rawBytes)
    {
        if (!started) {
            begin();
        }
        const int64_t t = nowNs();
        if (lastNs > 0) {
            intervals.push_back(t - lastNs);
            if (intervals.size() > 512) {
                intervals.erase(intervals.begin(), intervals.begin() + 128);
            }
        }
        lastNs = t;
        ++consumed;

        int bad = 0;
        int checked = 0;
        if (!m16.empty() && m16.type() == CV_16UC1) {
            const int mid = m16.cols / 2;
            for (int r = 0; r < m16.rows; ++r) {
                const ushort v = m16.at<ushort>(r, mid);
                ++checked;
                /* 允许 ±1：边界/位打包偶发偏差；大跳才算坏行 */
                if (std::abs(static_cast<int>(v) - r) > 1) {
                    ++bad;
                }
            }
        }
        if (bad == 0 && checked > 0) {
            ++rowOk;
        } else {
            ++rowBad;
        }

        if (!dumped && raw != nullptr && rawBytes > 0 && checked > 0) {
            dumped = true;
            QFile f(QStringLiteral("/tmp/cl_frame_audit_512x512_u16.raw"));
            if (f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
                f.write(reinterpret_cast<const char*>(raw), rawBytes);
                f.close();
                qInfo() << "[FRAME-AUDIT] dumped" << rawBytes
                        << "bytes -> /tmp/cl_frame_audit_512x512_u16.raw"
                        << "rows" << m16.rows << "cols" << m16.cols
                        << "row_bad_in_this_frame" << bad;
            }
        }

        if (consumed == 300 || consumed == 900) {
            report();
        }
    }

    void report()
    {
        const uint32_t in1 = xdma_cl_fifo_in_total();
        const uint32_t drop1 = xdma_cl_fifo_drop_total();
        const uint32_t dIn = in1 - in0;
        const uint32_t dDrop = drop1 - drop0;

        double medMs = 0;
        double maxMs = 0;
        uint64_t bigGaps = 0;
        if (!intervals.empty()) {
            std::vector<int64_t> sorted = intervals;
            std::sort(sorted.begin(), sorted.end());
            medMs = sorted[sorted.size() / 2] * 1e-6;
            maxMs = sorted.back() * 1e-6;
            const int64_t thr = sorted[sorted.size() / 2] * 3;  // >3×中位视为异常空档
            for (int64_t dt : intervals) {
                if (dt > thr && thr > 0) {
                    ++bigGaps;
                }
            }
        }

        qInfo() << "[FRAME-AUDIT] consumed=" << consumed
                << "row_ok_frames=" << rowOk
                << "row_bad_frames=" << rowBad
                << "kfifo_in_delta=" << dIn
                << "kfifo_drop_delta=" << dDrop
                << "interval_med_ms=" << medMs
                << "interval_max_ms=" << maxMs
                << "big_gaps(>3x med)=" << bigGaps;
        if (dDrop == 0 && rowBad == 0) {
            qInfo() << "[FRAME-AUDIT] 结论：kfifo 无丢帧；行号连续（帧内容自身无递增帧号）";
        } else if (dDrop > 0) {
            qInfo() << "[FRAME-AUDIT] 结论：有 kfifo 溢出丢帧 drop=" << dDrop;
        } else {
            qInfo() << "[FRAME-AUDIT] 结论：行号与造数不完全一致，检查 16bit 解包/位宽";
        }
    }
};

FrameAudit g_frameAudit;

/**
 * 连续保存 N 帧原始数据（采集线程每拿到一帧就拷进内存，收齐后再落盘，避免写盘拖慢丢帧）。
 * 环境变量：
 *   QTRACKER_SAVE_FRAMES=1000
 *   QTRACKER_SAVE_DIR=/tmp/cl_burst_frames   （可选）
 */
struct BurstFrameSaver {
    int target = 0;
    int got = 0;
    int width = 0;
    int height = 0;
    int bit = 0;
    int tap = 0;
    bool armed = false;
    bool finished = false;
    QString dir;
    uint32_t in0 = 0;
    uint32_t drop0 = 0;
    std::vector<std::vector<uint8_t>> frames;
    std::vector<int64_t> tsNs;

    static int64_t nowNs()
    {
        timespec ts {};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
    }

    void skipOnDisplayThread()
    {
        if (finished) {
            return;
        }
        finished = true;
        qInfo() << "[BURST-SAVE] 显示线程不存盘。连续帧由采集读线程写入，避免两边抢帧";
    }

    void maybeArm(int w, int h, int imageBit, int imageTap)
    {
        if (armed || finished) {
            return;
        }
        const char* envN = std::getenv("QTRACKER_SAVE_FRAMES");
        if (envN == nullptr || envN[0] == '\0') {
            finished = true;  // 未配置则不再检查
            return;
        }
        target = std::atoi(envN);
        if (target <= 0) {
            finished = true;
            return;
        }
        if (target > 5000) {
            target = 5000;  // 防 OOM：512×512×2×5000≈2.5GB
        }
        const char* envDir = std::getenv("QTRACKER_SAVE_DIR");
        dir = envDir && envDir[0] ? QString::fromLocal8Bit(envDir)
                                  : QStringLiteral("/tmp/cl_burst_frames");
        QDir().mkpath(dir);
        width = w;
        height = h;
        bit = imageBit;
        tap = imageTap;
        frames.reserve(static_cast<size_t>(target));
        tsNs.reserve(static_cast<size_t>(target));
        in0 = xdma_cl_fifo_in_total();
        drop0 = xdma_cl_fifo_drop_total();
        armed = true;
        qInfo() << "[BURST-SAVE] 开始缓存连续帧 target=" << target
                << "dir=" << dir << wxh(w, h) << "bit" << imageBit << "tap" << imageTap;
    }

    static QString wxh(int w, int h)
    {
        return QStringLiteral("%1x%2").arg(w).arg(h);
    }

    void onFrame(const uint8_t* raw, int rawBytes, int w, int h, int imageBit, int imageTap)
    {
        maybeArm(w, h, imageBit, imageTap);
        if (!armed || finished || raw == nullptr || rawBytes <= 0) {
            return;
        }
        frames.emplace_back(raw, raw + rawBytes);
        tsNs.push_back(nowNs());
        ++got;
        if (got == 1 || got % 100 == 0 || got == target) {
            qInfo() << "[BURST-SAVE] cached" << got << "/" << target
                    << "bytes/frame=" << rawBytes;
        }
        if (got >= target) {
            flushToDisk();
            finished = true;
            armed = false;
        }
    }

    void flushToDisk()
    {
        const uint32_t dIn = xdma_cl_fifo_in_total() - in0;
        const uint32_t dDrop = xdma_cl_fifo_drop_total() - drop0;
        QFile meta(dir + QStringLiteral("/meta.csv"));
        QFile readme(dir + QStringLiteral("/README.txt"));
        if (meta.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            QTextStream out(&meta);
            out << "index,ts_ns,dt_ms,file\n";
            for (int i = 0; i < got; ++i) {
                const QString name = QStringLiteral("frame_%1.raw")
                                        .arg(i, 6, 10, QChar('0'));
                QFile f(dir + QLatin1Char('/') + name);
                if (f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
                    const auto& buf = frames[static_cast<size_t>(i)];
                    f.write(reinterpret_cast<const char*>(buf.data()),
                            static_cast<qint64>(buf.size()));
                    f.close();
                }
                double dtMs = 0;
                if (i > 0) {
                    dtMs = (tsNs[static_cast<size_t>(i)] - tsNs[static_cast<size_t>(i - 1)]) * 1e-6;
                }
                out << i << ',' << tsNs[static_cast<size_t>(i)] << ','
                    << QString::number(dtMs, 'f', 3) << ',' << name << '\n';
            }
            meta.close();
        }
        if (readme.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            QTextStream out(&readme);
            out << "连续采集原始帧（软件消费侧按到达顺序，无跳号）\n"
                << "size=" << width << 'x' << height
                << " bit=" << bit << " tap=" << tap << '\n'
                << "frames=" << got << " target=" << target << '\n'
                << "kfifo_in_delta=" << dIn << " kfifo_drop_delta=" << dDrop << '\n'
                << "pixel: LE uint16, 造数模式下约等于行号\n"
                << "python: np.fromfile(f, dtype='<u2').reshape(H,W)\n";
            readme.close();
        }
        // 释放大块内存
        frames.clear();
        frames.shrink_to_fit();
        qInfo() << "[BURST-SAVE] 完成落盘" << got << "帧 ->" << dir
                << "kfifo_in_delta=" << dIn << "kfifo_drop_delta=" << dDrop
                << (dDrop == 0 ? "（保存期间无溢出丢帧）" : "（保存期间有溢出！）");
    }
};

BurstFrameSaver g_burstSave;
} // namespace

G400Camera::G400Camera()
{
    m_img_width = g_param->displayParam.VS_size.width;
    m_img_height = g_param->displayParam.VS_size.height;

    m_mono16 = Mat::zeros(g_param->Height,g_param->Width,CV_16UC1);
    m_mono16_bkd = Mat::zeros(g_param->Height,g_param->Width,CV_16UC1);
    m_mono16_scale = Mat::zeros(m_img_height,m_img_width,CV_16UC1);
    m_mono8 = Mat::zeros(m_img_height,m_img_width,CV_8UC1);
    m_mono16_bin = Mat::zeros(g_param->Height/2,g_param->Width/2,CV_16UC1);
    m_mono8_jd = Mat::zeros(m_img_height,m_img_width,CV_8UC1);
    m_mono16bkd = Mat::zeros(g_param->Height,g_param->Width,CV_16UC1);
    m_mono16bkd1 = Mat::zeros(g_param->Height,g_param->Width,CV_16UC1);
    m_mono16bkd2 = Mat::zeros(g_param->Height,g_param->Width,CV_16UC1);
}

G400Camera::~G400Camera()
{
    close();
    stopDisplayWorker();
}

bool G400Camera::init()
{
    /* 先停掉三缓冲和 SDI 转换线程，再改宽高。
     * 这两条线程的缓冲是按启动时的尺寸分配的。界面点到 1920 时如果还用 640 的缓冲，
     * 按新尺寸去拷，就会把程序打退出。停干净后，capture_proc 会按新尺寸重新分配。 */
    closecameralink_recv();
    _width = g_param->cameraconfigParam.ResolutionW;
    _height = g_param->cameraconfigParam.ResolutionH;
    g_param->Width = g_param->cameraconfigParam.ResolutionW;
    g_param->Height = g_param->cameraconfigParam.ResolutionH;
    uint32_t taps = g_param->cameraconfigParam.ImageTap;
    uint32_t bits = g_param->cameraconfigParam.ImageBit;
    uint32_t mode;
    qDebug()<<"_width"<<_width<<"_height"<<_height<<"taps"<<taps<<"bits"<<bits;
    switch (g_param->cameraconfigParam.CameraLinkMode)
    {
    case 0:
        mode = 0x0;
        break;
    case 1:
        mode = 0x1;
        break;
    case 2:
        mode = 0x2;
        break;
    default:
        break;
    }
    // 100fps 造数下 4 帧(~40ms)不够抗消费抖动会静默丢帧；32 帧≈16MB、~320ms 余量
    uint32_t num = 32;
    _bytes_per_pixel = (bits == 8 ? 1 : 2);
    _bytes_per_tap = (taps == 3 ? 3 : 1);
   // camera_cam_size = _width*_height*_bytes_per_pixel*taps;
  //  camera_cam_size = _width*_height*_bytes_per_pixel*_bytes_per_tap;
    camera_cam_size = _width*_height*_bytes_per_pixel*_bytes_per_tap;
    GetCameraParam(_width, _height, taps, bits, mode, num);
    m_img_width = g_param->Width;
    m_img_height = g_param->Height;

    return true;
}

void G400Camera::close()
{
    stopCapture();
    stopDisplayWorker();
    {
        QMutexLocker lock(&m_captureLock);
        releaseFpgaCaptureLocked();
    }
    xdma_app_stop();
}

void G400Camera::ensureCaptureStopped()
{
    if (!m_bCapture && !isRunning()) {
        stopDisplayWorker();
        CaptureFpsMeter::instance().reset();
        g_param->camerafps = 0;
        return;
    }

    m_bCapture = false;
    /* 只关端口、留下采图线程。界面马上能回待机，下次开始也不用重新装驱动线程。 */
    if (!m_fpgaWorkersStopped) {
        xdma_capture_request_pause();
    }

    if (isRunning() && !wait(1500)) {
        qWarning() << "[stopCapture] 采集线程 1.5s 内未退出";
    }
    stopDisplayWorker();

    g_param->camerafps = 0;
    g_param->rec_count = 0;
    CaptureFpsMeter::instance().reset();
    qInfo() << "[stopCapture] 采集已暂停（线程保留，便于马上再开）";
}

void G400Camera::startCapture()
{
    (void)startCaptureEx();
}

bool G400Camera::isCaptureActive() const
{
    return m_bCapture && isRunning();
}

bool G400Camera::startCaptureEx()
{
    QMutexLocker lock(&m_captureLock);

    if (isRunning()) {
        m_bCapture = false;
        if (!wait(1500)) {
            qWarning() << "[startCapture] 采集线程仍在运行，请稍后再试";
            return false;
        }
    }
    stopDisplayWorker();

    CaptureFpsMeter::instance().reset();
    g_param->camerafps = 0;
    g_param->rec_count = 0;
#ifdef ENABLE_MODULE_YOLOX
    while (!g_param->imageYoloxQueue.isEmpty()) {
        g_param->imageYoloxQueue.dequeue();
    }
#endif

    if (!init()) {
        qWarning() << "[startCapture] init() failed";
        return false;
    }
    rev_ImageState = 0;

    m_img_width = g_param->Width > 0 ? g_param->Width : g_param->displayParam.VS_size.width;
    m_img_height = g_param->Height > 0 ? g_param->Height : g_param->displayParam.VS_size.height;
    const int nativeW = g_param->Width > 0 ? g_param->Width : m_img_width;
    const int nativeH = g_param->Height > 0 ? g_param->Height : m_img_height;
    ensureMatSize(m_mono16, nativeH, nativeW, CV_16UC1);
    ensureMatSize(m_mono16_bkd, nativeH, nativeW, CV_16UC1);
    ensureMatSize(m_mono16_scale, m_img_height, m_img_width, CV_16UC1);
    ensureMatSize(m_mono8, m_img_height, m_img_width, CV_8UC1);
    ensureMatSize(m_mono16_bin, nativeH / 2, nativeW / 2, CV_16UC1);
    ensureMatSize(m_mono8_jd, m_img_height, m_img_width, CV_8UC1);
    ensureMatSize(m_mono16bkd, nativeH, nativeW, CV_16UC1);
    ensureMatSize(m_mono16bkd1, nativeH, nativeW, CV_16UC1);
    ensureMatSize(m_mono16bkd2, nativeH, nativeW, CV_16UC1);

    if (capture_proc() != 0) {
        qWarning() << "[startCapture] capture_proc 失败";
        xdma_capture_stop();
        m_fpgaWorkersStopped = true;
        CaptureFpsMeter::instance().reset();
        return false;
    }
    m16count = _width*_height;
    m_fpgaWorkersStopped = false;
    m_bCapture = true;
    startDisplayWorker();
    start(QThread::NormalPriority);
    qInfo() << "[startCapture] 采集已启动" << _width << "x" << _height
            << "tap" << g_param->cameraconfigParam.ImageTap
            << "bit" << g_param->cameraconfigParam.ImageBit
            << "(display/RTSP 已解耦到独立线程)";
    return true;
}

void G400Camera::releaseFpgaCaptureLocked()
{
    if (m_fpgaWorkersStopped) {
        return;
    }
    // 彻底停：关端口 + join 采图线程 + 释放 kfifo（禁止只 pause 导致二次开采帧率异常）
    xdma_capture_request_pause();
    closecameralink_recv();
    xdma_capture_stop();
    m_fpgaWorkersStopped = true;
    rev_ImageState = 0;
    reset_cameralink_frame_state();
    g_param->imageDisplay.release();
    g_param->camerafps = 0;
    g_param->rec_count = 0;
    g_param->show = false;
#ifdef ENABLE_MODULE_YOLOX
    while (!g_param->imageYoloxQueue.isEmpty()) {
        g_param->imageYoloxQueue.dequeue();
    }
    {
        QMutexLocker lk(&g_param->yoloxOmResultMutex);
        g_param->yoloxOmRes = DetectResult{};
    }
#endif
    CaptureFpsMeter::instance().reset();
    qInfo() << "[stopCapture] FPGA CameraLink 已彻底停止（驱动/UART 仍可用）";
}

void G400Camera::stopCapture()
{
    QMutexLocker lock(&m_captureLock);
    ensureCaptureStopped();
}

bool G400Camera::readCurrentFrame()
{
    if(outputImageState() == rev_ImageState)
    {
        return false;
    }
    rev_ImageState = outputImageState();
    _buf = outputMat();
    if(_buf == NULL)
    {
        qDebug() << "G400Camrea::readCurrentFrame mono16_raw NULL";
        return false;
    }
    bufToRGB();
    if(g_param->Width == 0 || g_param->Height == 0)
    {
        return false;
    }
    if (curMat.cols == m_img_width && curMat.rows == m_img_height) {
        curMat.copyTo(curMat_scale);
    } else {
#ifdef ENABLE_RGA
        if (!RgaConvert::resizeBgr(curMat, curMat_scale, m_img_width, m_img_height)) {
            cv::resize(curMat, curMat_scale, Size(m_img_width, m_img_height));
        }
#else
        cv::resize(curMat, curMat_scale, Size(m_img_width, m_img_height));
#endif
    }

    return true;
}

void G400Camera::startDisplayWorker()
{
    if (m_dispRunning.load()) {
        return;
    }
    {
        std::lock_guard<std::mutex> lk(m_dispMu);
        m_dispPending = false;
        m_dispLatest.release();
    }
    m_dispRunning.store(true);
    m_dispThread = std::thread(&G400Camera::displayWorkerLoop, this);
}

void G400Camera::stopDisplayWorker()
{
    if (!m_dispRunning.exchange(false) && !m_dispThread.joinable()) {
        return;
    }
    m_dispCv.notify_all();
    if (m_dispThread.joinable()) {
        m_dispThread.join();
    }
    std::lock_guard<std::mutex> lk(m_dispMu);
    m_dispPending = false;
    m_dispLatest.release();
}

void G400Camera::publishDisplayFrame(const cv::Mat& frame, int imageBit)
{
    if (frame.empty() || !m_dispRunning.load()) {
        return;
    }
    {
        std::lock_guard<std::mutex> lk(m_dispMu);
        /* 只保留最新一帧：显示/RTSP 跟不上就丢中间帧，采集线程不堵 */
        frame.copyTo(m_dispLatest);
        m_dispBit = imageBit;
        m_dispPending = true;
    }
    m_dispCv.notify_one();
}

void G400Camera::displayWorkerLoop()
{
    while (m_dispRunning.load()) {
        cv::Mat frame;
        int bit = 8;
        {
            std::unique_lock<std::mutex> lk(m_dispMu);
            m_dispCv.wait_for(lk, std::chrono::milliseconds(50), [this] {
                return m_dispPending || !m_dispRunning.load();
            });
            if (!m_dispRunning.load()) {
                break;
            }
            if (!m_dispPending) {
                continue;
            }
            m_dispLatest.copyTo(frame);
            bit = m_dispBit;
            m_dispPending = false;
        }
        processDisplayFrame(std::move(frame), bit);
    }
}

void G400Camera::processDisplayFrame(cv::Mat frame, int imageBit)
{
    if (frame.empty()) {
        return;
    }

    g_param->show = g_param->controlParam.ShowImage;

    /* 以这一帧的实际类型为准。界面上的位深如果和缓冲不一致，
     * 16 位数据会被当成 8 位字节，画面就只剩高位、几乎全黑。 */
    if (frame.type() == CV_16UC1) {
        /* 仅用本线程栈上 Mat，禁止写 curMat_scale/m_mono8（采集线程在用） */
        cv::Mat mono8;
        cv::Mat rgb8;
        if (!contrastStretch(frame, mono8,
                             g_param->displayParam.IR_up_factor,
                             g_param->displayParam.IR_low_factor)) {
            return;
        }
        cv::cvtColor(mono8, rgb8, COLOR_GRAY2RGB);
#ifdef ENABLE_ALGO_KIT
        AlgoKitSession::instance().drawOverlay(&rgb8);
#endif
        if (imageBit == 12 && ClPreviewMapping::fixed12().load()) {
            cv::Mat fixedMono = ClPreviewMapping::mapFixed12(frame);
            cv::Mat fixedRgb; cv::cvtColor(fixedMono, fixedRgb, COLOR_GRAY2RGB);
#ifdef ENABLE_ALGO_KIT
            AlgoKitSession::instance().drawOverlay(&fixedRgb);
#endif
            fixedRgb.copyTo(g_param->imageDisplay);
        } else {
            rgb8.copyTo(g_param->imageDisplay);
        }
#ifdef ENABLE_MODULE_YOLOX
        if (g_param->enableYoloxOm && g_param->showYoloxOmOverlay) {
            g_param->imageYoloxQueue.enqueue(rgb8.clone());
        }
#endif
#ifdef ENABLE_MODULE_RTSP
        if (RtspModule::instance()->isRunning()) {
            RtspModule::instance()->submitFrame(rgb8);
        }
#endif
    } else if (frame.type() == CV_8UC1) {
        /* 8 位灰度同样转成 RGB 再画跟踪十字，显示线程不改采集缓冲 */
        cv::Mat rgb8;
        cv::cvtColor(frame, rgb8, COLOR_GRAY2RGB);
#ifdef ENABLE_ALGO_KIT
        AlgoKitSession::instance().drawOverlay(&rgb8);
#endif
        rgb8.copyTo(g_param->imageDisplay);
#ifdef ENABLE_MODULE_YOLOX
        if (g_param->enableYoloxOm && g_param->showYoloxOmOverlay) {
            g_param->imageYoloxQueue.enqueue(rgb8.clone());
        }
#endif
#ifdef ENABLE_MODULE_RTSP
        if (RtspModule::instance()->isRunning()) {
            RtspModule::instance()->submitFrame(rgb8);
        }
#endif
    } else {
        frame.copyTo(g_param->imageDisplay);
#ifdef ENABLE_MODULE_YOLOX
        if (g_param->enableYoloxOm && g_param->showYoloxOmOverlay) {
            g_param->imageYoloxQueue.enqueue(frame.clone());
        }
#endif
#ifdef ENABLE_MODULE_RTSP
        if (RtspModule::instance()->isRunning()) {
            RtspModule::instance()->submitFrame(frame);
        }
#endif
    }
}

void G400Camera::run()
{
    bRefreshTime = true;
    int c_counter = 0;
    /* QTRACKER_QUIET=1：不显示、不送算法、不拉伸。只留采集，用来看能不能跑满 200。 */
    const char *quietEnv = std::getenv("QTRACKER_QUIET");
    const bool quiet = quietEnv != nullptr && quietEnv[0] == '1';
    if (quiet) {
        qInfo() << "[CL] QTRACKER_QUIET=1 显示/算法/拉伸已关，只采集";
    }
    while(true == m_bCapture )
    {
        if (quiet) {
            QThread::msleep(500);
            /* 统计打印放在这个线程。它会堵住调用者，不能放进拷贝线程。 */
            xdma_cl_stats_tick();
            qDebug() << "cur count num " << getRevFifo_count()
                     << " fpsRaw(avg) " << CaptureFpsMeter::instance().fpsRaw()
                     << " quiet=1";
            continue;
        }
        xdma_cl_stats_tick();
        if(bRefreshTime == true)
        {
            time_fps_counter = cv::getTickCount();
        }
        if(readCurrentFrame() == true)
        {
            g_param->EstimateGather = true;
            bRefreshTime = true;
            if(curMat_scale.empty() || curMat_scale.cols <= 0 || curMat_scale.rows <= 0)
            {
                qDebug() << "Camera::run curMat_scale size error";
                continue;
            }

            const int imageBit = g_param->cameraconfigParam.ImageBit;
            static bool automaticSequenceStarted = false;
            const int requestedSequenceFrames=qEnvironmentVariableIntValue("G4040_CL_SAVE_FRAMES");
            if (!automaticSequenceStarted && requestedSequenceFrames>0) {
                automaticSequenceStarted=ClImageSequence::instance().begin(requestedSequenceFrames);
            }
            ClImageSequence::instance().submit(curMat, imageBit);
#ifdef ENABLE_ALGO_KIT
            /* 8/10/12/14/16 位单通道灰度都送算法线程。彩色三通道不送。
             * submitGray 只拷贝最新一帧就返回，采集线程不等跟踪结果。 */
            if (curMat_scale.type() == CV_8UC1 || curMat_scale.type() == CV_16UC1) {
                AlgoKitSession::instance().submitGray(curMat_scale, imageBit);
            }
#endif
            /* 连续原始帧改由 kfifo 读线程保存。这里再拷会拖住显示，中间帧被盖掉。 */
            g_burstSave.skipOnDisplayThread();
            if (imageBit > 8 && curMat_scale.type() == CV_16UC1
                && curMat_scale.rows == 512 && curMat_scale.cols == 512) {
                g_frameAudit.onFrame16(curMat_scale, _buf, static_cast<int>(camera_cam_size));
            }
#ifdef ENABLE_MODULE_DATASAVE
            /* 未录像时 submitFrame 内部会直接 return；录像时才做 16→8，避免白烧 CPU */
            if (DataSaveModule::instance()->isRecording()) {
                if (imageBit > 8) {
                    cv::Mat preview8;
                    cv::Mat previewRgb;
                    curMat_scale.convertTo(preview8, CV_8U, 1.0 / 256.0);
                    cv::cvtColor(preview8, previewRgb, COLOR_GRAY2RGB);
                    DataSaveModule::instance()->submitFrame(
                        previewRgb, _buf, static_cast<int>(camera_cam_size), _width, _height,
                        imageBit, g_param->cameraconfigParam.ImageTap);
                } else {
                    DataSaveModule::instance()->submitFrame(
                        curMat_scale, _buf, static_cast<int>(camera_cam_size), _width, _height,
                        imageBit, g_param->cameraconfigParam.ImageTap);
                }
            }
#endif
            publishDisplayFrame(curMat_scale, imageBit);
        }
        else
        {
            // 无新帧时让出 CPU，避免空转把整机打满、拖垮 UI/采集
            bRefreshTime = false;
            QThread::msleep(2);
            continue;
        }
        time_fps_counter = cv::getTickCount() - time_fps_counter;
        totalFramefps = (cv::getTickFrequency() / time_fps_counter);
        /* 每处理 100 帧打一行：fpsRaw=近几秒墙钟平均，不是「每一帧的瞬时帧率」 */
        if (c_counter % 100 == 0) {
            qDebug() << "cur count num " << getRevFifo_count()
                     << " fpsRaw(avg) " << CaptureFpsMeter::instance().fpsRaw()
                     << " consumed_frames " << c_counter;
        }

        c_counter++;
        /* 只读平滑值；EMA 由 UI 定时器节拍更新，避免每帧改平滑导致狂抖 */
        g_param->camerafps = CaptureFpsMeter::instance().fps();

#if defined(__GLIBC__)
        if (c_counter % 300 == 0) {
            malloc_trim(0);
        }
#endif

    }
    // FPGA 资源释放由 ensureCaptureStopped（持锁 wait 之后）统一做，避免与 stopCapture 竞态
}

bool G400Camera::contrastStretch(const cv::Mat& src16, cv::Mat& dst8, float up_factor, float low_factor)
{
    if (src16.empty() || src16.type() != CV_16UC1) {
        return false;
    }
    ensureMatSize(dst8, src16.rows, src16.cols, CV_8UC1);

    /* 像素往往只落在 16 位里很窄的一段。用 1%～99% 分位拉开，
     * 少数极亮点不会把整幅图压成接近黑色。 */
    (void)up_factor;
    (void)low_factor;
    int hist[65536] = {};
    const int rows0 = src16.rows;
    const int cols0 = src16.cols;
    for (int j = 0; j < rows0; ++j) {
        const ushort* src = src16.ptr<ushort>(j);
        for (int i = 0; i < cols0; ++i) {
            ++hist[src[i]];
        }
    }
    const int total = rows0 * cols0;
    const int skip = std::max(1, total / 100);
    int acc = 0;
    int lower_bound = 0;
    int upper_bound = 65535;
    for (int v = 0; v < 65536; ++v) {
        acc += hist[v];
        if (acc >= skip) {
            lower_bound = v;
            break;
        }
    }
    acc = 0;
    for (int v = 65535; v >= 0; --v) {
        acc += hist[v];
        if (acc >= skip) {
            upper_bound = v;
            break;
        }
    }

    if (upper_bound <= lower_bound) {
        upper_bound = lower_bound + 1;
    }

    const double span = static_cast<double>(upper_bound) - static_cast<double>(lower_bound) + 1e-7;
    const double scale = 255.0 / span;
    const int rows = src16.rows;
    const int cols = src16.cols;
    for (int j = 0; j < rows; ++j) {
        const ushort* src = src16.ptr<ushort>(j);
        uchar* dst = dst8.ptr<uchar>(j);
        for (int i = 0; i < cols; ++i) {
            const double v = static_cast<double>(src[i]);
            if (v <= lower_bound) {
                dst[i] = 0;
            } else if (v >= upper_bound) {
                dst[i] = 255;
            } else {
                dst[i] = static_cast<uchar>((v - lower_bound) * scale);
            }
        }
    }
    return true;
}

void G400Camera::bufToRGB()
{
    /* 用这一帧真正采到的宽高，不用界面上刚改、还没重新开采的分辨率。
     * 否则 640 的缓冲会被当成 1920 去读，读过末尾程序就退出。 */
    const int w = static_cast<int>(_width);
    const int h = static_cast<int>(_height);
    if (_buf == nullptr || w <= 0 || h <= 0 || camera_cam_size == 0) {
        return;
    }
    const uint32_t pixels = static_cast<uint32_t>(w) * static_cast<uint32_t>(h);
    if (_bytes_per_pixel > 1)
    {
        if (pixels == 0 || pixels * 2u > camera_cam_size) {
            return;
        }
        if (static_cast<int>(m16scratch.size()) < static_cast<int>(pixels)) {
            m16scratch.resize(pixels);
        }
        for (uint32_t i = 0; i + 1u < pixels; i++)
        {
            m16scratch[i] = static_cast<ushort>((_buf[i * 2 + 1] << 8) | _buf[i * 2]);
        }
        cv::Mat ImageMat(h, w, CV_16UC1, m16scratch.data());
        ImageMat.copyTo(curMat);
    }
    else
    {
        if (_bytes_per_tap == 3)
        {
            if (pixels * 3u > camera_cam_size) {
                return;
            }
            cv::Mat ImageMat(h, w, CV_8UC3, _buf);
            ImageMat.copyTo(curMat);
        }
        else
        {
            if (pixels > camera_cam_size) {
                return;
            }
            cv::Mat ImageMat(h, w, CV_8UC1, _buf);
            ImageMat.copyTo(curMat);
//            if(g_param->controlParam.TCPOPEN == true)
//            {
//                memcpy(g_param->framebuffer,curMat.data,640*512);
//                emit SignalGrabData();
//            }
        }
    }
}

