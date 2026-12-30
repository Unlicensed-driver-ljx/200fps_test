#include "SdiHardwareLock.h"
#include "SdiCapture.h"
#include "SdiRegs.h"

#include <QDateTime>
#include <QDebug>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <unistd.h>

namespace {
/** 与 CameraLink 热恢复同类：停采再开太快，FPGA 写指针停在半帧会整段分屏/偏色。 */
void settleUs(unsigned us)
{
    ::usleep(us);
}

uint32_t bytesPerPixel(SdiPixelFormat fmt)
{
    switch (fmt) {
    case SdiPixelFormat::Gray8:
        return 1;
    case SdiPixelFormat::Gray16LE:
    case SdiPixelFormat::Yuyv422:
        return 2;
    case SdiPixelFormat::Rgb888:
        return 3;
    }
    return 2;
}

SdiPixelFormat parseFmt(const QByteArray& s)
{
    const QByteArray v = s.trimmed().toLower();
    if (v == "gray8" || v == "g8" || v == "raw8")
        return SdiPixelFormat::Gray8;
    if (v == "gray16" || v == "g16" || v == "raw16")
        return SdiPixelFormat::Gray16LE;
    if (v == "rgb" || v == "rgb888")
        return SdiPixelFormat::Rgb888;
    return SdiPixelFormat::Yuyv422;
}

const char* fmtName(SdiPixelFormat f)
{
    switch (f) {
    case SdiPixelFormat::Gray8:
        return "gray8";
    case SdiPixelFormat::Gray16LE:
        return "gray16";
    case SdiPixelFormat::Rgb888:
        return "rgb888";
    case SdiPixelFormat::Yuyv422:
        return "yuyv";
    }
    return "?";
}

}  // namespace

SdiConfig sdiConfigFromEnv()
{
    SdiConfig c;
    const QByteArray ch = qgetenv("SDI_CH");
    if (ch == "2")
        c.channel = SdiChannel::Sdi2;
    else
        c.channel = SdiChannel::Sdi1;

    if (!qgetenv("SDI_FMT").isEmpty())
        c.pixelFormat = parseFmt(qgetenv("SDI_FMT"));

    bool ok = false;
    const int w = QByteArray(qgetenv("SDI_W")).toInt(&ok);
    if (ok && w > 0)
        c.width = static_cast<uint32_t>(w);
    const int h = QByteArray(qgetenv("SDI_H")).toInt(&ok);
    if (ok && h > 0)
        c.height = static_cast<uint32_t>(h);
    const int bits = QByteArray(qgetenv("SDI_BITS")).toInt(&ok);
    if (ok && bits > 0)
        c.bits = static_cast<uint32_t>(bits);
    const int taps = QByteArray(qgetenv("SDI_TAPS")).toInt(&ok);
    if (ok && taps > 0)
        c.taps = static_cast<uint32_t>(taps);
    const int mode = QByteArray(qgetenv("SDI_MODE")).toInt(&ok);
    if (ok)
        c.mode = static_cast<uint32_t>(mode);
    return c;
}

QString sdiConfigSummary(const SdiConfig& cfg)
{
    return QString("SDI%1  %2x%3  fmt=%4  bits=%5 taps=%6 mode=%7")
        .arg(static_cast<int>(cfg.channel))
        .arg(cfg.width)
        .arg(cfg.height)
        .arg(fmtName(cfg.pixelFormat))
        .arg(cfg.bits)
        .arg(cfg.taps)
        .arg(cfg.mode);
}

SdiCapture::SdiCapture(QObject* parent) : QObject(parent) {}

SdiCapture::~SdiCapture()
{
    stop();
}

bool SdiCapture::start(const SdiConfig& cfg, QString* err)
{
    stop();
    framesOk_.store(0);
    framesFail_.store(0);
    framesSkip_.store(0);
    /* 线程不要挂 parent：停采时要能安全 delete，避免 “Destroyed while thread is still running”。 */
    thread_ = new QThread(nullptr);
    worker_ = new SdiCaptureWorker(this, cfg);
    worker_->moveToThread(thread_);
    connect(thread_, &QThread::started, worker_, &SdiCaptureWorker::runLoop);
    connect(worker_, &SdiCaptureWorker::finished, thread_, &QThread::quit, Qt::DirectConnection);
    thread_->start();
    Q_UNUSED(err);
    return true;
}

void SdiCapture::stop()
{
    if (!thread_)
        return;
    if (worker_)
        worker_->requestStop();
    /* runLoop 占着线程事件循环；requestStop 会关 event fd 唤醒 poll。 */
    if (!thread_->wait(3000)) {
        qWarning()<<"[SdiCapture] waiting for interrupted DMA; forced thread termination disabled";
        worker_->requestStop();thread_->quit();thread_->wait();
    }
    if (worker_) {
        worker_->disconnect();
        delete worker_;
        worker_ = nullptr;
    }
    thread_->disconnect();
    delete thread_;
    thread_ = nullptr;
}

SdiCaptureWorker::SdiCaptureWorker(SdiCapture* owner, SdiConfig cfg)
    : owner_(owner), cfg_(cfg)
{
}

SdiCaptureWorker::~SdiCaptureWorker()
{
    stop_.store(true);
    closeDevices();
}

void SdiCaptureWorker::requestStop()
{
    stop_.store(true);
    io_.interrupt();
    // poll has a 200ms timeout. Worker closes descriptors after it has stopped.

}

uint32_t SdiCaptureWorker::readReg(uint32_t off) const
{
    __sync_synchronize();const uint32_t value=bar_[off/4];__sync_synchronize();return value;
}

void SdiCaptureWorker::writeReg(uint32_t off, uint32_t val) const
{
    __sync_synchronize();bar_[off / 4] = val;__sync_synchronize();
}

bool SdiCaptureWorker::openDevices(QString* err)
{
    userFd_ = ::open("/dev/xdma0_user", O_RDWR | O_SYNC);
    if (userFd_ < 0) {
        if (err)
            *err = QString("打不开 /dev/xdma0_user：%1（大程序或其他采集是否还在跑？）")
                       .arg(strerror(errno));
        return false;
    }
    void* map = ::mmap(nullptr, SdiRegs::kBarSize, PROT_READ | PROT_WRITE, MAP_SHARED, userFd_, 0);
    if (map == MAP_FAILED) {
        if (err)
            *err = QString("mmap 失败：%1").arg(strerror(errno));
        return false;
    }
    bar_ = static_cast<volatile uint32_t*>(map);

    c2hFd_ = ::open("/dev/xdma0_c2h_0", O_RDONLY);
    if (c2hFd_ < 0) {
        if (err)
            *err = QString("打不开 /dev/xdma0_c2h_0：%1").arg(strerror(errno));
        return false;
    }

    const QByteArray path =
        QByteArray("/dev/xdma0_events_") + QByteArray::number(static_cast<int>(eventIndex_));
    eventFd_ = ::open(path.constData(), O_RDONLY | O_NONBLOCK);
    if (eventFd_ < 0) {
        if (err)
            *err = QString("打不开 %1：%2").arg(QString::fromUtf8(path), strerror(errno));
        return false;
    }
    return true;
}

void SdiCaptureWorker::closeDevices()
{
    if(ownsChannel_)disableChannel();
    if (bar_ && bar_ != MAP_FAILED) {
        ::munmap(const_cast<uint32_t*>(reinterpret_cast<volatile uint32_t*>(bar_)),
                 SdiRegs::kBarSize);
        bar_ = nullptr;
    }
    if (eventFd_ >= 0) {
        ::close(eventFd_);
        eventFd_ = -1;
    }
    if (c2hFd_ >= 0) {
        ::close(c2hFd_);
        c2hFd_ = -1;
    }
    if (userFd_ >= 0) {
        ::close(userFd_);
        userFd_ = -1;
    }
}

bool SdiCaptureWorker::configureFpga(QString* err)
{
    std::lock_guard<std::recursive_mutex> guard(sdiHardwareMutex());
    if (cfg_.channel == SdiChannel::Sdi2) {
        regBase_ = SdiRegs::kSdi2Base;
        pingAddr_ = SdiRegs::kSdi2Ddr;
        gpioMask_ = SdiRegs::kSdi2GpioUp;
        irqBit_ = SdiRegs::kSdi2IrqBit;
        eventIndex_ = SdiRegs::kSdi2Event;
    } else {
        regBase_ = SdiRegs::kSdi1Base;
        pingAddr_ = SdiRegs::kSdi1Ddr;
        gpioMask_ = SdiRegs::kSdi1GpioUp;
        irqBit_ = SdiRegs::kSdi1IrqBit;
        eventIndex_ = SdiRegs::kSdi1Event;
    }

    frameBytes_ = cfg_.width * cfg_.height * bytesPerPixel(cfg_.pixelFormat);
    if (frameBytes_ == 0 || (frameBytes_ % 1024) != 0) {
        /* 仍允许非整 KB，但 DMA 寄存器要整除；向上取整到 1KB。 */
        if (frameBytes_ == 0) {
            if (err)
                *err = QStringLiteral("帧长为 0，检查宽高和格式");
            return false;
        }
    }
    pongAddr_ = pingAddr_ + frameBytes_;
    const uint32_t dmaKb = (frameBytes_ + 1023u) / 1024u;

    /*
     * 关通道 → 多等一会 → 再写地址。
     * 只关再开太快时，写指针还停在半帧，后面每一帧都会分屏、蓝色发紫一类偏色
     *（与 CameraLink xdma_capture_arm_port 注释同一类问题）。
     */
    const uint32_t gpioBefore=readReg(SdiRegs::kGpio);
    const uint32_t otherVideo=gpioBefore & 0x39feu & ~gpioMask_;
    if(gpioBefore==0xffffffffu || otherVideo){if(err)*err=QStringLiteral("SDI初始化：寄存器无效或其他视频通道仍使能，请先停止当前采集/输出。");return false;}
    ownsChannel_=true;
    disableChannel();
    // Match CameraLink arm: clear stale frame/FIFO state before reapplying geometry.
    writeReg(SdiRegs::kGpio,1);settleUs(20000);
    writeReg(SdiRegs::kGpio,gpioBefore & ~0x39ffu);settleUs(30000);
    qInfo()<<"[SdiCapture] full frame-state reset, channel"<<int(cfg_.channel);


    writeReg(regBase_ + SdiRegs::kUpPingStart, pingAddr_);
    writeReg(regBase_ + SdiRegs::kUpPingEnd, pingAddr_ + frameBytes_);
    writeReg(regBase_ + SdiRegs::kUpPongStart, pongAddr_);
    writeReg(regBase_ + SdiRegs::kUpPongEnd, pongAddr_ + frameBytes_);
    writeReg(regBase_ + SdiRegs::kUpDmaKb, dmaKb);
    writeReg(regBase_ + SdiRegs::kMode, cfg_.mode);
    writeReg(regBase_ + SdiRegs::kFormat, (cfg_.height << 16) | (cfg_.width & 0xFFFFu));
    writeReg(regBase_ + SdiRegs::kParam, (cfg_.bits << 16) | (cfg_.taps & 0xFFFFu));

    writeReg(SdiRegs::kIrqUpClear, 1u << irqBit_);
    /*
     * 这里还没打开上行使能，FPGA 不会来新中断。
     * 若在这里 read(events)，驱动不认非阻塞时会一直堵住，日志里就永远没有「已配置」、也没有帧。
     * 半帧靠后面的 dropWarmup 丢掉。
     */
    settleUs(5000);

    /* 中断使能：只并上本通道上行位，不动别的模块。 */
    const uint32_t irqEn = readReg(SdiRegs::kIrqEnable) | (1u << irqBit_);
    writeReg(SdiRegs::kIrqEnable, irqEn);
    writeReg(SdiRegs::kIrqUpClear, 1u << irqBit_);

    /* GPIO 上行使能：读改写，避免清掉 CameraLink/UART 等位。 */
    const uint32_t gpio = readReg(SdiRegs::kGpio);
    writeReg(SdiRegs::kGpio, gpio | gpioMask_);

    /* 核对记录：使能后重写 UP_DMA_KB。 */
    writeReg(regBase_ + SdiRegs::kUpDmaKb, dmaKb);

    dmaBuf_.resize(static_cast<int>(frameBytes_));
    if (err)
        *err = QString("已配置 %1  reg=0x%2 ddr=0x%3/%4  bytes=%5 dmaKb=%6 event=%7 drop=%8")
                   .arg(sdiConfigSummary(cfg_))
                   .arg(regBase_, 0, 16)
                   .arg(pingAddr_, 0, 16)
                   .arg(pongAddr_, 0, 16)
                   .arg(frameBytes_)
                   .arg(dmaKb)
                   .arg(eventIndex_)
                   .arg(cfg_.dropWarmup);
    return true;
}

void SdiCaptureWorker::disableChannel()
{
    std::lock_guard<std::recursive_mutex> guard(sdiHardwareMutex());
    if (!bar_ || !ownsChannel_)
        return;
    const uint32_t gpio = readReg(SdiRegs::kGpio);
    writeReg(SdiRegs::kGpio, gpio & ~gpioMask_);
    const uint32_t irqEn = readReg(SdiRegs::kIrqEnable) & ~(1u << irqBit_);
    writeReg(SdiRegs::kIrqEnable, irqEn);
}

bool SdiCaptureWorker::waitFrame(int* pingPongFlag, QString* err)
{
    while (!stop_.load()) {
        const int fd = eventFd_;
        if (fd < 0) {
            if (err)
                *err = QStringLiteral("已停止");
            return false;
        }
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, 200);
        if (pr < 0) {
            if (errno == EINTR)
                continue;
            if (stop_.load())
                break;
            if (err)
                *err = QString("poll 失败：%1").arg(strerror(errno));
            return false;
        }
        if (pr == 0)
            continue;

        uint32_t ev = 0;
        const ssize_t n = ::read(fd, &ev, sizeof(ev));
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
                continue;
            if (stop_.load())
                break;
            continue;
        }
        if (n != static_cast<ssize_t>(sizeof(ev)))
            continue;

        if (!bar_) {
            if (err)
                *err = QStringLiteral("寄存器映射已关闭");
            return false;
        }
        const uint32_t flags = readReg(SdiRegs::kIrqUpFlag);
        *pingPongFlag = static_cast<int>((flags >> irqBit_) & 0x1u);
        writeReg(SdiRegs::kIrqUpClear, 1u << irqBit_);
        return true;
    }
    if (err)
        *err = QStringLiteral("已停止");
    return false;
}

bool SdiCaptureWorker::dmaRead(uint32_t ddrOffset, QByteArray* out, QString* err)
{
    if (c2hFd_ < 0) {
        if (err)
            *err = QStringLiteral("C2H 未打开");
        return false;
    }
    /*
     * 这块板上的 xdma 驱动 read() 不会把文件位置往后挪。
     * 只在开头 lseek 一次、再按 256KB 分段读时，每一段都从同一地址读，
     * 6MB 画面会变成同一段 256KB 反复铺满，看起来就是一条一条错位的黑带。
     * 所以每一段读之前都要重新 lseek 到 ddrOffset + 已读字节。
     * 分段仍然保留，方便点停止时打断，避免整帧 6MB 卡死。
     */
    char* p = out->data();
    size_t left = static_cast<size_t>(out->size());
    size_t done = 0;
    while (left > 0) {
        if (stop_.load()) {
            if (err)
                *err = QStringLiteral("已停止");
            return false;
        }
        if (::lseek(c2hFd_, static_cast<off_t>(ddrOffset + done), SEEK_SET) < 0) {
            if (err)
                *err = QString("lseek 失败：%1").arg(strerror(errno));
            return false;
        }
        const size_t chunk = left > (256u * 1024u) ? (256u * 1024u) : left;
        const ssize_t n = ::read(c2hFd_, p, chunk);
        if (n < 0) {
            if (errno == EINTR)
                continue;
            if (err)
                *err = QString("C2H read 失败：%1").arg(strerror(errno));
            return false;
        }
        if (n == 0) {
            if (err)
                *err = QStringLiteral("C2H read 提前结束");
            return false;
        }
        p += n;
        done += static_cast<size_t>(n);
        left -= static_cast<size_t>(n);
    }
    return true;
}

QImage SdiCaptureWorker::toRgb(const QByteArray& raw) const
{
    const int w = static_cast<int>(cfg_.width);
    const int h = static_cast<int>(cfg_.height);
    QImage img(w, h, QImage::Format_RGB888);
    if (img.isNull())
        return img;

    const uchar* src = reinterpret_cast<const uchar*>(raw.constData());
    switch (cfg_.pixelFormat) {
    case SdiPixelFormat::Gray8: {
        for (int y = 0; y < h; ++y) {
            uchar* d = img.scanLine(y);
            const uchar* s = src + y * w;
            for (int x = 0; x < w; ++x) {
                const uchar v = s[x];
                d[3 * x + 0] = v;
                d[3 * x + 1] = v;
                d[3 * x + 2] = v;
            }
        }
        break;
    }
    case SdiPixelFormat::Gray16LE: {
        for (int y = 0; y < h; ++y) {
            uchar* d = img.scanLine(y);
            const uchar* s = src + y * w * 2;
            for (int x = 0; x < w; ++x) {
                const uint16_t v16 = static_cast<uint16_t>(s[2 * x] | (s[2 * x + 1] << 8));
                const uchar v = static_cast<uchar>(v16 >> 8);
                d[3 * x + 0] = v;
                d[3 * x + 1] = v;
                d[3 * x + 2] = v;
            }
        }
        break;
    }
    case SdiPixelFormat::Rgb888: {
        for (int y = 0; y < h; ++y) {
            std::memcpy(img.scanLine(y), src + y * w * 3, static_cast<size_t>(w * 3));
        }
        break;
    }
    case SdiPixelFormat::Yuyv422: {
        for (int y = 0; y < h; ++y) {
            uchar* d = img.scanLine(y);
            const uchar* s = src + y * w * 2;
            for (int x = 0; x < w; x += 2) {
                const int y0 = s[2 * x + 0];
                const int u = s[2 * x + 1] - 128;
                const int y1 = s[2 * x + 2];
                const int v = s[2 * x + 3] - 128;
                auto put = [&](int xx, int yy) {
                    int r = yy + ((359 * v) >> 8);
                    int g = yy - ((88 * u + 183 * v) >> 8);
                    int b = yy + ((454 * u) >> 8);
                    r = r < 0 ? 0 : (r > 255 ? 255 : r);
                    g = g < 0 ? 0 : (g > 255 ? 255 : g);
                    b = b < 0 ? 0 : (b > 255 ? 255 : b);
                    d[3 * xx + 0] = static_cast<uchar>(r);
                    d[3 * xx + 1] = static_cast<uchar>(g);
                    d[3 * xx + 2] = static_cast<uchar>(b);
                };
                put(x, y0);
                if (x + 1 < w)
                    put(x + 1, y1);
            }
        }
        break;
    }
    }
    return img;
}

void SdiCaptureWorker::runLoop()
{
    InterruptibleIo::Guard ioGuard(io_);
    if(stop_){emit finished();return;}
    QString msg;
    /* 先填路由参数，openDevices 才知道 events 号。 */
    if (cfg_.channel == SdiChannel::Sdi2) {
        eventIndex_ = SdiRegs::kSdi2Event;
        gpioMask_ = SdiRegs::kSdi2GpioUp;
        irqBit_ = SdiRegs::kSdi2IrqBit;
        regBase_ = SdiRegs::kSdi2Base;
    } else {
        eventIndex_ = SdiRegs::kSdi1Event;
        gpioMask_ = SdiRegs::kSdi1GpioUp;
        irqBit_ = SdiRegs::kSdi1IrqBit;
        regBase_ = SdiRegs::kSdi1Base;
    }

    if (!openDevices(&msg)) {
        emit owner_->statusText(msg);
        emit finished();
        return;
    }
    if (!configureFpga(&msg)) {
        emit owner_->statusText(msg);
        disableChannel();
        closeDevices();
        emit finished();
        return;
    }
    emit owner_->statusText(msg);

    uint32_t warmup = cfg_.dropWarmup;
    qint64 lastStatMs = QDateTime::currentMSecsSinceEpoch();
    uint64_t localOk = 0;

    while (!stop_.load()) {
        int flag = 0;
        QString werr;
        if (!waitFrame(&flag, &werr)) {
            if (!stop_.load())
                emit owner_->statusText(werr);
            break;
        }

        if (warmup > 0) {
            --warmup;
            owner_->framesSkip_.fetch_add(1);
            continue;
        }

        const uint32_t addr = flag ? pongAddr_ : pingAddr_;
        QString derr;
        if (!dmaRead(addr, &dmaBuf_, &derr)) {
            if(stop_)break;
            owner_->framesFail_.fetch_add(1);
            emit owner_->statusText(derr);
            continue;
        }

        QImage rgb = toRgb(dmaBuf_);
        if (!rgb.isNull()) {
            owner_->framesOk_.fetch_add(1);
            ++localOk;
            emit owner_->frameReady(rgb);
        } else {
            owner_->framesFail_.fetch_add(1);
        }

        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        if (now - lastStatMs >= 2000) {
            const double fps = localOk * 1000.0 / static_cast<double>(now - lastStatMs);
            emit owner_->statusText(
                QString("%1  ok=%2 fail=%3 skip=%4  ~%5 fps  flag=%6")
                    .arg(sdiConfigSummary(cfg_))
                    .arg(owner_->framesOk())
                    .arg(owner_->framesFail())
                    .arg(owner_->framesSkip())
                    .arg(fps, 0, 'f', 1)
                    .arg(flag));
            localOk = 0;
            lastStatMs = now;
        }
    }

    disableChannel();
    closeDevices();
    emit finished();
}
