#include "InterruptibleIo.h"
#ifndef SDI_PREVIEW_SDI_CAPTURE_H
#define SDI_PREVIEW_SDI_CAPTURE_H

#include <QByteArray>
#include <QImage>
#include <QObject>
#include <QString>
#include <QThread>
#include <atomic>
#include <cstdint>

enum class SdiChannel { Sdi1 = 1, Sdi2 = 2 };
enum class SdiPixelFormat { Gray8, Gray16LE, Rgb888, Yuyv422 };

struct SdiConfig {
    SdiChannel channel = SdiChannel::Sdi1;
    SdiPixelFormat pixelFormat = SdiPixelFormat::Yuyv422;
    uint32_t width = 1920;
    uint32_t height = 1080;
    uint32_t bits = 8;
    uint32_t taps = 1;
    uint32_t mode = 0;
    /** 武装后先丢的帧数；过小则停采再开易半帧/偏色（蓝发紫）。 */
    uint32_t dropWarmup = 12;
};

class SdiCaptureWorker;

class SdiCapture : public QObject {
    Q_OBJECT
public:
    explicit SdiCapture(QObject* parent = nullptr);
    ~SdiCapture() override;

    bool start(const SdiConfig& cfg, QString* err);
    void stop();

    uint64_t framesOk() const { return framesOk_.load(); }
    uint64_t framesFail() const { return framesFail_.load(); }
    uint64_t framesSkip() const { return framesSkip_.load(); }

signals:
    void frameReady(QImage rgb);
    void statusText(QString text);

private:
    friend class SdiCaptureWorker;
    QThread* thread_ = nullptr;
    SdiCaptureWorker* worker_ = nullptr;
    std::atomic<uint64_t> framesOk_{0};
    std::atomic<uint64_t> framesFail_{0};
    std::atomic<uint64_t> framesSkip_{0};
};

class SdiCaptureWorker : public QObject {
    Q_OBJECT
public:
    SdiCaptureWorker(SdiCapture* owner, SdiConfig cfg);
    ~SdiCaptureWorker() override;

public slots:
    void runLoop();
    void requestStop();

signals:
    void finished();

private:
    bool openDevices(QString* err);
    void closeDevices();
    bool configureFpga(QString* err);
    void disableChannel();
    bool waitFrame(int* pingPongFlag, QString* err);
    bool dmaRead(uint32_t ddrOffset, QByteArray* out, QString* err);
    QImage toRgb(const QByteArray& raw) const;
    uint32_t readReg(uint32_t off) const;
    void writeReg(uint32_t off, uint32_t val) const;

    SdiCapture* owner_ = nullptr;
    SdiConfig cfg_;
    std::atomic_bool stop_{false};
    InterruptibleIo io_;

    int userFd_ = -1;
    int c2hFd_ = -1;
    int eventFd_ = -1;
    volatile uint32_t* bar_ = nullptr;

    uint32_t regBase_ = 0;
    uint32_t pingAddr_ = 0;
    uint32_t pongAddr_ = 0;
    uint32_t frameBytes_ = 0;
    uint32_t gpioMask_ = 0;
    uint32_t irqBit_ = 0;
    unsigned eventIndex_ = 0;

    bool ownsChannel_ = false;
    QByteArray dmaBuf_;
};

SdiConfig sdiConfigFromEnv();
QString sdiConfigSummary(const SdiConfig& cfg);

#endif
