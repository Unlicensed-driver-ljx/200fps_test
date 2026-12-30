#ifndef G400CAMREA_H
#define G400CAMREA_H

#include <QObject>
#include <QDir>
#include <QFile>
#include <QString>
#include <QTimer>
#include <QDataStream>
#include <QDateTime>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <sys/time.h>
#include <unistd.h>
#include <QImage>
#include <QStorageInfo>
#include <QMutex>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include "camerabase.h"
#include "opencv2/opencv.hpp"
#include "opencv2/core.hpp"
#include "xdma.h"

using namespace cv;

const int g400_width = 4096;
const int g400_height = 4096;

class G400Camera : public CameraBase
{
    Q_OBJECT
public:
    G400Camera();
    ~G400Camera();
    bool init();
    void close();
    void startCapture();
    void stopCapture();
    /** @return true 表示采集线程已启动 */
    bool startCaptureEx();
    bool isCaptureActive() const;
    bool readCurrentFrame();

    void bufToRGB();

signals:
     void SignalGrabData();
protected:
    void run();
private:
    bool contrastStretch(const cv::Mat& src16, cv::Mat& dst8, float up_factor, float low_factor);
    ushort DataTransfer(const ushort indata);

    bool WriteFitsFile(char *str_filename,int nW,int nH,int bingmode[4],double expTime,int obsTime[7],double obsPos[4],double ObsInf[9],double dbIXY[2],ushort *lpDif,bool bStandard);

    /** 采集线程只投递最新帧；显示/拉伸/RTSP 在独立线程做，避免拖慢取流 */
    void startDisplayWorker();
    void stopDisplayWorker();
    void publishDisplayFrame(const cv::Mat& frame, int imageBit);
    void displayWorkerLoop();
    void processDisplayFrame(cv::Mat frame, int imageBit);
private:
    Mat m_mono16;
    Mat m_mono16_scale;
    Mat m_mono8;
    Mat m_rgb8;
    Mat m_mono16_bkd;
    Mat m_mono16_bin;
    Mat m_mono8_jd;
    Mat m_rgb_jd;
    Mat m_mono16bkd1;
    Mat m_mono16bkd2;
    Mat m_mono16bkd;

    int m_img_width;
    int m_img_height;
    bool m_store_RemoverFPN_once;
    bool m_store_FPN_OK;
    double exposure;
    int v = 6;
    bool ready_START = false;
    int meanbkdnum = 0;
    double weight = 1;

    double time_fps_counter = 0;
    double totalFramefps = 0;
    bool bRefreshTime;
    int usbgain = 0;
    double grayval = 0;

    QTimer *timerSoftTriggerInc;

    uint32_t camera_cam_size;
    uint32_t _bytes_per_pixel;
    uint32_t _bytes_per_tap;
    uint32_t _count;
    uint32_t m16count;
    uint8_t *_buf;
    Mat curMat;
    Mat curMat_scale;
    std::vector<ushort> m16scratch;
    int _width;
    int _height;
    int rev_ImageState = 0;

    void releaseFpgaCaptureLocked();
    void ensureCaptureStopped();
    bool m_fpgaWorkersStopped = true;
    QMutex m_captureLock;

    std::thread m_dispThread;
    std::mutex m_dispMu;
    std::condition_variable m_dispCv;
    std::atomic<bool> m_dispRunning{false};
    bool m_dispPending = false;
    cv::Mat m_dispLatest;
    int m_dispBit = 8;

};

#endif // G400CAMREA_H
