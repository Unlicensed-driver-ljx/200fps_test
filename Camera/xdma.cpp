#include "LatestFrameMailbox.h"
#include <atomic>
#include "capture_only.h"






#include "xdma.h"
#include "FpgaProfile.h"
#include "Tool/CaptureFpsMeter.h"
#include "Tool/GlobalParameter.h"
#include <QMutexLocker>
#include <cerrno>
#include <cstring>
#include <sched.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <vector>

#ifdef CAMERALINK_RECV_TEST
static int cameralink_recv_test_work = 0;
static bool s_cameralink_recv_test_started = false;
pthread_t cameralink_recv_test_thread;
#endif
#ifdef UART_RECV_TEST
static int uart_recv_test_work = 1;
pthread_t uart_recv_test_thread;
#endif
#if defined(CAMERALINK_RECV_TEST) || defined(SDI_SEND_TEST)
static uint32_t cam_size;
static uint32_t sdi_size;
static uint32_t bytes_per_pixel;
static uint32_t bytes_per_tap;

static uint32_t width;
static uint32_t height;
static uint32_t taps;
static uint32_t bits;
static uint32_t mode;
static uint32_t num;
#endif

#ifdef SDI_SEND_TEST
static void sdi_publish_capture(const uint8_t* data,uint32_t size);
#endif
uint8_t *ImageBuf;
int ImageState = 0;

// 函数：将十六进制字符转换为相应的十进制数
unsigned int hexCharToUInt(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + c - 'A';
    if (c >= 'a' && c <= 'f') return 10 + c - 'a';
    return 0; // 对于非十六进制字符，简化处理返回0
}

// 函数：将四个字节的十六进制字符串转换为一个32位无符号整数
unsigned int hexStrToUInt(char *hex) {
    unsigned int result = 0;
    for (int i = 0; i < 8; i++) {
        result = result << 4; // 每次将结果左移4位
        result |= hexCharToUInt(hex[i]); // 将当前十六进制字符对应的数值合并到结果中
    }
    return result;
}

// Helper function to clamp values between 0 and 255
uint8_t clamp(int value) {
    if (value < 0) return 0;
    if (value > 255) return 255;
    return value;
}

// Resize an RGB image using nearest neighbor interpolation
void resize_rgb(uint8_t *src, int src_width, int src_height, uint8_t *dst, int dst_width, int dst_height) {
    for (int y = 0; y < dst_height; ++y) {
        for (int x = 0; x < dst_width; ++x) {
            int src_x = x * src_width / dst_width;
            int src_y = y * src_height / dst_height;
            int src_index = (src_y * src_width + src_x) * 3;
            int dst_index = (y * dst_width + x) * 3;
            dst[dst_index] = src[src_index];
            dst[dst_index + 1] = src[src_index + 1];
            dst[dst_index + 2] = src[src_index + 2];
        }
    }
}
// Convert an RGB image to YUYV format (packed Y0 U Y1 V)
static void rgb_to_yuyv(uint8_t *rgb, int width, int height, uint8_t *yuyv) {
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; x += 2) {
            int index = y * width + x;
            int rgb_index1 = index * 3;
            int rgb_index2 = rgb_index1 + 3;

            uint8_t r1 = rgb[rgb_index1];
            uint8_t g1 = rgb[rgb_index1 + 1];
            uint8_t b1 = rgb[rgb_index1 + 2];
            uint8_t r2 = rgb[rgb_index2];
            uint8_t g2 = rgb[rgb_index2 + 1];
            uint8_t b2 = rgb[rgb_index2 + 2];

            uint8_t y1 = clamp((77 * r1 + 150 * g1 + 29 * b1) >> 8);
            uint8_t y2 = clamp((77 * r2 + 150 * g2 + 29 * b2) >> 8);
            uint8_t u = clamp((((-43 * r1 - 85 * g1 + 128 * b1) >> 8) + 128 +
                               ((-43 * r2 - 85 * g2 + 128 * b2) >> 8) + 128) >> 1);
            uint8_t v = clamp((((128 * r1 - 107 * g1 - 21 * b1) >> 8) + 128 +
                               ((128 * r2 - 107 * g2 - 21 * b2) >> 8) + 128) >> 1);

            int yuyv_index = index * 2;
            yuyv[yuyv_index] = y1;
            yuyv[yuyv_index + 1] = u;
            yuyv[yuyv_index + 2] = y2;
            yuyv[yuyv_index + 3] = v;
        }
    }
}
uint64_t read_file(char const *filename, char *buf, uint64_t size)
{
    int file_fd;
    struct stat fileStat;

    file_fd = open(filename, O_RDONLY);
    if(file_fd < 0)
      printf("%s open %s error\n", __func__, filename);

    if (stat(filename, &fileStat) == -1) {
        printf("stat %s error\n", filename);
        return -1;
    }
    if (size > fileStat.st_size) {
        printf("The size to read is greater than the length of the file\n");
        return -1;
    }

    if (lseek(file_fd, 0, SEEK_SET) == -1) {
        printf("lseek error\n");
        return -1;
    }

    if (read(file_fd, buf, size) != size) {
        printf("read %s error\n", filename);
        return -1;
    }

    if (file_fd >= 0)
        close(file_fd);

    return size;
}
void write_file(char const *filename, uint8_t *buf, uint32_t count)
{
    int rc;
    int recv_fd = open(filename, O_RDWR | O_CREAT | O_TRUNC | O_SYNC, 0666);

    if(recv_fd < 0)
      printf("open %s error\n",filename);

    rc = write(recv_fd, buf, count);
    if(rc != count)
      printf("write error, rc = 0x%x\n", rc);
    else
      printf("write success, rc = 0x%x\n", rc);

    if (recv_fd >= 0)
        close(recv_fd);
}

#ifdef UART_RECV_TEST
static void *uart_recv_test(void *p)
{
    int i, j;
    char buf[64] = {0};
    uint32_t uart_num = 1;
    uint32_t frame_len = 10;
    int val = 0;

    /*init*/
    uart_port_init(uart_num, 115200);

    while (uart_recv_test_work)
    {
        /*read kfifo*/
        val = uart_read(uart_num, buf, frame_len);
        if (val != frame_len) {
            printf("%s uart %d read error %d\n", __func__, uart_num, val);
            continue;
        }
        // Output the contents of buf, 16 bytes per line
        for (i = 0; i < 64; i += 16) {
            printf("0x%04X: ", i); // Print the address offset
            qDebug()<<"i"<<i;
        for (j = 0; j < 16; ++j) {
            printf("%02X ", (unsigned char)buf[i + j]);
            qDebug()<<"(unsigned char)buf[i + j]"<<(unsigned char)buf[i + j];
        }
        printf("\n");
    }
    if (uart_write(uart_num, buf, 10) != 10) {
        printf("%s uart write error\n", __func__);
    }

    }
    return NULL;
}
#endif
#ifdef CAMERALINK_RECV_TEST
/**
 * 连续帧保存在「从 kfifo 取出每一帧」的这条线程上，只做内存拷贝。
 * 写盘交给旁边的线程。显示线程只看最新画面，不再参与存盘，两边就不会互相丢掉帧。
 * 环境变量：QTRACKER_SAVE_FRAMES=1000  QTRACKER_SAVE_DIR=/tmp/cl_burst_seq
 */
struct ClBurstSave {
    int target = 0;
    int got = 0;
    uint32_t frame_bytes = 0;
    uint8_t *buf = nullptr;
    int64_t *ts = nullptr;
    uint32_t in0 = 0;
    uint32_t drop0 = 0;
    uint32_t in1 = 0;
    uint32_t drop1 = 0;
    int state = 0; /* 0 未看环境变量，1 正在缓存，-1 关闭 */
    int writer_started = 0;
    pthread_t writer;
    char dir[256];
};

static ClBurstSave s_burst;

static int64_t cl_burst_now_ns(void)
{
    timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

static void *cl_burst_writer(void * /*p*/)
{
    const int n = s_burst.got;
    const uint32_t bytes = s_burst.frame_bytes;
    printf("[BURST-SAVE] 开始写盘 %d 帧 -> %s\n", n, s_burst.dir);
    char path[320];
    snprintf(path, sizeof(path), "%s/meta.csv", s_burst.dir);
    FILE *meta = fopen(path, "w");
    if (meta) {
        fprintf(meta, "index,ts_ns,dt_ms,file\n");
    }
    for (int i = 0; i < n; ++i) {
        snprintf(path, sizeof(path), "%s/frame_%06d.raw", s_burst.dir, i);
        FILE *f = fopen(path, "wb");
        if (f) {
            fwrite(s_burst.buf + static_cast<size_t>(i) * bytes, 1, bytes, f);
            fclose(f);
        }
        if (meta) {
            double dt = 0;
            if (i > 0) {
                dt = (s_burst.ts[i] - s_burst.ts[i - 1]) * 1e-6;
            }
            fprintf(meta, "%d,%lld,%.3f,frame_%06d.raw\n", i,
                    static_cast<long long>(s_burst.ts[i]), dt, i);
        }
    }
    if (meta) {
        fclose(meta);
    }
    snprintf(path, sizeof(path), "%s/README.txt", s_burst.dir);
    FILE *rd = fopen(path, "w");
    if (rd) {
        const uint32_t dIn = s_burst.in1 - s_burst.in0;
        const uint32_t dDrop = s_burst.drop1 - s_burst.drop0;
        fprintf(rd,
                "采集读线程按 kfifo 顺序保存，写盘在旁边的线程\n"
                "frames=%d target=%d bytes=%u\n"
                "kfifo_in_delta=%u kfifo_drop_delta=%u\n",
                n, s_burst.target, bytes, dIn, dDrop);
        fclose(rd);
    }
    printf("[BURST-SAVE] 写盘完成 %d 帧 kfifo_in_delta=%u kfifo_drop_delta=%u\n",
           n, s_burst.in1 - s_burst.in0, s_burst.drop1 - s_burst.drop0);
    free(s_burst.buf);
    free(s_burst.ts);
    s_burst.buf = nullptr;
    s_burst.ts = nullptr;
    return nullptr;
}

static void cl_burst_kick_writer(void)
{
    if (s_burst.writer_started || s_burst.got <= 0) {
        return;
    }
    s_burst.in1 = xdma_cl_fifo_in_total();
    s_burst.drop1 = xdma_cl_fifo_drop_total();
    /* The consumer is FIFO10; disk writes must retain ordinary scheduling. */
    pthread_attr_t writer_attr;
    int attr_rc = pthread_attr_init(&writer_attr);
    if (attr_rc != 0) {
        printf("[BURST-SAVE] pthread_attr_init failed rc=%d(%s), writer not started\n",
               attr_rc, strerror(attr_rc));
        return;
    }
    const char *attr_step = "pthread_attr_setinheritsched";
    attr_rc = pthread_attr_setinheritsched(&writer_attr, PTHREAD_EXPLICIT_SCHED);
    if (attr_rc == 0) {
        attr_step = "pthread_attr_setschedpolicy";
        attr_rc = pthread_attr_setschedpolicy(&writer_attr, SCHED_OTHER);
    }
    if (attr_rc == 0) {
        sched_param writer_param {};
        writer_param.sched_priority = 0;
        attr_step = "pthread_attr_setschedparam";
        attr_rc = pthread_attr_setschedparam(&writer_attr, &writer_param);
    }
    int create_rc = 0;
    if (attr_rc == 0) {
        s_burst.writer_started = 1;
        create_rc = pthread_create(&s_burst.writer, &writer_attr, cl_burst_writer, nullptr);
    }
    const int destroy_rc = pthread_attr_destroy(&writer_attr);
    if (destroy_rc != 0) {
        printf("[BURST-SAVE] pthread_attr_destroy failed rc=%d(%s)\n",
               destroy_rc, strerror(destroy_rc));
    }
    if (attr_rc != 0) {
        printf("[BURST-SAVE] %s failed rc=%d(%s), writer not started\n",
               attr_step, attr_rc, strerror(attr_rc));
        return;
    }
    if (create_rc != 0) {
        printf("[BURST-SAVE] 写盘线程创建失败 rc=%d(%s)\n", create_rc, strerror(create_rc));
        s_burst.writer_started = 0;
        return;
    }
    pthread_detach(s_burst.writer);
}

/** 每帧调用一次。只 memcpy，不写磁盘。调用者：cameralink_recv_test。 */
static void cl_burst_on_frame(const uint8_t *src, uint32_t nbytes)
{
    if (s_burst.state < 0 || src == nullptr || nbytes == 0) {
        return;
    }
    if (s_burst.state == 0) {
        const char *envN = getenv("QTRACKER_SAVE_FRAMES");
        if (envN == nullptr || envN[0] == '\0') {
            s_burst.state = -1;
            return;
        }
        int n = atoi(envN);
        if (n <= 0) {
            s_burst.state = -1;
            return;
        }
        if (n > 2000) {
            n = 2000;
        }
        s_burst.buf = static_cast<uint8_t *>(malloc(static_cast<size_t>(n) * nbytes));
        s_burst.ts = static_cast<int64_t *>(malloc(static_cast<size_t>(n) * sizeof(int64_t)));
        if (s_burst.buf == nullptr || s_burst.ts == nullptr) {
            free(s_burst.buf);
            free(s_burst.ts);
            s_burst.buf = nullptr;
            s_burst.ts = nullptr;
            s_burst.state = -1;
            printf("[BURST-SAVE] 内存不够，不保存 n=%d bytes=%u\n", n, nbytes);
            return;
        }
        const char *envDir = getenv("QTRACKER_SAVE_DIR");
        snprintf(s_burst.dir, sizeof(s_burst.dir), "%s",
                 (envDir && envDir[0]) ? envDir : "/tmp/cl_burst_seq");
        if (mkdir(s_burst.dir, 0755) != 0 && errno != EEXIST) {
            printf("[BURST-SAVE] 建目录失败 %s errno=%d\n", s_burst.dir, errno);
        }
        s_burst.target = n;
        s_burst.frame_bytes = nbytes;
        s_burst.in0 = xdma_cl_fifo_in_total();
        s_burst.drop0 = xdma_cl_fifo_drop_total();
        s_burst.state = 1;
        printf("[BURST-SAVE] 采集读线程开始缓存 %d 帧，每帧 %u 字节，目录 %s\n",
               n, nbytes, s_burst.dir);
    }
    if (s_burst.state != 1 || s_burst.got >= s_burst.target) {
        return;
    }
    if (nbytes != s_burst.frame_bytes) {
        return;
    }
    const int i = s_burst.got;
    memcpy(s_burst.buf + static_cast<size_t>(i) * nbytes, src, nbytes);
    s_burst.ts[i] = cl_burst_now_ns();
    s_burst.got = i + 1;
    if (s_burst.got == 1 || s_burst.got % 200 == 0 || s_burst.got == s_burst.target) {
        printf("[BURST-SAVE] 已缓存 %d / %d\n", s_burst.got, s_burst.target);
    }
    if (s_burst.got >= s_burst.target) {
        cl_burst_kick_writer();
    }
}

/** Keep FIFO draining on its own big core, below the DMA and copy priorities. */
static void cl_configure_consumer_thread()
{
    const int target_cpu = 4;
    const int target_priority = 99;
    const pthread_t self = pthread_self();
    const int name_rc = pthread_setname_np(self, "cl_consumer");

    cpu_set_t requested_cpus;
    CPU_ZERO(&requested_cpus);
    CPU_SET(target_cpu, &requested_cpus);
    const int affinity_set_rc = pthread_setaffinity_np(self, sizeof(requested_cpus), &requested_cpus);
    int sched_set_rc = -1;
    if (affinity_set_rc == 0) {
        sched_param requested_param {};
        requested_param.sched_priority = target_priority;
        sched_set_rc = pthread_setschedparam(self, SCHED_FIFO, &requested_param);
    }

    int actual_policy = -1;
    sched_param actual_param {};
    const int sched_get_rc = pthread_getschedparam(self, &actual_policy, &actual_param);
    cpu_set_t actual_cpus;
    CPU_ZERO(&actual_cpus);
    const int affinity_get_rc = pthread_getaffinity_np(self, sizeof(actual_cpus), &actual_cpus);
    char cpu_list[CPU_SETSIZE * 6 + 1] = {};
    size_t used = 0;
    if (affinity_get_rc == 0) {
        for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
            if (CPU_ISSET(cpu, &actual_cpus)) {
                const int n = snprintf(cpu_list + used, sizeof(cpu_list) - used,
                                       "%s%d", used == 0 ? "" : ",", cpu);
                if (n < 0 || static_cast<size_t>(n) >= sizeof(cpu_list) - used) {
                    break;
                }
                used += static_cast<size_t>(n);
            }
        }
    } else {
        snprintf(cpu_list, sizeof(cpu_list), "unavailable");
    }
    const bool configured = affinity_set_rc == 0 && sched_set_rc == 0
        && sched_get_rc == 0 && affinity_get_rc == 0
        && actual_policy == SCHED_FIFO && actual_param.sched_priority == target_priority
        && CPU_EQUAL(&requested_cpus, &actual_cpus);
    printf("[CL] cl_consumer requested_cpu=%d requested_policy=FIFO requested_priority=%d "
           "name_rc=%d(%s) affinity_set_rc=%d(%s) sched_set_rc=%d(%s) "
           "actual_policy=%d actual_priority=%d actual_cpus=%s "
           "sched_get_rc=%d(%s) affinity_get_rc=%d(%s) status=%s\n",
           target_cpu, target_priority, name_rc, name_rc == 0 ? "ok" : strerror(name_rc),
           affinity_set_rc, affinity_set_rc == 0 ? "ok" : strerror(affinity_set_rc),
           sched_set_rc, affinity_set_rc != 0 ? "skipped_after_affinity_failure"
                                            : (sched_set_rc == 0 ? "ok" : strerror(sched_set_rc)),
           sched_get_rc == 0 ? actual_policy : -1,
           sched_get_rc == 0 ? actual_param.sched_priority : -1, cpu_list,
           sched_get_rc, sched_get_rc == 0 ? "ok" : strerror(sched_get_rc),
           affinity_get_rc, affinity_get_rc == 0 ? "ok" : strerror(affinity_get_rc),
           configured ? "ok" : "warning_continuing_with_current_policy");
}

static void *cameralink_recv_test(void *p)
{
    uint32_t count = cam_size;
    uint32_t rx_len = 0;
    /* 三缓冲：写完再发布；消费者慢一拍时也不易撕帧 */
    uint8_t *slot[3] = {nullptr, nullptr, nullptr};
    int wr = 0;

    for (int i = 0; i < 3; ++i) {
        slot[i] = (uint8_t *)malloc(cam_size);
        if (!slot[i]) {
            printf("%s malloc error\n", __func__);
            for (int j = 0; j < 3; ++j) {
                free(slot[j]);
            }
            return NULL;
        }
        /* 读出的帧会反复写这三块。锁进内存，避免缺页拖住读队列。 */
        memset(slot[i], 0, cam_size);
        if (mlock(slot[i], cam_size) != 0) {
            printf("[CL] mlock 读缓冲失败 i=%d errno=%d\n", i, errno);
        }
    }
    cl_configure_consumer_thread();
    while (cameralink_recv_test_work)
    {
        rx_len = cameralink_read(slot[wr], count);
        if (!cameralink_recv_test_work) {
            break;
        }
        if (rx_len != static_cast<int>(count)) {
            continue;
        }
        if (qtracker_capture_only_active()) {
            qtracker_capture_only_frame(slot[wr], count);
            wr = (wr + 1) % 3;
            continue;
        }
        /* 帧率计时放在读线程。拷贝线程只负责把 DMA 缓冲还回去。 */
        CaptureFpsMeter::instance().onFrame();
        /* 先拷进保存缓冲，再交给显示。显示慢只丢画面，不丢这批原始帧。 */
        cl_burst_on_frame(slot[wr], count);
#ifdef SDI_SEND_TEST
        sdi_publish_capture(slot[wr],count);
#endif
        ImageBuf = slot[wr];
        if (ImageState == 0 || ImageState == 2) {
            ImageState = 1;
        } else {
            ImageState = 2;
        }
        wr = (wr + 1) % 3;
    }
    cl_burst_kick_writer();
    ImageBuf = nullptr;
    ImageState = 0;
    for (int i = 0; i < 3; ++i) {
        if (slot[i] != nullptr) {
            munlock(slot[i], cam_size);
        }
        free(slot[i]);
    }
    return NULL;
}
#endif
#ifdef SDI_SEND_TEST
static std::atomic<int> sdi_send_test_work{0};
static std::atomic<int> sdi_convert_work{0};
static bool s_sdi_threads_started = false;
static LatestFrameMailbox s_sdi_raw;
static void sdi_publish_capture(const uint8_t* data,uint32_t size){if(sdi_convert_work.load(std::memory_order_acquire))s_sdi_raw.publish(data,size);}
pthread_t sdi_send_test_thread;
pthread_t sdi_convert_thread;

/** 软件侧 YUYV 双缓冲：convert 写入，send 读出。 */
static uint8_t *sdi_yuyv_slot[2] = {nullptr, nullptr};
static int sdi_q_count = 0;   // 0..2
static int sdi_q_rd = 0;
static int sdi_q_wr = 0;
static pthread_mutex_t sdi_q_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t sdi_q_not_empty = PTHREAD_COND_INITIALIZER;
static pthread_cond_t sdi_q_not_full = PTHREAD_COND_INITIALIZER;

static void sdi_queue_reset(void)
{
    pthread_mutex_lock(&sdi_q_mu);
    sdi_q_count = 0;
    sdi_q_rd = 0;
    sdi_q_wr = 0;
    pthread_mutex_unlock(&sdi_q_mu);
}

/** 采集缓冲 → 1920×1080 RGB888，字节序与本地显示一致。先整帧拷贝，避免与生产者撕帧。 */
static bool sdi_frame_to_yuyv(uint8_t *src, uint8_t *dst_rgb)
{
    const int src_w = static_cast<int>(width);
    const int src_h = static_cast<int>(height);
    const int dst_w = SDI_IMAGE_WIDTH;
    const int dst_h = SDI_IMAGE_HEIGHT;
    if (src == nullptr || dst_rgb == nullptr || src_w <= 0 || src_h <= 0) {
        return false;
    }

    const size_t nbytes = static_cast<size_t>(cam_size);
    const size_t bpp = (bits > 8) ? 2u : ((taps == 3) ? 3u : 1u);
    const size_t need = static_cast<size_t>(src_w) * static_cast<size_t>(src_h) * bpp;
    /* 宽高已经换成新分辨率、缓冲还是旧的一帧时，禁止按新尺寸去读，避免进程退出。 */
    if (nbytes == 0 || need == 0 || nbytes < need) {
        return false;
    }
    // src belongs to this conversion thread until the complete frame is packed.

    cv::Mat rgb;
    if (bits > 8) {
        /* 16 位不能按 8 位字节去画，否则高低字节被拆成两列，画面发暗、像被切开 */
        cv::Mat gray16(src_h, src_w, CV_16UC1, src);
        double minv = 0;
        double maxv = 0;
        cv::minMaxLoc(gray16, &minv, &maxv);
        if (maxv <= minv) {
            maxv = minv + 1;
        }
        cv::Mat gray8;
        gray16.convertTo(gray8, CV_8U, 255.0 / (maxv - minv), -minv * 255.0 / (maxv - minv));
        cv::cvtColor(gray8, rgb, cv::COLOR_GRAY2RGB);
    } else if (taps == 3) {
        rgb = cv::Mat(src_h, src_w, CV_8UC3, src);
    } else {
        cv::Mat gray(src_h, src_w, CV_8UC1, src);
        cv::cvtColor(gray, rgb, cv::COLOR_GRAY2RGB);
    }

    cv::Mat resized;
    if (src_w != dst_w || src_h != dst_h) {
        cv::resize(rgb, resized, cv::Size(dst_w, dst_h), 0, 0, cv::INTER_LINEAR);
    } else {
        resized = rgb;
    }
    if (!resized.isContinuous() || resized.type() != CV_8UC3) {
        return false;
    }
    /* 左上角红块：本地和监视器都能看见。它停在左上角，说明行宽对齐了。 */
    if (!fpgaLegacyMode()) cv::rectangle(resized, cv::Rect(8, 8, 36, 36), cv::Scalar(255, 0, 0), cv::FILLED);
    rgb_to_yuyv(resized.data, dst_w, dst_h, dst_rgb);
    GlobalParameter *gp = GlobalParameter::getInstance();
    if (gp != nullptr && gp->showSdiOnLocal) {
        QMutexLocker lock(&gp->sdiPreviewMutex);
        resized.copyTo(gp->imageSdiPreview);
    }
    return true;
}

static void *sdi_convert_thread_fn(void * /*p*/)
{
    printf("[SDI] convert thread: cam=%ux%u -> sdi=%dx%d yuyv_bytes=%u\n", width, height, SDI_IMAGE_WIDTH,
           SDI_IMAGE_HEIGHT, SDI_IMAGE_BYTES);

    uint64_t sequence=0;
    std::vector<uint8_t> raw;
    bool first_ok = false;
    while (sdi_convert_work) {
        if(!s_sdi_raw.take(sequence,raw)){usleep(500);continue;}
        if(raw.size()!=size_t(cam_size))continue;
        uint8_t* src=raw.data();

        pthread_mutex_lock(&sdi_q_mu);
        while (sdi_convert_work && sdi_q_count >= 2) {
            // 发送跟不上时丢弃最旧帧，避免阻塞采集显示
            sdi_q_rd = (sdi_q_rd + 1) % 2;
            sdi_q_count--;
        }
        const int slot = sdi_q_wr;
        pthread_mutex_unlock(&sdi_q_mu);

        if (!sdi_frame_to_yuyv(src, sdi_yuyv_slot[slot])) {
            continue;
        }

        pthread_mutex_lock(&sdi_q_mu);
        sdi_q_wr = (sdi_q_wr + 1) % 2;
        sdi_q_count++;
        pthread_cond_signal(&sdi_q_not_empty);
        pthread_mutex_unlock(&sdi_q_mu);

        if (!first_ok) {
            first_ok = true;
            printf("[SDI] first frame converted ok\n");
        }
    }
    return nullptr;
}

static void *sdi_send_test(void * /*p*/)
{
    printf("[SDI] send thread started\n");
    std::vector<uint8_t> ownedFrame(sdi_size);
    while (sdi_send_test_work) {
        pthread_mutex_lock(&sdi_q_mu);
        while (sdi_send_test_work && sdi_q_count <= 0) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 20 * 1000 * 1000;
            if (ts.tv_nsec >= 1000000000L) {
                ts.tv_sec += 1;
                ts.tv_nsec -= 1000000000L;
            }
            pthread_cond_timedwait(&sdi_q_not_empty, &sdi_q_mu, &ts);
        }
        if (!sdi_send_test_work) {
            pthread_mutex_unlock(&sdi_q_mu);
            break;
        }
        const int slot = sdi_q_rd;
        uint8_t *frame = sdi_yuyv_slot[slot];
        // Keep an owned frame throughout DMA/credit waits.
        if(frame!=nullptr)std::memcpy(ownedFrame.data(),frame,sdi_size);
        sdi_q_rd = (sdi_q_rd + 1) % 2;
        sdi_q_count--;
        pthread_mutex_unlock(&sdi_q_mu);

        if (frame != nullptr) {
            sdi_write(ownedFrame.data(), sdi_size);
        }
    }
    return nullptr;
}

static int sdi_threads_start(void)
{
    if (s_sdi_threads_started) {
        return 0;
    }
    sdi_size = SDI_IMAGE_BYTES;
    for (int i = 0; i < 2; ++i) {
        if (sdi_yuyv_slot[i] == nullptr) {
            sdi_yuyv_slot[i] = static_cast<uint8_t *>(malloc(sdi_size));
            if (sdi_yuyv_slot[i] == nullptr) {
                printf("[SDI] malloc yuyv slot %d failed\n", i);
                return -1;
            }
        }
    }
    sdi_queue_reset();
    s_sdi_raw.reset();
    if (GlobalParameter::getInstance() != nullptr) {
        GlobalParameter::getInstance()->showSdiOnLocal = true;
    }
    sdi_convert_work = 1;
    sdi_send_test_work = 1;
    if (pthread_create(&sdi_convert_thread, nullptr, sdi_convert_thread_fn, nullptr) != 0) {
        sdi_convert_work = 0;
        sdi_send_test_work = 0;
        printf("[SDI] create convert thread failed\n");
        return -1;
    }
    if (pthread_create(&sdi_send_test_thread, nullptr, sdi_send_test, nullptr) != 0) {
        sdi_convert_work = 0;
        sdi_send_test_work = 0;
        pthread_join(sdi_convert_thread, nullptr);
        printf("[SDI] create send thread failed\n");
        return -1;
    }
    s_sdi_threads_started = true;
    return 0;
}

static void sdi_threads_stop(void)
{
    if (!s_sdi_threads_started) {
        return;
    }
    sdi_convert_work = 0;
    sdi_send_test_work = 0;
    /* 不再二次 pause（会反复 sem_post）；只唤醒 SDI 写线程 */
    xdma_wakeup_sdi_writers();
    pthread_mutex_lock(&sdi_q_mu);
    pthread_cond_broadcast(&sdi_q_not_empty);
    pthread_cond_broadcast(&sdi_q_not_full);
    pthread_mutex_unlock(&sdi_q_mu);
    pthread_join(sdi_convert_thread, nullptr);
    pthread_join(sdi_send_test_thread, nullptr);
    s_sdi_raw.reset();
    s_sdi_threads_started = false;
    sdi_queue_reset();
    if (GlobalParameter::getInstance() != nullptr) {
        GlobalParameter::getInstance()->showSdiOnLocal = false;
    }
}
#endif
#ifdef UART_SEND_TEST
/*
 * send all frames from file
 */
static int uart_send_test(uint32_t uart_n) {
    char buf[64] = {0};
    uint32_t uart_num = uart_n;
    uint32_t count = 64;
    int file_fd;
    char *file_name = "uart_send.bin";
    int file_offset = 0;
    struct stat fileStat;
    uint64_t file_size;

    /* init */
    uart_port_init(uart_num, 115200);
    file_fd = open(file_name, O_RDONLY);
    if (file_fd < 0) {
        printf("open %s error\n", file_name);
        return -1;
    }

    if (stat(file_name, &fileStat) == -1) {
        printf("stat %s error\n", file_name);
        return -1;
    }

    file_size = fileStat.st_size;

    // Main loop to send entire file content
    while (file_offset < file_size) {
        uint32_t remaining = file_size - file_offset;
        uint32_t to_read = remaining < count ? remaining : count;

        if (lseek(file_fd, file_offset, SEEK_SET) == -1) {
            printf("%s lseek error\n", __func__);
            break;
        }

        if (read(file_fd, buf, to_read) != to_read) {
            printf("%s read %s error\n", __func__, file_name);
            break;
        }

        file_offset += to_read;
    }

    if (file_offset >= file_size) {
        printf("%s has been sent successfully\n", file_name);
    }
    // Cleanup
    if (file_fd >= 0)
        close(file_fd);

    return 0;
}
#endif
static void sync_module_test(void)
{
    // rising edge
    int polarity_in = 0;
    // rising edge
    int polarity_out = 0;
    // 12.5MHz(10*8ns)
    //int sync_freq_out = 12500000;
    // 10KHz(10*8ns)
    int sync_freq_out = 10000;
    // 40ns
    //double sync_duty_out = 4e-8;
    // 40ns
    double sync_duty_out = 5e-5;

    sync_input_polarity_sel(polarity_in);
    sync_out_polarity_sel(polarity_out);
    sync_freq_out_set(sync_freq_out);
    sync_duty_out_set(sync_duty_out);
    sync_module_enable();
}

static void central_crosshair_test(void)
{
    int flag = 1;
    //int row = 540, col = 960, len = 500;
    int row = 960, col = 540, len = 500;

    central_crosshair_pos_set(row, col);
    central_crosshair_len_set(len);
    central_crosshair_set(flag);
}

static void target_crosshair_test(void)
{
    int i, flag = 1;
    int row = 100, col = 100, len = 100;

    for (i = 0; i < 10; i++ )
    {
        //target_crosshair_pos_set(i, (row + 50*i), (col + 100*i));
        target_crosshair_pos_set(i, (col + 20*i), (row + 100*i));
        target_crosshair_len_set(i, len);
        target_crosshair_set(i, flag);
    }
}
#define WIDTH 64
#define HEIGHT 64

void read_pixel_file(const char *filename, uint8_t pixels[HEIGHT][WIDTH / 8])
{
    FILE *file = fopen(filename, "r");
    if (!file) {
        perror("Error opening file");
        exit(EXIT_FAILURE);
    }

    for (int i = 0; i < HEIGHT; i++) {
        for (int j = 0; j < WIDTH / 8; j++) {
            fscanf(file, "%2hhx", &pixels[i][j]);
        }
    }

    fclose(file);
}

static void char_data_test(void)
{
    int i;
    int col = 100, row = 100;
    int space = 20;
    uint8_t pixels[HEIGHT][WIDTH/8] = {0};
    char file_name[32];

    character_data_size_set(WIDTH, HEIGHT);
    character_data_space_set(space, 1);
    character_data_space_set(space, 0);
    character_data_position_set(col, row, 1);
    character_data_position_set(col, row, 0);

    for (i = 0; i < 4; i++ )
    {
        sprintf(file_name, "zimo%d.txt", i);
        FILE *file = fopen(file_name, "r");
        if (!file) {
            perror("Failed to open file");
            return;
        }
        read_pixel_file(file_name, pixels);
        character_data_set(i, 1, HEIGHT*WIDTH/8, (uint8_t *)pixels);
        //character_data_set(i, 0, count, buf);
    }
    character_data_set_complete();
}
static void func_sig_int(int sig)
{
    printf("Received Ctrl+c\n");
#ifdef SDI_SEND_TEST
    sdi_send_test_work = 0;
#endif
#ifdef UART_RECV_TEST
    uart_recv_test_work = 0;
#endif
    xdma_app_stop();
    exit(0);
}

static void print_usage(void)
{
    printf("========xdma test app========\n");
    printf("Build time: %s %s\n", __DATE__,__TIME__);
    printf("help infomation:\n");
    printf("'q': quit\n");
    printf("'u': uart 0 send test\n");
    printf("=======================\n");

}


uint8_t *outputMat()
{
    return ImageBuf;
}

int outputImageState()
{
    return ImageState;
}

int capture_proc()
{
    if (xdma_app_init() != 0) {
        printf("%s: xdma_app_init error\n", __func__);
        return -1;
    }

    if (xdma_capture_prepare_start(width, height, taps, bits, mode, num) != 0) {
        printf("%s: xdma_capture_prepare_start error\n", __func__);
        return -1;
    }

    // Calculate the size of the image
    bytes_per_pixel = (bits == 8 ? 1 : 2);
    bytes_per_tap = (taps == 3 ? 3 : 1);
    cam_size = width * height * bytes_per_pixel * bytes_per_tap;
    // SDI 固定 YUYV，与 CameraLink taps / 采集分辨率解耦
    sdi_size = SDI_IMAGE_BYTES;
    qDebug() << "________________________________________";
#ifdef CAMERALINK_RECV_TEST
    /* 暂停后再开：读帧线程还在，不要再起一个 */
    if (!s_cameralink_recv_test_started) {
        cameralink_recv_test_work = 1;
        if (pthread_create(&cameralink_recv_test_thread, NULL, cameralink_recv_test, NULL) != 0) {
            printf("%s: pthread_create cameralink_recv_test error\n", __func__);
            xdma_capture_stop();
            return -2;
        }
        s_cameralink_recv_test_started = true;
    }
#endif
#ifdef SDI_SEND_TEST
    /* xdma_sdi_output_enabled：QTRACKER_SDI=0 时不建转换/H2C 线程，避免写 DDR 堵住采集。 */
    if (!xdma_sdi_output_enabled()) {
        printf("[SDI] 已关闭，只采集 CameraLink（QTRACKER_SDI=0）\n");
        sdi_threads_stop();
    } else if (sdi_threads_start() != 0) {
        printf("%s: sdi_threads_start error\n", __func__);
        closecameralink_recv();
        xdma_capture_stop();
        return -3;
    }
#endif
    return 0;
}

void reset_cameralink_frame_state(void)
{
    ImageBuf = nullptr;
    ImageState = 0;
}

void closecameralink_recv()
{
#ifdef SDI_SEND_TEST
    sdi_threads_stop();
#endif
#ifdef CAMERALINK_RECV_TEST
    if (!s_cameralink_recv_test_started) {
        return;
    }
    cameralink_recv_test_work = 0;
    xdma_wakeup_cameralink_readers();
    for (int i = 0; i < 500; ++i) {
#if defined(__GLIBC__) && defined(_GNU_SOURCE)
        if (pthread_tryjoin_np(cameralink_recv_test_thread, nullptr) == 0) {
            s_cameralink_recv_test_started = false;
            cameralink_recv_test_work = 0;
            return;
        }
#else
        if (i == 499) {
            pthread_join(cameralink_recv_test_thread, nullptr);
            s_cameralink_recv_test_started = false;
            cameralink_recv_test_work = 0;
            return;
        }
#endif
        usleep(2000);
    }
    printf("%s: cameralink_recv_test join timeout, blocking join\n", __func__);
    pthread_join(cameralink_recv_test_thread, nullptr);
    s_cameralink_recv_test_started = false;
    cameralink_recv_test_work = 0;
#endif
}

void GetCameraParam(uint32_t Width, uint32_t Height, uint32_t Taps, uint32_t Bits, uint32_t Mode, uint32_t Num)
{
    width = Width;
    height = Height;
    taps = Taps;
    bits = Bits;
    mode = Mode;
    num = Num;
}
