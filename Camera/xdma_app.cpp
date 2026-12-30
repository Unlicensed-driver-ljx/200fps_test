#include "SdiHardwareLock.h"

#include "xdma_app.h"
#include "SdiDownlinkProtocol.h"
#include "Tool/CaptureFpsMeter.h"

#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>

static uint32_t cam_image_size, sdi_image_size;
static uint32_t bytes_per_pixel;
static uint32_t taps_per_pixel;
static uint32_t kfifo_size;
static uint32_t cam_ping_start_addr, cam_ping_end_addr;
static uint32_t cam_pong_start_addr, cam_pong_end_addr;
static uint32_t sdi_ping_start_addr, sdi_ping_end_addr;
static uint32_t sdi_pong_start_addr, sdi_pong_end_addr;
/* 下行完成标志寄存器在本板读不到有效 ping/pong，用软件队列对齐 IRQ 与已发送槽 */
static int s_sdi_pending_q[2];
static int s_sdi_pending_n = 0;
static char *cam_rx_buf = NULL;
/** 两块按页对齐的 DMA 缓冲。读完一块立刻去读另一块，拷进 kfifo 在旁边做。 */
/* 8 块主机缓冲。板卡乒乓只有 2 块，采集线程不能在清完成位之前干等拷贝。 */
enum { CL_DMA_SLOTS = 8 };
static char *s_cl_slot[CL_DMA_SLOTS] = {};
static uint32_t s_cl_slot_bytes = 0;
static int s_cl_free_stack[CL_DMA_SLOTS];
static int s_cl_free_n = 0;
static int s_cl_ready_q[CL_DMA_SLOTS];
static int s_cl_ready_r = 0;
static int s_cl_ready_n = 0;
static pthread_mutex_t s_cl_slot_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_cl_slot_cv = PTHREAD_COND_INITIALIZER;
static pthread_t s_cl_copy_thread;
static volatile sig_atomic_t s_cl_copy_work = 0;
static bool s_cl_copy_started = false;
/** xdma_app_init 已成功完成（可重复调用）。 */
static bool s_xdma_app_initialized = false;
/** uart_recv 后台线程已启动（与采图线程独立，串口 tab 可单独拉起）。 */
static bool s_uart_recv_thread_started = false;
/* 收数线程和「清除接收」都会读数据寄存器、改软件缓存，两边要错开。 */
static pthread_mutex_t s_uart_hw_mu = PTHREAD_MUTEX_INITIALIZER;
/** event_up + event_down + cameralink_recv 采图/SDI 中断线程已启动。 */
static bool s_image_worker_threads_started = false;
/** image_init 已分配 kfifo / cam_rx_buf。 */
static bool s_image_inited = false;
/** event_up 线程持有的 events 设备 fd，停止时 close 以解除 read 阻塞。 */
static int s_event_up_fd = -1;
/** event_down（SDI 发送完成中断）fd，停止时 close 以解除 read 阻塞。 */
static int s_event_down_fd = -1;

/** 置 1 后 cameralink_read / 采图线程应尽快退出，避免 stop 时 pthread_join 永久阻塞。 */
static volatile sig_atomic_t s_capture_shutdown = 0;
/** 置 1 为暂停采图（保留 event 工作线程，快速重启）。 */
static volatile sig_atomic_t s_capture_paused = 0;
/**
 * 置 1 表示 CameraLink 口已武装：工作线程就绪、IRQ 已清、才允许 DMA 入 FIFO / 计帧。
 * 禁止在 event 线程启动前开端口，否则中断在驱动里堆积，二次/三次开采帧率虚高。
 */
static volatile sig_atomic_t s_capture_armed = 0;
/** 每次停采/武装递增；过期 DMA 结果丢弃，防止僵尸线程或迟到 IRQ 污染帧率。 */
static volatile uint32_t s_capture_epoch = 0;
/** 热恢复后丢掉前 N 帧（半帧/错 ping-pong），避免偶发分屏色花。 */
static volatile sig_atomic_t s_frames_to_drop = 0;
/** pause 时只唤醒一次 SDI，避免反复 sem_post 把握手计数撑爆。 */
static volatile sig_atomic_t s_sdi_wake_posted = 0;
/** join 失败留下的脏状态：禁止再起同名工作线程，避免双开计帧。 */
static bool s_workers_unclean = false;

static uint32_t s_last_width = 0;
static uint32_t s_last_height = 0;
static uint32_t s_last_taps = 0;
static uint32_t s_last_bits = 0;
static uint32_t s_last_mode = 0;
static uint32_t s_last_kfifo_num = 0;

/** CameraLink 丢帧诊断：区分 IRQ 缺口 vs kfifo 溢出 */
static std::atomic<uint32_t> s_cl_irq_post{0};      // event_up 成功 sem_post
static std::atomic<uint32_t> s_cl_dma_ok{0};        // DMA 读满一帧
static std::atomic<uint32_t> s_cl_dma_fail{0};      // DMA 长度不对
static std::atomic<uint32_t> s_cl_fifo_in{0};       // 成功入 kfifo（= 计帧）
static std::atomic<uint32_t> s_cl_fifo_drop{0};     // kfifo 满，静默丢弃
static std::atomic<uint32_t> s_cl_warmup_drop{0};   // 武装后故意丢的前几帧
static std::atomic<uint32_t> s_cl_epoch_discard{0}; // 停采/换 epoch 废掉的 DMA
/** 只由 event_up 线程读写：上一帧 C2H 返回时刻，用来算两帧 DMA 之间的空档。 */
static int64_t s_cl_prev_dma_done_ns = 0;
static std::atomic<uint64_t> s_cl_dma_us_sum{0};
static std::atomic<uint32_t> s_cl_dma_us_n{0};
static std::atomic<uint32_t> s_cl_dma_us_max{0};
static std::atomic<uint32_t> s_cl_dma_us_peak{0};
static std::atomic<uint64_t> s_cl_gap_us_sum{0};
static std::atomic<uint32_t> s_cl_gap_us_n{0};
static std::atomic<uint32_t> s_cl_gap_us_max{0};
static std::atomic<uint32_t> s_cl_gap_long_n{0};
/** 测试图帧计数在第 510 行第 386 列。只由拷贝线程更新前值。 */
static uint16_t s_ctr_prev = 0;
static int s_ctr_have = 0;
static std::atomic<uint32_t> s_ctr_step1{0};
static std::atomic<uint32_t> s_ctr_skip{0};
static std::atomic<uint32_t> s_ctr_same{0};
static std::atomic<uint32_t> s_ctr_back{0};
static std::atomic<uint32_t> s_ctr_last{0};

static void cl_stats_reset(void)
{
    s_cl_irq_post.store(0, std::memory_order_relaxed);
    s_cl_dma_ok.store(0, std::memory_order_relaxed);
    s_cl_dma_fail.store(0, std::memory_order_relaxed);
    s_cl_dma_us_peak.store(0, std::memory_order_relaxed);
    s_cl_fifo_in.store(0, std::memory_order_relaxed);
    s_cl_fifo_drop.store(0, std::memory_order_relaxed);
    s_cl_warmup_drop.store(0, std::memory_order_relaxed);
    s_cl_epoch_discard.store(0, std::memory_order_relaxed);
}

static int64_t cl_now_ns(void)
{
    timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL +
           static_cast<int64_t>(ts.tv_nsec);
}

/** 每 ~2s 打一行。只能由界面线程调用：打印会堵住调用者几百毫秒。 */
static void cl_head_maybe_print(void);
static void cl_hdr1000_maybe_print(void);

static void cl_stats_maybe_log(void)
{
    static int64_t s_last_ns = 0;
    static uint32_t s_last_irq = 0;
    static uint32_t s_last_dma_ok = 0;
    static uint32_t s_last_dma_fail = 0;
    static uint32_t s_last_in = 0;
    static uint32_t s_last_drop = 0;
    static uint32_t s_last_warm = 0;
    static uint32_t s_last_epoch = 0;

    const int64_t now = cl_now_ns();
    if (s_last_ns == 0) {
        s_last_ns = now;
        return;
    }
    if (now - s_last_ns < 2000000000LL) {
        return;
    }
    const double dt = static_cast<double>(now - s_last_ns) * 1e-9;
    const uint32_t irq = s_cl_irq_post.load(std::memory_order_relaxed);
    const uint32_t dma_ok = s_cl_dma_ok.load(std::memory_order_relaxed);
    const uint32_t dma_fail = s_cl_dma_fail.load(std::memory_order_relaxed);
    const uint32_t in = s_cl_fifo_in.load(std::memory_order_relaxed);
    const uint32_t drop = s_cl_fifo_drop.load(std::memory_order_relaxed);
    const uint32_t warm = s_cl_warmup_drop.load(std::memory_order_relaxed);
    const uint32_t epoch = s_cl_epoch_discard.load(std::memory_order_relaxed);

    const uint32_t d_irq = irq - s_last_irq;
    const uint32_t d_dma = dma_ok - s_last_dma_ok;
    const uint32_t d_fail = dma_fail - s_last_dma_fail;
    const uint32_t d_in = in - s_last_in;
    const uint32_t d_drop = drop - s_last_drop;
    const uint32_t d_warm = warm - s_last_warm;
    const uint32_t d_epoch = epoch - s_last_epoch;
    // IRQ 与入队差：≈ drop + warmup + dma失败/未处理；>drop 说明还有 IRQ→入队缺口
    const int gap = static_cast<int>(d_irq) - static_cast<int>(d_in) - static_cast<int>(d_drop)
                    - static_cast<int>(d_warm) - static_cast<int>(d_fail) - static_cast<int>(d_epoch);

    const uint64_t dma_us_sum = s_cl_dma_us_sum.exchange(0, std::memory_order_relaxed);
    const uint32_t dma_us_n = s_cl_dma_us_n.exchange(0, std::memory_order_relaxed);
    const uint32_t dma_us_max = s_cl_dma_us_max.exchange(0, std::memory_order_relaxed);
    const uint64_t gap_us_sum = s_cl_gap_us_sum.exchange(0, std::memory_order_relaxed);
    const uint32_t gap_us_n = s_cl_gap_us_n.exchange(0, std::memory_order_relaxed);
    const uint32_t gap_us_max = s_cl_gap_us_max.exchange(0, std::memory_order_relaxed);
    const uint32_t gap_long = s_cl_gap_long_n.exchange(0, std::memory_order_relaxed);
    const uint32_t ctr_step1 = s_ctr_step1.exchange(0, std::memory_order_relaxed);
    const uint32_t ctr_skip = s_ctr_skip.exchange(0, std::memory_order_relaxed);
    const uint32_t ctr_same = s_ctr_same.exchange(0, std::memory_order_relaxed);
    const uint32_t ctr_back = s_ctr_back.exchange(0, std::memory_order_relaxed);
    const unsigned ctr_last = s_ctr_last.load(std::memory_order_relaxed);
    cl_head_maybe_print();
    cl_hdr1000_maybe_print();
    const unsigned dma_us_avg = dma_us_n ? static_cast<unsigned>(dma_us_sum / dma_us_n) : 0;
    const unsigned gap_us_avg = gap_us_n ? static_cast<unsigned>(gap_us_sum / gap_us_n) : 0;

    printf("[CL-DROP] %.1fs irq=%.1f/s dma=%.1f/s in=%.1f/s drop=%u(%.1f/s) "
           "dma_fail=%u warm=%u epoch=%u gap_irq=%d dma_us avg=%u max=%u n=%u "
           "gap_us avg=%u max=%u n=%u long=%u ctr +1=%u skip=%u same=%u back=%u last=%u "
           "(skip>0=画面计数有空号)\n",
           dt,
           d_irq / dt,
           d_dma / dt,
           d_in / dt,
           d_drop,
           d_drop / dt,
           d_fail,
           d_warm,
           d_epoch,
           gap,
           dma_us_avg,
           dma_us_max,
           dma_us_n,
           gap_us_avg,
           gap_us_max,
           gap_us_n,
           gap_long,
           ctr_step1,
           ctr_skip,
           ctr_same,
           ctr_back,
           ctr_last);
    fflush(stdout);

    s_last_ns = now;
    s_last_irq = irq;
    s_last_dma_ok = dma_ok;
    s_last_dma_fail = dma_fail;
    s_last_in = in;
    s_last_drop = drop;
    s_last_warm = warm;
    s_last_epoch = epoch;
}

/** 界面线程顺路调用。采集线程和拷贝线程都不打这行，避免打印占住 DMA 缓冲。 */
extern void xdma_cl_stats_tick(void)
{
    cl_stats_maybe_log();
}

static void drain_semaphore(sem_t* sem);
static void drain_cameralink_kfifo(void);
static void image_port_enable(void);
void image_port_disable(void);
static void clear_pending_image_irqs(void);
static void write_reg(uint32_t offset, uint32_t val);
static uint32_t read_reg(uint32_t offset);
static void fpga_init(void);
static void cam_image_mem_init(uint32_t ping_s, uint32_t ping_e, uint32_t pong_s, uint32_t pong_e);
static void sdi_image_mem_init(uint32_t ping_s, uint32_t ping_e, uint32_t pong_s, uint32_t pong_e);
static void cameralink_size_set(uint32_t size);
static void sdi_size_set(uint32_t size);
static void cameralink_mode_set(uint32_t mode);
static void cameralink_param_set(uint32_t taps, uint32_t bits);
static void cameralink_format_set(uint32_t width, uint32_t height);

/** 复位后把分辨率/地址再写回去，否则乒乓从半帧接着写，画面分屏且颜色错位。 */
static void reapply_capture_geometry(void)
{
    cam_image_mem_init(cam_ping_start_addr, cam_ping_end_addr, cam_pong_start_addr, cam_pong_end_addr);
    sdi_image_mem_init(sdi_ping_start_addr, sdi_ping_end_addr, sdi_pong_start_addr, sdi_pong_end_addr);
    cameralink_size_set(cam_image_size);
    sdi_size_set(sdi_image_size);
    if (!fpgaLegacyMode()) {
        write_reg(SDI_IMAGE_FORMAT_REG, (uint32_t(SDI_IMAGE_HEIGHT)<<16)|uint32_t(SDI_IMAGE_WIDTH));
        write_reg(SDI_IMAGE_PARAM_REG, (8u<<16)|3u);
    }
    cameralink_mode_set(s_last_mode);
    cameralink_format_set(s_last_width, s_last_height);
    cameralink_param_set(s_last_taps, s_last_bits);
}

static int join_capture_thread(pthread_t th, const char* name)
{
    for (int i = 0; i < 500; ++i) {
        void* ret = nullptr;
#if defined(__GLIBC__) && defined(_GNU_SOURCE)
        if (pthread_tryjoin_np(th, &ret) == 0) {
            return 0;
        }
#else
        (void)ret;
        if (i == 499) {
            pthread_join(th, nullptr);
            return 0;
        }
#endif
        usleep(2000);
    }
    printf("%s: %s join timeout, trying cancel\n", __func__, name);
    pthread_cancel(th);
    for (int i = 0; i < 250; ++i) {
        void* ret = nullptr;
#if defined(__GLIBC__) && defined(_GNU_SOURCE)
        if (pthread_tryjoin_np(th, &ret) == 0) {
            printf("%s: %s joined after cancel\n", __func__, name);
            return 0;
        }
#else
        (void)ret;
        pthread_join(th, nullptr);
        return 0;
#endif
        usleep(2000);
    }
    printf("%s: %s still alive after cancel\n", __func__, name);
    return -1;
}

/** 清 CameraLink/SDI 完成中断挂起位，避免开端口瞬间被陈旧 IRQ 打爆信号量。 */
static void clear_pending_image_irqs(void)
{
    if (!reg_base) {
        return;
    }
    uint32_t up = read_reg(IRQ_UP_STATUS);
    if (up) {
        write_reg(IRQ_UP_CLEAR, up);
        printf("%s: cleared IRQ_UP status=0x%x\n", __func__, up);
    }
    uint32_t down = read_reg(IRQ_DOWN_STATUS);
    if (down) {
        write_reg(IRQ_DOWN_CLEAR, down);
        printf("%s: cleared IRQ_DOWN status=0x%x\n", __func__, down);
    }
}

static int wait_event_threads_ready(void)
{
    for (int i = 0; i < 500; ++i) {
        if (s_event_up_fd >= 0 && s_event_down_fd >= 0) {
            return 0;
        }
        usleep(2000);
    }
    printf("%s: event threads fd not ready (up=%d down=%d)\n",
           __func__, s_event_up_fd, s_event_down_fd);
    return -1;
}

/**
 * 工作线程已阻塞在 read_event 之后再开端口：这是根治「多次开停帧率爬升」的关键步骤。
 */
static int xdma_capture_arm_port(void)
{
    if (!s_image_inited || !s_image_worker_threads_started) {
        printf("%s: not ready inited=%d workers=%d\n",
               __func__, (int)s_image_inited, (int)s_image_worker_threads_started);
        return -1;
    }
    if (wait_event_threads_ready() != 0) {
        return -1;
    }

    s_capture_armed = 0;
    ++s_capture_epoch;
    /*
     * 采集口先关掉再拉复位，并多等一会儿。
     * 只脉冲 1ms 就重新打开时，FPGA 写指针还停在半帧，后面每一帧都会分屏、偏色。
     */
    image_port_disable();
    write_reg(GPIO_REG, 1);
    usleep(20000);
    write_reg(GPIO_REG, 0);
    reapply_capture_geometry();
    usleep(30000);
    clear_pending_image_irqs();
    drain_semaphore(&cameralink_rx_sem);
    drain_semaphore(&cameralink_kfifo_sem);
    drain_cameralink_kfifo();
    frame_in_kfifo = 0;
    frame_out_kfifo = 0;
    CaptureFpsMeter::instance().reset();
    cl_stats_reset();
    s_frames_to_drop = 8;
    s_capture_paused = 0;
    s_capture_shutdown = 0;
    s_capture_armed = 1;
    image_port_enable();
    printf("%s: port armed epoch=%u drop=%d (CL-DROP stats reset)\n",
           __func__, (unsigned)s_capture_epoch, (int)s_frames_to_drop);
    return 0;
}

static void drain_semaphore(sem_t* sem)
{
    while (sem_trywait(sem) == 0) {
    }
}

/** 复位 SDI ping/pong 软件握手（不 destroy 信号量，避免与 event_down 竞态）。 */
static void sdi_tx_handshake_reset(void)
{
    pthread_mutex_lock(&sdi_send_mutex);
    sdi_send_done = 3; /* bit0 ping / bit1 pong 均可写 */
    sdi_send_flag = 0;
    s_sdi_pending_n = 0;
    pthread_mutex_unlock(&sdi_send_mutex);

    drain_semaphore(&sdi_tx_sem);
    /* 恢复为 2 个写槽，禁止 sem_destroy（event_down 可能仍在 post） */
    for (int i = 0; i < 2; ++i) {
        sem_post(&sdi_tx_sem);
    }
    s_sdi_wake_posted = 0;
}

static int image_capture_sem_reset(void)
{
    if (!s_xdma_app_initialized) {
        return 0;
    }
    drain_semaphore(&cameralink_rx_sem);
    drain_semaphore(&cameralink_kfifo_sem);
    sem_destroy(&cameralink_rx_sem);
    sem_destroy(&cameralink_kfifo_sem);
    if (sem_init(&cameralink_rx_sem, 0, 0) != 0) {
        printf("%s: cameralink_rx_sem reinit error\n", __func__);
        return -1;
    }
    if (sem_init(&cameralink_kfifo_sem, 0, 0) != 0) {
        printf("%s: cameralink_kfifo_sem reinit error\n", __func__);
        return -1;
    }
    sdi_tx_handshake_reset();
    return 0;
}

static void image_deinit(void);

int open_event(char const *devicename)
{
    int fd;

    fd = open(devicename, O_RDWR|O_SYNC );
    if (fd < 0)
    {
        printf("open event error\n");
        return -1;
    }

    return fd;
}

int read_event(int fd)
{
    int val;
    ssize_t result;

    if ((result = read(fd, &val, 4)) == -1) {
        printf("read_event error \n");
        return -1;
    }

    return val;
}

static int open_control(char const *filename)
{
    int fd;

    fd = open(filename, O_RDWR | O_SYNC);
    if(fd < 0)
    {
        printf("open control error, file name: %s, fd = %d\n", filename, fd);
        return -1;
    }

    return fd;
}


/* map fpga regs to userspace */
static void *mmap_control(int fd,long mapsize)
{
    void *vir_addr;

    vir_addr = mmap(0, mapsize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (vir_addr == MAP_FAILED) {
        printf("%s mmap error\n", __func__);
        return NULL;
    }
    return vir_addr;
}

/*write regs*/
static void write_reg(uint32_t offset,uint32_t val)
{
    *((uint32_t volatile *)((char *)reg_base + offset)) = val;
}

/*read regs*/
static uint32_t read_reg(uint32_t offset)
{
    uint32_t val = *((uint32_t volatile *)((char *)reg_base + offset));
    return val;
}

void central_crosshair_set(int flag)
{
    if ((flag != 0 && flag != 1)) {
        printf("invalid flag\n");
        return;
    }

    write_reg(CENTRAL_CROSS_SELECT_REG, flag);
}

void central_crosshair_pos_set(int row, int col)
{
    // Combine the row and column into a single 32-bit value
    uint32_t reg_value = ((row & 0xFFFF) << 16) | (col & 0xFFFF);

    // Write the value to the register
    write_reg(CENTRAL_CROSS_POSITION_REG, reg_value);

}

void central_crosshair_len_set(int len)
{
    write_reg(CENTRAL_CROSS_LENGTH_REG, len);

}

/*
 * target_crosshairs_set
 * Function to set the crosshair display
 *
 * flag
 * 0: disable
 * 1: enable
 *
 */
void target_crosshair_set(int crosshair_num, int flag)
{
    if (crosshair_num < 0 || crosshair_num > 9 || (flag != 0 && flag != 1)) {
        // Invalid crosshair number or flag, handle the error appropriately
        printf("invalid crosshair number or flag\n");
        return;
    }

    // Read the current value of the TARGET_CROSS_DISPLAY_SELECT_REG
    uint32_t reg_value = read_reg(TARGET_CROSS_DISPLAY_SELECT_REG);

    // Update the specific bit for the crosshair
    if (flag == 1) {
        reg_value |= (1 << crosshair_num); // Set the bit to enable the crosshair
    } else {
        reg_value &= ~(1 << crosshair_num); // Clear the bit to disable the crosshair
    }

    // Write the updated value back to the register
    write_reg(TARGET_CROSS_DISPLAY_SELECT_REG, reg_value);
}

void target_crosshair_pos_set(int crosshair_num, int row, int col)
{

    if (crosshair_num < 0 || crosshair_num > 9) {
        // Invalid crosshair number, handle the error appropriately
        return;
    }

    // Calculate the register address for the specified crosshair number
    uint32_t reg_address = TARGET_CROSS_POSITION_REG(crosshair_num);

    // Combine the row and column into a single 32-bit value
    uint32_t reg_value = ((row & 0xFFFF) << 16) | (col & 0xFFFF);

    // Write the value to the register
    write_reg(reg_address, reg_value);
}

void target_crosshair_len_set(int crosshair_num, int len)
{

    if (crosshair_num < 0 || crosshair_num > 9) {
        // Invalid crosshair number, handle the error appropriately
        return;
    }

    // Calculate the register address for the specified crosshair number
    uint32_t reg_address = TARGET_CROSS_LENGTH_REG(crosshair_num);

    // Write the value to the register
    write_reg(reg_address, len);
}

void character_data_set(int char_num, int flag, int char_size, uint8_t *buf)
{
    int i;
    uint32_t reg_addr;

    if (flag == 1)
        reg_addr = UPPER_CHAR_DATA_REG(char_num);
    else if (flag == 0)
        reg_addr = LOWER_CHAR_DATA_REG(char_num);

    for (i = 0; i < char_size; i+=4)
    {
       write_reg(reg_addr, buf[i]);
    }

}

void character_data_position_set(int col, int row, int flag)
{
    uint32_t reg_addr;

    if (flag == 1)
        reg_addr = UPPER_CHAR_START_COORD_REG;
    else if (flag == 0)
        reg_addr = LOWER_CHAR_START_COORD_REG;

    write_reg(reg_addr, (col | (row << 16)));

}

void character_data_set_complete()
{
    write_reg(CHAR_DATA_COMPLETE_REG, 1);

}

void character_data_size_set(int width, int height)
{
    write_reg(CHAR_SIZE_REG, (height | (width << 16)));

}

// Function to set the character spacing
void character_data_space_set(int char_space, int flag)
{
    // Read the current value of the CHAR_SPACING_REG
    uint32_t reg_value = read_reg(CHAR_SPACING_REG);

    if (flag == 1) {
        // Set the spacing for the upper characters
        reg_value = (reg_value & 0xFFFF0000) | (char_space & 0xFFFF);
    } else {
        // Set the spacing for the lower characters
        reg_value = (reg_value & 0x0000FFFF) | ((char_space & 0xFFFF) << 16);
    }

    // Write the updated value back to the CHAR_SPACING_REG
    write_reg(CHAR_SPACING_REG, reg_value);

}

void uart_disable(void)
{
    int val;
    int gpio_reg = GPIO_REG;

    val = read_reg(gpio_reg);
    val &= (~UART_PORT_ENABLE);
    write_reg(gpio_reg, val);
}

void uart_enable(void)
{
    int val;
    int gpio_reg = GPIO_REG;

    val = read_reg(gpio_reg);
    val |= UART_PORT_ENABLE;
    write_reg(gpio_reg, val);
}

static int uart_is_ext(uint32_t uart_num);
static int uart_port_ok(uint32_t uart_num);
static int uart_ext_index(uint32_t uart_num);

static struct kfifo *uart_soft_fifo(uint32_t uart_num)
{
    if (uart_is_ext(uart_num)) {
        return &uart_ext_recv_fifo[uart_ext_index(uart_num)];
    }
    return &uart_recv_fifo[uart_num];
}

static uint32_t uart_hw_count(uint32_t uart_num)
{
    if (uart_is_ext(uart_num)) {
        return read_reg(UART_EXT_FIFO_COUNT(uart_num));
    }
    return read_reg(UART_FIFO_COUNT(uart_num));
}

static uint32_t uart_hw_data_reg(uint32_t uart_num)
{
    if (uart_is_ext(uart_num)) {
        return UART_EXT_DATA(uart_num);
    }
    return UART_DATA(uart_num);
}

/**
 * 把这个口的硬件接收缓存和软件 kfifo 清掉。
 * FPGA 只把已经收齐的字节放进缓存。上一包没取完的尾巴、插拔线时
 * 多出来的 1 个字节，都会留在缓存最前面，下一包看起来就像整段错位。
 * 先关再开串口使能，让 FPGA 里还没进缓存的半截字节也丢掉，然后把
 * 关开时可能新产生的杂字节读掉。
 */
int uart_rx_flush(uint32_t uart_num, uint32_t baud)
{
    int idle_streak = 0;
    int round;
    struct kfifo *fifo;

    if (!uart_port_ok(uart_num)) {
        return -1;
    }

    pthread_mutex_lock(&s_uart_hw_mu);

    if (baud > 0) {
        if (uart_is_ext(uart_num)) {
            write_reg(UART_EXT_BAUNDRATE(uart_num), FPGA_CLOCK / baud);
        } else {
            write_reg(UART_BAUNDRATE(uart_num), FPGA_CLOCK / baud);
        }
    }

    uart_disable();
    usleep(2000);
    uart_enable();
    usleep(2000);

    for (round = 0; round < 40 && idle_streak < 2; ++round) {
        uint32_t count = uart_hw_count(uart_num);
        uint32_t i;
        uint32_t reg;

        if (count == 0) {
            idle_streak++;
            usleep(200);
            continue;
        }
        idle_streak = 0;
        /* 复位瞬间个数寄存器可能读成全 1，不能按这个数去读。 */
        if (count > UART_MAX_DATA_LEN) {
            usleep(200);
            continue;
        }
        reg = uart_hw_data_reg(uart_num);
        for (i = 0; i < count; ++i) {
            (void)read_reg(reg);
        }
    }

    fifo = uart_soft_fifo(uart_num);
    if (fifo->myfifo.data != NULL) {
        fifo->myfifo.out = fifo->myfifo.in;
    }

    pthread_mutex_unlock(&s_uart_hw_mu);
    return 0;
}

static int uart_is_ext(uint32_t uart_num)
{
    return uart_num >= UART_EXT_PORT_MIN && uart_num <= UART_PORT_MAX;
}

static int uart_port_ok(uint32_t uart_num)
{
    return uart_num <= UART_PORT_MAX;
}

static int uart_ext_index(uint32_t uart_num)
{
    return (int)(uart_num - UART_EXT_PORT_MIN);
}

static int uart_sem_init(void)
{
    int i;
    int ret = 0;

    for (i = 0; i < UART_PORT_NUM; i++) {
        ret = sem_init(&uart_kfifo_sem[i], 0, 0);
        if (ret != 0) {
            printf("%s: uart_kfifo_sem[%d] init error\n", __func__, i);
            return -1;
        }
    }

    for (i = 0; i < UART_EXT_PORT_NUM; i++) {
        ret = sem_init(&uart_ext_kfifo_sem[i], 0, 0);
        if (ret != 0) {
            printf("%s: uart_ext_kfifo_sem[%d] init error\n", __func__, i);
            return -1;
        }
    }

    return ret;

}


/**
* init uart.
* Return Value: 0 if success, otherwise error code
*/
int uart_port_init(uint32_t uart_num, uint32_t baundrate)
{
    int ret = 0;

    if (!uart_port_ok(uart_num)) {
        printf("%s: invalid parameters\n", __func__);
        return -1;
    }

    /* 0.set the frequency division factor */
    if (uart_is_ext(uart_num)) {
        write_reg(UART_EXT_BAUNDRATE(uart_num), FPGA_CLOCK/baundrate);
    } else {
        write_reg(UART_BAUNDRATE(uart_num), FPGA_CLOCK/baundrate);
    }

    uart_enable();
    /* 打开时丢掉插拔线和上一包留下的旧字节，避免新数据前面多出一截。 */
    uart_rx_flush(uart_num, baundrate);

    return ret;
}

static int fpga_uart_recv_from_reg(uint32_t uart_num, uint32_t count, char *buf)
{
    int i, val;

    for (i = 0; i < count; i++) {
       val = read_reg(UART_DATA(uart_num));
       buf[i] = val;
    }

    return count;
}


/**/
static int fpga_uart_recv(uint32_t uart_num, uint32_t count)
{
#ifdef UART_DATA_PRINT
    int i;
#endif
    int ret = 0;
    int fifo_avail, recv_len;
    /*An integer multiple of 4 bytes ?*/
    char data_buf[UART_MAX_DATA_LEN] = {0};
    struct kfifo *fifo = &uart_recv_fifo[uart_num];

    recv_len = fpga_uart_recv_from_reg(uart_num, count, data_buf);
#ifdef UART_DATA_PRINT
    for (i = 0; i < recv_len; i++)
       printf("%s: off: %d, val: 0x%x\n",__func__, i, data_buf[i]);
#endif

    fifo_avail = kfifo_avail(fifo);

    if (fifo_avail >= recv_len) {
        kfifo_in(fifo, data_buf, recv_len);
        sem_post(&uart_kfifo_sem[uart_num]);
        ret = recv_len;
    } else {
        //printf("uart_recv_fifo[%d] has no enough room\n",uart_num);
        ret  = 0;
    }
    return ret;
}

static int fpga_uart_ext_recv_from_reg(uint32_t uart_num, uint32_t count, char *buf)
{
    int i, val;

    for (i = 0; i < (int)count; i++) {
        val = read_reg(UART_EXT_DATA(uart_num));
        buf[i] = val;
    }

    return (int)count;
}

static int fpga_uart_ext_recv(uint32_t uart_num, uint32_t count)
{
    int ret = 0;
    int fifo_avail, recv_len;
    char data_buf[UART_MAX_DATA_LEN] = {0};
    const int idx = uart_ext_index(uart_num);
    struct kfifo *fifo = &uart_ext_recv_fifo[idx];

    recv_len = fpga_uart_ext_recv_from_reg(uart_num, count, data_buf);

    fifo_avail = kfifo_avail(fifo);

    if (fifo_avail >= recv_len) {
        kfifo_in(fifo, data_buf, recv_len);
        sem_post(&uart_ext_kfifo_sem[idx]);
        ret = recv_len;
    } else {
        ret = 0;
    }
    return ret;
}

/**
* @brief
*
* @Param uart_num
* @Param buf
* @Param count
*
* @Returns
*/
int uart_read(uint32_t uart_num, char *buf, uint32_t count)
{
#ifdef UART_DATA_PRINT
    uint32_t i;
#endif
    uint32_t rd_len;
    uint32_t used_bytes;
    struct kfifo *fifo;
    sem_t *sem;

    if (!uart_port_ok(uart_num) || !buf) {
        printf("%s parameters error\n",__func__);
        return -1;
    }
    if (uart_is_ext(uart_num)) {
        const int idx = uart_ext_index(uart_num);
        fifo = &uart_ext_recv_fifo[idx];
        sem = &uart_ext_kfifo_sem[idx];
    } else {
        fifo = &uart_recv_fifo[uart_num];
        sem = &uart_kfifo_sem[uart_num];
    }
    sem_wait(sem);

    pthread_mutex_lock(&s_uart_hw_mu);
    used_bytes = kfifo_len(fifo);
    if (used_bytes >= count) {
        rd_len = kfifo_out(fifo, buf, count);
    } else {
        pthread_mutex_unlock(&s_uart_hw_mu);
        //printf("Not enough data for one frame %d\n", used_bytes);
        return -1;
    }
    pthread_mutex_unlock(&s_uart_hw_mu);
#ifdef UART_DATA_PRINT
    for (i = 0; i < count; i++)
       printf("%s: off: %d, val: 0x%x\n",__func__, i, buf[i]);
#endif

    return rd_len;
}

/**
 * 非阻塞读取 UART 接收数据。
 * 直接从 kfifo 取已有数据，不经过 sem_wait，适合定时轮询场景。
 * 返回实际读取的字节数（0 表示无数据），-1 表示参数错误。
 */
int uart_read_nonblock(uint32_t uart_num, char *buf, uint32_t count)
{
    if (!uart_port_ok(uart_num) || !buf || count == 0) {
        return -1;
    }

    struct kfifo *fifo = uart_is_ext(uart_num)
        ? &uart_ext_recv_fifo[uart_ext_index(uart_num)]
        : &uart_recv_fifo[uart_num];
    pthread_mutex_lock(&s_uart_hw_mu);
    uint32_t used_bytes = kfifo_len(fifo);
    if (used_bytes == 0) {
        pthread_mutex_unlock(&s_uart_hw_mu);
        return 0;
    }

    uint32_t to_read = (used_bytes < count) ? used_bytes : count;
    uint32_t rd_len = kfifo_out(fifo, buf, to_read);
    pthread_mutex_unlock(&s_uart_hw_mu);
    return (int)rd_len;
}

static int fpga_uart_send_to_reg(uint32_t uart_num, char *buf, uint32_t count)
{
    int i;
    uint32_t reg = UART_DATA(uart_num);

    for (i = 0; i < count; i++)
    {
        write_reg(reg, buf[i]);
    }

    return count;
}

/**
* @brief
*
* @Param uart_num
* @Param buf
* @Param count
*
* @Returns
*/
static int fpga_uart_send(uint32_t uart_num, char *buf, uint32_t count)
{
    int ret;
    uint32_t fifo_flag;
    uint32_t uart_send_fifo_reg = UART_SEND_FIFO_STATUS;

    /* Check if there is a frame of space
     */
    fifo_flag = (read_reg(uart_send_fifo_reg) >> uart_num) & 0x1;

    do {
        if (fifo_flag == 1)
            break;
        else
            usleep(1000);

        fifo_flag = (read_reg(uart_send_fifo_reg) >> uart_num) & 0x1;
    } while (fifo_flag == 0);

    ret = fpga_uart_send_to_reg(uart_num, buf, count);

    return ret;
}

static int fpga_uart_ext_send_to_reg(uint32_t uart_num, char *buf, uint32_t count)
{
    int i;
    uint32_t reg = UART_EXT_DATA(uart_num);

    for (i = 0; i < (int)count; i++)
    {
        write_reg(reg, buf[i]);
    }

    return (int)count;
}

static int fpga_uart_ext_send(uint32_t uart_num, char *buf, uint32_t count)
{
    int ret;
    uint32_t fifo_flag;
    const uint32_t bit = uart_num - UART_EXT_PORT_MIN;
    uint32_t uart_send_fifo_reg = UART_EXT_SEND_FIFO_STATUS;

    fifo_flag = (read_reg(uart_send_fifo_reg) >> bit) & 0x1;

    do {
        if (fifo_flag == 1)
            break;
        else
            usleep(1000);

        fifo_flag = (read_reg(uart_send_fifo_reg) >> bit) & 0x1;
    } while (fifo_flag == 0);

    ret = fpga_uart_ext_send_to_reg(uart_num, buf, count);

    return ret;
}

/**
* @brief
*
* @Param uart_num
* @Param buf
* @Param count
*
* @Returns
*/
int uart_write(uint32_t uart_num, char *buf, uint32_t count)
{
    if (!uart_port_ok(uart_num) || !buf) {
        printf("%s parameters error\n", __func__);
        return -1;
    }

    if (uart_is_ext(uart_num)) {
        return fpga_uart_ext_send(uart_num, buf, count);
    }
    return fpga_uart_send(uart_num, buf, count);
}

static void *uart_recv(void *p)
{
    int i;
    int all_ports_empty;

    while (uart_recv_work)
    {
        all_ports_empty = 1;

        pthread_mutex_lock(&s_uart_hw_mu);
        for (i = 0; i < UART_PORT_NUM; i++)
        {
            uint32_t count = read_reg(UART_FIFO_COUNT(i));

            /* 个数大得不像缓存（例如读成全 1）时跳过，避免写爆栈上的 1024 字节缓冲。 */
            if (count != 0 && count <= UART_MAX_DATA_LEN) {
                fpga_uart_recv(i, count);
                all_ports_empty = 0; // At least one port had data
            }
        }

        /* 口 7~14 走扩展寄存器。个数大得不像缓存时跳过，避免空读把线程占满。 */
        for (i = UART_EXT_PORT_MIN; i <= UART_PORT_MAX; i++)
        {
            uint32_t count = read_reg(UART_EXT_FIFO_COUNT(i));

            if (count != 0 && count <= UART_MAX_DATA_LEN) {
                fpga_uart_ext_recv((uint32_t)i, count);
                all_ports_empty = 0;
            }
        }
        pthread_mutex_unlock(&s_uart_hw_mu);

        if (all_ports_empty) {
            usleep(5);  // Sleep for 5 microseconds
        }
    }
    return NULL;
}

void sync_module_disable(void)
{
    int val;
    int gpio_reg = GPIO_REG;

    val = read_reg(gpio_reg);
    val &= (~SYNC_PORT_ENABLE);
    write_reg(gpio_reg, val);
}

void sync_module_enable(void)
{
    int val;
    int gpio_reg = GPIO_REG;

    val = read_reg(gpio_reg);
    val |= SYNC_PORT_ENABLE;
    write_reg(gpio_reg, val);
}

/**
 * @brief sync_duty_out_set
 * The duration of the low level or high level is in multiples of 8ns.
 *
 * @param freq
 *
 * @return
 */
void sync_duty_out_set(double time_in_seconds)
{
    // Convert time from seconds to 8ns intervals
    int times = (int)(time_in_seconds / 8e-9);

    // Write the calculated value to the register
    write_reg(SYNC_DUTY_OUT, times);
}

/**
 * @brief sync_freq_out_set
 *
 * @param freq
 *
 * @return
 */
void sync_freq_out_set(int freq)
{
    int reg_value = (int)(1.0 / ((double)freq * 8e-9));

    write_reg(SYNC_FREQ_OUT, reg_value);
}
/**
 * @brief sync_output_set
 *
 * @param polarity 0 rising edge; 1 falling edge
 */
void sync_out_polarity_sel(int polarity)
{
    write_reg(SYNC_OUT, polarity);
}

/**
 * @brief sync_input_set
 *
 * @param polarity 0 rising edge; 1 falling edge
 */
void sync_input_polarity_sel(int polarity)
{
    write_reg(SYNC_IN, polarity);
}

#ifdef SYNC_MODULE_TEST
void sync_module_init()
{
    // do nothing
}
#endif

static int image_sem_init(void)
{
    if (sem_init(&cameralink_rx_sem, 0, 0) != 0) {
        printf("%s: cameralink_rx_sem init error\n", __func__);
        return -1;
    }
    /* Initialized to 3 for sdi port reception */
    if (sem_init(&sdi_tx_sem, 0, 2) != 0) {
        printf("%s: sdi_tx_sem init error\n", __func__);
        return -1;
    }

    if (sem_init(&cameralink_kfifo_sem, 0, 0) != 0) {
        printf("%s: sdi_kfifo_sem init error\n", __func__);
        return -1;
    }

    return 0;
}

/**
* @brief Initializes the semaphores
*/
static int sdi_mutex_init(void)
{
    /**
    * Used to protect the frame buffer,
    * the host is the writer, FPGA is the reader
    */
    if (pthread_mutex_init(&sdi_send_mutex, NULL) != 0) {
        printf("%s: sdi_send_mutex created error\n", __func__);
        return -1;
    }

    if (pthread_mutex_init(&sdi_write_mutex, NULL) != 0) {
        printf("%s: sdi_write_mutex created error\n", __func__);
        return -1;
    };

    return 0;

}

/**
 * @brief fpga_cameralink_recv
 *
 * @param flag
 *
 * @return
 */
/**
 * RK3588 的 CPU4–7 是 A76，CPU0–3 是 A55。小核不跑读板卡。
 * 读板卡在 CPU6，优先级 30。桌面关掉后改到 CPU5，10000 帧空号从 12 增到 130，所以改回 CPU6。
 * 提到 80 后空号也会变多，因为读线程会压住完成这次搬运的内核处理。
 * 拷贝在 CPU7。
 */
static const int CL_CAPTURE_CPU = 6;
static const int CL_COPY_CPU = 7;

/** 中断/DMA 线程尽量不被普通界面线程拖过 5ms，否则驱动会把下一拍帧中断丢掉。 */
static void cl_try_sched_fifo(int prio, const char *name)
{
    sched_param sp {};
    sp.sched_priority = prio;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        printf("[CL] %s 实时优先级 %d 没设上 errno=%d（仍继续采集）\n", name, prio, errno);
    }
}

static int cl_cpu_online(void)
{
    const long n = sysconf(_SC_NPROCESSORS_ONLN);
    return n > 0 ? static_cast<int>(n) : 1;
}

/** 调用者：event_up、cameralink_recv。只绑当前线程。 */
static void cl_pin_this_thread(int cpu, const char *name)
{
    if (cpu < 0 || cpu >= cl_cpu_online()) {
        printf("[CL] %s 绑核 CPU%d 超出范围\n", name, cpu);
        return;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) {
        printf("[CL] %s 绑到 CPU%d 失败 errno=%d\n", name, cpu, errno);
        return;
    }
    printf("[CL] %s 绑到 CPU%d\n", name, cpu);
}

/**
 * 把已经存在的线程挪出采集核。新线程会继承创建者的亲和性，所以调用时机要在
 * pthread_create(event_up / cl_dma) 之前。这两个线程起来后会再把自己绑回去。
 * 调用者：xdma_event_init。
 */
static void cl_move_threads_off_capture_cpu(void)
{
    const int cpu = CL_CAPTURE_CPU;
    const int n = cl_cpu_online();
    if (cpu < 0 || cpu >= n) {
        return;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int i = 0; i < n; ++i) {
        if (i != cpu) {
            CPU_SET(i, &set);
        }
    }
    DIR *dir = opendir("/proc/self/task");
    if (dir == nullptr) {
        printf("[CL] 打不开 /proc/self/task errno=%d\n", errno);
        return;
    }
    int moved = 0;
    struct dirent *ent;
    while ((ent = readdir(dir)) != nullptr) {
        if (ent->d_name[0] < '0' || ent->d_name[0] > '9') {
            continue;
        }
        const long tid = strtol(ent->d_name, nullptr, 10);
        if (tid <= 0) {
            continue;
        }
        /* sched_setaffinity 用的是内核线程号。glibc 的 pthread_t 不是线程号，不能拿来绑别人。 */
        if (sched_setaffinity(static_cast<pid_t>(tid), sizeof(set), &set) == 0) {
            ++moved;
        }
    }
    closedir(dir);
    printf("[CL] 已有线程离开 CPU%d，共 %d 个\n", cpu, moved);
}

/** 把 xdma 这路 MSI 固定到采集核。调用者：xdma_event_init。写失败时启动脚本会再写一次。 */
static void cl_pin_xdma_irq(void)
{
    FILE *f = fopen("/proc/interrupts", "r");
    if (f == nullptr) {
        printf("[CL] 读不到 /proc/interrupts errno=%d\n", errno);
        return;
    }
    char line[512];
    int irq = -1;
    while (fgets(line, sizeof(line), f) != nullptr) {
        if (strstr(line, "xdma") == nullptr) {
            continue;
        }
        irq = atoi(line);
        break;
    }
    fclose(f);
    if (irq <= 0) {
        printf("[CL] /proc/interrupts 里没有 xdma\n");
        return;
    }
    char path[64];
    snprintf(path, sizeof(path), "/proc/irq/%d/smp_affinity_list", irq);
    FILE *out = fopen(path, "w");
    if (out == nullptr) {
        printf("[CL] 中断 %d 绑到 CPU%d 失败 errno=%d\n", irq, CL_CAPTURE_CPU, errno);
        return;
    }
    fprintf(out, "%d\n", CL_CAPTURE_CPU);
    fclose(out);
    printf("[CL] xdma 中断 %d 绑到 CPU%d\n", irq, CL_CAPTURE_CPU);
}

static void cl_slot_reset_locked(void)
{
    s_cl_free_n = 0;
    s_cl_ready_n = 0;
    s_cl_ready_r = 0;
    for (int i = 0; i < CL_DMA_SLOTS; ++i) {
        if (s_cl_slot[i] != nullptr) {
            s_cl_free_stack[s_cl_free_n++] = i;
        }
    }
}

/** 先写一遍让页变成可写，再锁进内存。限额不够就抬高。 */
static void cl_lock_region(void *p, size_t bytes, const char *what)
{
    if (p == nullptr || bytes == 0) {
        return;
    }
    std::memset(p, 0, bytes);
    madvise(p, bytes, MADV_DONTFORK);
    rlimit lim {};
    const rlim_t need = static_cast<rlim_t>(bytes) + 8u * 1024u * 1024u;
    if (getrlimit(RLIMIT_MEMLOCK, &lim) == 0 &&
        (lim.rlim_cur < need || lim.rlim_max < need)) {
        if (lim.rlim_max < need) {
            lim.rlim_max = need;
        }
        if (lim.rlim_cur < need) {
            lim.rlim_cur = need;
        }
        if (setrlimit(RLIMIT_MEMLOCK, &lim) != 0) {
            printf("[CL] 提高锁定内存上限失败 errno=%d\n", errno);
        }
    }
    if (mlock(p, bytes) != 0) {
        printf("[CL] mlock %s 失败，%zu 字节 errno=%d\n", what, bytes, errno);
    }
}

/** 释放队列前先解锁，避免反复开停把锁定页积下来。 */
static void cl_unlock_cam_fifo(void)
{
    void *p = cameralink_recv_fifo.myfifo.data;
    if (p == nullptr) {
        return;
    }
    const size_t bytes =
        static_cast<size_t>(cameralink_recv_fifo.myfifo.mask + 1u) *
        static_cast<size_t>(cameralink_recv_fifo.myfifo.esize);
    if (bytes > 0) {
        munlock(p, bytes);
    }
}

static void cl_slot_free_all(void)
{
    pthread_mutex_lock(&s_cl_slot_mu);
    for (int i = 0; i < CL_DMA_SLOTS; ++i) {
        if (s_cl_slot[i] != nullptr && s_cl_slot_bytes != 0) {
            munlock(s_cl_slot[i], s_cl_slot_bytes);
        }
        free(s_cl_slot[i]);
        s_cl_slot[i] = nullptr;
    }
    s_cl_slot_bytes = 0;
    cam_rx_buf = nullptr;
    s_cl_free_n = 0;
    s_cl_ready_n = 0;
    s_cl_ready_r = 0;
    pthread_mutex_unlock(&s_cl_slot_mu);
}

static int cl_slot_alloc(uint32_t bytes)
{
    cl_slot_free_all();
    if (bytes == 0) {
        return -1;
    }
    pthread_mutex_lock(&s_cl_slot_mu);
    for (int i = 0; i < CL_DMA_SLOTS; ++i) {
        void *p = nullptr;
        if (posix_memalign(&p, 4096, bytes) != 0 || p == nullptr) {
            pthread_mutex_unlock(&s_cl_slot_mu);
            cl_slot_free_all();
            printf("[CL] DMA 缓冲按 4K 对齐分配失败 bytes=%u\n", bytes);
            return -1;
        }
        s_cl_slot[i] = static_cast<char *>(p);
        /* 不锁的话，驱动每帧钉页会偶尔睡 8–15 毫秒，FPGA 乒乓就被盖掉。 */
        cl_lock_region(p, bytes, "DMA缓冲");
    }
    s_cl_slot_bytes = bytes;
    printf("[CL] DMA 缓冲已锁进内存，%u 字节 x %d\n", bytes, CL_DMA_SLOTS);
    cl_slot_reset_locked();
    cam_rx_buf = s_cl_slot[0];
    pthread_mutex_unlock(&s_cl_slot_mu);
    return 0;
}

static int cl_take_free_slot(void)
{
    pthread_mutex_lock(&s_cl_slot_mu);
    while (s_cl_free_n == 0 && s_cl_copy_work && cameralink_recv_work && !s_capture_shutdown) {
        pthread_cond_wait(&s_cl_slot_cv, &s_cl_slot_mu);
    }
    int slot = -1;
    if (s_cl_free_n > 0 && !s_capture_shutdown) {
        slot = s_cl_free_stack[--s_cl_free_n];
    }
    pthread_mutex_unlock(&s_cl_slot_mu);
    return slot;
}

static void cl_put_ready_slot(int slot)
{
    pthread_mutex_lock(&s_cl_slot_mu);
    s_cl_ready_q[(s_cl_ready_r + s_cl_ready_n) % CL_DMA_SLOTS] = slot;
    s_cl_ready_n++;
    pthread_cond_signal(&s_cl_slot_cv);
    pthread_mutex_unlock(&s_cl_slot_mu);
}

static void cl_put_free_slot(int slot)
{
    pthread_mutex_lock(&s_cl_slot_mu);
    s_cl_free_stack[s_cl_free_n++] = slot;
    pthread_cond_signal(&s_cl_slot_cv);
    pthread_mutex_unlock(&s_cl_slot_mu);
}

static int cl_take_ready_slot(void)
{
    pthread_mutex_lock(&s_cl_slot_mu);
    while (s_cl_ready_n == 0 && s_cl_copy_work && !s_capture_shutdown) {
        pthread_cond_wait(&s_cl_slot_cv, &s_cl_slot_mu);
    }
    int slot = -1;
    if (s_cl_ready_n > 0) {
        slot = s_cl_ready_q[s_cl_ready_r];
        s_cl_ready_r = (s_cl_ready_r + 1) % CL_DMA_SLOTS;
        s_cl_ready_n--;
    }
    pthread_mutex_unlock(&s_cl_slot_mu);
    return slot;
}

/**
 * 只做 C2H DMA，把 FPGA 乒乓里的这一帧读进 dst。
 * 调用者：cameralink_recv。拷贝进 kfifo 交给 cl_copy_thread，避免拷贝挡住下一次 DMA。
 * 返回 >0 表示这一帧要入队；0 表示热身丢弃；<0 失败。
 */
/* 一个通道只能登记一块。QTRACKER_REG_ONCE=1 时读进这一块，再抄到 8 槽里的 dst。 */
struct xdma_buffer_register {
    uint64_t address;
    uint64_t length;
    uint64_t flags;
};
#define XDMA_BUFFER_REGISTER _IOW('X', 0x80, struct xdma_buffer_register)
#define XDMA_BUFFER_UNREGISTER _IO('X', 0x81)

static void *s_cl_reg_buf = nullptr;
static uint32_t s_cl_reg_bytes = 0;
static int s_cl_reg_on = 0;
static std::atomic<uint32_t> s_cl_reg_copy_us_peak{0};

static void cl_reg_release(void)
{
    if (s_cl_reg_on && c2h_fd >= 0) {
        if (ioctl(c2h_fd, XDMA_BUFFER_UNREGISTER) != 0) {
            printf("[CL] 解除登记失败 errno=%d\n", errno);
        }
    }
    s_cl_reg_on = 0;
    if (s_cl_reg_buf != nullptr && s_cl_reg_bytes != 0) {
        munlock(s_cl_reg_buf, s_cl_reg_bytes);
    }
    free(s_cl_reg_buf);
    s_cl_reg_buf = nullptr;
    s_cl_reg_bytes = 0;
}

static void cl_reg_setup(uint32_t bytes)
{
    const char *env = std::getenv("QTRACKER_REG_ONCE");
    if (env == nullptr || std::strcmp(env, "1") != 0) {
        return;
    }
    cl_reg_release();
    if (c2h_fd < 0 || bytes == 0) {
        printf("[CL] 登记跳过：通道还没打开\n");
        return;
    }
    void *p = nullptr;
    if (posix_memalign(&p, 4096, bytes) != 0 || p == nullptr) {
        printf("[CL] 登记缓冲申请失败，改回每帧钉页\n");
        return;
    }
    cl_lock_region(p, bytes, "登记缓冲");
    xdma_buffer_register reg {};
    reg.address = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(p));
    reg.length = bytes;
    reg.flags = 0;
    if (ioctl(c2h_fd, XDMA_BUFFER_REGISTER, &reg) != 0) {
        printf("[CL] 登记失败 errno=%d，改回每帧钉页\n", errno);
        munlock(p, bytes);
        free(p);
        return;
    }
    s_cl_reg_buf = p;
    s_cl_reg_bytes = bytes;
    s_cl_reg_on = 1;
    printf("[CL] 已登记一块 %u 字节。后面的 read 只用这块，不再每帧钉页\n", bytes);
}

static int fpga_cameralink_recv(int flag, char *dst)
{
    int rx_len;
    uint32_t cameralink_offset = flag ? cam_pong_start_addr : cam_ping_start_addr;
    uint32_t count = cam_image_size;
    const uint32_t epoch_at_start = s_capture_epoch;
    char *dma_dst = dst;
    if (s_cl_reg_on && s_cl_reg_buf != nullptr && s_cl_reg_bytes == count) {
        dma_dst = static_cast<char *>(s_cl_reg_buf);
    }

    /* 未武装 / 停采期间禁止 DMA 入队，否则停采唤醒与陈旧 IRQ 会虚增帧率 */
    if (!s_capture_armed || s_capture_shutdown || s_capture_paused) {
        return -1;
    }

    lseek(c2h_fd, cameralink_offset, SEEK_SET);

    /* 缓冲在分配时已经 mlock。这里不要再逐页写：
     * 那一次写会抢进程的内存锁，空档能拖到几十毫秒，FPGA 乒乓就被盖掉。 */

    /* 记下 C2H 阻塞多久。200 帧/秒每帧只有 5ms，单次 read 超过这个就会把乒乓占住。 */
    const int64_t dma_t0 = cl_now_ns();
    if (s_cl_prev_dma_done_ns != 0) {
        const int64_t gap_ns = dma_t0 - s_cl_prev_dma_done_ns;
        if (gap_ns >= 0 && gap_ns < 1000000000LL) {
            s_cl_gap_us_sum.fetch_add(static_cast<uint64_t>(gap_ns / 1000),
                                      std::memory_order_relaxed);
            s_cl_gap_us_n.fetch_add(1, std::memory_order_relaxed);
            const uint32_t gap_us = static_cast<uint32_t>(gap_ns / 1000);
            uint32_t prev_gap = s_cl_gap_us_max.load(std::memory_order_relaxed);
            while (gap_us > prev_gap &&
                   !s_cl_gap_us_max.compare_exchange_weak(prev_gap, gap_us,
                                                          std::memory_order_relaxed)) {
            }
            if (gap_ns >= 8000000LL) {
                s_cl_gap_long_n.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }
    rx_len = read(c2h_fd, dma_dst, count);
    const int64_t dma_t1 = cl_now_ns();
    s_cl_prev_dma_done_ns = dma_t1;
    {
        const uint32_t dma_us = static_cast<uint32_t>((dma_t1 - dma_t0) / 1000);
        s_cl_dma_us_sum.fetch_add(dma_us, std::memory_order_relaxed);
        s_cl_dma_us_n.fetch_add(1, std::memory_order_relaxed);
        uint32_t peak = s_cl_dma_us_peak.load(std::memory_order_relaxed);
        while (dma_us > peak &&
               !s_cl_dma_us_peak.compare_exchange_weak(peak, dma_us, std::memory_order_relaxed)) {
        }
        uint32_t prev_max = s_cl_dma_us_max.load(std::memory_order_relaxed);
        while (dma_us > prev_max &&
               !s_cl_dma_us_max.compare_exchange_weak(prev_max, dma_us,
                                                      std::memory_order_relaxed)) {
        }
    }
    if (rx_len != count) {
        s_cl_dma_fail.fetch_add(1, std::memory_order_relaxed);
        printf("%s cameralink recv error\n",__func__);
        return rx_len;
    }
    if (dma_dst != dst) {
        const int64_t copy_t0 = cl_now_ns();
        std::memcpy(dst, dma_dst, count);
        const uint32_t copy_us = static_cast<uint32_t>((cl_now_ns() - copy_t0) / 1000);
        uint32_t copy_peak = s_cl_reg_copy_us_peak.load(std::memory_order_relaxed);
        while (copy_us > copy_peak &&
               !s_cl_reg_copy_us_peak.compare_exchange_weak(copy_peak, copy_us,
                                                            std::memory_order_relaxed)) {
        }
    }
    s_cl_dma_ok.fetch_add(1, std::memory_order_relaxed);

    /* DMA 期间若已停采/换 epoch，结果作废 */
    if (!s_capture_armed || s_capture_shutdown || s_capture_paused
        || epoch_at_start != s_capture_epoch) {
        s_cl_epoch_discard.fetch_add(1, std::memory_order_relaxed);
        return -1;
    }

    /* 武装后前几帧可能不完整，丢掉且不计帧率 */
    if (s_frames_to_drop > 0) {
        --s_frames_to_drop;
        s_cl_warmup_drop.fetch_add(1, std::memory_order_relaxed);
        return 0;
    }
    return rx_len;
}

static void cl_probe_row511(const char *frame, uint32_t count);

/**
 * 帧序号不在固定位置。开机两次，加 1 的那个像素分别在第 511 行的第 354 列和第 82 列。
 * 所以先连看几帧，找到连续两次都是同一个像素加 1 的位置，再拿它当帧序号。
 * 调用者：拷贝线程先找，读板卡线程拿来补帧。
 */
static std::atomic<uint32_t> s_ctr_off{0};
static std::atomic<int> s_ctr_ready{0};

int xdma_cl_counter_location(uint32_t *offset)
{
    if (!offset || !s_ctr_ready.load(std::memory_order_acquire)) return 0;
    *offset = s_ctr_off.load(std::memory_order_relaxed);
    return 1;
}

int xdma_capture_workers_clean(void) { return s_workers_unclean ? 0 : 1; }
uint32_t xdma_cl_dma_fail_total(void) { return s_cl_dma_fail.load(std::memory_order_relaxed); }
uint32_t xdma_cl_dma_us_peak(void) { return s_cl_dma_us_peak.load(std::memory_order_relaxed); }
int xdma_cl_reg_on(void) { return s_cl_reg_on; }
uint32_t xdma_cl_reg_copy_us_peak(void) { return s_cl_reg_copy_us_peak.load(std::memory_order_relaxed); }


static uint16_t cl_frame_ctr16(const char *frame, uint32_t count)
{
    if (!s_ctr_ready.load(std::memory_order_acquire) || frame == nullptr) {
        return 0;
    }
    const uint32_t off = s_ctr_off.load(std::memory_order_relaxed);
    if (count < off + 2u) {
        return 0;
    }
    uint16_t v = 0;
    std::memcpy(&v, frame + off, sizeof(v));
    return v;
}

/**
 * 取帧序号做连续判断。调用者：cl_copy_thread_fn。
 * 位置还没找出来时，不把 0 记成重复帧。
 */
static void cl_note_frame_counter(const char *frame, uint32_t count)
{
    if (frame == nullptr || count < 2u) {
        return;
    }
    cl_probe_row511(frame, count);
    if (!s_ctr_ready.load(std::memory_order_acquire)) {
        return;
    }
    const uint16_t v = cl_frame_ctr16(frame, count);
    s_ctr_last.store(v, std::memory_order_relaxed);
    if (s_ctr_have) {
        const uint16_t d = static_cast<uint16_t>(v - s_ctr_prev);
        if (d == 1) {
            s_ctr_step1.fetch_add(1, std::memory_order_relaxed);
        } else if (d == 0) {
            s_ctr_same.fetch_add(1, std::memory_order_relaxed);
        } else if (d < 0x8000u) {
            s_ctr_skip.fetch_add(static_cast<uint32_t>(d - 1), std::memory_order_relaxed);
        } else {
            s_ctr_back.fetch_add(1, std::memory_order_relaxed);
        }
    }
    s_ctr_prev = v;
    s_ctr_have = 1;
}

/** 前几帧整幅对比，找出那个每帧加 1 的像素。最多比 8 次，避免一直扫完整帧拖住拷贝。 */
static char s_prev_frame[524288];
static int s_prev_have = 0;
static int s_probe_left = 8;
static uint32_t s_ctr_candidate = 0;
static int s_ctr_confirm = 0;

static void cl_probe_row511(const char *frame, uint32_t count)
{
    if (s_ctr_ready.load(std::memory_order_relaxed) || frame == nullptr
        || count < 4 || count > sizeof(s_prev_frame)) {
        return;
    }
    if (!s_prev_have) {
        std::memcpy(s_prev_frame, frame, count);
        s_prev_have = 1;
        uint16_t p0 = 0;
        uint16_t p1 = 0;
        std::memcpy(&p0, frame, 2);
        std::memcpy(&p1, frame + 2, 2);
        printf("[CL-CTR] 像素(0,0)=%u (0,1)=%u\n", p0, p1);
        fflush(stdout);
        return;
    }
    if (s_probe_left <= 0) {
        return;
    }
    s_probe_left--;
    printf("[CL-CTR] 相对上一帧变化:");
    int shown = 0;
    int diffs = 0;
    uint32_t only_i = 0;
    uint16_t only_a = 0;
    uint16_t only_b = 0;
    const uint32_t pixels = count / 2u;
    for (uint32_t i = 0; i < pixels; ++i) {
        uint16_t a = 0;
        uint16_t b = 0;
        std::memcpy(&a, s_prev_frame + i * 2u, 2);
        std::memcpy(&b, frame + i * 2u, 2);
        if (a == b) {
            continue;
        }
        diffs++;
        only_i = i;
        only_a = a;
        only_b = b;
        if (shown < 12) {
            const unsigned row = i / 512u;
            const unsigned col = i % 512u;
            printf(" (%u,%u)%u->%u", row, col, a, b);
            shown++;
        }
    }
    if (shown == 0) {
        printf(" 无");
    } else if (diffs > shown) {
        printf(" ...共%d处", diffs);
    }
    printf("\n");
    /* 整幅只变一个像素，而且正好加 1。连续两次都是它，才把它当成帧序号。 */
    if (diffs == 1 && static_cast<uint16_t>(only_b - only_a) == 1u) {
        const uint32_t off = only_i * 2u;
        if (s_ctr_confirm > 0 && s_ctr_candidate == off) {
            s_ctr_confirm++;
        } else {
            s_ctr_candidate = off;
            s_ctr_confirm = 1;
        }
        if (s_ctr_confirm >= 2) {
            s_ctr_off.store(off, std::memory_order_relaxed);
            s_ctr_ready.store(1, std::memory_order_release);
            printf("[CL-CTR] 帧序号锁定在像素(%u,%u)\n", only_i / 512u, only_i % 512u);
        }
    } else {
        s_ctr_confirm = 0;
    }
    printf("\n");
    fflush(stdout);
    std::memcpy(s_prev_frame, frame, count);
}

/** 记下连续帧的第 3 个字节（下标 2），攒够后打一行。不写盘。调用者：cl_copy_thread_fn。 */
static uint8_t s_b2_log[256];
static int s_b2_n = 0;
static int s_b2_printed = 0;

static void cl_note_frame_b2(const char *frame)
{
    if (s_b2_printed || frame == nullptr) {
        return;
    }
    if (s_b2_n < 256) {
        s_b2_log[s_b2_n++] = static_cast<uint8_t>(static_cast<unsigned char>(frame[2]));
    }
    if (s_b2_n < 256) {
        return;
    }
    s_b2_printed = 1;
    int same = 1;
    printf("[CL-B2] 连续 256 帧的第3字节:");
    for (int i = 0; i < 256; ++i) {
        printf(" %02x", s_b2_log[i]);
        if (s_b2_log[i] != s_b2_log[0]) {
            same = 0;
        }
    }
    printf("\n[CL-B2] %s，第一帧=0x%02x\n",
           same ? "这 256 帧第3字节相同" : "这 256 帧第3字节不相同",
           s_b2_log[0]);
    fflush(stdout);
}

/**
 * 连续记下每帧最前面 16 个字节，用来看第 4 到第 8 个字节是不是帧序号。
 * 拷贝线程只往数组里写。打印放在界面线程，避免 printf 占住 DMA 缓冲。
 */
struct ClHeadSample {
    int64_t t_ns;
    uint8_t b[16];
    uint16_t ctr;
};
static ClHeadSample s_head[480];
static int s_head_n = 0;
static int s_head_printed = 0;

static void cl_note_head_bytes(const char *frame, uint32_t count)
{
    if (s_head_printed || s_head_n >= 480 || frame == nullptr || count < 16u) {
        return;
    }
    ClHeadSample *s = &s_head[s_head_n];
    s->t_ns = cl_now_ns();
    std::memcpy(s->b, frame, 16);
    s->ctr = cl_frame_ctr16(frame, count);
    s_head_n++;
}

/** 调用者：界面线程的 cl_stats_maybe_log。攒满 480 帧后只打一次。 */
static void cl_head_maybe_print(void)
{
    if (s_head_printed || s_head_n < 480) {
        return;
    }
    s_head_printed = 1;

    int same_4to8 = 1;
    int same_idx4 = 1;
    for (int i = 1; i < s_head_n; ++i) {
        if (std::memcmp(s_head[i].b + 3, s_head[0].b + 3, 5) != 0) {
            same_4to8 = 0;
        }
        if (std::memcmp(s_head[i].b + 4, s_head[0].b + 4, 5) != 0) {
            same_idx4 = 0;
        }
    }
    printf("[CL-SEQ] 480帧 第4到第8字节(下标3..7)=%02x %02x %02x %02x %02x %s\n",
           s_head[0].b[3], s_head[0].b[4], s_head[0].b[5], s_head[0].b[6], s_head[0].b[7],
           same_4to8 ? "全部相同，这里没有递增的帧序号" : "有变化");
    printf("[CL-SEQ] 下标4到8=%02x %02x %02x %02x %02x %s\n",
           s_head[0].b[4], s_head[0].b[5], s_head[0].b[6], s_head[0].b[7], s_head[0].b[8],
           same_idx4 ? "全部相同" : "有变化");

    int burst_frames = 1;
    int64_t burst_t0 = s_head[0].t_ns;
    int bursts = 0;
    for (int i = 1; i < s_head_n; ++i) {
        const int64_t dt_ns = s_head[i].t_ns - s_head[i - 1].t_ns;
        const int ctr_d = static_cast<int>(static_cast<uint16_t>(s_head[i].ctr - s_head[i - 1].ctr));
        if (dt_ns < 20000000LL) {
            burst_frames++;
            continue;
        }
        const double burst_ms = (s_head[i - 1].t_ns - burst_t0) / 1e6;
        const double fps = burst_ms > 0.5 ? (burst_frames - 1) * 1000.0 / burst_ms : 0;
        printf("[CL-SEQ] 一串 %d 帧 历时 %.1fms 约 %.0f帧/秒，然后空 %.1fms，计数 %u -> %u 差 %d\n",
               burst_frames, burst_ms, fps, dt_ns / 1e6,
               s_head[i - 1].ctr, s_head[i].ctr, ctr_d);
        bursts++;
        burst_frames = 1;
        burst_t0 = s_head[i].t_ns;
        if (bursts >= 6) {
            break;
        }
    }
    fflush(stdout);
}

/**
 * 按入队顺序记下 10000 帧的帧头序号。帧头在画面最前面，第 0、1 字节是 7E 7E。
 * 第 4、5、6 字节是序号，低字节在前。拷贝线程只记数，界面线程再打印。
 */
enum { CL_HDR_N = 10000 };
struct ClHdr1000 {
    int64_t t_ns;
    uint32_t ctr;
    uint32_t sig;
};
static ClHdr1000 s_hdr1000[CL_HDR_N];
static int s_hdr1000_n = 0;
static int s_hdr1000_printed = 0;

/** 帧头 8 字节以外，每隔 64 字节取一个样。连续两帧签名相同，就是画面一样。 */
static uint32_t cl_frame_body_sig(const uint8_t *frame, uint32_t count, uint32_t hdr_off)
{
    uint32_t sig = 2166136261u;
    for (uint32_t i = 0; i < count; i += 64u) {
        if (i >= hdr_off && i < hdr_off + 8u) {
            continue;
        }
        sig ^= frame[i];
        sig *= 16777619u;
    }
    return sig;
}

static void cl_note_hdr1000(const char *frame, uint32_t count)
{
    if (s_hdr1000_printed || s_hdr1000_n >= CL_HDR_N || frame == nullptr
        || !s_ctr_ready.load(std::memory_order_acquire)) {
        return;
    }
    const uint32_t off = s_ctr_off.load(std::memory_order_relaxed);
    if (count < off + 2u) {
        return;
    }
    const uint8_t *p = reinterpret_cast<const uint8_t *>(frame);
    s_hdr1000[s_hdr1000_n].t_ns = cl_now_ns();
    s_hdr1000[s_hdr1000_n].ctr = cl_frame_ctr16(frame, count);
    s_hdr1000[s_hdr1000_n].sig = cl_frame_body_sig(p, count, off);
    s_hdr1000_n++;
}

/** 调用者：界面线程的 cl_stats_maybe_log。攒满 10000 帧后只打一次。 */
static void cl_hdr1000_maybe_print(void)
{
    if (s_hdr1000_printed || s_hdr1000_n < CL_HDR_N) {
        return;
    }
    s_hdr1000_printed = 1;
    int plus1 = 0;
    int same_pic = 0;
    int dup = 0;
    int bad = 0;
    uint32_t missed = 0;
    const uint32_t off = s_ctr_off.load(std::memory_order_relaxed);
    const uint32_t pix = off / 2u;
    printf("[CL-HDR] %d帧 帧序号像素(%u,%u) %u -> %u\n",
           CL_HDR_N, pix / 512u, pix % 512u,
           s_hdr1000[0].ctr, s_hdr1000[CL_HDR_N - 1].ctr);
    for (int i = 1; i < CL_HDR_N; ++i) {
        const uint32_t d = s_hdr1000[i].ctr - s_hdr1000[i - 1].ctr;
        const double dt_ms = static_cast<double>(s_hdr1000[i].t_ns - s_hdr1000[i - 1].t_ns) / 1e6;
        const int pic_same = s_hdr1000[i].sig == s_hdr1000[i - 1].sig;
        if (d == 1u) {
            plus1++;
            if (pic_same) {
                same_pic++;
            }
            continue;
        }
        bad++;
        if (d == 0u) {
            dup++;
        } else if (d > 1u && d < 0x800000u) {
            missed += d - 1u;
        }
        if (bad <= 80) {
            printf("[CL-HDR] 第%d帧 %u -> %u 差 %u 间隔 %.1fms 画面%s\n",
                   i, s_hdr1000[i - 1].ctr, s_hdr1000[i].ctr, d, dt_ms,
                   pic_same ? "相同" : "不同");
        }
    }
    printf("[CL-HDR] 连续加1=%d 处 其中画面相同=%d 序号重复=%d 处 空号=%u\n",
           plus1, same_pic, dup, missed);
    fflush(stdout);
}

/** 把 DMA 好的帧拷进 kfifo。和 cameralink_recv 并行，好让下一次 C2H 马上开始。 */
static void *cl_copy_thread_fn(void * /*p*/)
{
    /* 拷贝离开采集核，绑到另一颗大核，尽快把 DMA 缓冲还回去。 */
    cl_try_sched_fifo(99, "cl_copy");
    cl_pin_this_thread(CL_COPY_CPU, "cl_copy");
    while (s_cl_copy_work || s_cl_ready_n > 0) {
        const int slot = cl_take_ready_slot();
        if (slot < 0) {
            break;
        }
        struct kfifo *fifo = &cameralink_recv_fifo;
        const uint32_t count = cam_image_size;
        bool queued = false;
        if (!s_capture_shutdown && kfifo_avail(fifo) >= count) {
            kfifo_in(fifo, s_cl_slot[slot], count);
            cl_note_frame_counter(s_cl_slot[slot], count);
            cl_note_frame_b2(s_cl_slot[slot]);
            cl_note_head_bytes(s_cl_slot[slot], count);
            cl_note_hdr1000(s_cl_slot[slot], count);
            frame_in_kfifo++;
            s_cl_fifo_in.fetch_add(1, std::memory_order_relaxed);
            queued = true;
        } else if (!s_capture_shutdown) {
            s_cl_fifo_drop.fetch_add(1, std::memory_order_relaxed);
        }
        /* 拷进队列后马上还缓冲。帧率计时和打印都在别的线程，这里一慢，两块缓冲都会被占住。 */
        cl_put_free_slot(slot);
        if (queued) {
            sem_post(&cameralink_kfifo_sem);
        }
    }
    return nullptr;
}

/**
* @brief
*
* @Param sdi_num
* @Param buf
* @Param count
*
* @Returns
*   count: success;
*   < count: failed;
*/
int cameralink_read(uint8_t *buf, uint32_t count)
{
    uint32_t rd_len = 0;
    struct kfifo *fifo = &cameralink_recv_fifo;

    if (!buf) {
        printf("%s invalid parameters\n", __func__);
        return -1;
    }
    if (s_capture_shutdown) {
        return -1;
    }
    /* 暂停时读线程还在，必须睡一下，否则会把 CPU 打满、拖慢界面切换 */
    if (s_capture_paused) {
        usleep(2000);
        return -1;
    }
#ifdef SHOW_INFO
    cameralink_read_count++;
#endif
    /* 必须同时看 paused：停采只 pause 不 shutdown，否则会在 timedwait 里空转，卡死 join */
    while (!s_capture_shutdown && !s_capture_paused) {
        struct timespec ts;
        if (clock_gettime(CLOCK_REALTIME, &ts) != 0) {
            return -1;
        }
        ts.tv_nsec += 200000000L;
        if (ts.tv_nsec >= 1000000000L) {
            ts.tv_sec += 1;
            ts.tv_nsec -= 1000000000L;
        }
        if (sem_timedwait(&cameralink_kfifo_sem, &ts) != 0) {
            continue;
        }
        break;
    }
    if (s_capture_shutdown || s_capture_paused) {
        return -1;
    }
    /*
     * 不足一帧绝不 kfifo_out：半帧会破坏字节对齐，后续会一直错尺寸。
     * 也不再每次 printf：xdma_wakeup 会空 post，刷屏本身就能拖死排空 → kfifo 溢出。
     */
    {
        const uint32_t avail = kfifo_len(fifo);
        if (avail < count) {
            static uint32_t s_short_log = 0;
            if ((++s_short_log % 500u) == 1u) {
                printf("[CL] cameralink_read short avail=%u need=%u (log#%u)\n",
                       avail, count, s_short_log);
            }
            return -1;
        }
    }
    rd_len = kfifo_out(fifo, buf, count);
    if (rd_len < count) {
        static uint32_t s_bad_log = 0;
        if ((++s_bad_log % 200u) == 1u) {
            printf("[CL] dequeue size %u != %u (log#%u)\n", rd_len, count, s_bad_log);
        }
        return -1;
    }
#ifdef SHOW_INFO
    frame_out_kfifo++;
#endif
    return rd_len;
}

/** 当前 sdi_send_flag 对应的 ping/pong 是否空闲可写。 */
static int sdi_can_send(void)
{
    int ok = 0;
    int flag;

    pthread_mutex_lock(&sdi_send_mutex);
    flag = sdi_send_flag;
    ok = (sdi_send_done & (1 << flag)) != 0;
    pthread_mutex_unlock(&sdi_send_mutex);

    return ok;
}

static void clear_send_done(void)
{
    /*ping or pong*/
    int flag = sdi_send_flag;

    pthread_mutex_lock(&sdi_send_mutex);
    sdi_send_done &= (~(1 << flag));
    sdi_send_flag = !flag;
    /* 记录已提交给 FPGA 的槽，等下行 IRQ 再释放 */
    if (s_sdi_pending_n < 2) {
        s_sdi_pending_q[s_sdi_pending_n++] = flag;
    }
    pthread_mutex_unlock(&sdi_send_mutex);
}

/** h2c 可能为 O_NONBLOCK，需循环写满整帧；超时返回失败，避免卡死整条采集。 */
static int h2c_write_full(uint32_t offset, const uint8_t *buf, uint32_t count)
{
    uint32_t done = 0;
    const int64_t deadline_us = 2000000; /* 2s：FPGA/SDI 异常时别把线程钉死 */
    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    if (lseek(h2c_fd, offset, SEEK_SET) < 0) {
        printf("%s: lseek 0x%x error\n", __func__, offset);
        return -1;
    }
    while (done < count) {
        struct timespec t1;
        clock_gettime(CLOCK_MONOTONIC, &t1);
        const int64_t elapsed_us =
            (t1.tv_sec - t0.tv_sec) * 1000000LL + (t1.tv_nsec - t0.tv_nsec) / 1000LL;
        if (elapsed_us > deadline_us) {
            printf("%s: timeout after %lld us done=%u/%u (SDI/H2C 可能卡死，请 scripts/reset_xdma.sh)\n",
                   __func__, (long long)elapsed_us, done, count);
            return -1;
        }
        ssize_t n = write(h2c_fd, buf + done, count - done);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                usleep(1000);
                continue;
            }
            printf("%s: write error errno=%d done=%u/%u\n", __func__, errno, done, count);
            return -1;
        }
        if (n == 0) {
            printf("%s: write returned 0 done=%u/%u\n", __func__, done, count);
            return -1;
        }
        done += (uint32_t)n;
    }
    return (int)done;
}

/**
 * @brief fpga_sdi_send
 *
 * @param sdi_num
 * @param buf
 * @param count
 *
 * @return
 */
static int fpga_sdi_send(uint8_t *buf, uint32_t count)
{
    int tx_len = 0;
    /* ping or pong */
    uint32_t sdi_offset;
    uint32_t write_done_reg;

    if (s_capture_shutdown || s_capture_paused) {
        return -1;
    }

    if (!fpgaLegacyMode()) {
        if (count != sdi_image_size) {
            printf("[SDI-TX] reject bytes=%u expected=%u\n",count,sdi_image_size);
            return -1;
        }
        if(!(read_reg(GPIO_REG)&fpgaOutputGpio())) {
            if(h2c_write_full(sdi_ping_start_addr,buf,count)!=int(count) || h2c_write_full(sdi_pong_start_addr,buf,count)!=int(count))return -1;
            if(s_capture_shutdown||s_capture_paused)return -1;
            write_reg(fpgaOutputBase()+0x20,1);write_reg(fpgaOutputBase()+0x24,1);
            {std::lock_guard<std::recursive_mutex> guard(sdiHardwareMutex());write_reg(GPIO_REG,read_reg(GPIO_REG)|fpgaOutputGpio());}
            write_reg(fpgaOutputBase()+0x2c,count/1024);
            // Both slots are queued; FPGA consumes ping first. Refill ping first.
            sdi_send_flag=0;
            printf("[SDI-TX] startup prefilled both complete buffers; enabled output=%u bytes=%u\n",fpgaOutputChannel(),count);
            return int(count);
        }
        const auto result=sendSdiFramePolled(buf,count,sdi_send_flag,fpgaOutputBase(),
            sdi_ping_start_addr,sdi_pong_start_addr,
            [](uint32_t address){return read_reg(address);},
            [](uint32_t address,uint32_t value){write_reg(address,value);},
            [](uint32_t address,const uint8_t* frame,uint32_t bytes){return h2c_write_full(address,const_cast<uint8_t*>(frame),bytes);},
            []{return s_capture_shutdown || s_capture_paused;});
        if(result!=SdiTransferResult::Sent) {
            if(result!=SdiTransferResult::Stopped) printf("[SDI-TX] transfer failed reason=%d slot=%d; DONE/slot retained\n",int(result),sdi_send_flag);
            return -1;
        }
        write_reg(IRQ_DOWN_CLEAR,SDI_DOWN_IRQ_MASK);
#ifdef SHOW_INFO
        ++sdi_write_count;
        if(sdi_write_count==1 || sdi_write_count%120==0)
            printf("[SDI-TX] polled-DONE submitted=%d bytes=%u next_slot=%d output=%u\n",sdi_write_count,count,sdi_send_flag,fpgaOutputChannel());
        fflush(stdout);
#endif
        return int(count);
    }
    sem_wait(&sdi_tx_sem);

    if (s_capture_shutdown || s_capture_paused) {
        sem_post(&sdi_tx_sem);
        return -1;
    }

    if (sdi_send_flag == 0) {
        // ping：用 image_init 写好的 Acq4V1 SDI1 下行 DDR 地址
        sdi_offset = sdi_ping_start_addr;
        write_done_reg = SDI_PING_WRITE_DONE_REG;
    } else {
        // pong
        sdi_offset = sdi_pong_start_addr;
        write_done_reg = SDI_PONG_WRITE_DONE_REG;
    }

    if (sdi_can_send()) {
        tx_len = h2c_write_full(sdi_offset, buf, count);
        if (tx_len != (int)count) {
            /* 写失败：归还信号量，不翻转 ping/pong，避免握手错乱 */
            sem_post(&sdi_tx_sem);
            printf("%s write error\n", __func__);
            return -1;
        }
        clear_send_done();
        /**
        * Tell the FPGA that the image is in memory.
        * 0x20 bit0 ping has writen to the fpga
        * 0x24 bit1 pong has writen to the fpga
        */
        write_reg(write_done_reg, 1);
#ifdef SHOW_INFO
        sdi_write_count++;
#endif
    } else {
#ifdef SHOW_INFO
        sdi_write_lost_count++;
#endif
        /* 已 sem_wait，失败必须 post，否则后续永久卡死 */
        sem_post(&sdi_tx_sem);
        printf(" %s has not been sent\n", sdi_send_flag ? "pong" : "ping");
        return -1;
    }

    return tx_len;
}

/**
* @brief
*
* @Param sdi_num
* @Param buf
* @Param count
*
* @Returns count: success;
*          < count:    failed;
*/
int sdi_write(uint8_t *buf, uint32_t count)
{
    int ret;

    if (!buf) {
        printf("%s parameters error\n",__func__);
        return -1;
    }
    pthread_mutex_lock(&sdi_write_mutex);
    ret = fpga_sdi_send(buf, count);
    pthread_mutex_unlock(&sdi_write_mutex);

    return ret;

}

#ifdef SHOW_INFO
static void *show_info(void *p)
{
    while (show_info_work)
    {

        printf("frame_in_fifo: %d\n", frame_in_kfifo);
        printf("frame_out_fifo: %d\n", frame_out_kfifo);
        printf("cameralink_read_count: %d\n", cameralink_read_count);
        printf("sdi_write_count: %d\n", sdi_write_count);
        printf("sdi_write_lost_count: %d\n", sdi_write_lost_count);
        printf("cameralink_recv_int_count: %d\n", cameralink_recv_int_count);
        printf("sdi_send_int_count: %d\n", sdi_send_int_count);
        usleep(3000000);
    }
    return NULL;
}
#endif

/**
 * 真正的搬帧在 event_up 里做。这个线程留着，是因为停止采集时要等它退出。
 * 调用者：xdma_event_init。
 */
static void *cameralink_recv(void *p)
{
    (void)p;
    pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, nullptr);
    pthread_setcanceltype(PTHREAD_CANCEL_DEFERRED, nullptr);
    while (cameralink_recv_work && !s_capture_shutdown) {
        usleep(200000);
    }
    return NULL;
}

/**
 * 看见一拍完成位就立刻 DMA。调用者：event_up。
 * 完成位先清，下一帧才能再置上。清完只读中断指着的那一块。
 * 序号跳了也不再读另一块：那一次多出来的 read() 会占住这条线程，
 * 下一次完成又被收成一个中断，空号会连锁变多。
 */
static void cl_dma_ready_frame(uint32_t status, uint32_t done_flag)
{
    asm volatile("dmb sy" ::: "memory");
    write_reg(IRQ_UP_CLEAR, status);
    s_cl_irq_post.fetch_add(1, std::memory_order_relaxed);
#ifdef SHOW_INFO
    cameralink_recv_int_count++;
#endif
    if ((status & 0x1u) == 0 || !s_capture_armed || s_capture_paused || s_capture_shutdown) {
        return;
    }
    const int slot = cl_take_free_slot();
    if (slot < 0) {
        return;
    }
    const int rc = fpga_cameralink_recv(static_cast<int>(done_flag & 0x1u), s_cl_slot[slot]);
    if (rc == static_cast<int>(cam_image_size)) {
        cl_put_ready_slot(slot);
    } else {
        cl_put_free_slot(slot);
    }
}

/**
 * @brief set_send_done
 *  It will be called by the function event_down.
 *
 * @param st
 *
 * @return
 */
static int set_send_done()
{
#ifdef SHOW_INFO
    sdi_send_int_count++;
#endif
    pthread_mutex_lock(&sdi_send_mutex);
    if (s_sdi_pending_n > 0) {
        const int flag = s_sdi_pending_q[0];
        s_sdi_pending_q[0] = s_sdi_pending_q[1];
        s_sdi_pending_n--;
        sdi_send_done |= (1 << flag);
    } else {
        /* 无排队记录时放开双槽，避免永久卡死 */
        sdi_send_done = 3;
    }
    pthread_mutex_unlock(&sdi_send_mutex);

    return 0;
}

/**
* @brief usr_irq_req 0
*
* @Param p
*
* @Returns
*/
static void *event_up(void *p)
{
    int event_up_fd;
    uint32_t status;
    long wait_us = 250;
    const char *wait_env = std::getenv("QTRACKER_CL_EVENT_WAIT_US");
    if (wait_env != nullptr && wait_env[0] != '\0') {
        char *end = nullptr;
        errno = 0;
        const long parsed = std::strtol(wait_env, &end, 10);
        if (errno == 0 && end != wait_env && *end == '\0'
            && (parsed == 0 || (parsed >= 50 && parsed <= 1000))) {
            wait_us = parsed;
        } else {
            printf("[CL] invalid QTRACKER_CL_EVENT_WAIT_US=%s; using 250 us (allowed: 0 or 50..1000)\n",
                   wait_env);
        }
    }
    unsigned long long poll_waits = 0;
    unsigned long long poll_timeouts = 0;
    unsigned long long timeout_ready = 0;
    unsigned long long direct_ready = 0;
    unsigned long long event_reads = 0;
    unsigned long long poll_errors = 0;

    (void)p;
    pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, nullptr);
    pthread_setcanceltype(PTHREAD_CANCEL_DEFERRED, nullptr);

    event_up_fd = open_event(DEVICE_EVENT_UP);
    if (event_up_fd < 0) {
        printf("%s: open %s error\n", __func__, DEVICE_EVENT_UP);
        return NULL;
    }
    s_event_up_fd = event_up_fd;
    /* 驱动事件把多次完成收成一个标志。醒来后在本线程立刻 DMA，
     * 并把还保持着的完成位一次读完，不再交给另一个线程。 */
    cl_try_sched_fifo(99, "event_up");
    cl_pin_this_thread(CL_CAPTURE_CPU, "event_up");
    printf("[CL] event_up 醒来后立刻 DMA\n");
    printf("[CL] event_up wait_us=%ld mode=%s\n", wait_us,
           wait_us == 0 ? "blocking_event" : "bounded_ppoll_and_status");

    /* 启动前清残留 UP 中断，避免一上来就把半帧 DMA 进来 */
    status = read_reg(IRQ_UP_STATUS);
    if (status) {
        write_reg(IRQ_UP_CLEAR, status);
        printf("[CL] event_up: cleared stale IRQ status=0x%x\n", status);
    }

    while (event_up_work)
    {
        bool woke_by_timeout = false;
        if (wait_us == 0) {
            /* Explicit rollback: preserve the original blocking event path. */
            if (read_event(event_up_fd) < 0) {
                if (!event_up_work || s_capture_shutdown) {
                    break;
                }
                continue;
            }
            ++event_reads;
        } else {
            /* An already-set hardware completion must not wait for an event. */
            status = read_reg(IRQ_UP_STATUS);
            if ((status & 0x1u) != 0) {
                ++direct_ready;
            } else {
                struct pollfd event_poll {};
                event_poll.fd = event_up_fd;
                event_poll.events = POLLIN;
                struct timespec timeout {};
                timeout.tv_nsec = wait_us * 1000L;
                ++poll_waits;
                const int poll_rc = ppoll(&event_poll, 1, &timeout, nullptr);
                if (!event_up_work || s_capture_shutdown) {
                    break;
                }
                if (poll_rc < 0) {
                    if (errno == EINTR) {
                        continue;
                    }
                    const int error = errno;
                    ++poll_errors;
                    printf("[CL] event_up ppoll failed errno=%d(%s)\n", error, strerror(error));
                    break;
                }
                if (poll_rc == 0) {
                    ++poll_timeouts;
                    woke_by_timeout = true;
                } else {
                    if ((event_poll.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                        ++poll_errors;
                        printf("[CL] event_up ppoll device error revents=0x%x\n", event_poll.revents);
                        break;
                    }
                    /* The driver read itself has no nonblocking timeout. */
                    if ((event_poll.revents & POLLIN) != 0) {
                        if (read_event(event_up_fd) < 0) {
                            if (!event_up_work || s_capture_shutdown) {
                                break;
                            }
                            continue;
                        }
                        ++event_reads;
                    }
                }
            }
        }
        if (!event_up_work || s_capture_shutdown) {
            break;
        }
        /* At most eight observed completions; timeout also checks hardware. */
        for (int n = 0; n < 8 && event_up_work && !s_capture_shutdown; ++n) {
            status = read_reg(IRQ_UP_STATUS);
            if ((status & 0x1u) == 0) {
                break;
            }
            if (woke_by_timeout) {
                ++timeout_ready;
                woke_by_timeout = false;
            }
            const uint32_t done_flag = read_reg(IRQ_UP_FLAG);
            cl_dma_ready_frame(status, done_flag);
        }
    }
    printf("[CL] event_up summary wait_us=%ld poll_waits=%llu timeouts=%llu timeout_ready=%llu "
           "direct_ready=%llu event_reads=%llu poll_errors=%llu\n",
           wait_us, poll_waits, poll_timeouts, timeout_ready, direct_ready, event_reads, poll_errors);
    /* 仅当本线程仍持有 fd 时关闭，避免与 shutdown 双 close 误关新线程的 fd */
    if (s_event_up_fd == event_up_fd) {
        s_event_up_fd = -1;
        close(event_up_fd);
    }

    return NULL;
}


/**
* @brief usr_irq_req 1 — SDI 发送完成中断（必须启动，否则 sdi_tx_sem 耗尽后卡死）
*
* @Param p
*
* @Returns
*/
static void *event_down(void *p)
{
    uint32_t status;
    int event_down_fd;

    (void)p;
    pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, nullptr);
    pthread_setcanceltype(PTHREAD_CANCEL_DEFERRED, nullptr);

    event_down_fd = open_event(DEVICE_EVENT_DOWN);
    if (event_down_fd < 0) {
        printf("%s: open %s error\n", __func__, DEVICE_EVENT_DOWN);
        return NULL;
    }
    s_event_down_fd = event_down_fd;

    /* 清掉启动前残留的 DOWN 中断，避免状态粘滞 */
    status = read_reg(IRQ_DOWN_STATUS);
    if (status) {
        write_reg(IRQ_DOWN_CLEAR, status);
        printf("[SDI] event_down: cleared stale IRQ status=0x%x\n", status);
    }

    printf("[SDI] event_down thread started (%s)\n", DEVICE_EVENT_DOWN);

    while (event_down_work)
    {
        /* read /dev/xdma0_events_1 */
        if (read_event(event_down_fd) < 0) {
            if (!event_down_work || s_capture_shutdown) {
                break;
            }
            continue;
        }
        if (!event_down_work || s_capture_shutdown) {
            break;
        }

        if (!fpgaLegacyMode()) {
            write_reg(IRQ_DOWN_CLEAR,SDI_DOWN_IRQ_MASK);
            continue;
        }
        status = read_reg(IRQ_DOWN_STATUS);

        /* Acq4V1：SDI1 下行完成在 bit1；兼容旧图 bit0 */
        if (status & SDI_DOWN_IRQ_MASK) {
            set_send_done();
            sem_post(&sdi_tx_sem);
        }
        /* clear interrupt */
        write_reg(IRQ_DOWN_CLEAR, status ? status : SDI_DOWN_IRQ_MASK);
    }

    /* 仅当本线程仍持有 fd 时关闭，避免与 shutdown 双 close */
    if (s_event_down_fd == event_down_fd) {
        s_event_down_fd = -1;
        close(event_down_fd);
    }

    return NULL;
}

static void xdma_reset(void)
{
    int gpio_reg = GPIO_REG;

    /**
    * bit[0]: 1 assert reset signal, 0 deassert
    */
    write_reg(gpio_reg, 1);
    usleep(1000);
    write_reg(gpio_reg, 0);
}

static void fpga_init(void)
{
    /* reset the lvds module */
    xdma_reset();
}

static void sem_mutex_deinit(void)
{
    int i;

    sem_destroy(&cameralink_rx_sem);
    sem_destroy(&sdi_tx_sem);

    sem_destroy(&cameralink_kfifo_sem);
    pthread_mutex_destroy(&sdi_send_mutex);

    for (i = 0; i < UART_PORT_NUM; i++) {
        sem_destroy(&uart_kfifo_sem[i]);
    }
    for (i = 0; i < UART_EXT_PORT_NUM; i++) {
        sem_destroy(&uart_ext_kfifo_sem[i]);
    }

    pthread_mutex_destroy(&sdi_write_mutex);
}

static int kfifos_init()
{
    int i;
    int ret = 0;

    for (i = 0; i < UART_PORT_NUM; i++)
    {
        /*The third parameter is not used*/
        ret = kfifo_alloc(&uart_recv_fifo[i], UART_KFIFO_SIZE, 0);
        if (ret != 0) {
            printf("%s uart kfifo init failed\n",__func__);
            return -1;
        }

    }

    for (i = 0; i < UART_EXT_PORT_NUM; i++)
    {
        ret = kfifo_alloc(&uart_ext_recv_fifo[i], UART_KFIFO_SIZE, 0);
        if (ret != 0) {
            printf("%s uart ext kfifo init failed\n", __func__);
            return -1;
        }
    }

    return 0;
}



static void kfifos_deinit(void)
{
    int i;

    for (i = 0; i < UART_PORT_NUM; i++)
    {
        kfifo_free(&uart_recv_fifo[i]);
    }
    for (i = 0; i < UART_EXT_PORT_NUM; i++)
    {
        kfifo_free(&uart_ext_recv_fifo[i]);
    }

    if (s_image_inited) {
        cl_slot_free_all();
        cl_unlock_cam_fifo();
        kfifo_free(&cameralink_recv_fifo);
        s_image_inited = false;
    }
}

/* map the fpga regs in usersapce */
static int fpga_regs_map_init(void)
{
    int reg_fd;

    // pcie bar0
    reg_fd = open_control(DEVICE_REG);
    if (reg_fd < 0) {
        printf("%s: open %s error\n", __func__, DEVICE_REG);
        return -1;
    }

    reg_base = mmap_control(reg_fd, PCIE_BAR0_SIZE);
    if (!reg_base) {
        printf("%s: mmap_control error\n", __func__);
        close(reg_fd);
        return -1;
    }

    return 0;

}

static void cam_image_mem_init(uint32_t cam_ping_start_addr, uint32_t cam_ping_end_addr, uint32_t cam_pong_start_addr, uint32_t cam_pong_end_addr)
{
    write_reg(CAMERALINK_PING_START_REG, cam_ping_start_addr);
    write_reg(CAMERALINK_PING_END_REG, cam_ping_end_addr);
    write_reg(CAMERALINK_PONG_START_REG, cam_pong_start_addr);
    write_reg(CAMERALINK_PONG_END_REG, cam_pong_end_addr);
}

static void sdi_image_mem_init(uint32_t sdi_ping_start_addr, uint32_t sdi_ping_end_addr, uint32_t sdi_pong_start_addr, uint32_t sdi_pong_end_addr)
{
    write_reg(SDI_PING_START_REG, sdi_ping_start_addr);
    write_reg(SDI_PING_END_REG, sdi_ping_end_addr);
    write_reg(SDI_PONG_START_REG, sdi_pong_start_addr);
    write_reg(SDI_PONG_END_REG, sdi_pong_end_addr);
}

static void cameralink_size_set(uint32_t cam_image_size)
{
    write_reg(CAMERALINK_IMAGE_SIZE_REG, (cam_image_size/1024));
}

static void sdi_size_set(uint32_t sdi_image_size)
{
    write_reg(SDI_IMAGE_SIZE_REG, (sdi_image_size/1024));
}

static void cameralink_mode_set(uint32_t mode)
{
    write_reg(CAMERALINK_MODE_REG, mode);
}

static void cameralink_param_set(uint32_t taps, uint32_t bits)
{
    write_reg(CAMERALINK_PARAM_REG, ((bits << 16) | taps));
}

static void cameralink_format_set(uint32_t width, uint32_t height)
{
    write_reg(CAMERALINK_IMAGE_FORMAT_REG, ((height <<16) | width));
}

int xdma_sdi_output_enabled(void)
{
    /* 默认开。QTRACKER_SDI=0/n/f 时只采集 CameraLink，不占 SDI 的 DDR 口。 */
    const char *e = std::getenv("QTRACKER_SDI");
    if (e == nullptr || e[0] == '\0') {
        return 1;
    }
    if (e[0] == '0' || e[0] == 'n' || e[0] == 'N' || e[0] == 'f' || e[0] == 'F') {
        return 0;
    }
    return 1;
}

static void image_port_enable(void)
{
    int val;

    val = read_reg(GPIO_REG);
    val |= CAMERALINK_PORT_ENABLE;
    /* 旧软件曾把 0x4 当 SDI；Acq4V1 上 0x4 是 CL 下行，必须清掉 */
    if (!fpgaLegacyMode()) val &= ~CAMERALINK_DOWN_ENABLE;
    if (xdma_sdi_output_enabled() && fpgaLegacyMode()) {
        val |= SDI_PORT_ENABLE; /* SDI1 下行 0x10 */
    } else {
        val &= ~SDI_PORT_ENABLE;
    }
    write_reg(GPIO_REG, val);
    printf("[SDI] profile=%s enabled=%d output=%u gpio=0x%x output_mask=0x%x CL-input=on\n",
        fpgaLegacyMode()?"legacy":"acq4",xdma_sdi_output_enabled(),fpgaOutputChannel(),val,fpgaOutputGpio());
}

void image_port_disable(void)
{
    int val;

    val = read_reg(GPIO_REG);
    val &= ~(CAMERALINK_PORT_ENABLE | SDI_PORT_ENABLE);
    write_reg(GPIO_REG, val);
}


/**
 * @brief image_init
 *
 */
int image_init(uint32_t width, uint32_t height, uint32_t taps, uint32_t bits, uint32_t mode, uint32_t image_kfifo_num)
{

    int ret = 0;

    if (s_image_inited) {
        image_deinit();
    }

    s_capture_shutdown = 0;

    if (s_xdma_app_initialized) {
        if (image_capture_sem_reset() != 0) {
            printf("%s: image_capture_sem_reset error\n", __func__);
            return -1;
        }
        frame_in_kfifo = 0;
        frame_out_kfifo = 0;
        CaptureFpsMeter::instance().reset();
        fpga_init();
    }

    if (mode != 0 && mode != 1 && mode != 2) {
        printf("%s cameralink mode set error, only 0(base) or 2(full)\n", __func__);
        return -1;
    }
    // Calculate the size of the image
    bytes_per_pixel = (bits == 8 ? 1 : 2);
    taps_per_pixel = (taps == 3 ? 3 : 1);
    // CameraLink：可含 RGB×3（taps=3）
    cam_image_size = width * height * bytes_per_pixel * taps_per_pixel;
    // SDI：固定头文件分辨率的 YUYV（2 字节/像素），禁止乘 taps
    sdi_image_size = SDI_IMAGE_BYTES;

    kfifo_size = image_kfifo_num*cam_image_size;

    // The third parameter is not used
    ret = kfifo_alloc(&cameralink_recv_fifo, kfifo_size, 0);
    if (ret != 0) {
        printf("%s cameralink kfifo init failed\n", __func__);
        return -1;
    }
    {
        void *p = cameralink_recv_fifo.myfifo.data;
        const size_t bytes =
            static_cast<size_t>(cameralink_recv_fifo.myfifo.mask + 1u) *
            static_cast<size_t>(cameralink_recv_fifo.myfifo.esize);
        /* 拷贝线程往这里写。页被换出时会拖住 DMA 缓冲的归还。 */
        cl_lock_region(p, bytes, "kfifo");
        printf("[CL] 队列缓冲已锁进内存，%zu 字节\n", bytes);
    }

    if (cl_slot_alloc(cam_image_size) != 0) {
        printf("%s cameralink receive buff malloc failed\n", __func__);
        cl_unlock_cam_fifo();
        kfifo_free(&cameralink_recv_fifo);
        return -1;
    }

    // Calculate the address of the image
    cam_ping_start_addr = CAMERALINK_PING_START_ADDR;
    cam_ping_end_addr = cam_ping_start_addr + cam_image_size;
    cam_pong_start_addr = CAMERALINK_PONG_START_ADDR;
    cam_pong_end_addr = cam_pong_start_addr + cam_image_size;
    /* Acq4V1：SDI1 下行 DDR 0x18000000 / 0x19000000（16MB 乒乓） */
    sdi_ping_start_addr = SDI_PING_START_ADDR;
    sdi_ping_end_addr = sdi_ping_start_addr + sdi_image_size;
    sdi_pong_start_addr = SDI_PONG_START_ADDR;
    sdi_pong_end_addr = sdi_pong_start_addr + sdi_image_size;

    cam_image_mem_init(cam_ping_start_addr, cam_ping_end_addr, cam_pong_start_addr, cam_pong_end_addr);
    sdi_image_mem_init(sdi_ping_start_addr, sdi_ping_end_addr, sdi_pong_start_addr, sdi_pong_end_addr);

    cameralink_size_set(cam_image_size);
    sdi_size_set(sdi_image_size);
    /* SDI1 下行：1920×1080，8bit×3tap RGB888（与 DDR 帧长一致） */
    if (!fpgaLegacyMode()) {
        write_reg(SDI_IMAGE_FORMAT_REG, ((uint32_t)SDI_IMAGE_HEIGHT << 16) | (uint32_t)SDI_IMAGE_WIDTH);
        write_reg(SDI_IMAGE_PARAM_REG, (8u << 16) | 3u);
    }
    printf("[FPGA-PROFILE] %s output=%u base=0x%x DDR=0x%x GPIO=0x%x bytes=%u event=%s\n",
        fpgaLegacyMode()?"legacy CL-down":"acq4 independent SDI", fpgaOutputChannel(), fpgaOutputBase(),
        fpgaOutputDdr(), fpgaOutputGpio(), sdi_image_size, fpgaOutputEvent());

    cameralink_mode_set(mode);
    cameralink_format_set(width, height);
    cameralink_param_set(taps, bits);

    /* 关键：此处绝不 image_port_enable。必须等 event 线程阻塞在 read 后再 arm。 */
    s_frames_to_drop = 10;
    s_capture_armed = 0;

    cl_reg_setup(cam_image_size);
    printf("[SDI] image_init: cam=%ux%u taps=%u -> cam_bytes=%u, sdi=%dx%d video_bytes=%u (port deferred)\n",
           width, height, taps, cam_image_size, SDI_IMAGE_WIDTH, SDI_IMAGE_HEIGHT, sdi_image_size);

    s_last_width = width;
    s_last_height = height;
    s_last_taps = taps;
    s_last_bits = bits;
    s_last_mode = mode;
    s_last_kfifo_num = image_kfifo_num;
    s_image_inited = true;
    return 0;
}

static void image_deinit(void)
{
    if (!s_image_inited) {
        return;
    }
    image_port_disable();
    cl_reg_release();
    cl_slot_free_all();
    cl_unlock_cam_fifo();
    kfifo_free(&cameralink_recv_fifo);
    s_image_inited = false;
}

void xdma_wakeup_cameralink_readers(void)
{
    for (int i = 0; i < 16; ++i) {
        sem_post(&cameralink_rx_sem);
        sem_post(&cameralink_kfifo_sem);
    }
}

static void drain_cameralink_kfifo(void)
{
    char trash[4096];

    if (!s_image_inited) {
        return;
    }
    while (kfifo_len(&cameralink_recv_fifo) > 0) {
        kfifo_out(&cameralink_recv_fifo, trash, sizeof(trash));
    }
}

void xdma_capture_request_pause(void)
{
    if (!s_image_inited) {
        return;
    }

    if (!s_capture_paused) {
        printf("%s: pause FPGA CameraLink capture\n", __func__);
    }
    s_capture_armed = 0;
    ++s_capture_epoch;
    s_capture_paused = 1;
    image_port_disable();
    clear_pending_image_irqs();
    /* only wake SDI writers once per pause cycle */
    if (!s_sdi_wake_posted) {
        s_sdi_wake_posted = 1;
        for (int i = 0; i < 4; ++i) {
            sem_post(&sdi_tx_sem);
        }
    }
    xdma_wakeup_cameralink_readers();
}

void xdma_wakeup_sdi_writers(void)
{
    if (!s_xdma_app_initialized) {
        return;
    }
    for (int i = 0; i < 4; ++i) {
        sem_post(&sdi_tx_sem);
    }
}

int xdma_capture_resume(uint32_t width, uint32_t height, uint32_t taps, uint32_t bits,
                        uint32_t mode, uint32_t image_kfifo_num)
{
    if (!s_xdma_app_initialized || !s_image_inited || !s_image_worker_threads_started) {
        return -1;
    }
    if (s_capture_shutdown || s_workers_unclean) {
        return -1;
    }
    if (width != s_last_width || height != s_last_height || taps != s_last_taps
        || bits != s_last_bits || mode != s_last_mode || image_kfifo_num != s_last_kfifo_num) {
        return -1;
    }

    /*
     * 热恢复禁止 sem_destroy：event / 读帧线程可能正堵在 sem_timedwait 上。
     * 只排空计数，再走和冷启动一样的「复位写指针 → 重写地址 → 清中断 → 再开端口」。
     * 复位很短，不会把线程拆掉，所以切换仍然快，但不会从半帧接着写。
     */
    drain_semaphore(&cameralink_rx_sem);
    drain_semaphore(&cameralink_kfifo_sem);
    drain_cameralink_kfifo();
    frame_in_kfifo = 0;
    frame_out_kfifo = 0;
    CaptureFpsMeter::instance().reset();
    sdi_tx_handshake_reset();
    s_sdi_wake_posted = 0;
    return xdma_capture_arm_port();
}

int xdma_capture_prepare_start(uint32_t width, uint32_t height, uint32_t taps, uint32_t bits,
                               uint32_t mode, uint32_t image_kfifo_num)
{
    /*
     * 分辨率没变且工作线程还在：热恢复。
     * 线程一直在读中断，驱动里不会堆积旧事件，所以不会再出现越开帧率越高。
     * 只有第一次，或线程已经拆掉时，才冷启动。
     */
    if (xdma_capture_resume(width, height, taps, bits, mode, image_kfifo_num) == 0) {
        printf("%s: warm resume armed\n", __func__);
        return 0;
    }

    if (s_image_worker_threads_started || s_image_inited) {
        xdma_capture_request_shutdown();
        xdma_capture_finalize_shutdown();
    }
    if (s_workers_unclean) {
        printf("%s: workers unclean after stop, refuse start (reset FPGA/app)\n", __func__);
        return -1;
    }

    if (image_init(width, height, taps, bits, mode, image_kfifo_num) != 0) {
        printf("%s: image_init error\n", __func__);
        return -1;
    }
    xdma_event_init();
    if (!s_image_worker_threads_started) {
        printf("%s: xdma_event_init failed to start workers\n", __func__);
        image_deinit();
        return -1;
    }
    if (xdma_capture_arm_port() != 0) {
        printf("%s: arm_port error\n", __func__);
        xdma_capture_stop();
        return -1;
    }
    printf("%s: cold start armed\n", __func__);
    return 0;
}

void xdma_capture_request_shutdown(void)
{
    if (!s_image_worker_threads_started && !s_image_inited) {
        if (s_xdma_app_initialized && reg_base) {
            image_port_disable();
        }
        return;
    }

    printf("%s: request FPGA CameraLink shutdown\n", __func__);
    s_capture_armed = 0;
    ++s_capture_epoch;
    s_capture_paused = 0;
    s_capture_shutdown = 1;
    image_port_disable();
    clear_pending_image_irqs();

    event_up_work = 0;
    event_down_work = 0;
    cameralink_recv_work = 0;
    s_cl_copy_work = 0;
    pthread_cond_broadcast(&s_cl_slot_cv);

    if (s_event_up_fd >= 0) {
        int fd = s_event_up_fd;
        s_event_up_fd = -1;
        close(fd);
    }
    if (s_event_down_fd >= 0) {
        int fd = s_event_down_fd;
        s_event_down_fd = -1;
        close(fd);
    }
    /* 唤醒可能堵在 sdi_write→sem_wait 的发送线程 */
    for (int i = 0; i < 8; ++i) {
        sem_post(&sdi_tx_sem);
    }
    xdma_wakeup_cameralink_readers();
}

void xdma_capture_finalize_shutdown(void)
{
    int join_fail = 0;

    if (s_image_worker_threads_started) {
        if (join_capture_thread(event_up_thread, "event_up") != 0) {
            printf("%s: event_up still running\n", __func__);
            join_fail = 1;
        }
        if (join_capture_thread(event_down_thread, "event_down") != 0) {
            printf("%s: event_down still running\n", __func__);
            join_fail = 1;
        }
        if (join_capture_thread(cameralink_recv_thread, "cameralink_recv") != 0) {
            printf("%s: cameralink_recv still running\n", __func__);
            join_fail = 1;
        }
        if (s_cl_copy_started) {
            if (join_capture_thread(s_cl_copy_thread, "cl_copy") != 0) {
                printf("%s: cl_copy still running\n", __func__);
                join_fail = 1;
            } else {
                s_cl_copy_started = false;
            }
        }
        if (join_fail) {
            /* 绝不假装线程已死再起新线程——那是帧率翻倍的根因 */
            s_workers_unclean = true;
            printf("%s: workers unclean, keep started=1 to block re-create\n", __func__);
        } else {
            s_image_worker_threads_started = false;
            s_workers_unclean = false;
        }
    }

    drain_semaphore(&cameralink_rx_sem);
    drain_semaphore(&cameralink_kfifo_sem);
    frame_in_kfifo = 0;
    frame_out_kfifo = 0;
    CaptureFpsMeter::instance().reset();
    s_capture_armed = 0;

    if (!s_workers_unclean) {
        image_deinit();
        event_up_work = 1;
        event_down_work = 1;
        cameralink_recv_work = 1;
        s_capture_shutdown = 0;
        s_capture_paused = 0;
    }
}

void xdma_capture_stop(void)
{
    xdma_capture_request_shutdown();
    xdma_capture_finalize_shutdown();
}

/**
 * @brief xdma_app_init
 *
 * @return
 *   0 on success; -1 on error.
 */
int xdma_app_init(void)
{
    if (s_xdma_app_initialized) {
        return 0;
    }

    char *device_h2c = DEVICE_H2C;
    char *device_c2h = DEVICE_C2H;

    /* open h2c device(/dev/xdma0_h2c_0) */
    h2c_fd = open(device_h2c, O_RDWR | O_NONBLOCK);
    if (h2c_fd < 0) {
        printf("%s : open %s error\n", __func__, device_h2c);
        return -1;
    }
    /* open c2h device(/dev/xdma0_c2h_0) */
    c2h_fd= open(device_c2h, O_RDWR | O_NONBLOCK);
    if (c2h_fd < 0) {
        printf("%s : open %s error\n", __func__, device_c2h);
        return -1;
    }
    if (uart_sem_init() != 0) {
        printf("%s uart_sem_init error\n", __func__);
        return -1;
    }
    if (image_sem_init() != 0) {
        printf("%s sdi_sem_init error\n", __func__);
        return -1;
    }
    if (sdi_mutex_init() != 0) {
        printf("%s sdi_sem_init error\n", __func__);
        return -1;
    }
    if (fpga_regs_map_init() != 0) {
        printf("%s fpga_reg_map_init error\n", __func__);
        return -1;
    }
    if (kfifos_init() != 0) {
        printf("%s fpga_reg_map_init error\n", __func__);
        return -1;
    }

    fpga_init();

    s_xdma_app_initialized = true;
    return 0;
}

int uart_recv_thread_ensure(void)
{
    if (s_uart_recv_thread_started) {
        return 0;
    }
    if (!s_xdma_app_initialized) {
        if (xdma_app_init() != 0) {
            return -1;
        }
    }
    uart_recv_work = 1;
    if (pthread_create(&uart_recv_thread, NULL, uart_recv, NULL) != 0) {
        printf("%s: pthread_create uart_recv error\n", __func__);
        return -1;
    }
    s_uart_recv_thread_started = true;
    return 0;
}

void xdma_event_init(void)
{
    if (uart_recv_thread_ensure() != 0) {
        printf("%s: uart_recv_thread_ensure error\n", __func__);
    }
    if (s_workers_unclean) {
        printf("%s: refuse create — previous workers unclean\n", __func__);
        return;
    }
    if (s_image_worker_threads_started) {
        printf("%s: image workers already started\n", __func__);
        return;
    }
    s_capture_shutdown = 0;
    s_capture_armed = 0;
    /* 先把中断和已有线程从采集核挪开，再拉起 event_up / cl_dma，它们会把自己绑回去。 */
    cl_pin_xdma_irq();
    cl_move_threads_off_capture_cpu();
    event_up_work = 1;
    event_down_work = 1;
    if (pthread_create(&event_up_thread, NULL, event_up, NULL) != 0) {
        printf("%s: pthread_create event_up error\n", __func__);
        return;
    }
    /* SDI 完成中断：不启动则 sdi_tx_sem 用尽后监视器只出一两帧就卡死 */
    if (pthread_create(&event_down_thread, NULL, event_down, NULL) != 0) {
        printf("%s: pthread_create event_down error\n", __func__);
        event_up_work = 0;
        if (s_event_up_fd >= 0) {
            int fd = s_event_up_fd;
            s_event_up_fd = -1;
            close(fd);
        }
        join_capture_thread(event_up_thread, "event_up");
        return;
    }
    cameralink_recv_work = 1;
    s_cl_copy_work = 1;
    if (!s_cl_copy_started) {
        if (pthread_create(&s_cl_copy_thread, NULL, cl_copy_thread_fn, NULL) != 0) {
            printf("%s: pthread_create cl_copy error\n", __func__);
            s_cl_copy_work = 0;
            event_up_work = 0;
            event_down_work = 0;
            if (s_event_up_fd >= 0) {
                int fd = s_event_up_fd;
                s_event_up_fd = -1;
                close(fd);
            }
            if (s_event_down_fd >= 0) {
                int fd = s_event_down_fd;
                s_event_down_fd = -1;
                close(fd);
            }
            join_capture_thread(event_up_thread, "event_up");
            join_capture_thread(event_down_thread, "event_down");
            return;
        }
        s_cl_copy_started = true;
    }
    if (pthread_create(&cameralink_recv_thread, NULL, cameralink_recv, NULL) != 0) {
        printf("%s: pthread_create cameralink_recv error\n", __func__);
        event_up_work = 0;
        event_down_work = 0;
        if (s_event_up_fd >= 0) {
            int fd = s_event_up_fd;
            s_event_up_fd = -1;
            close(fd);
        }
        if (s_event_down_fd >= 0) {
            int fd = s_event_down_fd;
            s_event_down_fd = -1;
            close(fd);
        }
        join_capture_thread(event_up_thread, "event_up");
        join_capture_thread(event_down_thread, "event_down");
        s_cl_copy_work = 0;
        pthread_cond_broadcast(&s_cl_slot_cv);
        if (s_cl_copy_started) {
            join_capture_thread(s_cl_copy_thread, "cl_copy");
            s_cl_copy_started = false;
        }
        return;
    }
    s_image_worker_threads_started = true;
}

void xdma_app_stop(void)
{
    printf("%s %d\n", __func__, __LINE__);
    xdma_capture_stop();
    /* 进程退出时清掉本程序可能打开的图像口：CL 上下行、两路 SDI 下行、FPGA 发生器。
     * 采集暂停只走 image_port_disable，不会进到这里。 */
    if (s_xdma_app_initialized && reg_base) {
        int val = read_reg(GPIO_REG);
        val &= ~(CAMERALINK_PORT_ENABLE | CAMERALINK_DOWN_ENABLE | 0x10 | 0x40
                 | 0x800 | 0x1000 | 0x2000 | UART_PORT_ENABLE);
        write_reg(GPIO_REG, val);
    }

    if (s_uart_recv_thread_started) {
        uart_recv_work = 0;
        pthread_join(uart_recv_thread, NULL);
        s_uart_recv_thread_started = false;
        uart_recv_work = 1;
    }
    if (!s_xdma_app_initialized) {
        return;
    }
    uart_disable();
    sem_mutex_deinit();
    kfifos_deinit();
    /* free the fpga regs of mmap */
    if (reg_base)
        munmap(reg_base, PCIE_BAR0_SIZE);
    /* close the fds */
    if (reg_fd)
        close(reg_fd);
    if (h2c_fd)
        close(h2c_fd);
    cl_reg_release();
    if (c2h_fd)
        close(c2h_fd);
    h2c_fd = -1;
    c2h_fd = -1;
    reg_fd = 0;
    s_xdma_app_initialized = false;
    printf("%s %d\n", __func__, __LINE__);
}

extern int getRevFifo_count(){
    return frame_in_kfifo;
}

extern uint32_t xdma_cl_fifo_in_total(void)
{
    return s_cl_fifo_in.load(std::memory_order_relaxed);
}

extern uint32_t xdma_cl_fifo_drop_total(void)
{
    return s_cl_fifo_drop.load(std::memory_order_relaxed);
}
