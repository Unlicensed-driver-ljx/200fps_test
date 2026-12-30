//#ifndef XDMA_APP_EXTERNAL_H
//#define XDMA_APP_EXTERNAL_H


#ifndef __XDMA_APP_EXTERNAL__
#define __XDMA_APP_EXTERNAL__
#include "FpgaProfile.h"

// 0x0: base
// 0x2: full
#define CAMERALINK_IMAGE_MODE 0x0

// taps(1,2,3,4,8)
// bits(8,10.12,14,16)
// for test 8bit 3taps
#define CAMERALINK_IMAGE_TAPS 3
#define CAMERALINK_IMAGE_BITS 8

// input: rgb888（采集侧宽高；运行时以 GetCameraParam / GlobalParameter 为准）
#define CAMERALINK_IMAGE_WIDTH      1920
#define CAMERALINK_IMAGE_HEIGHT     1080

// output: yuyv422 8bit（HD-SDI 固定分辨率；与 CameraLink taps 无关）
#define SDI_IMAGE_WIDTH     1920
#define SDI_IMAGE_HEIGHT    1080
/* SDI下行固定YUYV422，每像素2字节；上行RGB888的bits/taps不代表下行打包格式。 */
#define SDI_IMAGE_BYTES     fpgaOutputFrameBytes()
/**
* cameralink recv: 4 frames of data are cached, and if there is not enough space,
* the read frames are discarded
*/
#define CAMERALINK_IMAGE_KFIFO_NUM   4

// image moudle
extern int xdma_app_init(void);
extern int image_init(uint32_t width, uint32_t height, uint32_t taps, uint32_t bits, uint32_t mode, uint32_t image_kfifo_num);
extern void xdma_event_init(void);
/** 仅停止 CameraLink 采图线程并关闭 FPGA 图像口（保留 XDMA/UART，串口 tab 仍可用） */
extern void xdma_capture_stop(void);
/** 第一阶段：置停止标志、关 FPGA 口、唤醒阻塞读（不 join） */
extern void xdma_capture_request_shutdown(void);
/** 暂停采图（保留 FPGA 工作线程，用于快速重启） */
extern void xdma_capture_request_pause(void);
/** 热恢复采图（分辨率未变且工作线程仍在）；0 成功，-1 需完整 image_init */
extern int xdma_capture_resume(uint32_t width, uint32_t height, uint32_t taps, uint32_t bits, uint32_t mode, uint32_t image_kfifo_num);
/** 开始采图前准备：优先热恢复，否则完整 image_init + event_init；0 成功 */
extern int xdma_capture_prepare_start(uint32_t width, uint32_t height, uint32_t taps, uint32_t bits, uint32_t mode, uint32_t image_kfifo_num);
/** 第二阶段：join 采图 pthread 并释放 image 缓冲（须在 test 读线程退出后调用） */
extern void xdma_capture_finalize_shutdown(void);
/** 唤醒阻塞在 cameralink kfifo / rx 信号量上的读线程，供停止采图时退出 */
extern void xdma_wakeup_cameralink_readers(void);
/**
 * SDI 输出开关。环境变量 QTRACKER_SDI=0 关闭。
 * 调用者：image_port_enable（FPGA 口）、capture_proc（H2C 送图线程）。
 * 返回 1 开，0 关。
 */
extern int xdma_sdi_output_enabled(void);
/** 唤醒堵在 sdi_write→sem_wait 的发送线程 */
extern void xdma_wakeup_sdi_writers(void);
extern void xdma_app_stop(void);
extern int sdi_write(uint8_t *buf, uint32_t count);
extern int cameralink_read(uint8_t *buf, uint32_t count);

// uart module
extern int uart_port_init(uint32_t uart_num, uint32_t baundrate);
/**
 * 丢掉这个口已经收到、但界面还没取走的字节。
 * 打开串口和点「清除接收」时调用。插拔线产生的多余字节、上一包留在
 * FPGA 缓存里的尾巴，都会从这里清掉，避免下一包前面多出旧数据。
 * baud 不为 0 时，清完后按这个波特率再写一次分频。
 */
extern int uart_rx_flush(uint32_t uart_num, uint32_t baud);
/** 确保 uart_recv 后台线程运行（不采图也可收 FPGA 串口）；0 成功 */
extern int uart_recv_thread_ensure(void);
extern int uart_read(uint32_t uart_num, char *buf, uint32_t count);
extern int uart_write(uint32_t uart_num, char *buf, uint32_t count);
extern int getRevFifo_count();
/** 界面线程调用：大约每 2 秒打印一行采集统计。不要在采集线程里调用。 */
extern void xdma_cl_stats_tick(void);
/** 累计：成功入 kfifo / kfifo 溢出丢弃（用于丢帧审计） */
extern uint32_t xdma_cl_fifo_in_total(void);
extern uint32_t xdma_cl_fifo_drop_total(void);
/** Read-only capture audit accessors; worker cleanliness is checked after joins. */
extern int xdma_cl_counter_location(uint32_t *offset);
extern int xdma_capture_workers_clean(void);
extern uint32_t xdma_cl_dma_fail_total(void);
extern uint32_t xdma_cl_dma_us_peak(void);
extern int xdma_cl_reg_on(void);
extern uint32_t xdma_cl_reg_copy_us_peak(void);
/** 非阻塞读取：直接从 kfifo 取已有数据，不等待信号量，返回实际读取字节数 */
extern int uart_read_nonblock(uint32_t uart_num, char *buf, uint32_t count);

// sync module
extern void sync_module_disable(void);
extern void sync_module_enable(void);
extern void sync_duty_out_set(double time_in_seconds);
extern void sync_freq_out_set(int freq);
extern void sync_out_polarity_sel(int polarity);
extern void sync_input_polarity_sel(int polarity);

// central crosshair
extern void central_crosshair_set(int flag);
extern void central_crosshair_pos_set(int row, int col);
extern void central_crosshair_len_set(int len);

// target crosshair
extern void target_crosshair_set(int crosshair_num, int flag);
extern void target_crosshair_pos_set(int crosshair_num, int row, int col);
extern void target_crosshair_len_set(int crosshair_num, int len);

// character display
extern void character_data_set(int char_num, int flag, int char_size, uint8_t *buf);
extern void character_data_position_set(int col, int row, int flag);
extern void character_data_space_set(int char_space, int flag);
extern void character_data_size_set(int width, int height);
extern void character_data_set_complete();

#endif

