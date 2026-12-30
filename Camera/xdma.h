#ifndef XDMA_H
#define XDMA_H

#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <getopt.h>
#include <memory.h>
#include <stdlib.h>
#include <pthread.h>
#include <stdio.h>
#include <stdint.h>
#include <signal.h>
#include "xdma_app_external.h"

#include <QObject>
#include "camerabase.h"
#include "opencv2/opencv.hpp"
#include "opencv2/core.hpp"
#include "Tool/GlobalParameter.h"

#define CAMERALINK_RECV_TEST
#define SDI_SEND_TEST
#define UART_SEND_TEST
#define UART_RECV_TEST

void init_lookup_tables();
int capture_proc();
void closecameralink_recv();
void reset_cameralink_frame_state();
void GetCameraParam(uint32_t Width, uint32_t Height, uint32_t Taps, uint32_t Bits, uint32_t Mode, uint32_t Num);
uint8_t *outputMat();
int outputImageState();

#endif // XDMA_H
