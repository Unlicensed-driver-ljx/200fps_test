#ifndef SDI_PREVIEW_SDI_REGS_H
#define SDI_PREVIEW_SDI_REGS_H

#include <cstdint>

/** 四通道寄存器图（Acq4V1）：用户 BAR 内偏移，不是 0x44A* 物理绝对地址。 */
namespace SdiRegs {

constexpr uint32_t kBarSize = 0x100000;

constexpr uint32_t kGpio = 0x60000;
constexpr uint32_t kIrqEnable = 0x50000;
constexpr uint32_t kIrqUpClear = 0x50004;
constexpr uint32_t kIrqUpFlag = 0x5000C;

constexpr uint32_t kSdi1Base = 0x10000;
constexpr uint32_t kSdi2Base = 0x20000;

constexpr uint32_t kUpPingStart = 0x00;
constexpr uint32_t kUpPingEnd = 0x04;
constexpr uint32_t kUpPongStart = 0x08;
constexpr uint32_t kUpPongEnd = 0x0C;
constexpr uint32_t kUpDmaKb = 0x28;
constexpr uint32_t kMode = 0x30;
constexpr uint32_t kFormat = 0x34;
constexpr uint32_t kParam = 0x38;

constexpr uint32_t kSdi1Ddr = 0x10000000u;
constexpr uint32_t kSdi2Ddr = 0x20000000u;
constexpr uint32_t kSdi1DdrDown = 0x18000000u;
constexpr uint32_t kSdi2DdrDown = 0x28000000u;

constexpr uint32_t kDnPingStart = 0x10;
constexpr uint32_t kDnPingEnd = 0x14;
constexpr uint32_t kDnPongStart = 0x18;
constexpr uint32_t kDnPongEnd = 0x1C;
constexpr uint32_t kDnPingDone = 0x20;
constexpr uint32_t kDnPongDone = 0x24;
constexpr uint32_t kDnDmaKb = 0x2C;

constexpr uint32_t kSdi1GpioUp = 0x08u;    // bit3
constexpr uint32_t kSdi2GpioUp = 0x20u;    // bit5
constexpr uint32_t kSdi1GpioDown = 0x10u;  // bit4
constexpr uint32_t kSdi2GpioDown = 0x40u;  // bit6

constexpr uint32_t kSdi1IrqBit = 1u;
constexpr uint32_t kSdi2IrqBit = 2u;

constexpr unsigned kSdi1Event = 2u;      // /dev/xdma0_events_2 上行
constexpr unsigned kSdi2Event = 4u;      // /dev/xdma0_events_4 上行
constexpr unsigned kSdi1EventDown = 3u;  // /dev/xdma0_events_3 下行
constexpr unsigned kSdi2EventDown = 5u;  // /dev/xdma0_events_5 下行

}  // namespace SdiRegs

#endif
