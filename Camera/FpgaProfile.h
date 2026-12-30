#pragma once
#include <cstdlib>
#include <cstring>
#include <cstdint>
inline bool fpgaLegacyMode() {
    static const bool value = [] { const char* p = std::getenv("QTRACKER_FPGA_PROFILE"); return p && std::strcmp(p, "legacy") == 0; }();
    return value;
}
inline unsigned fpgaOutputChannel() {
    const char* p = std::getenv("QTRACKER_SDI_OUTPUT"); return p && std::strcmp(p, "2") == 0 ? 2u : 1u;
}
inline uint32_t fpgaOutputBase() { return fpgaLegacyMode() ? 0u : fpgaOutputChannel() * 0x10000u; }
inline uint32_t fpgaOutputDdr() { return fpgaLegacyMode() ? 0x08000000u : fpgaOutputChannel() * 0x10000000u + 0x08000000u; }
inline uint32_t fpgaOutputGpio() { return fpgaLegacyMode() ? 4u : 1u << (2u + 2u * fpgaOutputChannel()); }
inline uint32_t fpgaOutputIrq() { return fpgaLegacyMode() ? 1u : 1u << fpgaOutputChannel(); }
inline const char* fpgaOutputEvent() { return fpgaLegacyMode() ? "/dev/xdma0_events_1" : fpgaOutputChannel() == 2 ? "/dev/xdma0_events_5" : "/dev/xdma0_events_3"; }
inline uint32_t fpgaOutputFrameBytes() { return 1920u * 1080u * 2u; }
