#ifndef QTRACKER_CAPTURE_ONLY_H
#define QTRACKER_CAPTURE_ONLY_H

#include <stdint.h>

// Call from main before QApplication, logging setup, or application singletons.
int qtracker_capture_only_main(int argc, char **argv);
bool qtracker_capture_only_active();
// The existing single CameraLink consumer calls this after a complete FIFO read.
void qtracker_capture_only_frame(const uint8_t *data, uint32_t bytes);

#endif
