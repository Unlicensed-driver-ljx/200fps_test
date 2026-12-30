#include "Camera/capture_only.h"

// 小程序入口。只调用采集主函数，不创建跟踪界面。
// 调用关系：main -> qtracker_capture_only_main -> capture_proc -> 取帧线程。
// 取帧线程每来一帧调用 qtracker_capture_only_frame，主线程再把画面画到窗口。
int main(int argc, char **argv)
{
    return qtracker_capture_only_main(argc, argv);
}
