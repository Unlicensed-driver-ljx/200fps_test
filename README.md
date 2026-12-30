# 200fps_test

实时系统下 CameraLink 采集不丢帧测试程序。FPGA 模拟相机，当前实机参数为 **512×512、16bit、1 tap、约 200 fps**。

本仓库是独立小程序 `cl_preview`，只做采集和帧序号审计，不包含跟踪、地图、网络和模型。

## 环境

- 主机：RK3588 / OrangePi 5 Plus
- 系统：银河麒麟嵌入式 Linux
- 驱动：`xdma` 版本 `2025.2.0-g4040p2-shanhai`，`poll_mode=1`
- 依赖：Qt5、OpenCV core/imgproc、Python3

启动脚本不会替换硬件驱动。驱动版本或 `poll_mode` 不对时会直接退出。

## 编译

```bash
bash build.sh
```

生成文件：`build/cl_preview`

## 运行

测 10000 帧是否连续：

```bash
sudo bash run.sh --frames 10000 --timeout 100 --csv /tmp/new-frames.csv
python3 tools/verify_capture_csv.py /tmp/new-frames.csv 10000
```

CSV 必须是事先不存在的新文件。已有采集占用 XDMA 时，脚本会拒绝再开一份。

连续采集，按 `Ctrl+C` 停止：

```bash
sudo bash run.sh
```

开窗口预览：

```bash
sudo bash run.sh --preview
```

`--frames N` 最大 1000000。更长的测试用连续模式加 `--timeout`。

## 判定规则

程序按帧内 16 位序号检查：

- 相邻帧序号差必须为 1（65535 回到 0 算正常回绕）
- 空号、重复、倒退都算失败
- FIFO 溢出、DMA 失败也算失败

有限帧数跑完且上述检查全部通过时，结果行是 `status=PASS`。

## 本机已有结果

| 目录 | 内容 | 丢帧 |
|------|------|------|
| `results/10000-fifo99` | 10000 帧 | 0，PASS |
| `results/1hour-preview` | 720000 帧 | 0，PASS |
| `results/3hour-preview` | 约 216 万帧 / 3 小时 | 丢 10 帧 |
| `results/3hour-preview-2` | 约 216 万帧 / 3 小时 | 0 |
| `results/3hour-reg-once` | 约 216 万帧 / 3 小时 | 0 |

3 小时连续跑到点后，结果行会写成 `FAIL` 且 `timeout=1`，因为超时被程序记为失败。后两次长跑的序号检查本身是干净的：`forward_missing=0`、`fifo_drop=0`、`dma_fail=0`。

## 目录

| 路径 | 作用 |
|------|------|
| `apps/cl_preview/main.cpp` | 程序入口 |
| `Camera/capture_only.cpp` | 只采集和丢帧审计 |
| `Camera/xdma.cpp`、`Camera/xdma_app.cpp` | XDMA / FPGA 取帧 |
| `run.sh` | 检查驱动、拉高采集相关线程优先级并启动 |
| `tools/check_capture_hardware.py` | 启动前只读检查 PCIe/FPGA |
| `tools/verify_capture_csv.py` | 独立复核 CSV 序号 |
| `results/` | 历史测试日志和 CSV |
