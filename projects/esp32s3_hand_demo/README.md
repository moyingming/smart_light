# esp32s3_hand_demo —— S3 手部检测验证工程

> 2026-11-01 ｜ ESP32-S3 N16R8 + OV2640 ｜ 独立 demo，不改原 `esp32_gesture`

## 1. 这个工程回答什么问题

1. ESP-DL 官方 `hand_detect` 在 N16R8 + OV2640 上能不能稳定检测到手？
2. 实际推理耗时、整条循环帧率是多少？
3. 它输出的是「框」还是「21 关键点」？

## 2. 结论（实测）

| 项 | 结果 |
|---|---|
| 芯片/PSRAM | ESP32-S3，8MB Octal PSRAM，16MB Flash |
| 摄像头 | OV2640，PID=0x0026，320×240 YUYV |
| 模型 | `espressif/hand_detect` 0.2.1（esp-dl 3.3.14） |
| 单帧推理 | **128~130 ms**（优化后，与官方标称 128 ms 一致） |
| 循环帧率 | **7.5 fps**（dump=0）/ **6.0 fps**（dump=300 导图） |
| 检测结果 | 手在画面中时稳定输出框，如 `[60,145,175,238]`，score 0.73~0.88 |
| 输出内容 | **只有手部框 + 分数，没有 21 关键点** |
| 曝光 | 手动 aec=450 / gain=4，画面 Y≈153，偏亮但检测稳定 |

> `dl::detect::result_t` 里虽然有 `keypoint` 字段，但 `hand_detect` 的 `ESPDetPostProcessor` 不填它；这个组件是**检测器**，不是关键点回归器。

### 2.1 帧率优化记录（178 ms → 129 ms）

最初实测单帧推理 178 ms（5.6 fps），比官方标称的 128 ms 慢 50 ms。先分段定位：

| 场景 | 帧率 | 取帧 | 推理 |
|---|---|---|---|
| `det=0 dump=0`（只取帧） | **25.0 fps** | 35.9 ms | — |
| `det=1 dump=0`（只推理） | **5.6 fps** | 0 ms | 178 ms |

相机不是瓶颈，全在模型。逐项排查后改了三处 `sdkconfig`：

| 改动 | 原因 | 效果 |
|---|---|---|
| `CONFIG_ESPTOOLPY_FLASHMODE_QIO=y` | 默认 DIO 只有 2 线，模型权重在 flash 做 XIP 读取慢 | 178 → 161 ms |
| `CONFIG_ESP32S3_DATA_CACHE_64KB=y` + `INSTRUCTION_CACHE_32KB` | 默认 data cache 只有 32KB，权重反复读 PSRAM；官方 128 ms 的测试条件是 64KB | 与上项合计 |
| `CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y` | 默认 32B line，连续读权重命中率低 | 161 → 129 ms |
| `CONFIG_CAMERA_CORE1=y` | 摄像头任务原本钉在 core0，和推理抢同一个核 | 与上项合计 |

> 试过把采集降到 QQVGA 160×120，推理仍是 174 ms，**不降反掉精度**，已改回 QVGA。瓶颈是模型计算本身，不是预处理像素数。

## 3. 21 关键点模型的情况

已下载 MediaPipe 官方 `hand_landmarker.task`（7.8MB），包内是两个 TFLite：

| 文件 | 大小 | 说明 |
|---|---|---|
| `hand_detector.tflite` | 2.34 MB | 手掌检测，float16 |
| `hand_landmarks_detector.tflite` | 5.48 MB | 21 关键点回归，float16 |

结论：

- **有成品 21 点模型文件**，但不是 ESP-DL 格式，也不是 int8；
- 直接塞进 S3 不现实：float16 无硬件加速、5.5MB 模型放不进内部 SRAM；
- 要用必须做 **INT8 量化 + TFLite Micro / esp-dl 移植**，预计 1~3 周，3~8 fps；
- 官方 esp-dl 只有 `hand_detect`（框）和 `hand_gesture_recognition`（类别），没有 21 点组件。

## 4. 工程结构

```text
esp32s3_hand_demo/
├─ CMakeLists.txt
├─ partitions.csv            4MB app 分区
├─ sdkconfig.defaults        N16R8 / OCT PSRAM / 16MB flash
├─ main/
│  ├─ CMakeLists.txt
│  ├─ idf_component.yml      esp32-camera + hand_detect
│  └─ main.cpp               采集 + 推理 + 串口导图
└─ README.md
```

## 5. 编译/烧录

```powershell
cd D:\study\liaobei\smart_lamp\esp32s3_hand_demo
$env:IDF_TARGET='esp32s3'
node .workbuddy-ai/build/_idf_build.js build
node .workbuddy-ai/build/_idf_build.js -p COM21 flash
```

- S3 板在当前机器上是 **COM21（CH343）**；
- 第一次配置用 `set-target esp32s3`，已配好 `sdkconfig`；
- 模型由 `hand_detect` 组件自动打包进 flash rodata，不需要手写模型分区。

## 6. 串口导图（不靠猜，直接看图）

固件每 5 秒把当前帧缩成 160×120 灰度，以 base64 打到 UART0：

```text
IMG_BEGIN 160 120
IMG:...
IMG_END
```

PC 端抓一帧还原 PNG：

```powershell
& 'C:\Espressif\tools\python\v6.1\venv\Scripts\python.exe' `
  'D:\study\liaobei\smart_lamp\_s3_grab_frame.py' COM21 `
  'D:\study\liaobei\smart_lamp\_s3_frame.png' 50
```

## 7. 当前调试点

- `score_thr` 临时降到 **0.10**，用于确认模型能看见手；正式应回到 0.25~0.4。
- 曝光初值 `aec=450 / gain=4`，闭环目标 Y≈120；实测 Y≈153，可再降到 400 左右。
- 画面里手要完整进入，不要只露指尖；检测框贴边时分数会掉。

## 8. 下一步

### 路线 A（推荐先做，1~2 天）

用 `hand_detect` 的框做 ROI，框内跑现有的距离变换/孔/径向手指几何：

- 好处：框已经把背景、白纸、肤色墙砍掉大半；
- 坏处：仍然没有 21 点，捏合靠框内几何；
- 输出仍走 21 字节协议，STM32 不用改。

### 路线 B（1~3 周）

把 MediaPipe `hand_landmarks_detector.tflite` 做 INT8 量化并移植到 S3：

- 需要 representative dataset（真实场景手部图）；
- 需要 TFLite Micro 或转 esp-dl；
- 预期 3~8 fps，21 点齐全，捏合距离稳定。

### 路线 C

PC/树莓派跑 MediaPipe，S3 只做采集；违背“不接电脑”的硬约束，仅作备选。

## 9. 相关文件

- 抓图脚本：`D:\study\liaobei\smart_lamp\_s3_grab_frame.py`
- 串口日志：`D:\study\liaobei\smart_lamp\_s3_hand_demo_build.log`
- 实测帧：`D:\study\liaobei\smart_lamp\_s3_frame5.png`、`_s3_frame6.png`
- MediaPipe 模型：`D:\study\liaobei\smart_lamp\_hand_landmark_probe\`
