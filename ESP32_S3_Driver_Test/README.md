# E0750A08 ESP32-S3 JD79686 驱动测试

当前工程用于继续验证 E0750A08 是否兼容 JD79686A 系列。芯片型号仍待实测确认。

默认入口是 `main/moulin_jd79686.c`。`MOULIN_REGISTER_PARTIAL=1` 使用 Moulin-EPDPanel 的五张外载 LUT 和窗口刷新命令。默认 `MOULIN_FULL_WINDOW=1`，每次启动先全屏刷白（OLD 全 `FF`，NEW 全 `00`）。白帧刷新完成并关泵、休眠后，程序停留 1 秒，再唤醒面板，写入白底、左下箭头和单行文字“这是印上去的, 没法被刷新”（OLD 全 `00`，NEW 为 `main/printed_notice.bin`）。每个平面通过 10 MHz SPI 写入 48,000 字节。图案刷新完成后面板休眠。将 `MOULIN_FULL_WINDOW` 改为 `0` 可复现已出图的中央 160×96 黑白分区图。独立的 `MOULIN_REGISTER_PARTIAL=0` 可复现先前的 OTP 全刷对照。[上游源码](https://github.com/avanx/Moulin-EPDPanel/blob/b7eb3bfc4cf963ed95f362a9238ca7b44f744d0c/src/epd/ctrl/jd79686.c)

## 原厂手册波形对照模式

将 `main/CMakeLists.txt` 中的 `probe_entry` 从 `moulin_jd79686.c` 改为 `id_probe.c` 可运行下面的流程。

硬复位后，程序分别用 SDA 弱上拉和弱下拉读 `71h`。这块屏此前在 C5 和 S3 上的空闲读数都是 `13h`。如果读回随 SDA 上下拉变成 `FFh/00h`，程序会停止，避免在没有有效 SDA 回读时继续驱动高压。

通过通信检查后，程序将 GPIO4/5/6 切换给 ESP32-S3 SPI2，使用 Mode 0、10 MHz 硬件 SPI。GPIO7 仍作为 D/C，GPIO15/16 仍为复位和 BUSY。之后执行 JD79686A 手册中的 R1.2 黑白示例波形流程：

1. 写入 `F8h` 的 TDY 初始化序列。
2. 设置 `PSR(00h)=FFh`，即黑白模式、使用寄存器 LUT，并选择可容纳 800 列的 800×600 档。此前 `BFh` 选的是 720×540 档，与 800 列配置冲突。
3. 设置 `TRES(61h)=03 20 01 E0`，即 `800 x 480`。
4. 写入手册第 12 页 `LUTC/LUTWW/LUTBW/LUTWB/LUTBB` 的五组 42 字节 R1.2 黑白示例 LUT。
5. 写入 `PWR(01h)=03 00 3F 3F 28` 和参考初始化中的 OSC、VCOM、CDI、TCON、分组设置。
6. 通过 `DTM1(10h)`/`DTM2(13h)` 写入四组旧/新全屏数据，每平面 `48000` 字节，依次测试 `WW`、`WB`、`BW`、`BB` 转换；每次都执行 `PON(04h)`、`DRF(12h)`、等待 BUSY_N 完成、`POF(02h)`。刷新等待期间每 5 秒报告 BUSY_N 状态；超时会中止后续测试。

程序写入易失 LUT 寄存器，不写 OTP、温度校准或深睡眠寄存器。每个 48 KB 平面由硬件 SPI 分 4 KB DMA 块发送，CS 在块之间保持有效。四种转换结束后的目标图像是全黑。

## 接线

下表对应当前 `main/id_probe.c` 的引脚定义。启动日志会直接打印这些 GPIO 编号。

| 面板信号 | ESP32-S3 GPIO |
|---|---:|
| CLK / SCL | 5 |
| SDA | 4 |
| CS | 6 |
| D/C | 7 |
| RST / RES_N | 15 |
| BUSY / BUSY_N | 16 |
| GND | GND |
| VDD | 按转接板逻辑电压连接 |

SDA 必须双向连接。GPIO4 在发送命令时作为输出，在读寄存器时切换为输入。GPIO 逻辑电平应与屏幕逻辑接口电平兼容。当前高压外设必须按 JD79686A 的电源电路接好；目前已实测 VGH 到 VGL 约 40 V，再运行本版本。

## VS Code / ESP-IDF

在 VS Code 中打开本目录，使用 ESP-IDF 扩展的 Build、Flash 和 Monitor 命令。工程目标为 ESP32-S3，构建输出统一写入 `build/`。串口由扩展自动选择，或在烧录时手动选择实际连接的端口。

命令行构建方式如下：

```bash
source /opt/esp-idf/export.sh
idf.py set-target esp32s3
idf.py build
```

仅在屏幕和开发板已正确接线、串口已选定后才执行 Flash。烧录完成后可使用 VS Code Monitor 查看日志。

## 当前状态

中央 160×96 窗口已实测出图。800×480 全屏窗口待上板验证。手册波形对照模式使用适用于 R1.2 膜片的波形。芯片料号还需要独立证据确认。
