# WROOM 新版 PCB 硬件测试固件说明（历史文档）

> **测试模式已结束（2026-12-16）**：`CONFIG_WROOM_HW_TEST` 测试固件、测试语音和引脚诊断源码已删除。
> 本文档保留为硬件 IO、协议与测试记录参考。生产实现见 `main/audio_source.c`、`main/s3_link.c`、`main/mux.c`。

> 适用工程：`D:\Q\ESP32\Smart_Speaker`（ESP-IDF v5.5.2，target `esp32`）
> 测试对象：新版 PCB 上 **WROOM 侧新增/变化** 的部分
> 配套 S3 固件：`AI_xiaozhi_esp32-s3/`（**只读参考，本次没有修改其中任何文件**）

---

## 1. 这套固件做什么、不做什么

只验证 5 件事：

| 编号 | 测试项 | 实现文件 |
|---|---|---|
| 1 | 电池 ADC 采样与 3S 电压换算 | `main/adc.c` / `adc.h` |
| 2 | WROOM ↔ S3 UART1 双向文本协议 | `main/s3_link.c` / `.h` |
| 3 | SN74LVC157A 的 I2S 通道选择与切换 | `main/mux.c` / `.h` |
| 4 | WROOM 自身 I2S 播放测试语音 | `main/wroom_voice.c` / `.h` |
| 5 | 与 S3 配合的共享 PCM5102/PAM8403/扬声器切换 | `main/hw_test_app.c` / `.h` |

**不做**：蓝牙 A2DP/AVRCP、BLE 手表、串口屏 UI、灯带、健康数据、整机休眠、AI 小智、
MCU 端 TTS、UART 传 PCM。这些原版功能仍然完整保留在工程里，只是测试模式不初始化它们。

原版固件与测试固件用**同一个工程、同一个 Kconfig 开关**区分，没有复制粘贴第二套源码：

```
main/main.c
  #if CONFIG_WROOM_HW_TEST
      app_main() -> hw_test_app_main();     // 测试固件
  #else
      原版 app_main()（一行未改）            // 原版蓝牙音箱固件
  #endif
```

---

## 2. 引脚与依据

> 下表是 **ORIG** 板型（2026-12-06 设计值）。当前这块“半边引脚画反”的板子使用
> **REWORK** 映射，见 [2.1 板型差异](#21-板型差异orig--rework2026-12-08新增)。
> 两套表都固定在 `main/board_pins.h`，用 Kconfig 切换，不会丢。

| WROOM | 功能 | 方向/电平 | 依据 |
|---|---|---|---|
| GPIO2 | PAM8403 SHDN | 高=工作 | 原 `main/amp.h`，与新需求一致 |
| GPIO15 | PAM8403 MUTE | 低=静音 | 原 `main/amp.h`，与新需求一致 |
| GPIO13 | UART1 TX → S3 GPIO10 (RX) | 输出 | 需求表 |
| GPIO21 | UART1 RX ← S3 GPIO9 (TX) | 输入 | 需求表 |
| GPIO18 | MUX_CON | 0=WROOM，1=S3 | 需求表 |
| GPIO19 | MUX_OE_N | 0=使能，1=禁用 | 需求表 |
| GPIO25 | WROOM I2S DATA | 输出 | 原 `Kconfig.projbuild` 默认 25 |
| GPIO26 | WROOM I2S BCLK | 输出 | 原 `Kconfig.projbuild` 默认 26 |
| GPIO27 | WROOM I2S LRCK | 输出 | 原 `Kconfig.projbuild` 默认 27 |
| GPIO32 | 音源选择按键（WROOM） | **低有效** | 用户 2026-12-06 确认：IO 直连按键、按键接地、**无任何电容电阻** |
| GPIO36 | BAT_ADC / ADC1_CH0 | 模拟输入 | 需求表 |

> GPIO32 没有外部上拉，所以固件**必须**打开内部上拉（`SRC_BUTTON_PULL_UP=1`）。
> 若实际板子上按键是接 3V3 的高有效接法，请只改 `hw_test_config.h` 里的
> `SRC_BUTTON_ACTIVE_LEVEL` / `SRC_BUTTON_PULL_UP` 两个宏，不要改状态机。

### SN74LVC157A 真值表（本固件只使用 3 路）

| 信号 | A 输入（WROOM） | B 输入（S3） | 输出到 PCM5102 |
|---|---|---|---|
| BCLK | GPIO26 | S3 GPIO15 | BCK |
| LRCK | GPIO27 | S3 GPIO16 | LRCK |
| DATA | GPIO25 | S3 GPIO7 | DIN |

- `MUX_CON=0` → A（WROOM）；`MUX_CON=1` → B（S3）
- `MUX_OE_N=0` → 输出使能；`MUX_OE_N=1` → 输出高阻
- 第四路未用（输入接地、输出 NC），固件不涉及。
- **WROOM 是 MUX 的唯一控制者**，S3 固件里没有任何操作 MUX_CON/MUX_OE_N 的代码。

### 2.1 板型差异：ORIG / REWORK（2026-12-08 新增）

新板 WROOM 其中半边引脚画反，原 UART1/MUX/串口屏走线落到了别的 GPIO。为继续联调，
新增板型开关（`main/board_pins.h`）：

```
idf.py menuconfig -> Smart Speaker board revision -> Board pin map
  ( ) ORIG   —— 2026-12-06 设计值；改板重做后使用
  (X) REWORK —— 当前画反板的临时救险值
```

**ORIG（2026-12-06 设计值）**

| 功能 | 信号 | GPIO |
|---|---|---|
| UART1 → S3 | TX | GPIO13 |
| UART1 ← S3 | RX | GPIO21 |
| SN74LVC157A | MUX_CON | GPIO18 |
| SN74LVC157A | MUX_OE_N | GPIO19 |
| 串口屏 UART2 | TX | GPIO17 |
| 串口屏 UART2 | RX | GPIO16 |
| PAM8403 | SHDN | GPIO2 |
| PAM8403 | MUTE | GPIO15 |
| WROOM I2S | BCLK / LRCK / DATA | GPIO26 / GPIO27 / GPIO25 |
| 音源按键 | KEY | GPIO32 |
| 电池 | BAT_ADC | GPIO36 |

**REWORK（本次临时救险值）**

| 功能 | 信号 | GPIO | 变化 |
|---|---|---|---|
| UART1 → S3 | TX | GPIO13 | 不变（13 在未画反的另一半） |
| UART1 ← S3 | RX | **GPIO4** | 原 21 → 4 |
| SN74LVC157A | MUX_OE_N | **GPIO16** | 原 19 → 16 |
| SN74LVC157A | MUX_CON | **GPIO17** | 原 18 → 17 |
| 串口屏 UART2 | RX（← LCD TX） | **GPIO18** | 原 16 → 18 |
| 串口屏 UART2 | TX（→ LCD RX） | **GPIO19** | 原 17 → 19 |
| PAM8403 | SHDN | GPIO2 | 不变；**飞线**到功放模块 |
| PAM8403 | MUTE | GPIO15 | 不变；**飞线**到功放模块 |
| WROOM I2S | BCLK / LRCK / DATA | GPIO26 / GPIO27 / GPIO25 | 不变 |
| 音源按键 | KEY | GPIO32 | 不变 |
| 电池 | BAT_ADC | GPIO36 | 不变 |

> REWORK **只改 IO**，状态机、协议、ADC 算法、音频格式都不变。
> 功放不占用 RX0/TX0，UART0（GPIO1/GPIO3）继续做日志和下载口。
> REWORK 下原版固件的串口屏引脚也会跟着 `uart.h` 变成 19/18；GPIO15 是 strapping 脚，
> 上电默认上拉（MUTE=非静音），但 SHDN=GPIO2 上电为低（功放关断），不会出声。

---

## 3. 与现有工程冲突/差异（重要）

开发前对整个工程做了引脚与模块检索，发现以下 3 点，**已按你的确认处理，没有擅自改硬件定义**：

1. **GPIO18 / GPIO19 与旧 SD 卡 SPI 冲突**
   旧 `main/sd.c` 使用 `CLK=GPIO18`、`MISO=GPIO19`（另有 `MOSI=23`、`CS=5`）。
   你已确认 **新板没有 SD 卡、18/19 专用于 MUX**，因此测试模式不初始化 SD；
   原版固件里的 `sd.c` 保持原样（只有串口屏发 `sdon` 时才会调用）。

2. **旧 ADC 接的是 GPIO14 / ADC2_CH6**
   旧 `main/adc.c` 里写的是 `ADC_CHANNEL_6`（GPIO14），而且 `main.c` 里 `adc_init()`
   被 `#if 0` 停用。新需求是 **GPIO36 / ADC1_CH0**。本次把 `adc.c` 整个改写为
   新的电池采样模块（旧逻辑可从 git 历史取回），不再使用 ADC2。

3. **新版 PCB 没有可读原理图**
   `hardware/嘉立创PCB板.eprj2` 中的 `schematics` / `documents` 表为空，
   `hardware/嘉立创制板文件.zip` 只有 Gerber/BOM，没有网络表；`hardware/` 本身是**旧 WROOM 板**资料。
   因此除 GPIO32（你口头确认）外，新板网络无法做原理图交叉核对。
   若实物与需求表不符，请以原理图为准只改 `main/hw_test_config.h` 中的宏。

另外：`main.c` 旧注释里"电池分压接到 GPIO14"的说法已经过时，保留原文是为了不破坏
原版代码的可追溯性，测试模式以 `hw_test_config.h` 为准。

---

## 4. 电池 ADC 的实现与换算

参数（`main/hw_test_config.h`）：

```
上臂 150 kΩ，下臂 33 kΩ，串联 1 kΩ，滤波 100 nF
分压比 = (150 + 33) / 33 = 5.54545
满电 12.6 V → 节点 2.272 V（12 dB 衰减量程约 3.1 V，有余量）
空电按 9.0 V 估算
```

流程：

1. `adc_oneshot_new_unit(ADC_UNIT_1)` + `adc_oneshot_config_channel(ADC_CHANNEL_0)`，
   12 dB 衰减、默认 12 bit；
2. `adc_cali_create_scheme_line_fitting()` —— **ESP32 只支持 line fitting**
   （curve fitting 是 S2/S3/C3 才有的方案）；eFuse 没烧录时自动退回
   `raw × 3100 / 4095` 的近似换算，并在日志里标注"无(近似)"；
3. 每次测 32 个原始值 → 排序取中值（去毛刺）→ 8 点滑动平均；
4. `adc_cali_raw_to_voltage()` 得到**分压节点 mV**；
5. `电池 mV = 节点 mV × 5.54545`；
6. 百分比只是 **9.0 V ~ 12.6 V 的线性估算**，日志里明确写了
   "线性估算，未按 3S 电池曲线标定"，**不能当作准确电量**。

> 注意：150k/33k 的等效源阻抗约 27 kΩ，比 ESP32 ADC 推荐的源阻抗偏高。
> 100 nF 电容能明显改善，但仍建议第一次实测时用万用表量电池电压和节点电压，
> 对比日志里的换算值；若偏差固定，可微调 `BAT_DIV_UPPER_OHM / BAT_DIV_LOWER_OHM`，
> 或增加一个软件比例系数。

日志示例（每秒一行）：

```
I (5123) battery: ADC1_CH0(GPIO36) raw[min=2593 max=2601 med=2597 filt=2597] 节点=2273mV 电池=12607mV (12.61V) 估算=100% （线性估算，未按 3S 电池曲线标定） 校准=eFuse
```

---

## 5. UART1 协议与 WROOM 状态机

### 5.1 物理层

| WROOM | 方向 | S3 |
|---|---|---|
| GPIO13 (U1TXD) | → | GPIO10 (U1RXD) |
| GPIO21 (U1RXD) | ← | GPIO9 (U1TXD) |
| GND | — | GND |

115200 8N1，`\n` 结尾（兼容 `\r\n`），无流控。WROOM 日志走 UART0，串口屏走 UART2，互不占用。

### 5.2 命令表（逐字一致，未做任何改动）

| 命令 | 方向 | 用途 |
|---|---|---|
| `REQ:S3,<seq>` | S3 → WROOM | 请求切换至 S3 |
| `PREPARE:S3,<seq>` | WROOM → S3 | 要求 S3 准备 I2S |
| `READY:S3,<seq>` | S3 → WROOM | S3 准备完成 |
| `START:S3,<seq>` | WROOM → S3 | 允许 S3 开始输出 |
| `ACTIVE:S3,<seq>` | S3 → WROOM | S3 已开始输出 |
| `STOP:S3,<seq>` | WROOM → S3 | 请求 S3 停止 I2S |
| `STOPPED:S3,<seq>` | S3 → WROOM | S3 已停止输出 |
| `OWNER:WROOM,<seq>` | WROOM → S3 | 当前音源为 WROOM |
| `OWNER:S3,<seq>` | WROOM → S3 | 当前音源为 S3 |
| `ACK_OWNER:WROOM,<seq>` | S3 → WROOM | S3 确认 WROOM 为音源 |
| `ACK_OWNER:S3,<seq>` | S3 → WROOM | S3 确认 S3 为音源 |

- S3 发起的握手，WROOM 在 `PREPARE` / `START` / `STOP` / `OWNER:*` 中都**原样带回**
  `REQ` 的序号；
- 只有上电后从未收到过 `REQ`（开机默认切 WROOM）时，`OWNER:WROOM` 才自造
  `W1`、`W2`… 序号（S3 对 `OWNER:WROOM` 不校验序号，会原样回带）；
- 接收在独立任务里 20 ms 超时轮询 + 按 `\n` 断行，**不做任何阻塞等待**；
- 发送一行只有几十字节，写进 2 KB 环形缓冲即返回；
- 未知/格式错误的行会打印 `未知协议行（已忽略）` 或 `格式非法`，不会影响状态机。

### 5.3 超时与重发（`hw_test_config.h`）

| 阶段 | 超时 | 额外重发 |
|---|---|---|
| 等 `STOPPED` | 1000 ms | 每 400 ms 重发 `STOP`，最多 2 次 |
| 等 `READY` | 1000 ms | 每 400 ms 重发 `PREPARE`，最多 2 次 |
| 等 `ACTIVE` | 2000 ms | 每 400 ms 重发 `START`，最多 2 次 |
| 等 `ACK_OWNER` | 1500 ms | 每 400 ms 重发 `OWNER:*`，最多 2 次 |

重发是安全的：S3 会按自己的状态过滤重复/提前命令（例如还在分配 I2S 时收到重复
`PREPARE` 只打印 `PREPARE ignored in state ...`）。**任何一步最终超时 → 判失败**。

### 5.4 状态机

```
IDLE
 ├─ GPIO32 按下 ──────────────► 切 WROOM
 └─ 收到 REQ:S3,<seq> ────────► 切 S3

切 WROOM:
  1 功放静音
  2 MUX 禁用 (OE=1)
  3 若 S3 正在输出: STOP → 等 STOPPED
  4 MUX_CON=0
  5 I2S 通道使能（先只给时钟，输出静音）
  6 MUX 使能 (OE=0)
  7 延时 20 ms → 解除功放静音
  8 发 OWNER:WROOM → 等 ACK_OWNER:WROOM
  9 从第 0 字节播放测试语音

切 S3:
  1 功放静音
  2 MUX 禁用
  3 停止 WROOM I2S（关 BCLK/LRCK）
  4 MUX_CON=1
  5 PREPARE → 等 READY
  6 START → 等 ACTIVE
  7 MUX 使能
  8 解除功放静音
  9 发 OWNER:S3 → 等 ACK_OWNER:S3

任何一步失败/超时:
  功放静音 + MUX 禁用 (+ 若 S3 可能已输出，发 STOP 清理) → 音源=未知
```

**重复按当前音源按键**：

- 当前是 WROOM 时再按 GPIO32：不切换，重新走"切 WROOM"流程（重播语音 + 重新
  `OWNER:WROOM`/`ACK_OWNER:WROOM` 同步）；
- 当前是 S3 时再按 S3 的 GPIO1：S3 自己会发新的 `REQ:S3,<新序号>`，WROOM 重新走
  `PREPARE→READY→START→ACTIVE→OWNER:S3`，S3 会先停旧 TX 再重播。

### 5.5 上电行为

按你的选择：**上电默认 WROOM 音源，但不自动播放**。

- 上电即 `MUX_CON=0 + MUX_OE_N=1`（安全态），功放供电但静音；
- 启动后自动做一次"切 WROOM"握手（不播语音），等 S3 回 `ACK_OWNER:WROOM`；
- 若 S3 还没启动/没烧录，握手会超时 → 按需求保持**静音 + MUX 禁用**，
  日志提示"按 GPIO32 可重试"，不会让两颗 MCU 同时驱动 PCM5102；
- 之后按 GPIO32 才会播放"我是主控"。

> 因此联调时建议 **S3 先上电或同时上电**；如果 WROOM 先起来且 S3 还没就绪，
> 按一下 GPIO32 重试即可。

---

## 6. 测试语音：WAV → PCM

### 6.1 输入

`docs/wroom_test.wav` 实测为：

```
22050 Hz / 16-bit / 单声道 / 1.734 s（38235 帧）
```

与固件要求的 44.1 kHz / 16-bit / 双声道不同，所以必须由 PC 端转换。

### 6.2 转换脚本

`tools/wav_to_pcm.py`（纯标准库，不需要 numpy/ffmpeg）负责：

- 位宽：8/16/24/32-bit PCM → 16-bit；
- 声道：单声道复制到左右；>2 声道先平均再复制；
- 采样率：任意 → 44100 Hz（加窗 sinc 插值；降采样时自动收窄截止频率防混叠）；
- 输出**原始 PCM**（无 WAV 头），路径 `main/assets/wroom_test.pcm`；
- 转换后打印峰值/RMS/直流，若全 0 会报错退出。

运行（在工程根目录）：

```powershell
python tools\wav_to_pcm.py
# 或指定路径：
python tools\wav_to_pcm.py docs\wroom_test.wav main\assets\wroom_test.pcm
```

本次实际输出：

```
input : D:\Q\ESP32\Smart_Speaker\docs\wroom_test.wav
        22050 Hz, 16-bit, 1 ch, 38235 frames (1.734 s)
output: D:\Q\ESP32\Smart_Speaker\main\assets\wroom_test.pcm
        44100 Hz, 16-bit, 2 ch, 305880 bytes
check : frames=76470 时长=1.734s 峰值=13937(-7.4 dBFS) RMS=1370(-27.6 dBFS) 直流=52.1
```

### 6.3 重新编译

`main/CMakeLists.txt` 在 `CONFIG_WROOM_HW_TEST=y` 时：

```cmake
EMBED_FILES "assets/wroom_test.pcm"
```

PCM 被编进固件，固件里用 `_binary_wroom_test_pcm_start` 直接读取，不经过文件系统。
**换语音只需重新跑脚本 + `idf.py build` + 重新烧录**，不需要改代码。

---

## 7. 编译

### 7.1 环境（与 README 一致）

```powershell
$env:IDF_PATH='D:\Q\ESP32\ESPIDF_5.5.2\v5.5.2\esp-idf'
$env:IDF_TOOLS_PATH='D:\Q\ESP32\tools_5.5.2'
$env:PATH='D:\Q\ESP32\tools_5.5.2\tools\idf-python\3.11.2;' + $env:PATH
. "$env:IDF_PATH\export.ps1"
```

### 7.2 打开测试模式

方式一（推荐）：

```powershell
idf.py menuconfig
# Component config -> Smart Speaker board revision -> Board pin map
#   (X) REWORK (temporary pinout for the pin-reversed PCB)   # 当前画反板
#   ( ) ORIG   (2026-12-06 pinout, for the re-spun board)    # 改板重做后
# Component config -> Smart Speaker hardware test
#   [*] Build the new-PCB hardware test firmware (WROOM)
```

方式二：直接改 `sdkconfig`，加两行：

```
CONFIG_BOARD_REV_REWORK=y
CONFIG_WROOM_HW_TEST=y
```

本工作区当前已经打开这两个选项，原始配置备份在 `sdkconfig.before_hw_test`。

### 7.3 编译

```powershell
idf.py build
```

本工作区实测结果（ESP-IDF v5.5.2）：

| 模式 | 产物 | 大小 | app 分区(1.5 MB)剩余 |
|---|---|---|---|
| `CONFIG_WROOM_HW_TEST=y`（测试） | `build/Smart_Speaker.bin` | 0x85DC0 = 548,288 B | 64% |
| `CONFIG_WROOM_HW_TEST=n`（原版） | `build/Smart_Speaker.bin` | 0x124D50 = 1,200,464 B | 22% |

测试固件反而更小，是因为蓝牙没有被 `app_main` 引用，链接器把 BT 相关目标文件整段裁掉了；
原版固件的 `main.c` 分支、蓝牙/串口屏逻辑没有改动，大小与原来同量级（1.20 MB）。

### 7.4 切回原版固件

```powershell
idf.py menuconfig   # 取消勾选 Smart Speaker hardware test
idf.py build
idf.py -p COMx flash
```

- **在这块画反板上**跑原版固件：`BOARD_REV` 保持 **REWORK**，只关 `WROOM_HW_TEST`；
- **改板重做后**：`BOARD_REV` 切回 **ORIG**，并关 `WROOM_HW_TEST`。

原版 `app_main` 与蓝牙/串口屏逻辑没有改动；测试模块在关闭开关后不参与链接。

---

## 8. 烧录

WROOM 的下载口沿用原板（UART0 / CH340 或 USB 转串口）：

```powershell
idf.py -p COM21 flash monitor
```

- 若只改了 sdkconfig，第一次烧录建议 `idf.py -p COM21 erase-flash flash`（可选，
  主要用于清掉旧的 NVS 蓝牙配对信息）；
- S3 侧单独烧录 `AI_xiaozhi_esp32-s3`（其 README 有说明），两侧都烧好后共地。

---

## 9. 实物测试步骤

> 前提：新版 PCB 焊接完成；S3 已烧录 `AI_xiaozhi_esp32-s3`；WROOM 烧录本测试固件；
> 万用表/可调电源接电池输入；扬声器接 PAM8403 输出。

### 测试 A：上电与安全态

1. 只上电，不按键。
2. 观察日志：`MUX ... OE_N=1(禁用)`、`PAM8403 ... 保持静音`、`上电默认音源 = WROOM`。
3. 若 S3 已启动：应看到 `TX -> S3: OWNER:WROOM,W1` → `RX <- S3: ACK_OWNER:WROOM,W1`
   → `切换结果: 成功`；此时扬声器**无声**（符合"上电不播音"）。
4. 若 S3 未启动：约 1.5 s 后 `切换结果: 失败`，MUX 禁用、功放静音，属预期保护。

### 测试 B：电池 ADC

1. 用可调电源给 3S 输入 12.6 V、11.1 V、9.6 V 三档。
2. 每秒应有一行 `battery:` 日志，`电池=xxxxx mV` 与万用表读数对比。
3. 用万用表量 GPIO36 节点电压，应约为 `电池电压 / 5.545`。
4. 记录偏差；若需要更准，改分压比或加系数（见第 4 节）。

预期：12.6 V → 约 12.5~12.7 V（±1% 内算正常）；9.6 V → 约 9.5~9.7 V。

### 测试 C：WROOM 音源（GPIO32）

1. 按一下 GPIO32。
2. 日志应依次出现：静音 → MUX 禁用 → MUX_CON=0 → I2S 使能 → MUX 使能 → 解除静音
   → `TX OWNER:WROOM` → `RX ACK_OWNER:WROOM` → `切换结果: 成功` → `开始播放 WROOM 测试语音`。
3. 扬声器应听到"我是主控。"，约 1.73 s。
4. 再按一次 GPIO32：应**重播**同一句，而不是切到 S3。

### 测试 D：切到 S3（按 S3 的 GPIO1）

1. 按 S3 的 GPIO1。
2. S3 发 `REQ:S3,1`；WROOM 日志：静音 → MUX 禁用 → 停止 WROOM I2S → MUX_CON=1
   → `TX PREPARE:S3,1` → `RX READY:S3,1` → `TX START:S3,1` → `RX ACTIVE:S3,1`
   → MUX 使能 → 解除静音 → `TX OWNER:S3,1` → `RX ACK_OWNER:S3,1` → 成功。
3. 扬声器应听到 S3 的测试语音（S3 侧 `I2S_OWNER=S3`）。
4. 再按 S3 的 GPIO1：应重播 S3 语音（`REQ:S3,2`）。

### 测试 E：来回切换与失败保护

1. GPIO32 → S3 GPIO1 → GPIO32 → S3 GPIO1 连续切换，确认每次都有
   `切换结果: 成功`，且没有两段声音叠在一起。
2. 拔掉 UART 的 TX 线（WROOM GPIO13 → S3 GPIO10）后再按键：
   应在 1~2 s 内看到 `等待 S3 应答超时` → `切换结果: 失败` → `功放静音、MUX 禁用`，
   扬声器**无声**（不会出现半截杂音）。
3. 恢复接线后按键，应能重新成功。

### 测试 F：MUX 切换时的爆音检查

- 每次切换都先静音、再禁用 MUX、再改 CON，最后才使能 MUX/解除静音；
- 若仍有轻微"哒"声，属于 PCM5102/PAM8403 的固有上电/断电瞬态，
  可把 `enter_wroom_setup()` 里使能 MUX 后的 20 ms 延时调大（`vTaskDelay`）。

---

## 10. 预期日志（节选）

上电：

```
W (312) hwtest: ==========================================================
W (312) hwtest:  ESP32-WROOM-32E 新版 PCB 硬件测试固件（CONFIG_WROOM_HW_TEST=y）
W (312) hwtest:  只验证：电池 ADC / UART1 双主控 / SN74LVC157A / WROOM I2S / 共享音频链路
W (312) hwtest:  原版蓝牙音箱功能不在本模式下初始化，烧回原版固件即可恢复
W (312) hwtest: ==========================================================
I (322) hwtest: 芯片: ESP32 rev3.0, 2 核, IDF v5.5.2
I (332) hwtest: 引脚: MUX_CON=GPIO18 MUX_OE_N=GPIO19 | UART1 TX=GPIO13 RX=GPIO21 | I2S BCK=26 WS=27 DOUT=25 | 按键=GPIO32 | BAT_ADC=GPIO36
I (342) mux: SN74LVC157A 初始化: CON=GPIO18=0(选 WROOM) OE_N=GPIO19=1(禁用) -> 输出高阻
I (352) amp: PAM8403 静音初始化完成：SHDN=1(开启) MUTE=0(保持静音，等待测试状态机解除)
I (362) battery: ADC 校准方案: line fitting（eFuse 两点校准）
I (372) battery: 3S 电池采样初始化: GPIO36 / ADC1_CH0 / 12dB / 分压 150k:33k (比值 5.5455)
I (382) battery: 理论换算: 12.6 V 电池 -> 节点 2272 mV；9.0 V 电池 -> 节点 1623 mV
I (392) voice: WROOM I2S 初始化: BCK=26 WS=27 DOUT=25, 资源 305880 字节 (1.734 s)
I (402) s3link: UART1 协议链路就绪: TX=GPIO13 -> S3 GPIO10, RX=GPIO21 <- S3 GPIO9, 115200 8N1
I (412) s3link: UART1 接收任务启动（TX=GPIO13 RX=GPIO21 115200 8N1）
I (422) hwtest: 按键 GPIO32 就绪：低有效、内部上拉=1、消抖 30 ms（当前电平=1）
I (522) hwtest: 上电默认音源 = WROOM（按需求不自动播放，等 GPIO32 按键）
I (622) mux: MUX_OE_N=0 -> 使能输出（当前选 WROOM，GPIO19=0）
I (622) amp: 静音: 关
I (622) s3link: TX -> S3: OWNER:WROOM,W1
I (712) s3link: RX <- S3: ACK_OWNER:WROOM,W1
I (712) hwtest: 切换结果: 成功 -> 当前音源 = WROOM（MUX A 通道）
I (712) hwtest: [WROOM 就绪] 音源=WROOM MUX=WROOM/ENABLED 功放=非静音(已供电) S3输出=IDLE/未确认 | UART(tx=1 rx=1 err=0)
```

按 GPIO32：

```
I (5210) hwtest: GPIO32 检测到按下（低电平）
I (5210) hwtest: GPIO32 按下：当前已是 WROOM，重播测试语音并重新同步双方状态
I (5210) hwtest: ========== 音源切换请求 -> WROOM（WROOM 按键，当前=WROOM） ==========
I (5210) amp: 静音: 开
I (5210) voice: I2S0 通道已使能（44100 Hz / 16-bit / 2 ch），当前输出静音
I (5230) mux: MUX_OE_N=0 -> 使能输出（当前选 WROOM，GPIO19=0）
I (5250) amp: 静音: 关
I (5250) s3link: TX -> S3: OWNER:WROOM,W2
I (5290) s3link: RX <- S3: ACK_OWNER:WROOM,W2
I (5290) hwtest: 切换结果: 成功 -> 当前音源 = WROOM（MUX A 通道）
I (5290) voice: 开始播放 WROOM 测试语音（305880 字节）
I (7020) voice: 测试语音播放结束（305880 字节）
```

S3 按键：

```
I (8123) s3link: RX <- S3: REQ:S3,1
I (8123) hwtest: 收到 REQ:S3,1：S3 请求成为音源
I (8123) hwtest: ========== 音源切换请求 -> S3（S3 REQ 序号 1，当前=WROOM） ==========
I (8123) amp: 静音: 开
I (8123) voice: I2S0 通道已禁用（停止 静音输出）
I (8133) mux: MUX_CON=1 -> 选 S3（GPIO18=1）
I (8133) s3link: TX -> S3: PREPARE:S3,1
I (8253) s3link: RX <- S3: READY:S3,1
I (8253) s3link: TX -> S3: START:S3,1
I (8353) s3link: RX <- S3: ACTIVE:S3,1
I (8353) mux: MUX_OE_N=0 -> 使能输出（当前选 S3，GPIO19=0）
I (8363) amp: 静音: 关
I (8363) s3link: TX -> S3: OWNER:S3,1
I (8403) s3link: RX <- S3: ACK_OWNER:S3,1
I (8403) hwtest: 切换结果: 成功 -> 当前音源 = S3（MUX B 通道）
```

失败：

```
E (10450) hwtest: 切换失败: 等待 S3 应答超时（发生在 切S3-等ACTIVE）
W (10450) hwtest: S3 可能仍在输出，发送 STOP:1 做清理
W (11050) hwtest: 切换结果: 失败（失败清理等 STOPPED 超时（MUX 已禁用，不会出声））-> 功放静音、MUX 禁用、音源未知；按 GPIO32 可重试
```

---

## 11. 故障排查

| 现象 | 排查 |
|---|---|
| 按 GPIO32 没日志 | 量 GPIO32 按下是否为 0 V；确认内部上拉已开（启动日志 `内部上拉=1`） |
| 上电就 `切换失败` | S3 没运行/没烧录，或 UART 接反；量 GPIO13 是否有 3.3 V 数据 |
| 有 `REQ` 但 WROOM 没反应 | 检查 GPIO21 ↔ S3 GPIO9、共地；确认波特率 115200 |
| WROOM 有声音但很小/失真 | 量 PAM8403 的 SHDN=3.3 V、MUTE=3.3 V；检查 5 V 功放供电 |
| S3 有声、WROOM 切换后无声 | 看 `MUX_OE_N` 是否 0；量 GPIO18 电平；确认 PCM5102 的 BCK/LRCK/DIN 焊点 |
| 两段声音叠在一起 | 不应发生；若发生请立刻断电，检查 MUX_OE_N 是否被外部拉低 |
| 电池电压明显偏低 | 150k 源阻抗偏高，先量节点电压与万用表对比；必要时改分压参数 |
| `校准=无(近似)` | 芯片 eFuse 未烧录校准值，电压为近似值，误差可能 ±100 mV 以上 |

---

## 12. 已知限制

1. 新版 PCB 的原理图没有随工程提供，除 GPIO32 与需求表外**未做原理图交叉核对**；
2. 电量百分比是线性估算，**未按 3S 电池放电曲线标定**；
3. WROOM 的 I2S 引脚沿用原 A2DP 的 Kconfig（25/26/27）；如果以后关闭
   `CONFIG_BT_CLASSIC_ENABLED`，`hw_test_config.h` 已写好同一组默认值的兜底；
4. S3 在收到 `START` 后立即开始播放，而 WROOM 要等 `ACTIVE` 才使能 MUX 并解除静音，
   因此 S3 语音的**开头几十毫秒可能被切掉**；WROOM 侧是等 `ACK` 后才从头播放，
   不存在这个问题。这是现有协议时序决定的，未改协议；
5. 测试模式不初始化蓝牙，`CONFIG_BT_CLASSIC_ENABLED` 仍为 y（为了保留 I2S 引脚
   Kconfig 与后续联机基础），但未被引用，链接器会裁掉，不影响 flash 占用；
6. 本次开发期间 `AI_xiaozhi_esp32-s3/` 由**另一个 Agent 并行修改**（WROOM 侧只读该目录，
   未写入任何文件）。本固件是按 2026-12-06 20:55 的 `docs/wroom_protocol.md` 与
   `main/app_state.c` 实现的；如果 S3 之后改了命令字或序号规则，只需同步修改
   `main/s3_link.c` 的解析表和 `main/hw_test_app.c` 的流程，MUX/ADC/按键部分不用动。

---

## 13. 修改 / 新增文件清单

### 新增

| 文件 | 作用 |
|---|---|
| `main/hw_test_config.h` | 新版 PCB 全部引脚、分压参数、协议超时、音频格式 |
| `main/board_pins.h` | **ORIG / REWORK 两套板型引脚表**（Kconfig `Board pin map` 切换） |
| `main/hw_test_app.c` / `.h` | 测试应用入口、按键、音源仲裁状态机、失败保护 |
| `main/hw_test_events.h` | 统一事件定义（按键 / UART 协议行） |
| `main/s3_link.c` / `.h` | UART1 非阻塞收发、协议解析、事件投递 |
| `main/mux.c` / `.h` | SN74LVC157A（GPIO18/19）安全时序控制 |
| `main/wroom_voice.c` / `.h` | I2S0 44.1 kHz/16-bit/立体声，内嵌 PCM 播放 |
| `main/assets/wroom_test.pcm` | 由脚本生成的测试语音（305,880 B，1.734 s） |
| `tools/wav_to_pcm.py` | PC 端 WAV → PCM 转换（重采样/位宽/双声道） |
| `docs/WROOM_HW_TEST.md` | 本文档 |

### 修改

| 文件 | 改动 |
|---|---|
| `main/main.c` | 顶部加 `#if CONFIG_WROOM_HW_TEST` 预编译分支；原版 `app_main` 全文未改，放在 `#else` 内 |
| `main/Kconfig.projbuild` | 新增 `Smart Speaker board revision`（ORIG/REWORK）与 `Smart Speaker hardware test`（`WROOM_HW_TEST`）两个菜单 |
| `main/CMakeLists.txt` | 测试源文件与 `EMBED_FILES("assets/wroom_test.pcm")` 仅在开关打开时加入；`PRIV_REQUIRES` 增加 `esp_timer` |
| `main/amp.c` / `.h` | 抽出 `amp_hw_init_muted()`，新增 `amp_init_quiet()`；`amp_init()` 行为不变 |
| `main/adc.c` / `adc.h` | 由旧的 ADC2_CH6(GPIO14) 分段电量逻辑，改写为 ADC1_CH0(GPIO36) + 校准 + 分压换算 + 滤波 |
| `sdkconfig` | 当前已写入 `CONFIG_WROOM_HW_TEST=y`（原配置备份 `sdkconfig.before_hw_test`） |

### 没有改动的

- `AI_xiaozhi_esp32-s3/` 整目录（只读参考）；
- 蓝牙（`bt_*.c`）、BLE（`ble_*.c`）、串口屏（`uart.c` / `ui.c`）、灯带、健康数据、休眠（`power.c`）；
- 任何硬件引脚定义（GPIO18/19 的冲突按你的确认处理，未改原理图假设之外的接线）。

---

## 14. 下一步（毕设联机基础）

本模式的 `s3_link.c` / `mux.c` 已经是独立模块，后续做终版时：

1. 在 `CONFIG_WROOM_HW_TEST=n` 的正式固件里也可以直接调用 `mux_*` 与 `s3_link_*`；
2. 把 `hw_test_app.c` 里的仲裁状态机复制/抽出为正式音源管理模块（或在正式固件里
   直接复用同一事件队列）；
3. 正式固件的 A2DP 播放与 S3 播放互斥时，复用同一套"先静音 → 禁用 MUX → 切换 →
   使能 MUX → 解除静音"的顺序即可。

