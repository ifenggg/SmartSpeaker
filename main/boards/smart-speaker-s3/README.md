# Smart Speaker S3 Board（毕设主工程）

本目录是 `xiaozhi-esp32` v2.6.0 中的自定义板级实现，对应新版音箱的 ESP32-S3-WROOM-1-N16R8 副主控。目标是保留官方 Wi-Fi / 配网 / 激活 / 唤醒词 / AFE / ASR / LLM / TTS / AudioService 完整链路，同时接入本项目真实的 PCM5102 和 INMP441。

## 双主控语音控制

### 第二阶段：单独唤醒和连续语音

仅本板在 Idle 下由 WakeNet 唤醒时，保持 AFE 和麦克风连续运行，申请 WROOM 音源并打开云端音频通道。不发 `listen/detect`。从 AFE 缓存取最后一帧（60 ms，含检测边界），与后续音频共用原 Opus 编码和发送队列。发送 `listen/start` 前禁止出队，连接就绪后按原顺序上传。缓存最多 80 包（4.8 秒），若等待期间编码或发送队列溢出则取消当轮，不把可能缺少开头的指令交给识别服务。

初始参数为至少观察 6 帧（含缓存帧约 360 ms），前 4 帧不参与语音判定。后续任一帧出现 VAD 语音即按连说处理，保留缓存、跳过“叮”。无后续语音则只保留最后两帧，在监听就绪且收到 `OWNER:S3` 后播放本地提示音。若云端只识别出“你好小智”或“小智”，拦截该次回答并恢复监听。连接失败回到 Idle 时，迟到的授权也要归还。普通对话继续保持 8 秒无语音退出，设备控制收到 ACK 后播放“好的”随即归还。控制 ERR 或超时不播成功提示。

实测对比“你好小智”（停顿）、“你好小智开灯”、“你好小智不要关灯”和连续普通问答。检查 `[wake] buffered`、`continuous speech` / `prompt` 和原始 STT。若听见“好的”，区分 `[ctrl] local confirmation`（已收到对应 ACK，本地准备播放）与 `<< 好的`（云端 TTS 文本）。PLAY 的 ACK 只代表 WROOM 已登记归还后播放意图，需结合 WROOM 日志检查手机实际执行结果。

串口联调关注 `[wake] listening after`（唤醒到监听启动）、`[wake] prompt after`（唤醒到提示音入队）、`[ctrl] ... STT to ACK` 和 `[ctrl] STT to exit`。这些计时不包括实际扬声器出声、蓝牙播放器恢复耗时。测试时分别检查单独唤醒、普通问答及追问、设备控制、网络断开、归还中再次唤醒。

### 第三阶段：启动握手与音量同步

每次 REQ 前补一个 LF，清除对端可能留存的半行。仅在等待 PREPARE 且未取消时，首发后约 450 ms、1250 ms 各补发一次相同序号的 REQ；总期限仍为 2500 ms。日志 `[link] PREPARE` 包含首发至响应的时间和重试次数。重复 PREPARE 在 Ready 时只重发 READY，已 Active 后忽略。CTRL 命令不重发。

WROOM 与 S3 需要配套升级。VOL_UP、VOL_DOWN、VOL_SET 的 ACK 可带本机音量百分比，例如 `CTRL_ACK:VOL_UP,12,85`。该数值供界面和控制使用，实际 PCM 使用 WROOM 的统一增益。

WROOM 发送 `GAIN:<Q15>\n`（0–32768），含本机音量、手机绝对音量及睡眠衰减。变化时发送，另每 500 ms 补发一次。S3 启动后未同步或 1500 ms 未更新时输出静音。旧版 WROOM 不发送该帧，不能与本版 S3 单独搭配。

收到 `SLEEP:S3,<seq>\n` 时立即停输出、取消排队的请求、清理 AI 会话并返回 `STOPPED:S3,<seq>\n`，随后按 OWNER:WROOM 收尾。新的会话重新申请音源，已打断的语句不续播。

### 指令与音量

基础串口协议见 [初版 WROOM 开发提示词](WROOM_CTRL_PROMPT.md)，音量应答扩展以本页第三阶段为准。不支持 CTRL 的旧固件会导致命令超时退出。控制依赖服务端先发送 STT，按中文短句和歌曲请求前缀匹配，不做本地 ASR。匹配后中止云端回答，收到正确 ACK 才播放板载 24 kHz 单声道 PCM “好的”（本机 Huihui 语音合成，约 0.7 秒），再进入 Idle 归还。点歌只触发手机 PLAY，不搜索指定歌曲。未命中语句仍按普通云端对话处理。

本地 audio/s3_trim_vol 只记录音量设置，不再叠加一层增益。确认音也使用共享增益，静音时可能听不到。数字增益一致不等于不同音源的实测声压相同。

主机回归可在本目录运行 `g++ -std=c++20 voice_control.cc tests/voice_control_test.cc -o voice_control_test`，再运行生成的程序。

## 1. 硬件

| 功能 | S3 GPIO | 说明 |
|---|---:|---|
| INMP441 WS / LRCK | 4 | 3V3_S3 供电 |
| INMP441 SCK / BCLK | 5 |  |
| INMP441 SD / DATA | 6 | L/R 接 GND，左声道 |
| PCM5102 DATA | 7 | 经 SN74LVC157A B 路 |
| PCM5102 BCLK | 15 |  |
| PCM5102 LRCK | 16 |  |
| UART1 TX | 9 | → WROOM GPIO21 RX |
| UART1 RX | 10 | ← WROOM GPIO13 TX |
| 音源选择按键 | 1 | 外部 10 kΩ 上拉，按键到 GND，低有效 |
| BOOT / 下载按键 | 0 | CH340C DTR 经 100 nF 耦合；官方启动/配网按键 |
| USB 调试 | 43 / 44 | UART0，CH340C，115200 8N1 |

S3 不连接、不驱动 `MUX_CON`、`MUX_OE_N`、PAM8403 的 `MUTE`/`SHDN`；这些仍由 WROOM 唯一控制。

**开发期默认 WiFi**：NVS 中没有任何已保存 WiFi 时，S3 上电会自动写入并尝试连接 `Ifen` / `qpqpqpqp`；连接失败超时后仍按原有流程进入 AP 配网。NVS 中已有配网数据时不会覆盖。该凭证当前明文编入开发固件，量产前应移除或改为正式配置方式。

## 2. 音频实现

- 自定义 `SmartSpeakerAudioCodec`，不虚构 Codec 芯片。
- TX：I2S0，24 kHz / 16-bit / stereo，MSB（左对齐）slot，与 S3_test 已验证的 PCM5102 路径一致；单声道 PCM 在数字层复制到 L/R，PCM5102 两路模拟输出不在 PCB 上短接。
- RX：I2S1，16 kHz / 32-bit 数据宽度 / 32-bit 槽 / mono left；ESP32-S3 上 24-bit data width 会按 3 字节/样本写入 DMA，而本驱动按 `int32_t` 读取，因此这里配置为 32-bit data width，INMP441 的 24-bit 数据仍左对齐在高 24 位；`raw >> 16` 转为 int16。不要改用官方 `NoAudioCodec` 的 `>>12`，那会保留 20-bit 并额外放大约 24 dB，容易在 AFE 前削顶。
- AFE 使用 16 kHz 单声道、`input_reference_=false`，即当前没有播放参考通道，设备端 AEC 不启用。不要声称蓝牙音乐播放期间可稳定唤醒。
- TX 和 RX 使用两个独立 I2S 控制器，可以同时工作；没有使用 `I2S_NUM_AUTO` 共享时钟。

## 3. UART1 音频所有权

实际 WROOM 固件（父目录 `main/audio_source.c` + `main/s3_link.c`）的协议：

```text
S3  -> WROOM : REQ:S3,<seq> / RELEASE:S3,<seq>
WROOM -> S3  : PREPARE:S3,<seq> / START:S3,<seq> / STOP:S3,<seq>
S3  -> WROOM : READY:S3,<seq> / ACTIVE:S3,<seq> / STOPPED:S3,<seq>
WROOM -> S3  : OWNER:WROOM,<seq> / OWNER:S3,<seq>
S3  -> WROOM : ACK_OWNER:WROOM,<seq> / ACK_OWNER:S3,<seq>
```

- `S3AudioLink` 独立任务，115200 8N1，按行解析，带序号匹配、幂等重发应答和超时处理。
- 状态：`IDLE / REQUESTING / PREPARING / READY / ACTIVE / RELEASING / STOPPING / ERROR`。
- `PREPARE` 只关闭 TX 门控并回复 `READY`；`START` 才开启 BCLK/WS 并回复 `ACTIVE`；`STOP`/`OWNER:WROOM` 关闭 TX 并回复 `STOPPED`/`ACK_OWNER`。
- 默认 `smart-speaker-s3` 构建启用 `CONFIG_SMART_SPEAKER_AUTO_REQUEST_AUDIO=y`，AI 进入 listening / speaking / notifying 时自动发 `REQ:S3`，第一轮联调无需预先按 GPIO1。GPIO1 仍可随时手动请求。
- `smart-speaker-s3-debug` 构建同样启用 `CONFIG_SMART_SPEAKER_AUTO_REQUEST_AUDIO=y`，并额外启用调试统计和测试语音。
- 测试语音仅由 `CONFIG_SMART_SPEAKER_AUDIO_TEST` 启用，默认不编译、不自动播放。

### 3.1 AI 空闲自动归还

- AI 进入 `kDeviceStateIdle` / `kDeviceStateWifiConfiguring` 时，如果当前音源是 S3，`S3AudioLink` 会异步发送 `RELEASE:S3,<最后一次 REQ 的 seq>`并进入 `Releasing`。
- WROOM 收到 `RELEASE` 后按 Home 键收回路径执行：`STOP:S3` -> S3 回复 `STOPPED` -> WROOM 切 MUX A、恢复功放并按自身状态决定 AVRCP 恢复 -> `OWNER:WROOM` -> S3 回 `ACK_OWNER:WROOM`。
- S3 在等待 STOP/OWNER 时最多发送 3 次 RELEASE，每次间隔 2 秒；重试耗尽后停止 TX、owner 置为未知并允许后续重新请求。收到 STOP 后最多等待 5 秒 OWNER；该等待超时会按 WROOM 已归还收尾。
- 释放期间如 AI 又进入 Listening/Speaking/Notifying，挂起一次新的 `REQ:S3`；WROOM 的 `OWNER:WROOM + ACK` 完成后，如果 AI 仍在请求音频，S3 再补发新的 REQ。
- S3 不操作 MUX、功放、A2DP 或 AVRCP；MUX 切换、功放恢复和蓝牙暂停/恢复全部由 WROOM 负责。

### 3.2 8 秒无语音与语音退出

- Application 在本地维护 Listening 静音计时：只有设备处于 `kDeviceStateListening` 且语音处理运行时计时，VAD 检测到活动即清零；连续 8 秒无语音活动后关闭音频通道并进入 `Idle`，再由 `Idle` 触发 `RELEASE`。
- 进入 Listening（包括 TTS 结束后的追问监听）会重置计时，离开 Listening 立即停止计时。
- 服务端下发 `stt` 文本后，S3 会在本地去除空白和常见标点，匹配 `退出小智`、`结束对话`、`切回蓝牙` 等明确短句；命中后关闭音频通道并进入 `Idle`。
- 语音退出依赖服务端下发 `stt` 文本；如果当前服务端不下发该字段，S3 不会实现本地语音识别，语音退出不会生效。

## 4. 构建

使用 ESP-IDF 6.1.1（本机 EIM 安装）：

```powershell
. C:\Espressif\tools\Microsoft.v6.1.1.PowerShell_profile.ps1
cd D:\Q\ESP32\Smart_Speaker\AI_xiaozhi_esp32-s3\xiaozhi-esp32

# 正式固件（默认自动请求音频，GPIO1 仍可手动请求；中文唤醒词“你好小智”）
python scripts\build.py smart-speaker-s3 --name smart-speaker-s3 --wake-word nihaoxiaozhi

# 调试固件：麦克风 RMS/峰值、自动请求、测试语音；同样支持 GPIO1 手动请求
python scripts\build.py smart-speaker-s3 --name smart-speaker-s3-debug --wake-word nihaoxiaozhi
```

构建产物：

- `build/xiaozhi.bin`
- `build/merged-binary.bin`
- `build/generated_assets.bin`

不要烧录到未完成打板的硬件；本轮只做软件实现与编译验证。

## 5. 测试语音

`docs/s3_test.wav` 为原始“我是 ESP32-S3”语音。转换脚本：

```powershell
python tools\wav_to_pcm.py
# 默认输出 main/assets/s3_test_24k.pcm（24 kHz / 16-bit / mono）
```

调试固件通过 `EMBED_FILES` 嵌入该 PCM，在 `CONFIG_SMART_SPEAKER_AUDIO_TEST=y` 时由独立任务播放；正式固件不嵌入。测试语音不是 TTS 替代品。

## 6. 当前验证状态

- A. 代码实现：已完成板级、codec、UART 状态机、Application 钩子、中文日志、调试变体。
- B. 软件编译：ESP-IDF 6.1.1 下 `smart-speaker-s3` 与 `smart-speaker-s3-debug` 均编译通过；app 约 2.1 MB / 2.26 MB，4 MB app 分区剩余约 49% / 45%。
- C. 真实硬件：**未验证**。PCB 尚未打板；GPIO、I2S、UART、MUX 时序、PCM5102 输出和 INMP441 采集都必须在实物上复测。

### 2026-12-08 修复记录

1. **音频采样率读成 0 的根因已修复**：`SmartSpeakerAudioCodec` 曾在派生类中重复声明
   `input_sample_rate_`/`output_sample_rate_`，遮蔽了 `AudioCodec` 的同名基类成员，
   导致 `AudioService` 通过基类 getter 读到 0，Opus 解码器和输入/输出重采样器创建失败。
   现在删除重复成员，并在构造函数中直接给基类成员赋值。修复后 S3Audio 日志和
   AudioService 应使用 16000/24000，不再出现 `Incorrect dest/source sample rate(0)`。
2. **S3 UART1 初始化顺序已改为 IDF 6.1.1 UART echo 示例/WROOM 的顺序**：
   `uart_driver_install -> uart_param_config -> uart_set_pin`。
   之前是 `param_config -> set_pin -> driver_install`，现场表现为 RX 正常但 TX 没有输出；
   改为安装驱动后再做最终引脚映射，作为 TX 问题的软件侧修复尝试。
   如果重新烧录后 S3 GPIO9 仍无输出，则剩余原因在 GPIO9 焊盘/PCB 走线/引脚硬件。

## 7. 其他已知限制

- S3 板没有显示、LED、电池采样；这些仍在 WROOM。S3 没有屏幕时，配网/激活提示只能走串口日志或 AP Web，WROOM 的 LCD 尚未与 S3 状态联动；实物阶段需要确认激活码是否可见。
- 语音退出依赖服务端下发 `stt` 文本；S3 不做本地语音识别。
- 当前无播放参考通道，设备端 AEC 关闭；蓝牙音乐播放期间的唤醒稳定性未验证。
- `AUDIO_I2S_MIC_RAW_SHIFT=16` 基于 INMP441 24-bit 左对齐的常规配置；若实物 `raw` 形态不符，先核对数据手册/示波器，再调整该宏，不要盲目改协议。
