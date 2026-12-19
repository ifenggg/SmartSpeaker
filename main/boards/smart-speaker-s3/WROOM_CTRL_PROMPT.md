# 给 WROOM 开发助手的任务

仅修改 D:\Q\ESP32\Smart_Speaker 的 WROOM 工程。中文沟通。实际板型 ORIG，烧录基线 13a8ff0，先检查当前分支、git status、工程说明与最新文件，保留其他改动。不要把未跟踪的 AI_xiaozhi_esp32-s3/ 或 sdkconfig.before_hw_test 加入 Git。禁止修改 S3、S3_test、引脚、功放硬件配置、I2S 格式、依赖锁或生成文件，未经授权不提交、不推送、不烧录。使用 WROOM 自己的 IDF 环境。若文件与下述行为冲突先说明。

## 任务

给现有 UART1 115200 8N1 增加小智语音设备控制。先阅读 main/s3_link.c、audio_source.c、audio_events.h、bt_app_core.c、bt_app_av.c、audio_vol.c/.h、led_strip.c/.h、ui.c 及相关头文件。复用已有 UART 收发任务、事件队列、音源状态机、AVRCP 和 UI 控制路径，不要另开 UART。原 REQ/PREPARE/READY/START/ACTIVE/OWNER/ACK_OWNER/RELEASE/STOP/STOPPED 的格式、序号、超时与归还逻辑保持兼容。

## 已确定的 S3 协议

每行 ASCII，逗号分隔，以 LF 结束，容忍接收 CRLF。S3 只在已获得 OWNER:S3 时发送。控制 seq 为独立十进制 uint32，1 到 4294967295，重启从 1 开始，和所有权 seq 不关联。一次只有一条待确认，S3 等待约 2 秒，不重发。WROOM 应快速应答，不能等 RELEASE 才 ACK，否则相互等待。

~~~text
CTRL:PLAY,<seq>
CTRL:PAUSE,<seq>
CTRL:NEXT,<seq>
CTRL:PREV,<seq>
CTRL:LIGHT_ON,<seq>
CTRL:LIGHT_OFF,<seq>
CTRL:VOL_UP,<seq>
CTRL:VOL_DOWN,<seq>
CTRL:BRIGHT_UP,<seq>
CTRL:BRIGHT_DOWN,<seq>
CTRL:VOL_SET,<seq>,<percent>
CTRL:BRIGHT_SET,<seq>,<percent>

CTRL_ACK:<原命令名>,<seq>
CTRL_ERR:<原命令名>,<seq>,<reason>
~~~

例如收到 CTRL:VOL_SET,17,30，成功只回 CTRL_ACK:VOL_SET,17，勿附加数值。失败如 CTRL_ERR:PLAY,18,NO_BT。reason 使用非空、无逗号的 ASCII 短码。检查长度、字段数、数字完整性、溢出和范围。SET 仅接受十进制整数 0..100。错误可用 BAD_ARG、UNKNOWN_CMD、NOT_OWNER、NO_BT、BUSY、FAILED。无法可靠解析命令名或 seq 时丢弃并记录。不能让 CTRL 错包影响音源状态机。应答经现有串行发送路径整行输出。

ACK 表示已执行，或延迟播放意图已可靠登记。只在接收成功后 ACK。当前接管周期内对重复命令和序号复用原应答，不重复改变音量或切歌，同序号异内容报错。跨接管清除缓存，避免 S3 重启复用序号误判。UART 回调只做解析和非阻塞投递，按现有任务模型串行更新状态，队列满要报错。

## 行为

1. S3 匹配 STT 后拦截本轮云端回答。收到 ACK 才在当前 B 路播本地“好的”，之后退出到 Idle，走原 RELEASE。ERR 或无应答也会退出，不播成功提示。控制处理本身绝不能抢先切换 MUX、关功放或发 STOP。
2. PAUSE 是用户明确暂停。即使 AI 接管时 WROOM 已经暂停了音乐，也要按成功处理并禁止这次归还自动 PLAY。若仍在播放，复用 bt_avrcp_pause_remote()。检查并正确处理 s_bt_paused_by_ai 和 s_bt_resume_allowed 等标志。
3. PLAY 是用户明确播放，包括点名歌曲的请求。只控制当前手机播放器，不搜索歌曲。确认蓝牙及 AVRCP 可用，登记本轮归还后播放意图并立即 ACK。等正常归还并切回 A 路后，通过 bt_avrcp_play_remote() 执行一次，即使进入 AI 前已暂停也允许播放。与原 resume_bt_after_ai() 合并决策，避免重复 PLAY，已播放则跳过。若登记后手机或串口屏有更新的手动操作，以最新用户操作为准。断连、异常恢复或会话结束清除过期意图，延迟执行失败记录日志。
4. NEXT/PREV 复用或补齐 AVRCP FORWARD/BACKWARD 的按下、释放流程。只切一次，正常保留接管前的播放/暂停意图，识别自身命令引起的播放状态变化，避免误判成手机干预。不要用功放开关或蓝牙任务挂起来替代媒体指令。未连接时媒体命令报 NO_BT，灯光和本机音量不依赖手机连接。
5. VOL_UP/DOWN 按本机音量满量程增减 10 个百分点并限幅。VOL_SET 将百分比四舍五入映射至 0..127，例如 (pct * 127 + 50) / 100。复用 audio_vol_get()/audio_vol_set()，同步串口屏 ui_push_bt_volume() 和原静音/恢复状态。不能改变手机绝对音量、固定 TRIM、睡眠 dim 或硬件电位器。S3 在 ACK 后独立增减 10 或设定同一百分比，不需要回传音量。
6. LIGHT_ON/OFF 只控制 WS2812 氛围灯，复用 leds_on()/leds_off() 及 UI 同步，不能反复 init/deinit。保留颜色、模式及用户亮度。不控制屏幕背光，不增加语音灯效与颜色接口。
7. BRIGHT_UP/DOWN 按 10 个百分点增减，BRIGHT_SET 设定 0..100%。建议增加独立用户亮度倍率，初值 100%，与原睡眠 leds_set_dim_permille() 相乘，不能互相覆盖。对静态和已有动画的最终输出统一生效，避免反复修改原 RGB 导致累计失真。关灯时只记住亮度，不擅自开灯。亮度 0 与电源开关状态分开。同步已有 UI 能表示的状态。

## 验收与汇报

- WROOM 编译验证，报告未验证项。无需实际烧录。
- 联调清单包括手机播放中说暂停后保持暂停，手机暂停时说放歌后只播放一次，切歌一次，灯光和音量命令后正常恢复原播放意图，用户手动干预优先，无蓝牙控制灯光，亮度与睡眠调暗叠加，音量和亮度 0/30/100 及边界步进。
- 检查无效参数、重复帧、断连、异常归还和超时。对照时序 CTRL → ACK → S3 播“好的” → RELEASE → STOP → STOPPED → OWNER:WROOM → ACK_OWNER:WROOM，确认无提前切断和重复 PLAY。保留普通 AI 对话、8 秒静音退出、语音退出、多轮追问、pending REQ 的现有行为。

## 注意
仅修改 D:\Q\ESP32\Smart_Speaker 的 WROOM 工程。
有不清楚的地方先问我。
