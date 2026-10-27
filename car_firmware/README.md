# STM32F407 小车固件

`f407_line_follower/` 来自 `ds_backup_20260803_比赛版_直线PWM153_右追080备份`，已剔除 Keil 对象文件、日志和 CMSIS 示例，保留：

- CubeMX 配置 `ds.ioc`；
- `Core/`、`hardware/`、`middle/` 实际工程源码；
- 当前 Keil MDK 工程与启动文件；
- 工程所需 HAL/CMSIS 驱动；
- `releases/competition_20260803_pwm153_right080.hex` 已构建比赛版。

## 比赛参数摘要

- 直线 PWM 上限：153；
- 弯道 PWM 上限：195；
- 最小运行 PWM：78；
- 丢线右搜速度：0.80；
- USART1：PA9 TX / PA10 RX，115200 8N1；
- 任务安全状态机：`WAIT_ACK` 期间停车，仅匹配 `READY,MISSION:n` 后启车；
- ACK 超时 300 ms、最多重发 3 次，READY 等待 25 s 并使用同一帧查询缓存结果。

## 构建与烧录

1. 使用 STM32CubeMX 打开 `ds.ioc` 核对引脚，不要盲目重新生成覆盖 `USER CODE` 之外的手工逻辑。
2. 用 Keil MDK 打开 `MDK-ARM/ds.uvprojx`。
3. 选择 STM32F407VETx 目标并编译，确认无错误/警告后烧录。
4. 如只需恢复已验证版，可直接烧录 `releases/competition_20260803_pwm153_right080.hex`。

串口帧和 ACK/READY 状态机详见 `../docs/F407_树莓派_ROS2串口通信开发规范.md`。
