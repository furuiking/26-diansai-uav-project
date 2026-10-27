# 26电赛无人机项目

该工程将机载 ROS 2 / PX4 任务控制与 Qt 6 地面站整合到一个仓库。机载端负责定位、离板控制、航线、视觉伴飞/抛投和平台降落；地面站显示小车/无人机点位与动作，并可下发两类任务。

## 目录

```text
26电赛无人机项目/
├─ car_firmware/          # STM32F407 小车比赛固件与已验证 HEX
├─ raspberry_pi_ws/       # F407 串口 ↔ ROS 2 桥接
├─ airborne/px4_ws/       # Jetson/PX4 机载 ROS 2 工作区
│  ├─ src/car_state_track_car/  # 统一任务控制器（主用）
│  └─ src/car_state_takeoff/    # 早期单任务控制器（保留）
├─ ground_station/        # Qt 6 + rclcpp 地面站
└─ docs/                 # 通信协议、原始规范与联调检查表
```

`build/`、`install/`、`log/`、`__pycache__/` 和历史备份已从交付版中剔除，避免把旧机器的编译产物带入新环境。

## 系统链路

```text
F407 任务按键
  → 115200 8N1 + CRC16 串口帧
  → 树莓派 car_serial_bridge
  → ROS 2 /car/state
  → Jetson 统一任务控制器 → PX4 ARM
  → /Drone/state: Task n Takeoff Authorized
  → 树莓派 READY,MISSION:n
  → F407 启动小车运动
```

安全约束：F407 收到 ACK 后仍须保持停车，只能在收到序号、任务号和 CRC 都匹配的 READY 后进入运动状态。

## 任务定义

| 任务 | 触发字符串 | 主要流程 |
|---|---|---|
| Task One | `Set off for Task One` | 起飞至 1.3 m，执行 A→B→C→D 航线；发现小车后伴飞对中、抛投、返航并在平台上降落 |
| Task Two | `Set off for Task Two` | 起飞至 1.3 m，寻找降落平台，视觉对中后受控下降 |

## 机载端快速开始

默认部署路径为 `/workspace/px4_ws`，外部 PX4/Faster-LIO 工作区为 `/home/planck/px4_Offboard`。

```bash
cd /workspace/px4_ws
source /opt/ros/humble/setup.bash
source /home/planck/px4_Offboard/install/setup.bash
colcon build --symlink-install
chmod +x ./*.sh ./gpio18_startup_pulse.py
./start_car_state_missions.sh
```

`start_itself_and_init.sh` 是开机自启版，会等待 80 秒后启动 DDS Agent。手动联调使用无延时的 `start_car_state_missions.sh`。

## 树莓派串口桥

```bash
cd raspberry_pi_ws
source /opt/ros/humble/setup.bash
sudo apt install python3-serial
colcon build --symlink-install
source install/setup.bash
ros2 run car_serial_bridge car_serial_bridge --ros-args \
  --params-file src/car_serial_bridge/config/serial_bridge.yaml
```

F407 源码与比赛版 HEX 见 `car_firmware/f407_line_follower/`。当前集成版默认开启 Task Two；若尚未完成实机验证，将树莓派参数 `mission_2_enabled` 改为 `false`。

## 地面站快速开始

地面站需与机载端使用相同 `ROS_DOMAIN_ID`，且网络允许 ROS 2 DDS 发现。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
colcon build --base-paths ground_station
source install/setup.bash
ros2 run diansai26_ground_station dianasai26
```

完整版通过 CMake/colcon 构建，可实时订阅 ROS 2 话题并下发任务。`26电赛.pro` 仅用于无 ROS 环境下预览 UI，任务按钮会禁用。

## 联调

1. 断开电机动力并拆下桨叶，先验证 F407—树莓派 PING/ACK 串口链路。
2. 启动机载端，确认 `/Drone/state` 收到 `Init OK!`。
3. 启动地面站，用 `ros2 topic list` 确认多机话题可见。
4. 用命令行模拟 `/car_info`、`/uav_info`、`/uav_action`，确认界面刷新。
5. 无桨叶验证 ACK 期间停车、READY 后启车、NACK/超时始终停车。
6. 完成 PX4 失控保护、手动接管和场地清空检查后，再安装桨叶进行低高度测试。

详细话题与整合帧协议见 [docs/通信协议.md](docs/通信协议.md)，上场前检查见 [docs/联调与安全检查.md](docs/联调与安全检查.md)。用户提供的 2026-08-01 规范原文保存在 [docs/F407_树莓派_ROS2串口通信开发规范.md](docs/F407_树莓派_ROS2串口通信开发规范.md)。
