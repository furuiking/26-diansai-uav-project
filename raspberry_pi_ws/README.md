# 树莓派 ROS 2 串口桥

`car_serial_bridge` 把 STM32F407 的 CRC16-Modbus ASCII 帧映射到 ROS 2，并严格区分 `ACK` 与 `READY`：只有机载控制器发布 `Task n Takeoff Authorized` 后才回复 READY。

```bash
cd raspberry_pi_ws
source /opt/ros/humble/setup.bash
sudo apt install python3-serial
colcon build --symlink-install
source install/setup.bash
ros2 run car_serial_bridge car_serial_bridge --ros-args \
  --params-file src/car_serial_bridge/config/serial_bridge.yaml
```

树莓派需禁用串口登录终端、启用 UART，并确保运行用户有 `/dev/serial0` 读写权限。本整合版的 Task Two 机载控制器已存在，因此 `mission_2_enabled` 默认为 `true`；如未完成实机验证，应改为 `false`。

F407 比赛固件还会在上电时发送 `RESET,1`。该桥接将它作为安全会话重置扩展，清空未完成任务/回复缓存后返回 ACK，然后等待 F407 的 PING。
