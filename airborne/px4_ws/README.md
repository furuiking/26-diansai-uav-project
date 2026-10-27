# 机载端

主用节点为 `car_state_track_car`，它同时管理 Task One 与 Task Two，两个任务不允许并发飞行。

## 脚本

- `start_car_state_missions.sh`：手动联调入口，启动 Micro XRCE-DDS Agent、Livox、Faster-LIO、里程计桥接和统一任务控制器。
- `start_itself_and_init.sh`：开机自启入口，为等待飞控上电保留 80 秒延时。
- `start_car_state_track_car.sh`：历史单任务入口。
- `start_car_state_land_on_car.sh`：历史平台降落入口。
- `start_car_state_takeoff.sh`：早期简化起飞节点入口。
- `gpio18_startup_pulse.py`：Jetson 物理排针 18 启动信号。

## 构建

```bash
cd /workspace/px4_ws
source /opt/ros/humble/setup.bash
source /home/planck/px4_Offboard/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

参数位于 `src/car_state_track_car/config/`：`track_car.yaml` 对应 Task One，`land_on_car.yaml` 对应 Task Two。飞行前必须核对高度、速度、点位坐标、相机方向与 PX4 NED 坐标系。
