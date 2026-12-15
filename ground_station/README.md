# Qt 6 / ROS 2 地面站

地面站实时订阅 `/car_info`、`/uav_info`、`/uav_action` 和 `/Drone/state`，并向 `/car/state` 下发 Task One/Task Two 指令。下发前有二次确认，但它不代替 PX4 失控保护和人工接管。

正式比赛的整车流程应以 F407 任务按键为唯一入口，由 ACK/READY 握手同步小车与无人机。界面中的 Task One/Task Two 按钮主要用于无人机单机联调，不会让小车获得 READY。

## 导出最近日志

收到消息后，选择「文件 → 导出最近日志…」即可将当前日志保存为 UTF-8 文本。导出内容以点击时为准，最多保留最近 200 个文本段落。选取路径期间收到的新消息只在窗口中更新。取消保存不会清空日志。

## 完整版（推荐）

依赖 ROS 2 Humble、Qt 6 Widgets 与 CMake：

```bash
source /opt/ros/humble/setup.bash
cd <项目根目录>
colcon build --base-paths ground_station
source install/setup.bash
ros2 run diansai26_ground_station dianasai26
```

## 界面预览版

不带 ROS 2 的环境可用 Qt Creator 打开 `26电赛.pro`。该模式只预览界面，任务按钮会禁用，不能收发真实话题。
