# 🤖 室内巡检机器人调度系统 (Indoor Inspection Robot Scheduling System)

![ROS2](https://img.shields.io/badge/ROS2-Humble-22314e)
![Python](https://img.shields.io/badge/Python-3.10%2B-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Classic-orange)
![RViz2](https://img.shields.io/badge/RViz2-Visualization-red)
![URDF](https://img.shields.io/badge/URDF-Xacro-green)
![TF2](https://img.shields.io/badge/TF2-odom--base-yellowgreen)

本项目是一个基于 **ROS2 Humble + Python** 的室内巡检机器人调度与仿真系统。系统围绕 `task_scheduler`、`robot_motion_sim`、`sensor_publisher` 三个核心节点，结合自定义 `msg/srv`、URDF/Xacro、TF2、RViz2 与 Gazebo，实现 **“任务派发 → 点位巡检 → 状态反馈 → 传感器可视化”** 的完整演示闭环，适合用于课程设计、ROS2 入门实践与机器人仿真学习。

## ✨ 核心特性

- 🚦 **服务式任务派发**：通过 `/dispatch_task` 服务接收 `task_id`、点位索引序列和线速度，并校验任务状态、点位索引与速度合法性。
- 🧭 **四状态调度状态机**：调度器在 `IDLE`、`MOVING`、`WAITING`、`COMPLETE` 之间切换，采用“转向优先”的差速控制策略，实现点到点巡检。
- 🚗 **差速底盘运动仿真**：`robot_motion_sim` 订阅 `/cmd_vel`，基于一阶积分模拟差速运动，并发布 `/odom` 与 `odom → base_footprint` 的 TF。
- 📡 **模拟传感器数据**：`sensor_publisher` 周期性发布 360 点 `LaserScan` 和 `BatteryState`，便于在 RViz2 中观察激光点云与电池状态。
- 🧩 **自定义 ROS2 接口**：独立 `inspection_interfaces` 功能包定义 `DispatchTask.srv` 与 `InspectionStatus.msg`，接口与业务节点解耦。
- 🖥️ **双仿真模式**：既支持不依赖 Gazebo 的纯 RViz2 仿真，也支持 Gazebo 物理仿真；Gazebo 模式使用差速驱动与激光雷达插件。

## 🏗️ 系统架构

系统采用 **“接口层 — 控制层 — 仿真层 — 可视化层”** 分层设计：

1. **接口层**：`inspection_interfaces` 定义任务派发服务与巡检状态消息。
2. **控制层**：`task_scheduler` 接收任务、维护状态机、读取里程计并发布运动指令与巡检状态。
3. **仿真层**：`robot_motion_sim` 模拟差速底盘运动并发布里程计与 TF；`sensor_publisher` 模拟激光雷达与电池数据。
4. **可视化层**：`robot_state_publisher` 加载 URDF，RViz2 显示机器人模型、TF 和激光点云；Gazebo 提供物理仿真与真实扫描。

```mermaid
flowchart LR
    U["用户 / 上位机"] -->|"/dispatch_task"| S["task_scheduler"]
    S -->|"/cmd_vel"| R["robot_motion_sim"]
    R -->|"/odom + TF"| S
    R -->|"/odom"| P["sensor_publisher"]
    P -->|"/scan /battery_state"| V["RViz2 / 监控端"]
    S -->|"/inspection_status"| V
    RS["robot_state_publisher"] -->|"URDF / static TF"| V
```

## 📁 项目代码结构

```text
inspection_robot_ws/
├── src/
│   ├── inspection_interfaces/          # 自定义 msg/srv 接口包
│   │   ├── msg/
│   │   │   └── InspectionStatus.msg
│   │   ├── srv/
│   │   │   └── DispatchTask.srv
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   └── inspection_system/              # 节点、launch、URDF、world、RViz 配置
│       ├── inspection_system/
│       │   └── nodes/
│       │       ├── task_scheduler.py   # 任务调度器
│       │       ├── robot_motion_sim.py # 差速运动仿真
│       │       └── sensor_publisher.py # 模拟激光与电池
│       ├── launch/
│       │   ├── inspection_sim.launch.py
│       │   └── inspection_gazebo.launch.py
│       ├── urdf/
│       │   └── inspection_robot.urdf.xacro
│       ├── worlds/
│       │   └── inspection_room.world
│       ├── config/
│       │   └── rviz2.rviz
│       ├── resource/
│       │   └── inspection_system
│       ├── setup.py
│       ├── setup.cfg
│       └── package.xml
├── docs/
│   └── 设计文档.md
└── README.md
```

## 🚀 快速开始

### 1. 环境准备

- Ubuntu 22.04（或 Windows + WSL2）
- ROS2 Humble
- Python 3.10+
- `colcon`、`rosdep`
- 可选：Gazebo Classic、`ros-humble-gazebo-ros-pkgs`

### 2. 构建工作空间

将 `src/inspection_interfaces` 与 `src/inspection_system` 放入 ROS2 工作空间的 `src/` 目录后执行：

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build --symlink-install
source install/setup.bash
```

### 3. 运行纯仿真模式

```bash
ros2 launch inspection_system inspection_sim.launch.py
```

该模式会启动 `robot_state_publisher`、`task_scheduler`、`robot_motion_sim`、`sensor_publisher` 与 RViz2。默认开启 `auto_start`，机器人会自动执行一次 A → B → C → D 的环形巡检。

### 4. 运行 Gazebo 仿真模式

```bash
ros2 launch inspection_system inspection_gazebo.launch.py
```

如需无界面后台运行：

```bash
ros2 launch inspection_system inspection_gazebo.launch.py gui:=false
```

### 5. 手动派发任务

```bash
ros2 service call /dispatch_task inspection_interfaces/srv/DispatchTask \
  "{task_id: 'task_01', waypoint_indices: [0, 1, 2, 3], speed: 0.3}"
```

### 6. 查看运行状态

```bash
ros2 topic echo /inspection_status
ros2 topic echo /scan --once
ros2 topic echo /battery_state --once
ros2 run tf2_tools view_frames
```

## 📚 接口设计

### 服务 `/dispatch_task`

文件：`src/inspection_interfaces/srv/DispatchTask.srv`

| 方向 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 请求 | `task_id` | `string` | 任务编号 |
| 请求 | `waypoint_indices` | `int32[]` | 要巡检的点位索引序列 |
| 请求 | `speed` | `float32` | 本次任务线速度 |
| 响应 | `success` | `bool` | 是否接受任务 |
| 响应 | `message` | `string` | 拒绝原因或接受提示 |

调度器仅在 `IDLE` 或 `COMPLETE` 状态接受任务；在 `MOVING`、`WAITING` 状态返回 `Robot is busy`。

### 话题 `/inspection_status`

文件：`src/inspection_interfaces/msg/InspectionStatus.msg`

主要字段包括 `state`、`current_waypoint`、`battery`、`x`、`y`、`theta`、`linear_velocity`、`angular_velocity`，并携带 `robot_id`、`task_id` 与 `header`。

## ⚙️ 关键参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `waypoints` | `[0, 0, 1, 0, 1, 1, 0, 1]` | 扁平坐标数组，按 `x0, y0, x1, y1, ...` 解析 |
| `speed` | `0.3` | 默认线速度，单位 m/s |
| `waypoint_dwell` | `2.0` | 到点停留时间，单位 s |
| `tolerance` | `0.08` | 到点判定距离，单位 m |
| `inspection_loop` | `false` | 是否循环巡检 |
| `auto_start` | `true` | 启动后是否自动执行示例巡检 |

## 🧪 测试验证

### 接口测试

```bash
ros2 interface show inspection_interfaces/srv/DispatchTask
ros2 interface show inspection_interfaces/msg/InspectionStatus
```

### 服务派发测试

```bash
ros2 service call /dispatch_task inspection_interfaces/srv/DispatchTask \
  "{task_id: 'test_01', waypoint_indices: [0, 2], speed: 0.25}"
```

预期返回 `success: true`，机器人前往 0 号点，再前往 2 号点。任务执行期间再次派发应返回 `success: false, message: Robot is busy`。

### 状态与传感器测试

```bash
ros2 topic echo /inspection_status --once
ros2 topic hz /scan
ros2 topic echo /battery_state --once
ros2 run tf2_tools view_frames
```

预期 `/scan` 发布频率约为 10 Hz，TF 树应包含 `odom`、`base_footprint`、`base_link`、`left_wheel`、`right_wheel`、`laser_link`。

## 🛠️ 工程化说明

- 接口包与应用包职责分离：`inspection_interfaces` 只负责消息与服务定义，`inspection_system` 负责节点与仿真资源。
- 使用 `ament_python` 的 `data_files` 安装 `launch`、`urdf`、`worlds`、`config`，保证 `ros2 launch` 能正确定位资源。
- 通过 `entry_points` 注册 `task_scheduler`、`robot_motion_sim`、`sensor_publisher` 三个可执行文件。
- 所有节点在捕获 `KeyboardInterrupt` 后正常销毁节点并关闭 `rclpy`。
- Gazebo 模式关闭运动仿真节点与模拟传感器节点，避免 `/odom`、`/scan` 话题重复发布。

## 📌 后续改进方向

- 接入 `nav2`，增加避障、局部路径规划与全局路径规划能力。
- 增加 SLAM 建图节点，输出 `OccupancyGrid` 地图。
- 增加电量低于阈值自动返航逻辑。
- 增加任务队列持久化与任务回放功能。
