# space-arm · OpenArm v1.0（左臂真机 + Gazebo 仿真）

Ubuntu 24.04 + ROS 2 Jazzy 的 OpenArm 工作空间。实物是 **v1.0（`v10`）**，目前**只接了左臂**（`can1`）；Gazebo Harmonic 仿真仍支持双臂。

| 能力 | 入口 |
|---|---|
| 真机左臂（ros2_control + OpenArmHW） | `robot_ws/real_startall.sh` |
| 末端位置闭环（MoveIt IK/规划 → 关节轨迹） | `ros2 run armctrl_py armctrl`（订阅 `/target_pose`） |
| Gazebo 仿真（双臂 + 夹爪 + RViz） | `ros2 launch openarm_description gazebo_openarm.launch.py` |
| 只看模型 | `ros2 launch openarm_description display_openarm.launch.py` |

## 1. 目录

```
space-arm_ws/
├── docs/
│   ├── AI_HANDOFF.md               ← AI 开工必读（当前主线 / 硬约束 / 改动记录）
│   ├── AI_PROMPT.md                ← 新会话提示词模板
│   ├── PROJECT_MAP.md              ← 功能 → 文件 速查（人看的）
│   └── gazebo_simulation_guide.md  ← Gazebo 接入 / 排查（仅仿真）
├── robot_ws/
│   ├── openarm_left_control.urdf     ← 左臂专用 URDF（MoveIt 用绝对路径 include）
│   ├── openarm_bimanual_control.urdf ← 双臂原始 URDF（对照用）
│   ├── real_startall.sh / sim_startall.sh
│   └── src/                          ← 6 个包（见 §2）
├── openarm_hold.py                   ← 直接发 CAN MIT 帧保持位置的脚本（未跟踪）
└── README.md
```

## 2. 包

| 包 | 作用 |
|---|---|
| `openarm_description` | URDF/xacro、mesh、仿真 launch/世界、rviz |
| `openarm_hardware` | ros2_control 硬件接口 `OpenArmHW`（SocketCAN / CAN-FD / kp·kd） |
| `openarm_bringup` | 真机/假硬件 launch + 控制器 yaml |
| `openarm_moveit_config` | MoveIt：srdf / kinematics / joint_limits / move_group |
| `armctrl_py` | `ctrl_node`：`/target_pose` → MoveIt 规划 → 发 JTC 轨迹 |
| `realsense2_description` | 相机 URDF（未接入主链路） |

## 3. 快速开始

### 3.1 真机（左臂，can1）

```bash
cd /home/leo/space-arm_ws/robot_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
./real_startall.sh        # = left_only bringup + move_group + armctrl
```

启动后确认：

```bash
ros2 control list_controllers
# joint_state_broadcaster / left_joint_trajectory_controller / left_gripper_controller  active
```

### 3.2 末端位置闭环（会动，先小步）

```bash
ros2 topic pub --once /target_pose geometry_msgs/msg/PoseStamped \
"{header: {frame_id: 'openarm_body_link0'},
  pose: {position: {x: 0.0316, y: 0.1538, z: 0.2910},
         orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}"
```

`armctrl` 日志出现 `✅ 规划成功！共 N 个轨迹点` / `🚀 已成功下发轨迹到 ...` 即成功。目标在 `openarm_body_link0` 下，容差：位置 1 cm 盒（±5 mm）、姿态 0.05 rad。

### 3.3 仿真

```bash
source /opt/ros/jazzy/setup.bash && source robot_ws/install/setup.bash
ros2 launch openarm_description gazebo_openarm.launch.py              # GUI + RViz
ros2 launch openarm_description gazebo_openarm.launch.py gui:=false rviz:=false  # headless
```

仿真控制器是 `left_arm_controller` / `right_arm_controller`，和真机不同；要用 `armctrl` 跑仿真得加 `-p trajectory_topic:=/left_arm_controller/joint_trajectory`。

## 4. 构建

```bash
cd /home/leo/space-arm_ws/robot_ws
source /opt/ros/jazzy/setup.bash
colcon build                                        # 全量
colcon build --packages-select armctrl_py           # 只改控制节点
colcon build --packages-select openarm_moveit_config  # 只改 MoveIt 配置
```

> `install/` 是复制而非符号链接：改 `assets/`、`config/` 后必须重新 build。

## 5. 硬规则（违反必出问题）

| # | 规则 | 后果 |
|---|---|---|
| 1 | **同一时刻只跑一套栈** | 两个 `ros2_control_node` 抢 `can1` → 电机剧烈抖动 |
| 2 | 真机必须 `left_can_interface:=can1` | launch 默认 `can0`（DOWN），硬件初始化失败 |
| 3 | 目标姿态用 `quat=(1,0,0,0)`（精确 180°） | 微小倾斜会让 KDL IK 返回 `-31` |
| 4 | 轨迹必须覆盖该臂全部 7 个关节 | `allow_partial_joints_goal: false`，少给不报错但不动 |
| 5 | 发轨迹前把 `header.stamp` 改成 now | 过期轨迹被 JTC 丢弃 |
| 6 | 改 `assets/`、`config/` 后重新 `colcon build` | install 是复制，不重建等于没改 |
| 7 | 不要挪动仓库路径 | MoveIt 的 `config/openarm.urdf.xacro` 用**绝对路径** include `robot_ws/openarm_left_control.urdf` |

## 6. 抖动 / 不动 排查

```bash
# 1) 看是不是有多套栈（每类应只有 1 个）
pgrep -af 'ros2_control_node|move_group|armctrl|robot_state_publisher|rviz2'

# 2) 全部清干净
pkill -f 'bin/ros2 launch'; pkill -f 'lib/armctrl_py/armctrl'
pkill -f 'lib/moveit_ros_move_group/move_group'; pkill -f 'lib/controller_manager/ros2_control_node'
pkill -f 'lib/robot_state_publisher/robot_state_publisher'; pkill -f 'lib/rviz2/rviz2'

# 3) 只启动一次
./real_startall.sh
```

其它常见原因：

- **发目标不动**：`trajectory_topic` 不是当前实际控制器（真机 `left_joint_trajectory_controller`，仿真 `left_arm_controller`）。
- **规划失败 `99999`**：`openarm_moveit_config/config/joint_limits.yaml` 缺加速度限值（TOTG 需要）。
- **MoveIt Execute 无效**：`moveit_controllers.yaml` 里的控制器名与实际不一致（写的是 `openarm_left_controller`）。

## 7. 文档

| 文档 | 用途 |
|---|---|
| [`docs/AI_HANDOFF.md`](docs/AI_HANDOFF.md) | **AI 开工必读**：当前主线、接口、参数、硬约束、改动记录 |
| [`docs/PROJECT_MAP.md`](docs/PROJECT_MAP.md) | 功能 → 文件 速查 |
| [`docs/AI_PROMPT.md`](docs/AI_PROMPT.md) | 新会话提示词模板 |
| [`docs/gazebo_simulation_guide.md`](docs/gazebo_simulation_guide.md) | Gazebo 仿真接入 / 排查（仅仿真） |
