# CarNav项目说明

本文档按 `src/` 下的功能模块梳理项目结构、常用启动入口和关键参数。

## 模块总览
| 项目 | 本项目的具体要求 |
|---|---|
| 软件环境 | 按当前环境复现，用 Ubuntu 22.04、ROS 2 Humble。除 ROS 基础包外，还需要 colcon、rosdep、PyQt5、Python Xlib、RViz2、Cartographer、Nav2 及其 RViz 插件。相机预览用到 cv_bridge 和 OpenCV，串口驱动用到 pyserial。 |
| 厂商 SDK | MID360 驱动在编译时查找 Livox-SDK2 的共享库和头文件；D435 需要匹配的 realsense-ros 和 librealsense2。当前本机 RealSense 源码提交是 7a87097c499e。不能假设普通 ROS 安装已包含这些依赖。 |
| 设备配置 | 当前 NUC 的系统规则生成 /dev/chassis_stm32 和 /dev/imu，不在 install/ 里；新机需要配置 udev 和串口访问权限。底盘规则还匹配了具体 STM32 序列号，换板时不能照抄。设备网当前是 NUC 192.168.31.10、MID360 192.168.31.101、xArm 192.168.31.100，与登录 NUC 的 SSH 地址是两回事。 |
| 工作区和地图 | 带上源码、模型、配置和 src/map，在新机重新编译，不要复制旧机的 build/、install/。控制台默认从工作区找 src/map；地图另存时可设 CARNAV_MAP_DIR，建图账号要有写权限。 |

- `bringup/`：顶层启动入口。负责组合车体描述、MID360、WIT IMU、STM32 底盘串口、xArm、SLAM、定位和导航等节点。
- `robot/`：机器人本体资源与硬件驱动。`arm/` 集中机械臂 SDK、控制、遥控和 `xarm_description`；旧 `drivers/xarm_driver` 保留为回退。
- `slam/`：建图与定位相关包，分别位于 `mapping/` 和 `localization/`。当前仍是 Cartographer 2D `/scan` 链路，尚未完成 MID360 点云方案重构。
- `navigation/`：Nav2 参数、地图服务器和导航启动包。当前 obstacle layer 仍以 `/scan` 为主，尚未完成 MID360 点云障碍层方案重构。
- `map/`：实车本地地图目录，当前版本不随源码分发。
- `tasks/`：应用层任务。独立抓放演示见 [gptask](tasks/gptask/README.md)。
- `ui/`：实车 PyQt5 控制台。
- `docs/`：实车能力、上位机说明及共享笔记；日常命令另见 [Command/](Command/)。

## 1.bringup

`bringup` 是当前项目的顶层启动包。它本身不实现复杂业务逻辑，主要负责把各模块的 launch 文件和少量前置检查脚本串起来。

### launch 文件

#### `launch/run_mobile_manipulator.launch.py`

基础启动入口，组合以下节点：

- `mycar_description/launch/run_description.launch.py`：发布唯一模型；整车通过 `arm_model:=auto|live|hidden` 选择机械臂显示方式。
- `run_mid360.launch.py`：启动 MID360 和二维转换；单独测 /scan 也需要模型提供安装 TF。
- `run_chassis.launch.py`：启动 STM32 底盘串口和 WIT IMU（可用 `use_imu:=false` 关闭 IMU）。
- `camera_ros2/launch/camera.launch.py`：启动 D435，不另开预览窗口。
- `run_arm.launch.py`：启动 xArm 节点。

当前 rplidar 已从项目中删除，`run_mobile_manipulator.launch.py` 不再启动单线雷达。

#### `launch/devices/run_mid360.launch.py`

单独启动 MID360 的入口。固定格式（非启动开关）：

- `xfer_format=0`：发布 `sensor_msgs/PointCloud2`。
- `multi_topic=0`：所有 Livox 雷达共用 `/livox/lidar` 话题。
- `frame_id=livox_frame`：点云消息 frame。

公开参数：

- `publish_freq=10.0`：点云发布频率 10Hz。
- `mid360_config_file=.../MID360_config.json`：MID360 网络配置。
- `use_rviz=false`：默认不打开 RViz。

当前配置文件中的网段为：

- 上位机：`192.168.31.10`
- MID360：`192.168.31.101`

#### `launch/devices/run_chassis.launch.py`

默认随底盘启动 IMU，可用 `use_imu:=false` 关闭。串口节点的下列参数在 `serial_to_stm_py/config/chassis.yaml` 中配置，用 `chassis_config_file` 选择文件，不再逐个传 launch 参数：

- `serial_port=/dev/chassis_stm32`
- `baudrate=115200`
- `send_period=0.02`
- `cmd_timeout=0.25`
- `vxy_deadzone=0.0`
- `wz_deadzone=0.0`

`serial_node` 只订阅 `/cmd_vel` 并持续向 STM32 发送旧协议速度包，不读取 STM32 ODO/IMU 回传，也不从下位机发布 `/odom`。

当前下发协议：

- header：`NUCB`
- len：`0x0C`
- cmd：`101`
- data：little-endian float `vx, vy, wz`
- crc8：1 byte

`send_period=0.02` 表示上位机 50Hz 给 STM32 发速度帧。`cmd_timeout=0.25` 是上位机侧 watchdog：超过 0.25 秒没有新的 `/cmd_vel`，就持续发送零速度。

#### `launch/devices/run_arm.launch.py`

默认启动新的 `arm_control/control_node`，只读连接，不自动使能、回位或修改 TCP。
`arm_allow_motion:=true` 是显式的运动许可。独立遥控窗口需先获取控制权再使能；Qt 控制台则在获取控制权成功后请求使能，均以驱动反馈为准。
`arm_mock:=true` 可无硬件测试；`arm_driver:=legacy` 切回旧 `xarm_control/xarm_ros_node`，禁止自动 home。
抓放演示 `gptask` 使用目标位姿服务，需要选择 legacy。

新遥控入口为 `ros2 run bringup teleop_arm`、`ros2 run bringup teleop_mobile_arm`。
原底盘单独遥控保持不变。完整步骤与安全限制见 [实车遥控说明](robot/arm/README.md)。

#### `launch/run_teleop.launch.py`

以 launch 方式启动 `teleop_twist_keyboard`，默认参数：

- `speed=0.2`
- `turn=0.3`
- `repeat_rate=30.0`
- `key_timeout=0.2`

这个 launch 适合查看和覆盖参数，但键盘遥控更推荐使用 `ros2 run bringup teleop_keyboard`，因为它直接占用当前终端输入，行为更可控。

#### `launch/run_slam.launch.py`

建图入口，启动流程：

1. include `run_mobile_manipulator.launch.py`
2. 启动 `carto_mapping/imu_gate`
3. include `carto_mapping/launch/mapping.launch.py`

主要参数：

- `configuration_basename=carto_2d_mapping.lua`
- `imu_topic=/imu/data_cartographer`
- `imu_min_acc_norm=0.1`
- `resolution=0.05`
- `publish_period_sec=1.0`
- `use_rviz=true`，默认加载 `bringup/rviz/mapping.rviz`

MID360 点云先转换为二维扫描，Cartographer 消费的是 `/scan`，不是原始三维点云。

#### `launch/run_nav.launch.py`

导航入口，启动流程：

1. include `run_mobile_manipulator.launch.py`
2. `wait_for_nav_inputs.py` 等待 `/scan` 和 `/imu/data`
3. include `carto_localization/launch/localization.launch.py`
4. `wait_for_nav_tf.py` 等待 TF、`/odom` 和 `/scan`
5. include `carto_navigation/launch/nav.launch.py`

主要参数：

- `map_name=lab612`
- `configuration_basename=carto_2d_localization.lua`
- `odom_frame=odom`
- `base_frame=base_footprint`
- `use_rviz=true`，默认加载 `bringup/rviz/navigation.rviz`
- `record_debug=false`
- `debug_bag_prefix=~/CarNav/debug_bags/run_nav_debug`

`record_debug=true` 时会录制 TF、`/scan`、`/imu/data`、`/odom`、`/cmd_vel`、Nav2 action、costmap 等调试话题。

注意：该链路当前仍等待 `/scan`，因此还不是 MID360 最终导航方案。

### 辅助脚本

#### `scripts/wait_for_nav_inputs.py`

导航启动前的传感器输入检查脚本。默认检查：

- `/scan` 至少收到 3 帧。
- `/imu/data` 至少收到 10 帧。
- 超时时间 30 秒。

检查失败时 `run_nav.launch.py` 会停止后续定位和导航启动。

#### `scripts/wait_for_nav_tf.py`

导航启动前的 TF 和基础话题检查脚本。默认检查：

- `map -> odom`
- `odom -> base_footprint`
- `/odom` 有发布者。
- `/scan` 有发布者。
- 连续通过 3 次后才启动 Nav2。

### 键盘遥控为什么这样做

推荐入口：

```bash
ros2 run bringup teleop_keyboard
```

当前脚本内容等价于：

```bash
xset r rate 150 30
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.2 \
  -p turn:=0.3 \
  -p repeat_rate:=30.0 \
  -p key_timeout:=0.2
```

退出时脚本会自动恢复键盘 repeat：

```bash
xset r rate 500 25
```

参数含义：

- `speed=0.2`：线速度基准，单位 m/s。
- `turn=0.3`：角速度基准，单位 rad/s。
- `repeat_rate=30.0`：理论上表示按住按键时 30Hz 发布命令。
- `key_timeout=0.2`：理论上表示 0.2 秒无按键后发布零速。

但当前 Ubuntu/ROS2 Humble 中安装的 `teleop_twist_keyboard` 实现只读取 `speed` 和 `turn`，没有实际使用 `repeat_rate` 和 `key_timeout`。它依赖系统键盘自动重复事件。默认系统键盘长按通常是：按下立即产生一次事件，等待几百毫秒后才开始连续重复。

如果系统键盘首个 repeat 延迟超过 `serial_node` 的 `cmd_timeout=0.25`，底盘表现就是：

1. 按下按键，底盘先动一下。
2. 键盘 repeat 还没开始，上位机串口节点超时，发送零速度。
3. 键盘 repeat 开始，底盘恢复连续运动。

因此脚本启动时临时执行：

```bash
xset r rate 150 30
```

含义：

- `150`：按住按键后 150ms 开始自动重复。
- `30`：开始重复后每秒产生 30 次按键事件。

这样第二个按键事件会在 `serial_node cmd_timeout=0.25` 之前到达，避免长按时中间归零。退出时恢复到 `500 25`，避免正常打字时过于容易连击。

当前遥控链路实际生效关系：

- `xset r rate 150 30` 决定长按键盘事件节奏。
- `speed/turn` 决定 `/cmd_vel` 的速度大小。
- `serial_node send_period=0.02` 决定上位机 50Hz 向 STM32 发送速度帧。
- `serial_node cmd_timeout=0.25` 负责上位机侧兜底停车。
- STM32 侧仍应保留自己的接收超时保护，不能只依赖上位机停车。

## 2.robot

`robot` 目录放机器人本体描述、第三方硬件驱动和自定义硬件控制包。当前正在重点维护的是 `robot/mycar_description`，其中 `car.urdf.xacro` 是带机械臂、MID360、IMU、支撑板和支撑架的主模型文件。

### `mycar_description` 模型约定

当前机器人模型采用 ROS 常用车体坐标：

- `x`：车头方向为正。
- `y`：车体左侧为正。
- `z`：竖直向上为正。
- 长度单位统一为米，角度单位统一为弧度。

TF 根部约定为：

- `base_footprint`：地面投影基准，近似位于车体中心的地面点。
- `base_link`：车体主坐标系，相对 `base_footprint` 抬高 `0.075564m`。

因此，从 `base_link` 的 `z` 坐标换算到离地高度时，使用：

```text
ground_z = base_link_z + 0.075564
```

右前轮中心在 `base_link` 下的坐标为：

```text
front_right_joint = 0.186 -0.239 0
```

现场做水平位置标定时，常用右前轮中心作为间接参考。换算关系为：

```text
dx_from_front_right = target_x - 0.186
dy_from_front_right = target_y - (-0.239)
```

也就是说，`dx_from_front_right` 为正表示目标在右前轮前方，`dy_from_front_right` 为正表示目标在右前轮左侧。

### 当前主模型文件

当前带机械臂模型为：

- `robot/mycar_description/urdf/car.urdf.xacro`

该文件包含：

- 底盘主体：`base_link`
- 四个轮子：`front_left_link`、`front_right_link`、`back_left_link`、`back_right_link`
- 支撑板：`board`
- 支撑架：`support`
- MID360：`livox_frame`
- IMU：`imu_link`
- xArm6 机械臂、夹爪和末端 RealSense 模型

### 关键标定参数

以下参数来自当前 `car.urdf.xacro`。其中 `base_link_xyz` 是写在 URDF/xacro 中的 joint origin；`ground_z` 是按 `base_link` 离地 `0.075564m` 换算后的离地高度；`dx/dy` 是相对右前轮中心的水平偏移。

|   部件   |                  joint/link                |  base_link_xyz  |         rpy         |   ground_z   |     相对右前轮水平偏移     |
| -------- | ----------------------------------------- | --- -------------| ------------------ | --- ---------| ----------------------- |
| 右前轮中心 | `front_right_joint` -> `front_right_link` | `0.186 -0.239 0` |      `0 0 0`       |  `0.075564m` | `dx=0, dy=0` |
|  MID360  |       `livox_joint` -> `livox_frame`      | `0.278 0 0.163`  | `0 0.3490658504 0` |  `0.238564m` | `dx=+0.092m, dy=+0.239m` |
|   IMU    | `imu_joint` -> `imu_link` | `0.274 0 0.004436`| `0 0 0` | `0.080m` | `dx=+0.088m, dy=+0.239m` |
| xArm 底座（沿用启动值，尚非实测） | `xarm_link_base` | `0 0 0` | `0 0 0` | `0.075564m` | `dx=-0.186m, dy=+0.239m` |

MID360 的 pitch 为：

```text
0.3490658504 rad = 20 deg
```

该角度来自 3D 打印雷达支架的机械设计角度，当前按可信安装角处理，不用单次点云观测反标定。

### 视觉模型和几何模型

URDF 中要区分三类几何：

- `joint origin`：决定 TF 树和各 link 之间的真实几何关系。
- `visual origin`：只决定 RViz/Gazebo 中模型看起来的位置。
- `collision origin`：决定碰撞、接触和规划碰撞体。

当前 `car.urdf.xacro` 里，底盘、轮子、支撑板和支撑架的 STL 正在重新导出和校准。理想状态下，新导出的 STL 顶点坐标应与对应 link 坐标系重合，此时对应的 `visual origin` 应保持：

```text
xyz="0 0 0"
rpy="0 0 0"
```

如果 STL 导出后坐标原点不在预期位置，可以临时调整 `visual origin` 修显示效果，但这不会改变 TF，也不会改变碰撞模型。后续仿真若需要真实接触支撑，必须单独检查或补齐对应 `collision`。

当前 `board` 和 `support` 只用于视觉显示，没有定义碰撞体。也就是说，它们在 RViz 中可见，但不会在 Gazebo 接触仿真中提供实际支撑作用。
