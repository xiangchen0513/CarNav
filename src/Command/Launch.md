# 启动命令
先在 NUC 的每个终端执行 `source ~/CarNav/install/setup.bash`。查看入口参数只需加 `--show-args`，不会启动设备。

| bringup 入口 | 公开参数（括号内为默认值） |
|---|---|
| `run_mobile_manipulator.launch.py` | `use_chassis`、`use_mid360`、`use_arm`、`use_camera`（均 true）；`arm_model`（auto）、`show_camera_preview`（false）、`camera_config_file`（d435.yaml） |
| `run_arm.launch.py` | `arm_driver`（new，可选 legacy）、`arm_mock`（false）、`arm_allow_motion`（false）、`arm_config_file`（arm_control.yaml）、`use_description`（false） |
| `run_chassis.launch.py` | `use_imu`（true）、`chassis_config_file`（chassis.yaml） |
| `run_mid360.launch.py` | `use_rviz`（false）、`publish_freq`（10 Hz）、`mid360_config_file`（MID360_config.json） |

整车的 `--show-args` 只列组合入口；设备参数仍能同名传入，例如 `use_imu:=false`、`arm_driver:=legacy` 或 `chassis_config_file:=/path/to/chassis.yaml`。例外：整车自己发布唯一模型，不透传机械臂的 `use_description`，也不启动雷达独立 RViz。

## [遥控]命令
### 遥控
```bash
ros2 run bringup teleop_keyboard
# 原生终端入口（二选一）：ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run bringup teleop_arm
ros2 run bringup teleop_mobile_arm
ros2 run robot_ui console

```

## [硬件打包启动]命令
### 1）启动所有硬件节点（底盘+雷达+imu+机械臂+相机）
```bash
ros2 launch bringup run_mobile_manipulator.launch.py
```
### 2）仅准备移动平台和传感器（保留整车模型）
```bash
ros2 launch bringup run_mobile_manipulator.launch.py use_arm:=false use_camera:=false
```

整车的 `use_arm` 只管驱动，`arm_model:=auto|live|hidden` 管显示。默认 auto，不弹 RViz 或相机预览窗口。

- `use_arm:=false`：保留机械臂模型，采用 `mycar_description/config/arm_display_pose.yaml` 中的展示角度（弧度）；不会驱动机械臂。
- `use_arm:=true`：模型跟随真实 `/joint_states`；没有反馈时不回退到展示角。
- 驱动在另一个终端提供反馈时，用 `use_arm:=false arm_model:=live`。不显示机械臂用 `arm_model:=hidden`，同时不启动其驱动再加 `use_arm:=false`。

旧整车参数 `external_arm_feedback:=true` 对应 `arm_model:=live`，`include_arm:=false` 对应 `arm_model:=hidden`。旧命令仍可用，不要把旧参数和显式 live/hidden 混用。独立模型入口的 `include_arm` 不变。

固定模式的关节消息仅发在 `/arm_display/joint_states`，但整车 TF 中的机械臂姿态也是展示值，不能当作实车测量用于抓取。

```bash
ros2 launch bringup run_mobile_manipulator.launch.py show_camera_preview:=true
```

已经启动整机后，不要重复启动独立相机驱动；可用 `ros2 run camera_ros2 preview`
仅订阅画面。`gptask` 共用 ROS 相机；使用 SDK 直接取流时需要 `use_camera:=false`。

机械臂默认使用新 `arm_control`，启动只读；新遥控需要核实 TCP/负载后显式设置
`arm_allow_motion:=true` 并在窗口中启用。运行 `gptask` 抓放演示需选 `arm_driver:=legacy`；
不要与新驱动同时连接控制器。详细步骤见 [实车机械臂遥控](../robot/arm/README.md)。

```bash
# 无硬件键位测试，不要用整机入口替代下面这个独立 mock 入口
ros2 launch bringup run_arm.launch.py arm_mock:=true arm_allow_motion:=true
# X11 远程终端，二选一
ros2 run bringup teleop_arm
ros2 run bringup teleop_mobile_arm
```

## [建图/导航]命令
### 建图
以下两种方式二选一。不要先启动整车，再运行不带参数的建图命令。

**整车已在终端一运行**：终端二只启动建图算法和 RViz，复用已有设备。
```bash
ros2 launch bringup run_slam.launch.py start_basic:=false
```

**尚未启动整车或单独的硬件驱动**：一条命令启动整车、建图和 RViz。
```bash
ros2 launch bringup run_slam.launch.py
```

默认打开 RViz 并加载 `src/bringup/rviz/mapping.rviz`。已有 RViz 时在所选命令后加 `use_rviz:=false`。建图过程中可在另一终端保存地图：
```bash
ros2 run carto_mapping save_pbstream -- --filename /home/xiangchen/CarNav/src/map/map_612.pbstream --include-unfinished-submaps
ros2 run carto_mapping export_map -- --pbstream-file /home/xiangchen/CarNav/src/map/map_612.pbstream --map-name 612
```
### 导航
同理，整车已经运行时用 `ros2 launch bringup run_nav.launch.py start_basic:=false`；以下是从零启动：
```bash
ros2 launch bringup run_nav.launch.py
```
导航通过传感器和 TF 检查后自动打开 RViz，加载 `src/bringup/rviz/navigation.rviz`，不需要手动运行 rviz2。
两个入口都支持 `use_rviz:=false` 或 `rviz_config:=/绝对路径/其他配置.rviz`。

## [硬件单独启动]命令
### 启动底盘节点
```bash
ros2 launch bringup run_chassis.launch.py
# 只启底盘，不启 WIT IMU
ros2 launch bringup run_chassis.launch.py use_imu:=false
```
### 启动机械臂节点
```bash
ros2 launch bringup run_arm.launch.py
# 单独调试时可加 use_description:=true（旧名 load_description）；整车已发布模型时不要重复开启。
```
### 启动雷达节点
默认同时启动二维转换。单开雷达可看原始点云；要测 `/scan`，如果还没有整车 TF，
另开终端执行 `ros2 launch mycar_description run_description.launch.py include_arm:=false`。
```bash
ros2 launch bringup run_mid360.launch.py
# 如需独立 RViz，改为在上述命令末尾加 use_rviz:=true，不要再启动一份驱动。
```
雷达的 `user_config_path` 旧名仍兼容，新命令统一用 `mid360_config_file`。单雷达话题、PointCloud2 和 `livox_frame` 是转换链路约束，不再是模式开关。
底盘原有的 `serial_port/baudrate/send_period/cmd_timeout/vxy_deadzone/wz_deadzone` 移至 `serial_to_stm_py/config/chassis.yaml`；命令行指定其他配置用 `chassis_config_file`。
### 启动相机节点
以下 ROS 与 SDK 方式二选一，不要同时运行。整机已启相机时无需执行这些启动命令。
```bash
ros2 launch camera_ros2 camera.launch.py
ros2 launch camera_ros2 camera.launch.py show_preview:=true
python3 -m camera_sdk.preview
```

## 抓放演示
抓取入口是 `ros2 run gptask grasp`，放置入口是 `ros2 run gptask place`。
先检查驱动与相机条件，再按[独立演示说明](../tasks/gptask/README.md)操作。

### 启动仿真模型
```bash
ros2 launch mycar_description car_xarm_display.launch.py
ros2 launch mycar_description car_xarm_display.launch.py use_joint_state_publisher:=false
ros2 launch mycar_description car_display.launch.py
```
