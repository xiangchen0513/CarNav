# 交互式抓取与放置演示

`gptask` 包含独立的抓放实现、机械臂位姿、ArUco 映射和
YOLO 模型；相机订阅、预览和标定统一使用 robot 层的 `camera_ros2`、`camera_config`。
机械臂仍需 `xarm_control` 驱动及 `msg_interfaces`。

整机入口现默认使用新的点动驱动 `arm_control`。本包的运动接口尚未迁移，
因此下文明确选择 `arm_driver:=legacy`，不要同时启动新旧机械臂驱动。

在已经编译 RealSense 驱动、`msg_interfaces` 和 `xarm_control` 的工作区根目录，
编译并加载 `gptask`：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select camera_config camera_ros2 gptask bringup --symlink-install
source install/setup.bash
```

抓取还需要当前 Python 环境中有 `torch`、`ultralytics` 和支持 ArUco 的 OpenCV。

## 相机测试

推荐由整车入口启动机械臂和 ROS 相机驱动：

```bash
ros2 launch bringup run_mobile_manipulator.launch.py arm_driver:=legacy
```

整车入口支持 `show_camera_preview:=true` 显示底层预览，默认不弹窗；
`use_camera:=false` 可禁用相机。任务自己的识别窗口仍在抓放期间显示。
如果已运行整机入口，**不要再单独启动相机或机械臂驱动**。

仅测相机时，先确保其他直接打开 D435 的程序已经退出，再单独运行：

```bash
source ~/CarNav/install/setup.bash
ros2 launch camera_ros2 camera.launch.py
```

在图形桌面的另一个终端，仅测试相机画面，不控制机械臂：

```bash
source ~/CarNav/install/setup.bash
ros2 run camera_ros2 preview
```

窗口左侧是彩色图，右侧是伪彩色深度图，按 `q` 退出。驱动使用 640×480、
15 FPS，并启用同步，将深度图对齐到彩色图。订阅默认话题为
`/camera/camera/color/image_raw` 和 `/camera/camera/aligned_depth_to_color/image_raw`；
话题、分辨率、帧率和取流超时统一由底层配置决定；不再使用
`GPTASK_COLOR_TOPIC`、`GPTASK_DEPTH_TOPIC` 环境变量。

抓放计算从 `src/robot/camera/camera_config/camera_config/config/d435.yaml` 读取原有内外参，
不再保留任务层的 `camera_config.yaml`，也不会自动采用
相机发布的 `camera_info`。640×480 只是必要条件，实机移动前还需确认当前
D435、分辨率、相机安装位置和手眼标定确实对应这份配置。

原命令 `ros2 launch gptask camera.launch.py` 和 `ros2 run gptask camera_preview`
保留为底层入口的兼容转发，分别支持 `config:=PATH` 和 `--config PATH`。
抓放关闭时只释放订阅，不停止驱动；断流时会报错，不会自动切换 SDK 抢占设备。

修改配置路径时，驱动和任务必须显式使用同一文件，例如：

```bash
ros2 launch bringup run_mobile_manipulator.launch.py arm_driver:=legacy camera_config_file:=/absolute/path/d435.yaml
ros2 run gptask grasp --camera-config-file /absolute/path/d435.yaml
ros2 run gptask place --camera-config-file /absolute/path/d435.yaml
```

SDK 直连与 ROS 相机驱动不能同时占用同一台 D435。

## 机械臂与抓放

若未使用整机入口，在另一个终端单独启动机械臂驱动：

```bash
ros2 launch bringup run_arm.launch.py arm_driver:=legacy
```

在图形桌面运行以下命令之一：

```bash
ros2 run gptask grasp
ros2 run gptask place
ros2 run gptask pose home
ros2 run gptask pose observe_d
ros2 run gptask pose holditem
ros2 run gptask opengripper
ros2 run gptask closegripper
```

夹爪开合目标值分别为 850 和 450，运行时需要机械臂驱动。

点击相机窗口，按 `y` 确认当前选中目标，按 `n` 丢弃并重新识别，按 `q` 或
Escape 取消。抓取命令在 `observe_d` 等待确认稳定的 YOLO 识别结果，抓取后记录
物品类别并移动至 `holditem`。放置命令要求夹爪已夹持物体，在 `observe_e` 识别
ArUco 码，在所选码旁放置后经 `holditem` 返回 `home`。准备和运动过程中持续显示预览。

匹配的码显示绿框，不匹配或未知 ID 显示红框。程序优先选择面积最大的匹配码；没有
匹配码时选择面积最大的有效码。**红框按 `y` 也会执行放置**，确认前务必检查。
取消不会自动释放物体或移动机械臂。`q` / Escape 只在等待确认时生效，运动期间
预览窗口按键不是急停。

`pose` 接受 `gptask/config/arm_pose.yaml` 中的确切位姿名。可用
`--arm-pose-file PATH` 指定其他位姿文件，`grasp` 和 `place` 也支持
`--camera-config-file PATH`，这里需要完整的底层 `d435.yaml` 格式，而不是仅含标定的旧文件。

最近一次成功抓取的类别保存在 `~/.ros/gptask/target.yaml`，也可以在不连接机械臂
或相机的情况下修改：

```bash
ros2 run gptask changetarget meat
ros2 run gptask changetarget vegetable
ros2 run gptask changetarget fruit
ros2 run gptask changetarget drink
```

放置后目标记录会保留，直到下次抓取或手动更改。码与类别的映射来自
`gptask/config/aruco_item_map.yaml`；在其他终端切换目标也会更新放置预览。
`grasp`、`place` 和 `changetarget` 支持通过 `--target-file PATH` 或环境变量
`GPTASK_TARGET_FILE` 指定目标记录文件。

清除控制器错误前，先排除故障原因、停止当前任务并重启机械臂驱动，然后执行：

```bash
ros2 run gptask clearerror
```

该命令会打印恢复前后的控制器状态。机械臂运动中、暂停中或控制器存在排队命令时
会拒绝恢复；它不会发送 home 或其他目标位姿。
