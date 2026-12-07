# 相机底层

ROS 2 和直接 SDK 是两种二选一的设备取流方式；同一台 D435 不要同时启动两种驱动。
ROS 模式允许多个订阅者同时读取，不会重复打开设备。

```text
camera/
├── camera_ros2/                  # 分类目录，不是 ROS 包
│   ├── realsense-ros/            # 官方驱动源码，由 realsense.repos 固定版本
│   ├── realsense.repos           # 上游来源与固定提交
│   ├── realsense-source.md       # 源码及 SDK 安装说明
│   └── camera_ros2/              # 自有 ROS 包：启动、订阅、预览
├── camera_sdk/                   # SDK Python 包：直接取流、预览
└── camera_config/                # 共用配置与帧数据定义
    └── camera_config/config/d435.yaml
```

`gptask` 已接入 ROS 订阅和共用配置，bringup 的 `run_mobile_manipulator.launch.py` 默认启动 ROS 相机驱动。
使用 SDK 直接取流时，给整车入口传 `use_camera:=false`，避免同时打开设备。底层不依赖任务包。

## 编译

在工作区根目录、没有叠加旧工作区的终端执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to camera_ros2 camera_sdk realsense2_description --symlink-install
source install/setup.bash
```

官方源码安装见 [realsense-source.md](camera_ros2/realsense-source.md)。移动源码后不能继续使用
指向旧路径的 CMake 缓存，需要先将相应包的旧 build/install 目录备份，再编译。

## ROS 2 方式

```bash
# 只启动驱动，不显示窗口（默认）
ros2 launch camera_ros2 camera.launch.py

# 或启动驱动并显示彩色/深度预览
ros2 launch camera_ros2 camera.launch.py show_preview:=true

# 已有驱动运行时，可单独启动预览，不会再次占用设备
ros2 run camera_ros2 preview
```

预览窗口按 `q`、ESC 或关闭窗口退出；不会结束独立的驱动进程。
在 launch 终端按 Ctrl+C 则结束本次 launch 的驱动和预览。
无桌面环境时不要启用预览；预览失败不会主动关闭驱动。

`camera.launch.py` 接受 `config:=/绝对路径/d435.yaml`，预览接受 `--config /绝对路径/d435.yaml`。
两端必须使用相同配置。默认彩色和对齐深度话题分别为：

```text
/camera/camera/color/image_raw
/camera/camera/aligned_depth_to_color/image_raw
```

机械臂遥控窗口可直接嵌入这两路话题，不需要 `show_preview:=true`：

```bash
ros2 run bringup teleop_arm
# 或 ros2 run bringup teleop_mobile_arm
```

`camera_ros2.preview_stream.PreviewStream` 是专供界面的非阻塞最新帧接口，调用者负责
ROS 初始化和退出。彩色/深度独立订阅，接收和解码在独立线程；`snapshot()` 返回各路
RGB 缩略图或缺图原因，`close()` 结束接收线程。支持折叠暂停和断流恢复，不用于替代
抓放任务的同步 `ROSCamera.read()`。线程不访问 Tk 或机械臂。

预览参数集中在共用 `d435.yaml` 的 `preview`：`fps: 5`、`max_width: 320`、
`max_height: 240`、`stale_timeout_sec: 1.0`、`depth_max_mm: 2000`。
这些参数只控制内嵌缩略图，不改变相机采集帧率、分辨率或标定。
深度伪彩色只接受毫米单位 `16UC1`，无效深度为黑色，超过量程上限饱和显示。
缺图或过期显示叉，不保留看似实时的旧图；收到新图自动恢复，不自动重启 USB。

## SDK 方式

先停止 ROS 相机驱动及其他直接访问 D435 的程序，再执行：

```bash
python3 -m camera_sdk.preview
# colcon 安装后也可使用以下入口；其内部不创建 ROS 节点
ros2 run camera_sdk preview
```

SDK 运行时需要 `pyrealsense2`，与 ROS 驱动的系统 librealsense C++ 库是不同的依赖。
`camera_sdk` 和 `camera_config` 支持普通 Python 安装，不要求 ROS；例如在独立虚拟环境中
于工作区根目录执行（不会自动安装 CUDA、任务代码等）：

```bash
python -m pip install ./src/robot/camera/camera_config './src/robot/camera/camera_sdk[sdk]'
python -m camera_sdk.preview
```

ROS Humble 模式请使用系统 Python/OpenCV/NumPy，避免向其环境随意升级 NumPy。

## 上层接口

```python
from camera_config.loader import load_config
from camera_sdk.realsense import SDKCamera

config = load_config()
with SDKCamera() as camera:
    frame = camera.read()
    color_bgr = frame.color
    aligned_depth_mm = frame.depth_mm
```

ROS 模式使用 `camera_ros2.subscriber.ROSCamera`，具有相同的 `read()`、`return_data()` 和
`close()` 方法，调用者负责 `rclpy.init()` / `rclpy.shutdown()`，订阅内部有独立执行线程。
`return_data()` 返回 `(color_bgr, depth_mm, sequence)`。两者只保留最新的同步帧对，
重复读取可以返回同一个 sequence；不保证每次调用都等待下一帧。

`read()` 在首次取流时最多等待配置的超时；断流超过该时间或后台错误会抛出异常，
不会一直把旧画面当作新画面。发生设备/数据错误后请关闭并重建接口，底层不自动重启 USB。
ROS 订阅校验分辨率和 `16UC1` 编码，采用 best-effort QoS 与近似时间同步。
SDK 按设备的实际 depth scale 换算毫米；常规 1 mm 单位时为 uint16，否则为 float32。
`timestamp_sec` 是源时间，`timestamp_domain` 标识其来源；不能直接与系统时间相减。
`received_monotonic` 只反映本机收到帧的时间，不能据此测量完整的相机/网络延迟。

## 配置和坐标系

只保留一份 `d435.yaml`，包含原有标定及现有 640×480、15 FPS、深度对齐、话题和超时参数。
没有新增未知标定值。`gptask` 读取 `load_config()['camera']`，不再复制标定文件。

- `intrinsics`：彩色相机光学坐标系到像素坐标的投影参数，不是两个三维坐标系之间的刚体变换。
- `dist_coeffs`：保留原有五项零畸变系数，加载后是一维列表；上层按需转成 NumPy 数组。
- `extrinsics_cam2gripper`：按现有代码语义，变换相机光学坐标点到机械臂末端参考系，平移单位为米。
- 末端参考系究竟是法兰还是配置过 TCP 的工具系，仅凭数值无法确认，仍需核对原始标定过程。

固定安装在末端的是手眼外参；相机到机械臂基座的变换仍随关节运动而变化，不能作为固定 TF 发布。
底层暂不发布手眼 TF，也不覆盖驱动发布的原厂 `CameraInfo`。保留的手工内参和驱动 CameraInfo
不是自动等价的；本轮不改动算法使用的标定来源。改变图像分辨率时必须重新核对内参，
不能直接把这里的矩阵用于任意分辨率。

所有测试可使用模拟帧，不需要启动机械臂；真实 USB 稳定性和窗口显示仍需在 NUC 上实测。
