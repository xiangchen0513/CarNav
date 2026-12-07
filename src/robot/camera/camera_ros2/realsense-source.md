# RealSense ROS 2 源码依赖

官方 `realsense-ros` 源码版本固定在同目录的 [realsense.repos](realsense.repos)。
只想阅读时，可直接查看[实车使用的上游版本](https://github.com/realsenseai/realsense-ros/tree/7a87097c499e3b0b69518d54a8e7a9ac1924e87c)，无需下载或编译。
主仓库只忽略上游源码目录，自有 ROS 封装、SDK 取流代码和标定配置都保留。如果修改上游源码，需要单独提交，并更新清单指向的仓库及提交。

在另一台机器上重新下载源码时，如未安装 `vcs`，请先安装 `python3-vcstool`，
然后在清单所在目录导入：

```bash
cd ~/CarNav/src/robot/camera/camera_ros2
vcs import . < realsense.repos
```

固定的上游提交为 `7a87097c499e3b0b69518d54a8e7a9ac1924e87c`
（标签 `4.59.1`，上游标记为 beta 版本）。在 Ubuntu 22.04 / ROS 2 Humble 下，
该驱动要求 librealsense >= 2.59.0。可以通过 ROS 软件源中的
`ros-humble-librealsense2` 软件包安装 SDK。

安装系统 SDK 和其他 ROS 依赖后，回到工作区根目录编译驱动：

```bash
cd ~/CarNav
source /opt/ros/humble/setup.bash
colcon build --packages-up-to realsense2_camera realsense2_description --symlink-install
source install/setup.bash
```

使用以下命令检查源码提交和驱动包：

```bash
git -C src/robot/camera/camera_ros2/realsense-ros rev-parse HEAD
ros2 pkg prefix realsense2_camera
```

现有基于 Python SDK 的任务和相机标定参数保持不变。不要让现有直接访问相机的任务
与 ROS 相机驱动同时使用同一台 D435。
