# CarNav 实车移动机械臂

这是 NUC 上的实车 ROS 2 工作区，包含底盘、xArm6、腕部 D435、二维建图导航、抓放任务和操作控制台。仿真项目可以把这里作为实车接口参考；只读代码和文档不需要安装 ROS。

## 仿真侧从哪里读

先读[实车能力与遮挡抓取实验基线](src/docs/实车能力与遮挡抓取实验基线.md)第 2 节：它区分了可下发的动作、能测到的反馈、尚未验证的假设和未来设想。随后按需核对源码：

| 关心的问题 | 对照入口 | 容易混淆的地方 |
| --- | --- | --- |
| 底盘能接什么动作？ | [STM32 串口节点](src/robot/drivers/serial_to_stm_py/serial_to_stm_py/serial_node.py) | `/cmd_vel` 是车体系速度指令，不是实测轮速。 |
| 机械臂动作与反馈是什么？ | [实车控制驱动](src/robot/arm/arm_control/arm_control/) | 遥控发送的是臂基座系 TCP 速度；不要与关节速度混用。命令和反馈的单位需分别核对。 |
| 相机观测和标定如何解释？ | [取流与坐标约定](src/robot/camera/README.md)、[D435 参数](src/robot/camera/camera_config/camera_config/config/d435.yaml) | 手眼外参固定在末端；相机到臂基座的变换随关节运动。 |
| 车体、传感器和机械臂如何安装？ | [整车模型](src/robot/mycar_description/urdf/car.urdf.xacro)、[整车启动入口](src/bringup/launch/run_mobile_manipulator.launch.py) | 区分模型中预设的显示姿态和实机反馈。 |

在仿真仓库的接口说明里记录所对照的 **CarNav 提交号**（提交后用 `git rev-parse HEAD` 获取）。实车动作、单位、坐标系或反馈发生变化时，更新这里的接口说明，再更新仿真侧引用；无需在两个仓库分别维护一套标定值。

## 项目文档

- [Git 同步规范](src/docs/gitguide.md)：首次上传的历史选择、两台机器交接和仿真接口版本对齐。
- [源码与启动结构](src/README.md)：模块分工、launch 参数以及模型说明。
- [控制台功能与测试扩展](src/docs/上位机UI功能与测试扩展说明.md)：硬件管理、遥控、建图导航和实验页面；预留页面不代表已经实现实验。
- [操作命令](src/Command/)：启动、调试以及任务命令。跨模块说明放在 `src/docs/`，包自己的接口说明放在包旁边。
- [RealSense 上游版本](src/robot/camera/camera_ros2/realsense.repos)：只记录上游来源和提交；本项目的相机封装与标定直接在仓库中阅读。

当前工作树不收录现场地图、调试 rosbag、构建结果、编辑器配置或本机随记。`src/docs/old_docs/` 是本地历史资料，不作为当前接口依据。这些排除规则不删除旧提交里的内容。
