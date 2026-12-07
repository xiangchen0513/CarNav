# 实车工作台

在 NUC 的 X11 转发终端执行 `source ~/CarNav/install/setup.bash`，再运行 `ros2 run robot_ui console`。
打开界面只读监测，不启动硬件。已接入硬件管理、联合遥控、建图与导航，切页不启动 ROS 任务。自主抓取暂未启用。底部“测试”入口可通过下拉框切换独立实验子页，目前只有预留页面，不执行实验。新增项目在 `robot_ui/experiments/` 下单独建包，并在该包的 `PROJECTS` 列表中登记页面工厂。
已有独立驱动时可取消选择对应设备；如果已有整车模型，需先在原终端结束该整车启动，不能再开第二份。
右栏区分驱动、数据流和真实机械臂状态。底盘无下位机心跳，串口打开不能证明底盘健康。
右栏随工作区宽高缩放，常驻两幅 4:3 的彩色和对齐深度图。工作台按画框大小生成预览，最高使用输入流分辨率，沿用相机配置的预览帧率与超时；不改变驱动出流或独立预览。未收到、断流或解码失败的画框显示叉，不冻结上一帧。悬停设备行可查看状态依据。
驱动退出及相机占用、断开等事件从本窗口的 launch 输出识别；原始行保留在详细日志，恢复仍以 ROS 数据为依据。
启动前的 ROS 发现不是跨进程互斥锁，请勿在多个终端同时启动。普通停止须先确认静止，不替代物理急停。

`robot_ui/console/` 中，`hardware.py` 定义配置、命令和状态规则；
`monitor.py` 在单独线程只读采集 ROS 快照；`session.py` 管理整车进程和事件；
`window.py` 管理常驻双栏及页面生命周期；`hardware_page.py` 只处理配置和展示。
建图、导航共享整车，两者互斥。后台分别运行 run_slam / run_nav，均用
`start_basic:=false use_rviz:=false`。RViz 独立托管，使用 bringup 的 mapping.rviz 或 navigation.rviz。

## Windows 连接现有 NUC

Windows 只负责显示和键鼠输入，不需要安装 ROS、WSL、VS Code 或复制工作区。使用者需有 NUC 登录权限，
并连接能访问 NUC 的局域网。不要在另一名操作者控制车辆时再开第二个控制台。

1. 在 Windows 打开 [MobaXterm](https://mobaxterm.mobatek.net/)，确认内置 X server 正在运行。
2. 新建 Session → SSH。主机填 NUC 的局域网地址（例如 `192.168.0.104`，不是雷达或机械臂地址），
   用户名填获授权的 NUC 账号。Advanced SSH settings 中勾选 X11-Forwarding，连接并登录。
3. 在这个 SSH 终端执行以下命令（示例使用现有 xiangchen 账号的工作区）：

```bash
echo "$DISPLAY"
source /home/xiangchen/CarNav/install/setup.bash
ros2 run robot_ui console
```

DISPLAY 应类似 `localhost:10.0`，编号可以不同。若为空，先检查 X server、会话转发选项并重新连接；
不要手工把 DISPLAY 改成 Windows IP，也不需要开放 X11 端口。若控制台可见但 RViz 黑屏或键盘焦点异常，
先保持实车失能，检查 RViz 错误输出，可尝试 MobaXterm 的带窗口管理器显示模式；普通窗口可见不代表 GLX 或嵌入一定可用。
操作期间保持 SSH 会话连接，退出时先停车、停止任务并正常关闭控制台，再断开 SSH。
详见 [MobaXterm 官方 X11 说明](https://mobaxterm.mobatek.net/documentation.html)。

## 建图与导航

1. 硬件管理启动底盘、IMU、雷达和整车模型；已有外部驱动也可使用。等 /scan 和 /imu/data 有数据。
2. 点击“建图 → 启动建图”。切页不会停止建图。下方“使能控制”只开启底盘遥控；确认显示已使能后使用实体方向键。
   空格或 Stop 发送零速。输入地图名、切页或失焦会停止并释放底盘；返回后需重新使能。无需机械臂。
3. 输入如 `613_new`，点击“保存地图”。当前子图也写入快照；保存不终止建图。pbstream 导出失败时，用原名再次保存可重试导出。
   不覆盖已有地图。临时文件位于地图目录的隐藏子目录，失败时路径见硬件页事件。完整文件以 YAML 最后发布。
4. 停车、停止建图，然后在导航页选择地图、启动导航。列表读取工作区的 `src/map`，也可用环境变量
   `CARNAV_MAP_DIR` 指定目录。只列出具有 pbstream 和 YAML 所引用图像的地图；选择会同时指定这两种地图的绝对路径。
5. 导航启动前可用底栏手动调整底盘，失能后再启动导航。导航运行时底栏锁定；其 Stop 只停止本页手动指令，不取消 Nav2 目标。
   速度文本是设定值而非实测速度，调速区下方留给后续点位导航。等待导航就绪，再使用 RViz 的 Nav2 Goal。
   常驻状态栏与硬件页详细日志可用于排错。RViz 退出可点“打开 RViz”单独重开。

## 联合遥控

在硬件页启动支持分区停止的 arm_control。实车运动需要明确允许机械臂运动，并确认现场安全。
进入遥控页不会自动使能。左侧“使能控制”仅打开本页底盘键盘门控，不要求启动机械臂；
“失能控制”先发零速度，再释放 /cmd_vel 发布者。没有串口订阅者、存在其他发布者时拒绝接管；
运行时发现冲突或界面超时则自动失能。图发现不是分布式互斥锁，请勿同时启动其他控制器。
速度面板显示设定值，不是瞬时输出或实测轮速。X/Y 共用线速（初始 0.2 m/s，上限 1 m/s），
Z 为角速（初始 0.3 rad/s，上限 1 rad/s）。Q/Z 同调两者，W/X 只调线速，E/C 只调角速；
每按一次增减当前值的 10%，也可点击这六个键。失能时可预设，不发运动指令。
停车、失能或切页后保留数值，重新打开控制台才恢复初始值。串口接收记录见硬件管理的详细日志。
硬件页 xArm 下方的缩进子项“使能机械臂”默认关闭，只决定本次驱动是否允许后续使能，不影响 RViz。
勾选后，右侧“获取控制权”先申请会话，确认归属后再发送使能请求。收到成功反馈才接受新的运动按键；启动驱动本身不使能。
左侧方向键按住运动、松开停止，大写模式切换为横移；右侧为小键盘，S 切换 XYZ/RPY。
两个红色按钮可直接点击，也可使用对应的实体键：

- 空格：只向本遥控底盘发布零速度；仍按着的旧方向键不会恢复，需要松开再按。
- 小键盘 Enter 或“释放控制权”：先停止机械臂，有新的停稳反馈后释放权限。失败会提示检查实机，不自动重新使能。恢复需松开停止键，再点“获取控制权”，重新按方向键。底盘门控不变；软件停止不等于电机断电。
- 窗口失焦清除方向输入，不自动释放控制权。离开遥控页或退出时关闭底盘门控、释放机械臂控制权。底盘和机械臂各有输入超时保护；软件停止不替代物理急停。

独立的 `ros2 run bringup teleop_mobile_arm` 保留原有快捷键。

机械臂的设备状态会在新鲜的实机关节反馈含有效 S40 时提示“关节欠压”，不会根据掉线推断电池故障。
驱动的故障日志包含关节伺服状态/子码和当时可读的关节电压。若驱动未占用控制器，可用
`ros2 run arm_control joint_diagnostic` 做一次只读 SDK 查询；不会使能或清错。当前读数不能代替历史记录或电池 BMS 数据。

## MID360 / RViz 嵌入验证

以下仅指独立验证入口 `mid360_preview`，不是上文的完整 `console`。验证程序在 NUC 上运行，用于测试点云与 RViz 窗口嵌入，不控制底盘或机械臂。

## 构建与启动

依赖 NUC 系统的 `python3-pyqt5`、`python3-xlib`、ROS Humble、已编译的 bringup 和 livox_ros_driver2。
不要向系统 Python 安装另一套 pip Qt/OpenCV 插件环境来覆盖系统 Qt。

```bash
cd ~/CarNav
source /opt/ros/humble/setup.bash
colcon build --packages-select robot_ui --symlink-install
source install/setup.bash
ros2 run robot_ui mid360_preview
```

打开界面不自动启动雷达或 RViz。先点“独立窗口打开”检查 RViz 在当前 X11 会话下能否渲染，
关闭后再点“打开 RViz”验证嵌入。窗口识别会等待最多约 22 秒（含 X11 建连超时余量），
启动时 RViz 可能短暂独立出现。进程 PID、客户端主机名和窗口类型共同用于识别，
不会仅凭“RViz”标题抓取其他窗口。通过独立辅助进程持有 Xlib 连接，读取窗口管理器的
`_NET_CLIENT_LIST`，避免递归扫描所有子窗口。辅助进程超时可终止，不阻塞 Qt 退出。
未找到时原 RViz 仍可独立使用。

如果独立 RViz 报 OpenGL/GLX 错误，可在关闭界面后尝试软件渲染；它不保证解决显示环境问题，
也不保证流畅：

```bash
ros2 run robot_ui mid360_preview --software-rendering
```

显示正常后，再点“启动雷达”，内部复用：

```bash
ros2 launch bringup run_mid360.launch.py use_rviz:=false
```

RViz 独立启动，由界面单独管理，默认加载 livox_ros_driver2 安装目录的
`config/display_point_cloud_ROS2.rviz`。网络配置仍由原 launch 使用
`config/MID360_config.json`，不复制、不覆盖。`--rviz-config /绝对路径/file.rviz`
只覆盖显示配置；点云监测仍固定为本次 MID360 验证的 `/livox/lidar`。

默认驱动发布 PointCloud2（xfer_format=0），固定坐标系 livox_frame。
雷达网络、供电和 IP 配置需按原项目要求设置。其他终端已有雷达时，只打开 RViz。
检测到 /livox/lidar 发布者后会禁止重复启动；ROS 发现存在延迟，无法排除另一终端同时启动的竞态。
“进程运行中”不代表设备就绪；“点云已接收”只代表本机收到消息，不保证源数据新鲜或 RViz 已渲染。
本验证订阅使用 best-effort、depth=1，超过 2 秒没有新消息显示接收超时。

## 生命周期

- UI 使用 Qt 定时器管理子进程，不在 GUI 线程等待窗口识别、ROS 数据或进程退出。
- RViz 是独立进程，不是 Python RViz 绑定；保留原生 Displays、菜单和交互工具。
- 支持 Linux xcb/X11；原生 Wayland 嵌入不在本版范围内。SSH/X11/OpenGL 性能仍需实测。
- 关闭 RViz 时取消窗口查找，向自己的进程组发送 SIGINT；超时依次 SIGTERM、SIGKILL。
  保留嵌入容器直到 RViz 退出后再销毁，避免 OGRE 渲染期间重设父窗口导致退出崩溃。
- 关闭整个界面会清理自己启动的两个进程组和监测线程；不发送全局 pkill，不清理外部启动的雷达。
- 切换独立/嵌入模式需要先关闭本窗口的 RViz，再用对应按钮打开，不自动启动第二份。
- 界面日志有界，详细输出也打印到终端，可用 `2>&1 | tee /tmp/mid360_preview.log` 保存。

## 测试

默认单元测试不需要显示器或 ROS 图发现。X11 和真实 RViz 测试需显式启用，并使用隔离
`ROS_DOMAIN_ID`。普通离屏测试可在已加载工作区环境后运行：

```bash
QT_QPA_PLATFORM=offscreen /usr/bin/python3 -m pytest -q src/ui/robot_ui/test
```
