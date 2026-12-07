# 实车机械臂控制与键盘遥控

本文介绍 `bringup teleop_arm` 和 `teleop_mobile_arm` 的独立 Tk 窗口。
Qt 控制台的控制权和分区停止键不同，见[控制台说明](../../ui/robot_ui/README.md)。
实车 Num5 **只请求清错**，不是仿真的 HOLD / CONTACT RECOVER。

## 目录

```text
robot/arm/
  arm_sdk/             原项目 SDK 1.13.16 快照，独立打包
  arm_control/         唯一 SDK 控制节点、状态反馈、指令超时与互斥
  arm_teleop/          单臂/联合遥控共用的键盘窗口及输入状态机
  xarm_description/    迁入的独立模型包，ROS 包名不变
```

`bringup/scripts/teleop_arm` 和 `teleop_mobile_arm` 只负责入口。
原 `teleop_keyboard` 及 `run_teleop.launch.py` 未改动。
单臂界面由 `arm_teleop/arm_window.py` 维护，联合界面由
`arm_teleop/mobile_arm_window.py` 独立维护；`keyboard_window.py` 共用事件循环、
安全状态和基础控件，不复制驱动通信或停止逻辑。联合界面从左到右为底盘虚拟键盘、
机械臂虚拟小键盘、反馈区。原底盘终端入口不受影响。
`dashboard.py` 维护共用状态卡、详情和日志控件，`dashboard_model.py` 负责显示状态与
有界日志模型；`status_inbox.py` 负责接收线程到主线程的状态交接。
旧 `robot/drivers/xarm_driver` 保留为回退；只增加共享连接锁、退出断连，
并修正了读取位姿失败时自动回位的危险路径。

## 构建

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select camera_config camera_ros2 arm_sdk arm_control arm_teleop xarm_control xarm_description bringup --symlink-install
source install/setup.bash
```

GUI 使用系统 Python 的 Tkinter，依赖 `python3-tk`、`python3-pil`、`python3-pil.imagetk`。
相机订阅复用 `camera_ros2` 的 ROS/CvBridge/OpenCV 依赖。输入程序运行在 NUC，
窗口通过 SSH X11 显示在 Linux 笔记本上；笔记本不需要安装 ROS。
模型源码移动后，已有 `xarm_description` 的旧 build/install 应先备份再重建。

## 先做无硬件测试

在 NUC 终端启动纯 mock 驱动，不启动整机 launch：

```bash
source ~/CarNav/install/setup.bash
ros2 launch bringup run_arm.launch.py arm_mock:=true arm_allow_motion:=true
```

在笔记本通过已配置 X11 的 SSH 终端连接 NUC，或在能正常显示 X11 窗口的 VS Code 远程终端运行：

```bash
echo "$DISPLAY"
source ~/CarNav/install/setup.bash
ros2 run bringup teleop_arm
# 或者，二选一：
ros2 run bringup teleop_mobile_arm
```

窗口出现后：点击 `获取控制权`，再点击 `使能运动`，松开方向键后重新按键。
界面小键盘只显示实体键盘输入，不支持鼠标点击执行运动。按下时键帽凹下并亮起，
松开恢复；黄色表示收到按键，青色表示使能状态下的有效运动输入，均不代表动作完成。
主键区数字不控制机械臂，日志区提示未绑定；keysym/keycode 的逐键诊断保留在终端日志。
右侧显示控制器 TCP 位姿及运动输入；mock 模式显示模拟位姿，不代表实物运动。
失焦或最小化时取消方向输入和高亮，持续发送零速度，不因窗口切换撤销使能或控制权。
切回后重新按键；状态栏说明未连接、未获取控制权、
只读或未使能等原因。驱动原始详情保留，便于排查底层拒绝原因。
可测试 XYZ/RPY、小键盘与主键区区分、组合按键、失焦、空格、Num5。
mock 不连接 SDK，底盘输出只发 `/teleop_mock/cmd_vel`，关节状态只发
`/teleop_mock/joint_states`；不会直接发实车 `/cmd_vel`。不要主动把 mock 输出重映射到硬件。
mock 只是协议和输入测试，不模拟真实运动学、限位或碰撞。

若已有 VS Code 会话占用了 SSH 配置中的固定 `RemoteForward` 端口，新建 SSH 会话
可能因端口绑定冲突而失败；应在已可用的会话中运行，或使用不重复申请该端口的连接配置。
不要靠手动填写 DISPLAY 假装 X11 已建立。

## 界面与状态接收

- 顶端：驱动通信、机械臂连接、控制权、运动许可、故障五张状态卡；绿色正常、黄色受限、红色异常、灰色未知。
- 操作按钮：获取控制权、使能运动、释放控制权；最右侧红色圆形 STOP 是软件停止，保留空格绑定，不替代实体急停。
- 左侧：模拟键盘；左下固定提示。联合窗口在机械臂键盘左侧增加底盘键盘。
- 右上：TCP 位姿、六轴关节角、mode/state/queue 和当前输入；“更多详情”显示 TCP 偏移、负载和最近 SDK 返回。
- 两条速度滑条在详情区下方；只调整设定值，不将它们标为实测速度。
- 右下：只读事件日志，保留最近 500 条并合并连续重复项；支持全部/警告错误过滤、复制、清屏、回到最新。

日志显示操作请求、驱动状态变化、故障和连接变化，不显示每帧心跳、位姿或逐键输出。
看历史记录时不会强制滚到底部；清屏不删除 ROS 原始日志。复制使用“复制”按钮，
Ctrl+C 仍是原来的退出操作。点击日志或详情页签不改变键盘遥控绑定，空格仍用于停止。
模拟键帽仅反映输入，不是鼠标运动按钮；SDK 接受指令不等于动作完成。

ROS 状态订阅由界面进程内独立的 `arm-status-rx` 线程执行，不额外查询 SDK。
接收线程只缓存最新状态及最多 128 条状态变化事件，不接触 Tk，也不发布任何运动命令或心跳。
主线程每轮取一次快照后处理键盘、发布命令并绘制；状态卡按控制循环检查，数值详情约 5 Hz 更新，
日志按事件增量绘制并限频。后台事件溢出时显示丢弃数，原始驱动日志仍保留。
退出时停止并等待接收线程结束，再销毁 ROS 节点。

驱动消息时间与机械臂反馈时间分开检查；驱动在线但机械臂反馈过期时，连接/许可卡不能显示绿色，
位姿和关节角显示 `--`。独立接收线程不能保证 X11 卡顿时画面即时刷新；GUI 卡住时不会有后台线程
替它续发旧运动指令，原有超时停止仍生效。

只看界面、不连接 ROS 或 SDK，可运行假数据预览：

```bash
source install/setup.bash
python3 src/robot/arm/arm_teleop/test/preview_dashboard.py
# 联合界面：追加 --mobile
# 带模拟相机图：追加 --camera-demo，不打开真实相机
```

## 内嵌相机预览

两个遥控界面右侧均支持上下排列的 RGB 和对齐深度伪彩色图。相机驱动单独启动，
遥控界面只订阅话题，不打开设备、不启动 SDK、不执行识别或控制动作：

```bash
# 终端 1：若整机 launch 已启动相机，不要重复启动
ros2 launch camera_ros2 camera.launch.py
# 终端 2：沿用原有机械臂驱动启动方式，再启动遥控窗口
ros2 run bringup teleop_arm
# 或联合窗口
ros2 run bringup teleop_mobile_arm
```

- 无相机时显示叉和“等待图像”；断流超过 1 秒清除旧图；重新收到有效帧后自动恢复。
- 彩色与深度独立显示，一路故障不阻止另一路更新。错误和恢复只在状态变化时记入日志。
- 顶部“收起相机 / 显示相机”控制侧栏；折叠暂停解码和显示，不停止相机驱动。
- 默认缩略图不超过 320×240、5 Hz，保持宽高比；深度 0 为黑色，超过 2 m 按 2 m 饱和显示。
- 展开需要单臂窗口至少 1320px、联合窗口至少 1600px 宽的屏幕；较窄屏幕默认折叠，可使用独立预览。
- `ros2 run bringup teleop_arm --no-camera` 完全禁用图像订阅，联合入口也支持。
- 自定义配置用 `--camera-config /绝对路径/d435.yaml`，应与相机 launch 的 `config:=...` 一致。

话题及预览参数统一放在 `robot/camera/camera_config/camera_config/config/d435.yaml` 的
`ros`、`preview` 字段，遥控层不复制参数文件。`show_preview:=true` 仍只表示启动独立 OpenCV
窗口；内嵌预览不需要它，两种显示也可同时使用。

图像接收与缩放/伪彩色转换由独立 `camera-preview-rx` 线程处理，只保留各路最新帧，
不等待同步帧对；Tk 主线程只更新缩略图。旧时间戳帧会被拒绝，未携带时间戳的帧按本机
接收时间检查超时。此预览不是测距/抓取接口，不改变原有同步 RGB-D 取流逻辑。
相机断流不会主动撤销使能，但 SSH/X11 绘制仍可能卡顿；原有 GUI 和驱动停止看门狗
保持不变，后台不代发运动或心跳。慢链路可收起侧栏或使用 `--no-camera`。

## 实车只读检查与启用

确认没有旧驱动、其他机器或 Studio 同时发运动命令，先停止 mock 驱动，再运行：

```bash
ros2 launch bringup run_arm.launch.py
```

默认使用新驱动，`arm_allow_motion=false`：连接并读取状态，不自动使能、不回位、
不修改 TCP 偏移/负载/重心。窗口显示当前反馈中的 TCP 偏移（mm/rad）及负载（kg、重心 mm）。
读取值不等于标定已验证；还需与 Studio 和实际夹爪参考点核对。

用户提供的固件版本为 1.9.0、硬件标识 XI1203、负载质量 0.82 kg；
TCP 偏移和负载重心尚待确认。程序不据此猜测或覆盖控制器设置。
速度命令的有限 duration 要求固件至少 1.8.0，启动时读取固件并检查。

确认 TCP、负载、急停和空旷测试区域后，重新启动允许运动的驱动：

```bash
ros2 launch bringup run_arm.launch.py arm_allow_motion:=true
```

仍需在窗口中点击 `获取控制权`、`使能运动`，启动驱动本身不产生运动。
使能期间显示“正在使能”，ROS 主线程继续发布反馈、接收零速度心跳和停止请求；
非零运动、夹爪、清错及重复使能均不执行。确认显示“已使能”后，松开方向键再重新按下。
SDK 使能步骤在专用工作线程中串行执行，反馈 `mode=5, state=1` 也可完成握手；
使能前仍要求静止、无错误、队列为空，成功时再次检查新鲜反馈和控制权。
若明确点击使能时控制器为 `state=5`，工作线程先执行 STOP，最多等待 1 秒取得
STOP 请求之后的新鲜 `state=4` 且静止反馈，再执行 SDK 使能步骤。
不将 `state=5` 直接视为就绪，不自动清错；准备失败或取消时不执行后续使能。
该准备阶段计入原有 3 秒总握手期限，命令和反馈超时保护照常生效。
`enable_timeout_sec=3.0` 仅限制整次使能握手，不延长 0.25 s 输入或 0.5 s 反馈超时。

空格、释放控制权、断线、超时或控制器错误会取消使能。
单纯失焦不取消使能，已使能窗口在通信正常时发送零速度保持会话，不继续旧方向运动。
已经发出的 SDK 调用无法由 Python 强行撤回：窗口会显示“等待停止”，待该调用返回后，
工作线程跳过后续使能步骤并执行 STOP。此期间不得启动新使能或其他 SDK 操作，
迟到的成功结果不能恢复运动。STOP 返回失败会明确提示物理急停。
退出驱动时会等在途使能及停止处理结束后才断开 SDK；网络卡死或强制杀进程情况下，
不能依赖软件保证立即停止，现场物理急停仍然必需。正常点动、夹爪和清错的 SDK 调用
仍在原线程执行；本次异步改动仅针对使能流程。
首先测试单臂，确认 XYZ 和 RPY 每个方向、松键和失焦停止后，再测试底盘联合控制。
首次实测可先将 TCP 速度调至 20%（20 mm/s、5 deg/s）；这不是任何场景下都安全的速度保证。

整车入口也接入 `run_arm.launch.py`，可以传同样参数：

```bash
ros2 launch bringup run_mobile_manipulator.launch.py arm_allow_motion:=true
```

整机已运行时不要重复启动独立机械臂驱动。带机械臂模型的整机入口不再发布假的
默认机械臂关节状态，新驱动发布六轴真实反馈；目前没有生成夹爪关节的反馈映射。

## 键位

| 键 | XYZ | RPY |
| --- | --- | --- |
| Num8 / Num2 | +X / -X | +Pitch / -Pitch |
| Num4 / Num6 | +Y / -Y | +Yaw / -Yaw |
| Num9 / Num3 | +Z / -Z | +Roll / -Roll |
| S | 切到 RPY | 切到 XYZ |
| Num5 | 清除错误 | 清除错误 |
| Num0 / Num. | 夹爪关闭 / 打开 | 同左 |
| 空格 | 本遥控端软件停止 | 同左 |
| ESC / Ctrl+C / 关闭窗口 | 停止并释放本遥控端控制权 | 同左 |

推荐 Num Lock ON。支持 X11 的 KP_Up 等小键盘别名，不把主键区数字或普通方向键当小键盘。
RPY 通过 SDK 非 tool 坐标的角速度分量下发；实际 TCP、方向和旋转效果仍需低速实测，
不把 Isaac 中的 IK/接触检测实现直接搬到实车。

联合模式复用底盘平面键位 `u i o / j k l / m , .`，大写字母表示横移，
可用 Caps Lock 或 Shift 输入；Caps Lock 不会把 `,`、`.` 变成 `<`、`>`。
底盘虚拟键帽合并显示大小写键位，按下时显示实际收到的字符及其动作。
主键区 `.` 控制底盘，小键盘 `.` 打开夹爪，分别高亮。
`q/z`、`w/x`、`e/c` 调整底盘速度比例，不能超过底层配置上限；`k` 只清除底盘输入。
底盘不支持垂直运动，因此 `t/b` 不下发 Z 速度。单臂模式忽略底盘输入。

夹爪复用目标值 450 / 850；这是 SDK 控制值，不标称为毫米。按下沿触发一次，
显示 accepted 只表示指令接受，不代表开合完成或抓取成功。

## 速度滑条

单臂和联合窗口各有 TCP 速度、夹爪两个独立滑条，范围均为底层上限的
10% 到 100%。每次启动 TCP 默认 50%，夹爪默认 100%，不保存上次选择。

- TCP 滑条同时缩放 XYZ 线速度和 RPY 角速度，不改变底盘速度。
  当前配置对应 10 到 100 mm/s、2.5 到 25 deg/s。
- 夹爪滑条对应 SDK 速度值 500 到 5000，不将该值解释为 mm/s。
  仅在下一次按 Num0 / Num. 开合时生效，不改变目标开度，也不修改正在执行的开合。
- 调整任一滑条会取消当前机械臂和底盘方向输入，松开方向键再重新按下才能继续点动。
  拖动本身不触发运动，也不是夹爪停止键。

速度上限仍统一来自 `arm_control/arm_control/config/arm_control.yaml` 中的
`linear_speed_m_s`、`angular_speed_rad_s` 和 `gripper_speed`；驱动独立限制输入，
滑条不能突破上限。此次没有提高原有上限，也没有放宽超时停止保护。
更新后需重启驱动和窗口；旧驱动没有提供夹爪速度上限时，新窗口会提示更新并拒绝开合。

## Num5、空格及控制权

切到相机等其他窗口或最小化遥控窗口时，取消机械臂和底盘方向输入，并持续发送零速度。
不发送控制器 STOP、不释放控制权，也不重新执行使能；正常切回后重新按键即可操作。
尚未发送的使能、夹爪、清错等请求会取消；已经发出的夹爪开合不承诺因此中止。
失焦前按住的按键不会自动续动。如果松键发生在其他窗口，遥控窗口可能收不到松键事件，
切回后需将该键按下、松开一次，再重新按下；这是防止旧按键自动重复引起运动的保护。

如果切换期间发生真实通信超时、故障，或主动按了空格/停止，仍需显式恢复：

1. 松开所有方向键，检查机械臂周围是否安全。
2. 若显示控制权未获取，先点【获取控制权】；X11 延迟可能引起租约超时释放。
3. 无故障、静止且队列为空时，点【使能运动】。若为 `state=5`，驱动会先 STOP
   并确认新的 `state=4` 静止反馈，再使能；未确认则终止，不将命令接受视为状态已恢复。
4. 待显示已使能，再重新按方向键。准备失败时保留日志检查，不要反复尝试或绕过保护。

切回窗口会记录 `[GUI focus restored]` 及当时控制权、使能和控制器状态。
单纯 `state=5, error=0` 不需要按 Num5 清错；本界面不会自动获取控制权、清错或重新使能。

- Num5 不充当停止键。仍有运动输入、反馈表明正在运动、状态未知或存在排队指令时拒绝清错。
- 排除碰撞/故障原因后，停止并等待稳定，再按 Num5。清错不会自动使能、回 home、松爪或续动。
- 清错后保持 DISARMED；确认状态正常，再点 Enable，松开并重新按方向键。
- 空格停止单臂窗口的机械臂，或联合窗口的底盘和机械臂；不清错误，不自动打开夹爪。
- 空格后保持 DISARMED，需要显式 Enable；指令超时会同时释放控制权，需要重新 Acquire。
- 普通失焦只发送零速度，切回后重新按键；不会通过后台线程绕过 GUI/X11 卡顿检测。
- X11 自动重复的 Release/Press 对会被合并；真实松键最多额外等待约 25 ms 再清除方向。
- S 只切换机械臂输入模式并清除机械臂方向意图，不清故障，不影响底盘方向；方向键需要重新按下。
- 一次只允许一个窗口持有机械臂租约。连接锁防止同一主机上的新旧驱动同时连接同一 IP。
- 同机锁不能阻止另一台电脑、Studio 或直接 SDK 程序发指令；ROS 会话 ID 也不是身份认证。

## 保护范围与限制

GUI 每次心跳前进行 X11 服务端往返检查，心跳不放在独立后台线程中，
避免 GUI/X11 卡住后仍持续刷新运动。NUC 驱动按单调时钟检查输入超时（默认 0.25 s），
SDK 每条速度指令设置有限 duration（默认 0.15 s）。反馈过期、模式改变、控制器错误、
非法速度、工作空间盒越界会停止并禁止自动续动。停止失败会提示使用物理急停。

这些超时不是硬实时停止时间上界，机械减速、系统调度和通信都存在延迟。
软件停止请求控制器 STOP，不自动改变夹爪开度；不要假定夹爪正在执行的开合能即时中止。
没有环境障碍物避让，也没有复制 Isaac 的接触角色分类或自动脱困。

`workspace_min_m/max_m` 默认空，因为没有已验证的工作空间数据；不宣称启用了空间限制。
填写后只检查 TCP 当前位置和短时线速度外推点，不检查整条机械臂、旋转扫掠或制动距离。
关节限位和控制器碰撞故障仍依赖实际控制器，不能认为软件已提供完整碰撞保护。

联合模式发现其他 `/cmd_vel` 发布者时拒绝启用/停止本端，但不能阻断那个发布者的指令。
必须先停导航及其他底盘遥控。当前不是全系统 cmd_vel 仲裁器，物理急停不可省略。

## ROS 接口与旧任务回退

新驱动提供 `/arm/teleop/command` 和 `/arm/teleop/status`（std_msgs/String JSON），
`/arm/stop`、`/arm_clear_error`（std_srvs/Trigger）以及六轴 `/joint_states`。
命令含 session UUID、递增 seq、NUC 单调时钟 sent_at、action；jog 额外含
arm 六维 m/s、rad/s 和 base 三维 vx/vy/wz。通信队列只保留最新意图，过期/重复消息拒绝。
open / close 可携带整数 `speed`（1 到配置的 `gripper_speed`），省略时采用独立的 `gripper_default_speed`（默认 1500，而不是上限 5000）；
非法值在调用 SDK 前拒绝。status 的 limits 包含 `gripper_speed` 上限。
这一版的时间戳协议限定发布者与驱动都在 NUC；不是此前讨论的笔记本本地客户端方案。
ROS 域及话题本身未提供访问认证，应使用可信网络。

新驱动不提供旧 `/arm_goal_pose`、`/gripper_control` 和 `/arm_pose` 兼容层。
运行依赖目标位姿服务的 `gptask` 演示时，显式选择旧驱动：

```bash
ros2 launch bringup run_mobile_manipulator.launch.py arm_driver:=legacy
```

新键盘窗口不能连接旧驱动进行点动。原底盘单独遥控仍使用：

```bash
ros2 run bringup teleop_keyboard
```

`ros2 run gptask clearerror` 可调用同名清错服务；新驱动下没有控制租约时才允许外部清错，
且只清错、不自动恢复使能。持有租约时在对应窗口按 Num5。

## 验证

### 按键不运动时的日志

GUI 和驱动现在默认输出诊断到各自启动终端及 ROS 日志目录（通常为 `~/.ros/log`）：

- GUI 的 `[KEY down/up]`：实体键是否收到、keysym/keycode、标准化键名及使能状态。
- GUI 的 `[TX jog]`：通过 ROS 发布的速度，单位 m/s、rad/s；相同心跳不重复刷屏。
- 驱动的 `[RX jog accepted]` / `[RX rejected]`：指令是否被接收及拒绝原因。
- 驱动的 `[BACKEND velocity]`：实际传给后端的速度及返回值，`code=0` 不是运动完成证明。
- 驱动的 `[MOTION feedback]`：非零输入期间最多每秒一次的 TCP、关节和发送计数。
- `[STATE]` / `[DRIVER status]`：使能、控制权、控制器 mode/state、错误和停止原因。
- `[GUI timeout]` / `[GUI focus lost]` / `[INPUT inhibited]`：界面延迟、失焦、需松开重按等输入阻断。
- `[GUI timing]`：`x11_ms` 为同步 X11 探测，`ros_ms` 为取接收缓存快照的耗时（字段名为兼容旧日志保留），
  `control_ms` 为输入检查/发布，`view_ms` 为本次界面变量和键帽更新，
  `gap_ms` 为上次回调结束至本次开始的间隔（含定时等待、事件处理、Tk 延迟绘制和调度），
  `previous_work_ms` 为上次回调耗时。不能把整个 gap 直接视为网络延迟。
- `[DRIVER timing]`：区分驱动主循环间隔、保护逻辑/同步 SDK 调用、发布及日志耗时。

界面心跳目标周期仍为 40 ms（25 Hz），在同一 GUI 线程中执行 X11 探测后才发送；
位姿和详细计数最多每 200 ms 刷新一次（5 Hz），文本不变时不重复写入 Tcl，
控制状态、故障变化及实体按键反馈不等待这一定时刷新。不会用后台线程替卡死窗口续发旧速度。
计时日志平时约每 5 秒一条，慢循环最多每秒一条；超时停止仍即时记录，保护阈值没有放宽。

`state=5` 不等于错误码。新版仅在明确点击使能且无故障、静止、队列为空时，
执行 STOP 准备并检查新鲜 `state=4`，不会因恢复通信或重开窗口而自动使能。
出现 `STOP preparation failed` 时没有执行后续使能，应保留日志进一步检查。
如果仍收到旧的 `unsupported controller state; request STOP` 使能拒绝，确认驱动也已更新重启。
拒绝日志会列出 `stationary/mode/state/queued` 和具体原因。

界面显示控制器 mode/state/queue、最近后端速度调用结果；成功次数保留在 ROS 诊断中。
`/arm/teleop/status` 的 `diagnostics` 字段包含已处理序号、当前请求速度和最后一次后端速度调用；
后端调用的 `sent_at` 是同机单调时钟，停止后保留最后一次结果作诊断，不代表仍在下发运动。
不运动时不要通过放宽超时、反复清错或增加速度来绕过保护，先对照上述链路定位。

### 自动测试

```bash
python3 -m pytest -q src/robot/arm/arm_control/test src/robot/arm/arm_teleop/test src/bringup/test
# 可选：独立 ROS 域中的纯 mock 传输测试，无硬件连接
ROS_DOMAIN_ID=159 ROS_LOCALHOST_ONLY=1 ARM_TEST_ROS=1 python3 -m pytest -q src/robot/arm/arm_control/test/test_ros_mock.py
```

自动测试不能代替 SSH/X11 实体键盘、Num Lock、失焦/断线、实车轴向、停止距离、TCP 和夹爪验证。
