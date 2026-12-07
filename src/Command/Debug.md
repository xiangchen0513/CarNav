## 调试与清理

在已加载工作区环境的终端按需运行。`--verbose` 显示发布者、订阅者及 QoS。

```bash
ros2 topic info /livox/lidar --verbose
  ros2 topic echo /livox/lidar --once
  ros2 topic hz /livox/lidar

  ros2 topic info /imu/data --verbose
  ros2 topic echo /imu/data --once
  ros2 topic hz /imu/data

  ros2 run tf2_tools view_frames
  ros2 run tf2_ros tf2_echo base_footprint livox_frame
  ros2 run tf2_ros tf2_echo base_footprint imu_link

  ros2 topic info /odom --verbose
  ros2 topic echo /odom --once
  ros2 topic hz /odom

  ros2 topic info /scan_raw --verbose
  ros2 topic info /scan --verbose
  ros2 topic echo /scan_raw --once
  ros2 topic echo /scan --once
  ros2 topic hz /scan_raw
  ros2 topic hz /scan
```

### 查看还活着的进程

```bash
pgrep -af "run_nav|run_slam|cartographer_node|nav2_|map_server|livox_ros_driver2|serial_node|wit_ros2_imu|rviz2"
```

### 按启动链路清理

先停车并释放控制权，再在启动任务的控制台或终端停止该任务。不要按进程名批量终止其他窗口管理的整车驱动。

### 导航调试

```bash
# 前提：本机已有对应地图。每次录制指定尚不存在的目录。
bag="$HOME/CarNav/debug_bags/run_nav_$(date +%Y%m%d_%H%M%S)"
ros2 launch bringup run_nav.launch.py map_name:=lab612 record_debug:=true debug_bag_prefix:="$bag"
ros2 bag info "$bag"
```

注意：
- 如果要回放给 Nav2 看，Nav2 启动时一定要 `use_sim_time:=true`
- 包含 `/cmd_vel`，回放只能在与实车隔离的 ROS 域中进行；不要对着实车驱动播放。

Nav2 局部/全局代价地图排查

当 RViz 里看到局部代价地图和全局代价地图几乎重合，或者局部地图看起来不是滚动窗口时，优先按下面顺序查，不要只看 RViz 颜色。

一、先确认 Nav2 真的在跑

```bash
ros2 node list --no-daemon
ros2 topic list --no-daemon -t | rg 'local_costmap|global_costmap|map|plan|scan|odom'
```

重点关注是否存在：

- `/local_costmap/local_costmap`
- `/global_costmap/global_costmap`
- `/nav2_container`

二、直接读 costmap 节点参数

局部代价地图参数：

```bash
ros2 service call /local_costmap/local_costmap/get_parameters rcl_interfaces/srv/GetParameters '{names: [global_frame, robot_base_frame, rolling_window, width, height, robot_radius, plugins, static_layer.enabled, static_layer.plugin, obstacle_layer.enabled, inflation_layer.inflation_radius]}'
```

全局代价地图参数：

```bash
ros2 service call /global_costmap/global_costmap/get_parameters rcl_interfaces/srv/GetParameters '{names: [global_frame, robot_base_frame, rolling_window, width, height, robot_radius, plugins, static_layer.enabled, static_layer.plugin, obstacle_layer.enabled, inflation_layer.inflation_radius]}'
```

重点看这些值：

- `local_costmap` 应该是 `global_frame = odom`
- `local_costmap` 应该是 `rolling_window = True`
- `local_costmap` 应该是 `width = 3`、`height = 3`
- `local_costmap` 正常情况下不应该带 `static_layer`
- `global_costmap` 才应该是 `global_frame = map` + `static_layer`

如果看到的是下面这组，说明 local costmap 实际还在跑“静态全图式”配置：

- `global_frame = map`
- `robot_base_frame = base_link`
- `rolling_window = False`
- `width = 5`
- `height = 5`
- `plugins = ['static_layer', 'obstacle_layer', 'inflation_layer']`

三、直接读 topic 头部和尺寸

局部代价地图：

```bash
ros2 topic echo /local_costmap/costmap --once | rg 'frame_id|resolution|width:|height:|origin:'
ros2 topic echo /local_costmap/costmap_raw --once | rg 'frame_id|resolution|size_x|size_y|origin:'
ros2 topic echo /local_costmap/costmap_updates --once | rg 'x:|y:|width:|height:|data:'
```

全局代价地图：

```bash
ros2 topic echo /global_costmap/costmap --once | rg 'frame_id|resolution|width:|height:|origin:'
ros2 topic echo /global_costmap/costmap_raw --once | rg 'frame_id|resolution|size_x|size_y|origin:'
ros2 topic echo /global_costmap/costmap_updates --once | rg 'x:|y:|width:|height:|data:'
```

如果 local 和 global 的消息都满足下面特征，说明 local costmap 实际没有做成滚动窗口：

- `frame_id = map`
- `width` 和 `height` 接近整张静态地图尺寸
- `costmap_raw` 也是同样尺寸
- `costmap_updates` 的更新块仍然落在静态地图坐标系里

四、看实际发布分布

如果想确认 RViz 里那片“深蓝”到底是不是大面积高代价区域，可以直接看 cell 值分布：

```bash
ros2 topic echo /local_costmap/costmap --once --field data
ros2 topic echo /global_costmap/costmap --once --field data
```

如果两者的分布完全一样，而且大部分值是 `0/1/2/5/10`，那通常说明：

- 深蓝色主要是 inflation 梯度，不是单独障碍块
- local 和 global 目前确实在同一张图上工作

五、排查环境前缀链

如果参数看起来不对，再查当前 shell 和 setup 链是否被旧 workspace 污染：

```bash
tr '\0' '\n' < /proc/$(pgrep -n -f 'ros2 launch bringup run_nav.launch.py')/environ | rg 'AMENT|CMAKE|COLCON|CAR'
sed -n '1,40p' install/setup.bash
```

如果 `install/setup.bash` 里出现了类似下面的旧链：

```bash
COLCON_CURRENT_PREFIX="/home/xiangchen/CAR/install"
```

就说明当前环境会自动继承旧 workspace，需要先去掉这条链，再重新开 shell。

六、结论判定

- 如果 `local_costmap` 参数是 `map + base_link + static_layer + width=5 + height=5`，就是运行时参数污染，不是 RViz 问题。
- 如果 `local_costmap` 参数已经是 `odom + rolling_window + obstacle_layer + inflation_layer`，但 topic 还是整图，那就继续查 Nav2 组件内部覆盖或生命周期状态。
- 如果 topic 分布里大多数 cell 都是低代价，深蓝通常只是 inflation 梯度，不一定代表障碍物本身。

一、检查项

frame 名称要一致，先看节点和话题有没有起来。

检查节点：
```bash
ros2 node list
ros2 node info /cartographer_node
ros2 node info /map_server
ros2 node info /controller_server
ros2 node info /bt_navigator
```

检查话题：
```bash
ros2 topic list | grep -E '/map|/tf|/tf_static|/scan|/imu|/odom|/cmd_vel'
ros2 topic echo /scan --once
ros2 topic echo /imu/data --once
ros2 topic echo /odom --once
ros2 topic echo /map --once
ros2 topic info /scan -v
ros2 topic info /imu/data -v
ros2 topic hz /scan
ros2 topic hz /imu/data
ros2 topic hz /odom
ros2 topic hz /cmd_vel
```

检查 TF：
```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link livox_frame
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 run tf2_ros tf2_monitor
```

检查参数和服务：
```bash
ros2 param list /cartographer_node
ros2 param list /map_server
ros2 param get /map_server yaml_filename
ros2 param get /cartographer_node use_sim_time
ros2 service list | grep write_state
ros2 service type /write_state
ros2 action list | grep navigate
ros2 action info /navigate_to_pose
```

检查串口设备：
```bash
ls -l /dev/imu /dev/ttyUSB* /dev/ttyACM*
```

检查 ROS 日志：
```bash
ls ~/.ros/log
find ~/.ros/log -maxdepth 2 -type f | sort | tail
```

二、编译

```bash
colcon build --symlink-install
colcon build --symlink-install --packages-select carto_mapping
colcon build --symlink-install --packages-select carto_localization
colcon build --symlink-install --packages-select carto_navigation
colcon build --symlink-install --packages-select bringup
```

三、常用排障

如果底盘不动，先查：
```bash
ros2 topic echo /cmd_vel --once
ros2 node list | grep serial
ros2 topic info /cmd_vel --verbose
```

如果地图不显示，先查：
```bash
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo map odom
```

如果雷达不出数，先查：
```bash
ros2 topic hz /livox/lidar
ros2 topic hz /scan
ros2 topic echo /scan --once
```

如果 IMU 不出数，先查：
```bash
ros2 node list | grep imu
ros2 topic hz /imu/data
ros2 topic echo /imu/data --once
```

四、远程关机器

```bash
sudo shutdown now
```
