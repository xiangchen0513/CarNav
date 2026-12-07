# WIT IMU 驱动

整车默认随底盘启动 IMU，不要同时单独启动第二份。已有 `/dev/imu` 时无需重复配置 udev；换设备时先检查[绑定规则](script/imu_usb.rules)是否匹配，再按需使用同目录的 `bind_usb.sh`。

独立测试时，加载工作区环境后运行：

```bash
ros2 run wit_ros2_imu wit_ros2_imu --ros-args -p port:=/dev/imu -p baudrate:=115200 -p protocol:=TTL_STD
```

以上是节点默认值，改端口或波特率不需要改源码。输出为 `/imu/data`（`sensor_msgs/msg/Imu`，帧名 `imu_link`）和 `/imu/ImuDataWithRPY`（`msg_interfaces/msg/ImuData`，附加欧拉角单位为度）。


