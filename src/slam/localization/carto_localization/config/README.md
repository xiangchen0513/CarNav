# Cartographer Localization Config

默认配置是 [carto_2d_localization.lua](carto_2d_localization.lua)。定位入口加载已有的 `.pbstream`；同包的 odom bridge 根据 TF 生成里程计，而不是读取底盘编码器。整车入口和传感器就绪条件见 [bringup 说明](../../../../README.md)。
