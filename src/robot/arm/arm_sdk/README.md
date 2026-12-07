# SDK 来源

本包保留当前项目已有的 Python SDK **1.13.16**，未升级固件或 SDK。
`vendor/xarm` 从原目录
`src/robot/drivers/xarm_driver/xarm_control/robot_sdk/xArm/xarm` 原样复制，保留许可证。
这是实验室仓库的版本快照；尚未逐文件比对官方对应提交，不宣称已经验证与官方 tag 完全一致。

上游：https://github.com/xArm-Developer/xArm-Python-SDK

colcon 包名为 `arm_sdk`，安装 Python 模块 `xarm` 以及本项目的 `arm_sdk.connection_lock`。
新驱动导入时检查 SDK 版本，避免无意混用 pip 安装的其他版本。
旧驱动仍使用自己的相对导入快照；两个驱动通过同机连接锁互斥。
未来换官方版本时应单独固定提交、记录差异并回归，不同时升级固件。
