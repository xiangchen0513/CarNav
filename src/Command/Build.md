# 编译命令
只阅读源码不需要编译。需要在 NUC 构建时，从工作区根目录和只加载 ROS Humble 的终端开始：

```bash
cd ~/CarNav
source /opt/ros/humble/setup.bash
```

### 全量编译
```bash
colcon build
```

### 单独编译某个包（依赖已安装）
```bash
colcon build --packages-select mycar_description
```

### 使用符号链接安装
```bash
colcon build --packages-select mycar_description --symlink-install
```


### 隔离旧构建目录做一次验证
不删除现有工作区产物。以下命令在新的临时目录输出构建、安装和日志；运行常规整车工作区时仍加载 `~/CarNav/install/setup.bash`。

```bash
out=$(mktemp -d)
colcon --log-base "$out/log" build --base-paths src --build-base "$out/build" --install-base "$out/install"
```
### 检验是否混杂
```bash
echo "$AMENT_PREFIX_PATH"
echo "$CMAKE_PREFIX_PATH"
echo "$COLCON_PREFIX_PATH"
```
