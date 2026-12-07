# Carto Nav Config

[nav2_params.yaml](nav2_params.yaml) 是整车导航入口使用的 Nav2 参数文件。地图不在本目录，也不随当前源码分发。导航既需要地图服务器使用的 YAML 和图像，也需要 Cartographer 定位使用的同一场景的 pbstream。整车入口支持分别用 `map:=...` 和 `pbstream:=...` 指定绝对路径。
