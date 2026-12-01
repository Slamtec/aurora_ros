# slamware_ros_sdk

目前支持 ROS Noetic

# 开发环境需求

基于 Ubuntu 20.04 操作系统，并装有 ROS

# 硬件需求

为使用 ROS SDK，您需要一台 Auraro 空间建图设备，开启并配置合适的 IP 地址。slamware_ros_sdk_server_node 节点启动后将尝试连接该设备。

# 使用指南

1.下载源码

```bash
git clone https://github.com/Slamtec/aurora_ros
```

2.编译

```bash
cd aurora_ros
source /opt/ros/noetic/setup.bash
catkin_make
```

3.启动节点
若 Aurora 设备处于 AP 模式，连接 Aurora 热点。

执行如下命令行启动节点

```bash
source devel/setup.bash
roslaunch slamware_ros_sdk slamware_ros_sdk_server_and_view.launch ip_address:=192.168.11.1
```

4.具体相关的 aurora_ros_sdk_server_node 节点可以查看相关的 Wiki 说明
<https://developer.slamtec.com/docs/slamware/aurora-ros2-sdk/slamware_ros_sdk_server_node/>

## 相机图像来源

默认配置下，左右图像 topic 通过 SDK 相机预览接口读取最新帧。压缩预览由 SDK 解码后，以 ROS Image 消息发布。
相机流持续输出时，即使没有新的 tracking 数据，左右图像仍会更新；特征点图仍来自 tracking。

raw_image_on=true 保留原始图像回调路径，no_preview_image=true 关闭压缩预览订阅。
topic 名称、RGB8 编码和 frame ID 保持不变。默认预览的左右图像共用 ROS 发布时间戳，该时间戳不是设备采集时间。
