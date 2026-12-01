# Welcome to Aurora ROS2 SDK

Aurora是SLAMTEC公司全新打造的融合激光、视觉、惯导和深度学习技术，一体化定位与建图感知传感器。该传感器无需外部依赖，开机即可实现室内外三维高精建图机提供六自由度定位能力。

## Get Started

### 目录结构

Aurora ROS2 SDK包含了您开发过程中可能会用到的资源、代码，其目录结构组织如下：

| 目录                     | 说明              |
| ---------------------- | --------------- |
| src                    | 源码              |
| --slamware_ros_sdk     | ROS SDK源码包      |
| --aurora_remote_public | Aurora相关头文件与库文件 |

### 开发环境需求

基于Ubuntu 20.04 / 22.04操作系统，并装有ROS2软件包。

### 硬件需求

为使用ROS2 SDK，您需要一台基于Auraro空间建图设备，开启并配置合适的IP地址。slamware_ros_sdk_server_node节点启动后将尝试连接该设备。

### Hello World

#### 1. 创建工作空间

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
```

#### 2. 下载源码
```bash
git clone -b ros2 https://github.com/Slamtec/aurora_ros.git
```

#### 3. 编译

```bash
cd ..
colcon build
```

#### 4. 配置工作空间系统环境

```bash
source install/setup.bash
```

**为了每次启动终端时自动加载环境：** 将以下命令添加到 `~/.bashrc` 中

```
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

**由于aurora_remote_public lib为动态库，因此需要将所用平台路径加入到LD_LIBRARY_PATH中，如将aurora_ros放置在~/ros2_ws/src文件夹下，需要将以下命令添加到 `~/.bashrc` 中**

```
export LD_LIBRARY_PATH=~/ros2_ws/src/aurora_ros/src/aurora_remote_public/lib/linux_x86_64:$LD_LIBRARY_PATH
```

#### 5. 启动节点

若Aurora设备处于AP模式，连接Aurora WIFI，启动节点

```bash
ros2 launch slamware_ros_sdk slamware_ros_sdk_server_and_view.xml ip_address:=192.168.11.1
```

#### 6. 查看详细文档
关于aurora_ros_sdk_server_node的详细信息，请参考相关Wiki文档：https://developer.slamtec.com/docs/slamware/aurora-ros2-sdk/slamware_ros_sdk_server_node/
## 相机图像来源

默认配置下，左右图像 topic 通过 SDK 相机预览接口读取最新帧。压缩预览由 SDK 解码后，以 ROS Image 消息发布。
相机流持续输出时，即使没有新的 tracking 数据，左右图像仍会更新；特征点图仍来自 tracking。

raw_image_on=true 保留原始图像回调路径，no_preview_image=true 关闭压缩预览订阅。
topic 名称、RGB8 编码和 frame ID 保持不变。默认预览的左右图像共用 ROS 发布时间戳，该时间戳不是设备采集时间。
