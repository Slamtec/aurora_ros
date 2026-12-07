# Welcome to Aurora ROS SDK

([中文版点此](README-CN.md))

Currently supports ROS Noetic.

**Note**: For ROS2 version, please check the [ros2 branch](https://github.com/slamtec/aurora_ros/tree/ros2)

# Development Environment Requirements

Based on the Ubuntu 20.04 operating system with ROS installed.

# Hardware Requirements

To use the ROS SDK, you need an Aurora mapping device. Ensure it is powered on and configured with the appropriate IP address. The `slamware_ros_sdk_server_node` will attempt to connect to the device after being launched.

# Steps to build

1.Download the source code:

```bash
git clone https://github.com/Slamtec/aurora_ros
```

2.Compile

```bash
cd aurora_ros
source /opt/ros/noetic/setup.bash
catkin_make
```

3.Launch the node
If the Aurora device is in AP mode, connect to the Aurora hotspot.

Run the following command to launch the node:

```bash
source devel/setup.bash
roslaunch slamware_ros_sdk slamware_ros_sdk_server_and_view.launch ip_address:=192.168.11.1
```

4.For detailed information about the aurora_ros_sdk_server_node, refer to the related Wiki documentation:
<https://developer.slamtec.com/docs/slamware/aurora-ros2-sdk/slamware_ros_sdk_server_node/>

## Camera image source

With the default settings, the left/right image topics read the latest camera preview using
the SDK camera-preview API. The SDK decodes the compressed stream before ROS publishes sensor_msgs/Image.
Images continue updating without new tracking data while the camera stream is active; stereo_keypoints remains tracking-derived.

raw_image_on=true retains the raw-image callback path. no_preview_image=true disables the compressed preview subscription.
Topic names, RGB8 encoding and frame IDs are unchanged. Default preview pairs share a ROS publication timestamp; it is not the device capture timestamp.
