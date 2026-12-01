/**
 * @file server_params.cpp
 * @brief Implementation of the ServerParams class for managing server parameters in the SLAMWARE ROS SDK.
 */

#include "server_params.h"

#include <cmath>

namespace {

template <typename T>
void loadParam(const ros::NodeHandle &node, const std::string &name, T &value)
{
    if (node.hasParam(name) && !node.getParam(name, value)) {
        ROS_WARN_STREAM("Invalid type for parameter '" << name << "'; using default");
    }
}

}  // namespace

namespace slamware_ros_sdk
{

    //////////////////////////////////////////////////////////////////////////

    const float C_FLT_PI = ((float)M_PI);
    const float C_FLT_2PI = (C_FLT_PI * 2);

    //////////////////////////////////////////////////////////////////////////

    ServerParams::ServerParams()
    {
        resetToDefault();
    }

    void ServerParams::resetToDefault()
    {
        ip_address = "192.168.11.1";
        robot_port = 1445;
        reconn_wait_ms = (1000U * 3U);
        map_transfer_timeout_s = 1800;

        angle_compensate = true;
        ladar_data_clockwise = true;

        robot_frame = "base_link";
        laser_frame = "laser";
        map_frame = "map";
        imu_frame = "imu_link";
        camera_left = "camera_left";
        camera_right = "camera_right";
        odom_frame = "odom";

        robot_pose_pub_period = 0.05f;
        scan_pub_period = 0.1f;
        map_update_period = 0.2f;
        map_pub_period = 0.2f;

        map_sync_once_get_max_wh = 100.f;
        map_update_near_robot_half_wh = 8.0f;

        imu_raw_data_period = 0.05f;
        system_status_pub_period = 0.05f;
        // stereo_image_pub_period = 0.067f;
        stereo_image_pub_period = 0.05f;
        point_cloud_pub_period = 0.1f;
        robot_basic_state_pub_period = 0.1f;
        odometry_pub_period = 0.1f;
        enhanced_imaging_pub_period = 0.05f;
        sensor_tf_retry_period = 1.0f;

        scan_topic = "/slamware_ros_sdk_server_node/scan";
        robot_pose_topic = "/slamware_ros_sdk_server_node/robot_pose";
        odom_topic = "/slamware_ros_sdk_server_node/odom";
        map_topic = "/slamware_ros_sdk_server_node/map";
        map_info_topic = "/slamware_ros_sdk_server_node/map_metadata";
        system_status_topic_name = "/slamware_ros_sdk_server_node/system_status";
        relocalization_status_topic_name = "/slamware_ros_sdk_server_node/relocalization_status";
        force_pose_status_topic_name = "/slamware_ros_sdk_server_node/force_pose_status";
        freeze_localization_status_topic_name = "/slamware_ros_sdk_server_node/freeze_localization_status";
        map_file_path = "data/auroramap.stcm";
        left_image_raw_topic_name = "/slamware_ros_sdk_server_node/left_image_raw";
        right_image_raw_topic_name = "/slamware_ros_sdk_server_node/right_image_raw";
        point_cloud_topic_name = "/slamware_ros_sdk_server_node/point_cloud";
        stereo_keypoints_topic_name = "/slamware_ros_sdk_server_node/stereo_keypoints";
        imu_raw_data_topic = "/slamware_ros_sdk_server_node/imu_raw_data";

        // Enhanced imaging topics
        depth_image_raw_topic_name = "/slamware_ros_sdk_server_node/depth_image_raw";
        depth_image_colorized_topic_name = "/slamware_ros_sdk_server_node/depth_image_colorized";
        semantic_segmentation_topic_name = "/slamware_ros_sdk_server_node/semantic_segmentation";

        event_period = 1.0f;
        no_preview_image = false;
        raw_image_on = false;
        
    }

    void ServerParams::setBy(const ros::NodeHandle &nhRos)
    {

        loadParam(nhRos, "event_period", event_period);

        // new ----------------
        loadParam(nhRos, "ip_address", ip_address);
        loadParam(nhRos, "reconn_wait_ms", reconn_wait_ms);
        loadParam(nhRos, "map_transfer_timeout_s", map_transfer_timeout_s);

        loadParam(nhRos, "angle_compensate", angle_compensate);
        loadParam(nhRos, "ladar_data_clockwise", ladar_data_clockwise);

        loadParam(nhRos, "robot_frame", robot_frame);
        loadParam(nhRos, "laser_frame", laser_frame);
        loadParam(nhRos, "map_frame", map_frame);
        loadParam(nhRos, "imu_frame", imu_frame);
        loadParam(nhRos, "camera_left", camera_left);
        loadParam(nhRos, "camera_right", camera_right);
        loadParam(nhRos, "odom_frame", odom_frame);

        loadParam(nhRos, "robot_pose_pub_period", robot_pose_pub_period);
        loadParam(nhRos, "scan_pub_period", scan_pub_period);
        loadParam(nhRos, "map_update_period", map_update_period);
        loadParam(nhRos, "map_pub_period", map_pub_period);

        loadParam(nhRos, "map_sync_once_get_max_wh", map_sync_once_get_max_wh);
        loadParam(nhRos, "map_update_near_robot_half_wh", map_update_near_robot_half_wh);

        loadParam(nhRos, "imu_raw_data_period", imu_raw_data_period);
        loadParam(nhRos, "system_status_pub_period", system_status_pub_period);
        loadParam(nhRos, "stereo_image_pub_period", stereo_image_pub_period);
        loadParam(nhRos, "point_cloud_pub_period", point_cloud_pub_period);
        loadParam(nhRos, "robot_basic_state_pub_period", robot_basic_state_pub_period);
        loadParam(nhRos, "odometry_pub_period", odometry_pub_period);
        loadParam(nhRos, "sensor_tf_retry_period", sensor_tf_retry_period);

        loadParam(nhRos, "scan_topic", scan_topic);
        loadParam(nhRos, "robot_pose_topic", robot_pose_topic);
        loadParam(nhRos, "odom_topic", odom_topic);
        loadParam(nhRos, "map_topic", map_topic);
        loadParam(nhRos, "map_info_topic", map_info_topic);
        loadParam(nhRos, "system_status_topic_name", system_status_topic_name);
        loadParam(nhRos, "relocalization_status_topic_name", relocalization_status_topic_name);
        loadParam(nhRos, "force_pose_status_topic_name", force_pose_status_topic_name);
        loadParam(nhRos, "freeze_localization_status_topic_name", freeze_localization_status_topic_name);
        loadParam(nhRos, "map_file_path", map_file_path);
        loadParam(nhRos, "left_image_raw_topic_name", left_image_raw_topic_name);
        loadParam(nhRos, "right_image_raw_topic_name", right_image_raw_topic_name);
        loadParam(nhRos, "point_cloud_topic_name", point_cloud_topic_name);
        loadParam(nhRos, "stereo_keypoints_topic_name", stereo_keypoints_topic_name);
        loadParam(nhRos, "imu_raw_data_topic", imu_raw_data_topic);
        // Enhanced imaging topics
        loadParam(nhRos, "depth_image_raw_topic_name", depth_image_raw_topic_name);
        loadParam(nhRos, "depth_image_colorized_topic_name", depth_image_colorized_topic_name);
        loadParam(nhRos, "semantic_segmentation_topic_name", semantic_segmentation_topic_name);

        loadParam(nhRos, "no_preview_image", no_preview_image);
        loadParam(nhRos, "raw_image_on", raw_image_on);
    }

}
