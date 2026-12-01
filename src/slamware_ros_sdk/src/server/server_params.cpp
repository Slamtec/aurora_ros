
#include "server_params.h"

#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>

namespace {

rclcpp::ParameterValue normalizeParameter(
    const rclcpp::ParameterValue &value,
    const rclcpp::ParameterValue &fallback,
    bool &converted)
{
    converted = false;
    if (value.get_type() == fallback.get_type()) {
        return value;
    }
    if (fallback.get_type() == rclcpp::PARAMETER_DOUBLE &&
        value.get_type() == rclcpp::PARAMETER_INTEGER) {
        converted = true;
        return rclcpp::ParameterValue(static_cast<double>(value.get<int64_t>()));
    }
    if (fallback.get_type() == rclcpp::PARAMETER_INTEGER &&
        value.get_type() == rclcpp::PARAMETER_DOUBLE) {
        const double number = value.get<double>();
        if (std::isfinite(number) && std::trunc(number) == number &&
            number >= static_cast<double>(std::numeric_limits<int64_t>::min()) &&
            number < 9223372036854775808.0) {
            converted = true;
            return rclcpp::ParameterValue(static_cast<int64_t>(number));
        }
    }
    return fallback;
}

}  // namespace

namespace slamware_ros_sdk {

    //////////////////////////////////////////////////////////////////////////

    const float C_FLT_PI = ((float)M_PI);
    const float C_FLT_2PI = (C_FLT_PI * 2);

    //////////////////////////////////////////////////////////////////////////

    ServerParams::ServerParams()
    : Node("server_params", rclcpp::NodeOptions().use_global_arguments(false))
    {
        resetToDefault();
    }

    void ServerParams::resetToDefault()
    {
        this->declare_parameter<std::string>("ip_address", "192.168.11.1");
        this->declare_parameter<int>("reconn_wait_ms", 1000 * 3);

        this->declare_parameter<bool>("angle_compensate", true);
        this->declare_parameter<bool>("ladar_data_clockwise", true);

        this->declare_parameter<std::string>("robot_frame", "base_link");
        this->declare_parameter<std::string>("laser_frame", "laser");
        this->declare_parameter<std::string>("map_frame", "map");
        this->declare_parameter<std::string>("odom_frame", "odom");
        this->declare_parameter<std::string>("imu_frame", "imu_link");
        this->declare_parameter<std::string>("camera_left", "camera_left");
        this->declare_parameter<std::string>("camera_right", "camera_right");

        this->declare_parameter<float>("odometry_pub_period", 0.1f);
        this->declare_parameter<float>("robot_pose_pub_period", 0.05f);
        this->declare_parameter<float>("scan_pub_period", 0.1f);
        this->declare_parameter<float>("map_update_period", 0.3f);
        this->declare_parameter<float>("map_pub_period", 0.3f);

        this->declare_parameter<float>("map_sync_once_get_max_wh", 100.f);
        this->declare_parameter<float>("map_update_near_robot_half_wh", 8.0f);

        this->declare_parameter<float>("imu_raw_data_period", 0.005f);
        this->declare_parameter<float>("robot_basic_state_pub_period", 0.1f);
        this->declare_parameter<float>("system_status_pub_period", 0.1f);
        this->declare_parameter<float>("stereo_image_pub_period", 0.05f);
        this->declare_parameter<float>("enhanced_imaging_pub_period", 0.05f);
        this->declare_parameter<float>("point_cloud_pub_period", 0.2f);
        this->declare_parameter<float>("sensor_tf_retry_period", 1.0f);

        this->declare_parameter<std::string>("scan_topic", "/slamware_ros_sdk_server_node/scan");
        this->declare_parameter<std::string>("robot_pose_topic", "/slamware_ros_sdk_server_node/robot_pose");
        this->declare_parameter<std::string>("odom_topic", "/slamware_ros_sdk_server_node/odom");
        this->declare_parameter<std::string>("map_topic", "/slamware_ros_sdk_server_node/map");
        this->declare_parameter<std::string>("map_info_topic", "/slamware_ros_sdk_server_node/map_metadata");
        this->declare_parameter<std::string>("system_status_topic_name", "/slamware_ros_sdk_server_node/system_status");
        this->declare_parameter<std::string>("relocalization_status_topic_name", "/slamware_ros_sdk_server_node/relocalization_status");
        this->declare_parameter<std::string>("force_pose_status_topic_name", "/slamware_ros_sdk_server_node/force_pose_status");
        this->declare_parameter<std::string>("freeze_localization_status_topic_name", "/slamware_ros_sdk_server_node/freeze_localization_status");
        this->declare_parameter<std::string>("map_file_path", "data/auroramap.stcm");
        this->declare_parameter<std::string>("left_image_raw_topic_name", "/slamware_ros_sdk_server_node/left_image_raw");
        this->declare_parameter<std::string>("right_image_raw_topic_name", "/slamware_ros_sdk_server_node/right_image_raw");
        this->declare_parameter<std::string>("point_cloud_topic_name", "/slamware_ros_sdk_server_node/point_cloud");
        this->declare_parameter<std::string>("stereo_keypoints_topic_name", "/slamware_ros_sdk_server_node/stereo_keypoints");
        
        // Enhanced imaging topics
        this->declare_parameter<std::string>("depth_image_raw_topic_name", "/slamware_ros_sdk_server_node/depth_image_raw");
        this->declare_parameter<std::string>("depth_image_colorized_topic_name", "/slamware_ros_sdk_server_node/depth_image_colorized");
        this->declare_parameter<std::string>("semantic_segmentation_topic_name", "/slamware_ros_sdk_server_node/semantic_segmentation");

        this->declare_parameter<std::string>("imu_raw_data_topic", "/slamware_ros_sdk_server_node/imu_raw_data");

        // false: enable compressed image stream, true: disable this stream to save cpu cost
        this->declare_parameter<bool>("no_preview_image", false); 
        //false: disable raw image stream, true: enable raw image stream,please make sure the network bandwidth is no less than 300mbps
        this->declare_parameter<bool>("raw_image_on", false); 
    }

    void ServerParams::setBy(const std::shared_ptr<rclcpp::Node> nhRos)
    {
        // The launched node declares overrides during construction, preserving
        // their supplied types. Declare only parameters without an override here.
        const auto names = this->list_parameters({}, 1).names;
        for (const auto &name : names)
        {
            const auto defaultValue = this->get_parameter(name).get_parameter_value();
            try {
                if (!nhRos->has_parameter(name)) {
                    nhRos->declare_parameter(name, defaultValue);
                }
                const auto supplied = nhRos->get_parameter(name).get_parameter_value();
                bool converted = false;
                const auto normalized = normalizeParameter(supplied, defaultValue, converted);
                if (supplied.get_type() != defaultValue.get_type()) {
                    if (converted) {
                        RCLCPP_WARN(nhRos->get_logger(),
                            "Converted parameter '%s' to its expected numeric type", name.c_str());
                    } else {
                        RCLCPP_WARN(nhRos->get_logger(),
                            "Invalid type for parameter '%s'; using default", name.c_str());
                    }
                }
                if (supplied.get_type() != defaultValue.get_type()) {
                    const auto nodeResult = nhRos->set_parameter(rclcpp::Parameter(name, normalized));
                    if (!nodeResult.successful) {
                        RCLCPP_WARN(nhRos->get_logger(),
                            "Cannot update node parameter '%s': %s; using normalized value internally",
                            name.c_str(), nodeResult.reason.c_str());
                    }
                }
                const auto storeResult = this->set_parameter(rclcpp::Parameter(name, normalized));
                if (!storeResult.successful) {
                    RCLCPP_WARN(nhRos->get_logger(),
                        "Cannot apply parameter '%s': %s; using default",
                        name.c_str(), storeResult.reason.c_str());
                }
            } catch (const std::exception &error) {
                RCLCPP_WARN(nhRos->get_logger(),
                    "Cannot load parameter '%s': %s; using default",
                    name.c_str(), error.what());
            }
        }
    }

    //////////////////////////////////////////////////////////////////////////
    
}
