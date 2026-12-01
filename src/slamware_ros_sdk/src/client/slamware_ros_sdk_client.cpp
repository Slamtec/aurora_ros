
#include <slamware_ros_sdk/slamware_ros_sdk_client.h>

namespace slamware_ros_sdk {
    
    SlamwareRosSdkClient::SlamwareRosSdkClient(const char* serverNodeName
        , const char* msgNamePrefix
        )
        : Node("slamware_ros_sdk_client")
    {
        if (nullptr != serverNodeName)
            sdkServerNodeName_ = serverNodeName;
        else
            sdkServerNodeName_ = "slamware_ros_sdk_server_node";

        if (nullptr != msgNamePrefix)
        {
            msgNamePrefix_ = msgNamePrefix;
        }
        else if (!sdkServerNodeName_.empty())
        {
            if ('/' != sdkServerNodeName_.front())
                msgNamePrefix_ = "/";
            msgNamePrefix_ += sdkServerNodeName_;
            if ('/' != msgNamePrefix_.back())
                msgNamePrefix_ += "/";
        }

        // initialize publishers
        {
            pubSyncMap_ = this->create_publisher<slamware_ros_sdk::msg::SyncMapRequest>(genTopicFullName_("sync_map"), 1);
            pubClearMap_ = this->create_publisher<slamware_ros_sdk::msg::ClearMapRequest>(genTopicFullName_("clear_map"), 1);
            pubSetMapUpdate_ = this->create_publisher<slamware_ros_sdk::msg::SetMapUpdateRequest>(genTopicFullName_("set_map_update"), 1);
            pubSetMapLocalization_ = this->create_publisher<slamware_ros_sdk::msg::SetMapLocalizationRequest>(genTopicFullName_("set_map_localization"), 1);
        }

        // initialize service clients
        {
            scMapWithHint_ = this->create_client<slamware_ros_sdk::srv::MapWithHint>(genTopicFullName_("map_with_hint"));
            scForcePose_ = this->create_client<slamware_ros_sdk::srv::ForcePoseRequest>(genTopicFullName_("force_pose"));
            scFreezeLocalization_ = this->create_client<slamware_ros_sdk::srv::FreezeLocalizationRequest>(genTopicFullName_("freeze_localization"));
        }
    }

    SlamwareRosSdkClient::~SlamwareRosSdkClient()
    {
        //
    }

    bool SlamwareRosSdkClient::requestMapWithHint(const geometry_msgs::msg::Pose& pose, std::string& errMsg)
    {
        errMsg.clear();

        auto request = std::make_shared<slamware_ros_sdk::srv::MapWithHint::Request>();
        request->pose = pose;

        while (!scMapWithHint_->wait_for_service(std::chrono::seconds(1)))
        {
            if (!rclcpp::ok())
            {
                RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the map_with_hint service. Exiting.");
                errMsg = "Interrupted while waiting for the map_with_hint service. Exiting.";
                return false;
            }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "map_with_hint service not available, waiting again...");
        }

        auto result = scMapWithHint_->async_send_request(request);

        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result) ==
            rclcpp::FutureReturnCode::SUCCESS)
        {
            auto response = result.get();
            if (response->success)
            {
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Map with hint request accepted");
                return true;
            }
            errMsg = "Map with hint request rejected: " + response->message;
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "%s", errMsg.c_str());
            return false;
        }

        errMsg = "Failed to call service map_with_hint";
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "%s", errMsg.c_str());
        return false;
    }

    bool SlamwareRosSdkClient::requestForcePose(const geometry_msgs::msg::Pose& pose, std::string& errMsg)
    {
        errMsg.clear();

        auto request = std::make_shared<slamware_ros_sdk::srv::ForcePoseRequest::Request>();
        request->pose = pose;

        while (!scForcePose_->wait_for_service(std::chrono::seconds(1)))
        {
            if (!rclcpp::ok())
            {
                RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the force_pose service. Exiting.");
                errMsg = "Interrupted while waiting for the force_pose service. Exiting.";
                return false;
            }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "force_pose service not available, waiting again...");
        }

        auto result = scForcePose_->async_send_request(request);

        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result) ==
            rclcpp::FutureReturnCode::SUCCESS)
        {
            auto response = result.get();
            if (response->success)
            {
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Force pose request accepted");
                return true;
            }
            errMsg = "Force pose request rejected";
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "%s", errMsg.c_str());
            return false;
        }

        errMsg = "Failed to call service force_pose";
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "%s", errMsg.c_str());
        return false;
    }

    bool SlamwareRosSdkClient::requestFreezeLocalization(bool freeze, std::string& errMsg)
    {
        errMsg.clear();

        auto request = std::make_shared<slamware_ros_sdk::srv::FreezeLocalizationRequest::Request>();
        request->freeze = freeze;

        while (!scFreezeLocalization_->wait_for_service(std::chrono::seconds(1)))
        {
            if (!rclcpp::ok())
            {
                RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the freeze_localization service. Exiting.");
                errMsg = "Interrupted while waiting for the freeze_localization service. Exiting.";
                return false;
            }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "freeze_localization service not available, waiting again...");
        }

        auto result = scFreezeLocalization_->async_send_request(request);

        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result) ==
            rclcpp::FutureReturnCode::SUCCESS)
        {
            auto response = result.get();
            if (response->success)
            {
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Freeze localization request accepted");
                return true;
            }
            errMsg = "Freeze localization request rejected";
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "%s", errMsg.c_str());
            return false;
        }

        errMsg = "Failed to call service freeze_localization";
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "%s", errMsg.c_str());
        return false;
    }

}
