/**
 * @file slamware_ros_sdk_client.cpp
 * @brief Implementation of the SlamwareRosSdkClient class for interacting with the Slamware ROS SDK.
 */

#include <slamware_ros_sdk/slamware_ros_sdk_client.h>

namespace slamware_ros_sdk
{

    SlamwareRosSdkClient::SlamwareRosSdkClient(ros::NodeHandle &nhRos, const char *serverNodeName, const char *msgNamePrefix)
        : nh_(&nhRos)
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
            pubSyncMap_ = nh_->advertise<SyncMapRequest>(genTopicFullName_("sync_map"), 1);

            pubClearMap_ = nh_->advertise<ClearMapRequest>(genTopicFullName_("clear_map"), 1);
            pubSetMapUpdate_ = nh_->advertise<SetMapUpdateRequest>(genTopicFullName_("set_map_update"), 1);
            pubSetMapLocalization_ = nh_->advertise<SetMapLocalizationRequest>(genTopicFullName_("set_map_localization"), 1);
        }

        // initialize service clients
        {
            scForcePose_ = nh_->serviceClient<ForcePoseRequest>(genTopicFullName_("force_pose"));
            scFreezeLocalization_ = nh_->serviceClient<FreezeLocalizationRequest>(genTopicFullName_("freeze_localization"));
            scMapWithHint_ = nh_->serviceClient<MapWithHint>(genTopicFullName_("map_with_hint"));
            scSyncGetStcm_ = nh_->serviceClient<SyncGetStcm>(genTopicFullName_("sync_get_stcm"));
            scSyncSetStcm_ = nh_->serviceClient<SyncSetStcm>(genTopicFullName_("sync_set_stcm"));
        }
    }

    SlamwareRosSdkClient::~SlamwareRosSdkClient()
    {
        //
    }

    bool SlamwareRosSdkClient::requestForcePose(const geometry_msgs::Pose &pose, std::string &errMsg)
    {
        errMsg.clear();

        ForcePoseRequest srv;
        srv.request.pose = pose;

        if (!scForcePose_.waitForExistence(ros::Duration(1.0)))
        {
            if (!ros::ok())
            {
                ROS_ERROR("Interrupted while waiting for the force_pose service. Exiting.");
                errMsg = "Interrupted while waiting for the force_pose service. Exiting.";
                return false;
            }
            ROS_INFO("force_pose service not available, waiting again...");
        }

        if (scForcePose_.call(srv))
        {
            if (srv.response.success)
            {
                ROS_INFO("Force pose request accepted");
                return true;
            }
            errMsg = "Force pose request rejected";
            ROS_ERROR("%s", errMsg.c_str());
            return false;
        }

        errMsg = "Failed to call service force_pose";
        ROS_ERROR("%s", errMsg.c_str());
        return false;
    }

    bool SlamwareRosSdkClient::requestFreezeLocalization(bool freeze, std::string &errMsg)
    {
        errMsg.clear();

        FreezeLocalizationRequest srv;
        srv.request.freeze = freeze;

        if (!scFreezeLocalization_.waitForExistence(ros::Duration(1.0)))
        {
            if (!ros::ok())
            {
                ROS_ERROR("Interrupted while waiting for the freeze_localization service. Exiting.");
                errMsg = "Interrupted while waiting for the freeze_localization service. Exiting.";
                return false;
            }
            ROS_INFO("freeze_localization service not available, waiting again...");
        }

        if (scFreezeLocalization_.call(srv))
        {
            if (srv.response.success)
            {
                ROS_INFO("Freeze localization request accepted");
                return true;
            }
            errMsg = "Freeze localization request rejected";
            ROS_ERROR("%s", errMsg.c_str());
            return false;
        }

        errMsg = "Failed to call service freeze_localization";
        ROS_ERROR("%s", errMsg.c_str());
        return false;
    }

    bool SlamwareRosSdkClient::requestMapWithHint(const geometry_msgs::Pose &pose, std::string &errMsg)
    {
        errMsg.clear();

        MapWithHint srv;
        srv.request.pose = pose;

        if (!scMapWithHint_.waitForExistence(ros::Duration(1.0)))
        {
            if (!ros::ok())
            {
                ROS_ERROR("Interrupted while waiting for the map_with_hint service. Exiting.");
                errMsg = "Interrupted while waiting for the map_with_hint service. Exiting.";
                return false;
            }
            ROS_INFO("map_with_hint service not available, waiting again...");
        }

        if (scMapWithHint_.call(srv))
        {
            if (srv.response.success)
            {
                ROS_INFO("Map-with-hint request accepted");
                return true;
            }
            errMsg = "Map-with-hint request rejected: " + srv.response.message;
            ROS_ERROR("%s", errMsg.c_str());
            return false;
        }

        errMsg = "Failed to call service map_with_hint";
        ROS_ERROR("%s", errMsg.c_str());
        return false;
    }

    bool SlamwareRosSdkClient::syncGetStcm(std::string &errMsg, const std::string &filePath)
    {
        errMsg.clear();
        SyncGetStcm srv;
        srv.request.mapfile = filePath;

        if (!scSyncGetStcm_.waitForExistence(ros::Duration(1.0)))
        {
            errMsg = "sync_get_stcm service is not available";
            ROS_ERROR("%s", errMsg.c_str());
            return false;
        }

        if (!scSyncGetStcm_.call(srv))
        {
            errMsg = "Failed to call service sync_get_stcm";
            ROS_ERROR("%s", errMsg.c_str());
            return false;
        }

        if (!srv.response.success)
        {
            errMsg = srv.response.message;
            ROS_ERROR("Map download failed: %s", errMsg.c_str());
            return false;
        }

        ROS_INFO("Map downloaded successfully to %s", filePath.c_str());
        return true;
    }

    bool SlamwareRosSdkClient::syncSetStcm(const std::string &mapfile, std::string &errMsg)
    {
        errMsg.clear();
        SyncSetStcm srv;
        srv.request.mapfile = mapfile;

        if (!scSyncSetStcm_.waitForExistence(ros::Duration(1.0)))
        {
            errMsg = "sync_set_stcm service is not available";
            ROS_ERROR("%s", errMsg.c_str());
            return false;
        }

        if (!scSyncSetStcm_.call(srv))
        {
            errMsg = "Failed to call service sync_set_stcm";
            ROS_ERROR("%s", errMsg.c_str());
            return false;
        }

        if (!srv.response.success)
        {
            errMsg = srv.response.message;
            ROS_ERROR("Map upload failed: %s", errMsg.c_str());
            return false;
        }

        ROS_INFO("Map uploaded successfully from %s", mapfile.c_str());
        return true;
    }

}
