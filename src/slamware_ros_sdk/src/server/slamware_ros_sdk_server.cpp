#include  "slamware_ros_sdk_server.h"
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <cmath>
#include <memory>
#include <sstream>
#include <cv_bridge/cv_bridge.h>

namespace slamware_ros_sdk {

    using namespace std::placeholders;
    //////////////////////////////////////////////////////////////////////////

    namespace
    {
        static constexpr float kForcePoseSearchRadius_ = 8.0f;
        static constexpr std::uint32_t kForcePoseMaxCandidates_ = 10U;
        static constexpr std::int32_t kForcePoseMapId_ = -1;

        static void copyPoseMsgToAuroraPose_(const geometry_msgs::msg::Pose &src, slamtec_aurora_sdk_pose_se3_t &dst)
        {
            dst.translation.x = static_cast<float>(src.position.x);
            dst.translation.y = static_cast<float>(src.position.y);
            dst.translation.z = static_cast<float>(src.position.z);
            dst.quaternion.x = static_cast<float>(src.orientation.x);
            dst.quaternion.y = static_cast<float>(src.orientation.y);
            dst.quaternion.z = static_cast<float>(src.orientation.z);
            dst.quaternion.w = static_cast<float>(src.orientation.w);
        }

        static const char *forcePoseStatusToStr_(slamtec_aurora_sdk_pose_recovery_status_t status)
        {
            switch (status)
            {
            case SLAMTEC_AURORA_SDK_POSE_RECOVERY_STATUS_NONE:
                return "ForcePoseNone";
            case SLAMTEC_AURORA_SDK_POSE_RECOVERY_STATUS_IN_PROGRESS:
                return "ForcePoseInProgress";
            case SLAMTEC_AURORA_SDK_POSE_RECOVERY_STATUS_SUCCEED:
                return "ForcePoseSucceed";
            case SLAMTEC_AURORA_SDK_POSE_RECOVERY_STATUS_FAILED:
                return "ForcePoseFailed";
            default:
                return "ForcePoseUnknown";
            }
        }

        static const char *freezeLocalizationStatusToStr_(slamtec_aurora_sdk_mapping_flag_t flags)
        {
            if (flags & SLAMTEC_AURORA_SDK_MAPPING_FLAG_LOCALIZATION_FREEZING) return "FreezeLocalizationFreezing";
            if (flags & SLAMTEC_AURORA_SDK_MAPPING_FLAG_LOCALIZATION_RESUMING) return "FreezeLocalizationResuming";
            if (flags & SLAMTEC_AURORA_SDK_MAPPING_FLAG_LOCALIZATION_FROZEN) return "FreezeLocalizationFrozen";
            return "FreezeLocalizationRunning";
        }

        static bool freezeLocalizationStateMeansOn_(slamtec_aurora_sdk_mapping_flag_t flags)
        {
            return (flags & (SLAMTEC_AURORA_SDK_MAPPING_FLAG_LOCALIZATION_FREEZING |
                             SLAMTEC_AURORA_SDK_MAPPING_FLAG_LOCALIZATION_FROZEN)) != 0;
        }

        static bool fileExists_(const std::string &path)
        {
            std::ifstream ifs(path.c_str(), std::ios::binary);
            return ifs.good();
        }

        static bool waitForMapUploadSessionInactive_(rp::standalone::aurora::RemoteSDK *aurora, int timeout_s, std::string &errMsg)
        {
            errMsg.clear();
            const auto start = std::chrono::steady_clock::now();
            while (aurora && aurora->mapManager.isSessionActive())
            {
                aurora->mapManager.abortSession();
                std::this_thread::sleep_for(std::chrono::milliseconds(50));

                const auto elapsedS = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - start).count();
                if (elapsedS > timeout_s)
                {
                    errMsg = "timed out waiting for previous map session to stop";
                    return false;
                }
            }
            return true;
        }

        static bool uploadMapWithProgress_(rp::standalone::aurora::RemoteSDK *aurora,
                                           const std::string &mapfile,
                                           int upload_timeout_s,
                                           std::string &errMsg,
                                           const slamtec_aurora_sdk_mapstorage_session_options_t *options = nullptr)
        {
            errMsg.clear();
            if (!aurora)
            {
                errMsg = "aurora sdk is not available";
                return false;
            }

            if (!fileExists_(mapfile))
            {
                errMsg = "cannot open map file: " + mapfile;
                return false;
            }

            std::string abortErrMsg;
            if (!waitForMapUploadSessionInactive_(aurora, 5, abortErrMsg))
            {
                errMsg = abortErrMsg;
                return false;
            }

            slamtec_aurora_sdk_errorcode_t startEc = SLAMTEC_AURORA_SDK_ERRORCODE_OK;
            const bool started = options
                ? aurora->mapManager.startSession(mapfile.c_str(),
                    SLAMTEC_AURORA_SDK_MAPSTORAGE_SESSION_TYPE_UPLOAD, *options, nullptr, nullptr, &startEc)
                : aurora->mapManager.startUploadSession(mapfile.c_str(), nullptr, nullptr, &startEc);
            if (!started)
            {
                errMsg = "failed to start map upload session, ec=" + std::to_string(static_cast<int>(startEc));
                return false;
            }

            const auto start = std::chrono::steady_clock::now();
            slamtec_aurora_sdk_mapstorage_session_status_t lastStatus{};
            bool hasStatus = false;

            while (aurora->mapManager.isSessionActive())
            {
                slamtec_aurora_sdk_mapstorage_session_status_t status{};
                if (!aurora->mapManager.querySessionStatus(status))
                {
                    errMsg = "failed to query map upload status";
                    return false;
                }
                lastStatus = status;
                hasStatus = true;
                RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Map upload progress: %f", status.progress);

                const auto elapsedS = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - start).count();
                if (elapsedS > upload_timeout_s)
                {
                    aurora->mapManager.abortSession();
                    errMsg = "map upload timeout";
                    return false;
                }

                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }

            slamtec_aurora_sdk_mapstorage_session_status_t finalStatus{};
            if (aurora->mapManager.querySessionStatus(finalStatus))
            {
                lastStatus = finalStatus;
                hasStatus = true;
            }

            if (!hasStatus || lastStatus.flags != SLAMTEC_AURORA_SDK_MAPSTORAGE_SESSION_STATUS_FINISHED)
            {
                std::ostringstream oss;
                oss << "map upload failed";
                if (hasStatus)
                {
                    oss << ", final_flags=" << static_cast<int>(lastStatus.flags)
                        << ", progress=" << lastStatus.progress;
                }
                errMsg = oss.str();
                return false;
            }

            RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Map uploaded successfully");
            return true;
        }

        static bool queryForcePoseStatus_(rp::standalone::aurora::RemoteSDK *aurora,
                                          slamtec_aurora_sdk_pose_recovery_status_t &status_out,
                                          slamtec_aurora_sdk_errorcode_t *errcode_out = nullptr)
        {
            if (!aurora)
            {
                if (errcode_out)
                {
                    *errcode_out = SLAMTEC_AURORA_SDK_ERRORCODE_INVALID_ARGUMENT;
                }
                return false;
            }
            slamtec_aurora_sdk_tracking_status_desc_t trackingStatus{};
            if (!aurora->controller.getTrackingStatus(trackingStatus, 100, errcode_out)) return false;
            status_out = trackingStatus.pose_recovery_status;
            return true;
        }

        static bool queryFreezeLocalizationStatus_(rp::standalone::aurora::RemoteSDK *aurora,
                                                   slamtec_aurora_sdk_mapping_flag_t &flags_out,
                                                   slamtec_aurora_sdk_errorcode_t *errcode_out = nullptr)
        {
            if (!aurora)
            {
                if (errcode_out)
                {
                    *errcode_out = SLAMTEC_AURORA_SDK_ERRORCODE_INVALID_ARGUMENT;
                }
                return false;
            }
            return aurora->dataProvider.getMappingFlags(flags_out, errcode_out);
        }
    } // namespace

    SlamwareRosSdkServer::SlamwareRosSdkServer()
        : Node("slamware_ros_sdk_server",
            rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
        , state_(ServerStateNotInit)
        , isStopRequested_(false)
        , relocalization_active_(false)
        , cancel_requested_(false)
        , raw_img_listener_(nullptr)
    {
        tfBrdcstr_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    SlamwareRosSdkServer::~SlamwareRosSdkServer()
    {
        cleanup_();
    }

    bool SlamwareRosSdkServer::startRun(std::string& errMsg)
    {
        errMsg.clear();
        const auto oldState = state_.load();
        if (ServerStateNotInit != oldState && ServerStateStopped != oldState)
        {
            errMsg = "it is running or already initialized.";
            return false;
        }

        isStopRequested_.store(false);
        bool bRet = init_(errMsg);
        if (bRet)
        {
            state_.store(ServerStateRunning);
            workThread_ = std::thread(&SlamwareRosSdkServer::workThreadFun_, this);
        }

        if (!bRet)
        {
            cleanup_();
        }
        return bRet;
    }

    void SlamwareRosSdkServer::requestStop()
    {
        isStopRequested_.store(true);
    }

    void SlamwareRosSdkServer::waitUntilStopped()
    {
        if (workThread_.joinable())
            workThread_.join();
        assert(!isRunning_());
    }

    void SlamwareRosSdkServer::requestSyncMap()
    {
        auto wkDat = safeGetMutableWorkData_();
        if (wkDat)
            wkDat->syncMapRequested.store(true);
        auto aurora = safeGetAuroraSdk();
        if (aurora)
            aurora->controller.resyncMapData();
    }

    std::chrono::milliseconds SlamwareRosSdkServer::sfConvFloatSecToChronoMs_(float fSec)
    {
        if (fSec < 0.0f)
            throw std::runtime_error("invalid float value of seconds.");

        const std::uint32_t uMs = static_cast<std::uint32_t>(std::floor(fSec * 1000));
        return std::chrono::milliseconds(uMs);
    }

    bool SlamwareRosSdkServer::shouldContinueRunning_() const
    {
        return (!isStopRequested_.load());
    }

    ServerWorkData_ConstPtr SlamwareRosSdkServer::safeGetWorkData_() const
    {
        std::lock_guard<std::mutex> lkGuard(workDatLock_);
        return workDat_;
    }

    ServerWorkData_Ptr SlamwareRosSdkServer::safeGetMutableWorkData_()
    {
        std::lock_guard<std::mutex> lkGuard(workDatLock_);
        return workDat_;
    }

    bool SlamwareRosSdkServer::discoverAndSelectAuroraDevice(rp::standalone::aurora::RemoteSDK *sdk, rp::standalone::aurora::SDKServerConnectionDesc &selectedDeviceDesc)
    {
        std::vector<SDKServerConnectionDesc> serverList;
        size_t count = sdk->getDiscoveredServers(serverList, 32);
        if (count == 0)
        {
            RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "No aurora devices found");
            return false;
        }

        RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Found %ld aurora devices", count);
        for (size_t i = 0; i < count; i++)
        {
            RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Device %ld", i);
            for (size_t j = 0; j < serverList[i].size(); ++j)
            {
                auto &connectionOption = serverList[i][j];
                RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "  option %ld: %s", j, connectionOption.toLocatorString().c_str());
            }
        }

        // select the first device
        selectedDeviceDesc = serverList[0];
        RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Selected first device: %s", selectedDeviceDesc[0].toLocatorString().c_str());
        return true;
    }


    void SlamwareRosSdkServer::loopTryConnectToAuroraSdk_()
    {
        std::uint32_t tryCnt = 1;
        while (shouldContinueRunning_())
        {
            {
                RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "try to connect to aurora, tryCnt: %u.", tryCnt);
                connectAuroraSdk_();
                if (auroraSdkConnected_.load())
                {
                    RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "connect to aurora, OK, tryCnt: %u.", tryCnt);
                    return;
                }
                int iVal = params_.getParameter<int>("reconn_wait_ms");
                RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "connect to aurora, FAILED, tryCnt: %u, wait %d ms to retry."
                    , tryCnt, iVal);
            }
            int iVal = params_.getParameter<int>("reconn_wait_ms");
            const std::uint32_t maxSleepMs = (0 <= iVal ? (std::uint32_t)iVal : 0U);
            roughSleepWait_(maxSleepMs, 100U);
            ++tryCnt;
        }
    }


    void SlamwareRosSdkServer::connectAuroraSdk_()
    {
        SDKConfig config = SDKConfig();
        if(params_.getParameter<bool>("no_preview_image"))
            config.setCreationFlags(SLAMTEC_AURORA_SDK_SESSION_FLAG_NO_PREVIEW_IMAGE_SUBSCRIPTION);
        if(raw_img_listener_ == nullptr)
        {
            raw_img_listener_ = new RawImageListener();
            raw_img_listener_->Init(this);
        }
        
        auroraSdk_ = rp::standalone::aurora::RemoteSDK::CreateSession(raw_img_listener_,config);
        if(auroraSdk_ == nullptr)
        {
            RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "Failed to create aurora sdk session.");
            return;
        }

        std::string ip = params_.getParameter<std::string>("ip_address");
        rp::standalone::aurora::SDKServerConnectionDesc selectedDeviceDesc;
        const char *connectionString = nullptr;
        if (!ip.empty())
        {
            connectionString = ip.c_str();
        }

        if (connectionString == nullptr)
        {
            RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Device connection string not provided, try to discover aurora devices..." );
            std::this_thread::sleep_for(std::chrono::seconds(5));

            if (!discoverAndSelectAuroraDevice(auroraSdk_, selectedDeviceDesc))
            {
                RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "Failed to discover aurora devices");
                return;
            }
        }
        else
        {
            selectedDeviceDesc = SDKServerConnectionDesc(connectionString);
            RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Selected device: %s", selectedDeviceDesc[0].toLocatorString().c_str());
        }

        // connect to the selected device
        RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Connecting to the selected device...");
        if (!auroraSdk_->connect(selectedDeviceDesc))
        {
            RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "Failed to connect to the selected device");
            return;
        }
        RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "Connected to the selected device");
        auroraSdk_->controller.setMapDataSyncing(true);
        LIDAR2DGridMapGenerationOptions genOption;
        if(!auroraSdk_->lidar2DMapBuilder.startPreviewMapBackgroundUpdate(genOption)) 
        {
            RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "Failed to start preview map update");
        }
        auroraSdkConnected_.store(true);
        //start raw image stream according to config
        auroraSdk_->controller.setRawDataSubscription(params_.getParameter<bool>("raw_image_on")); 
    }

    void SlamwareRosSdkServer::disconnectAuroraSdk_()
    {
        if (auroraSdkConnected_.load())
        {
            {
                std::lock_guard<std::mutex> lkGuard(auroraSdkLock_);
                auroraSdk_->lidar2DMapBuilder.stopPreviewMapBackgroundUpdate();
                auroraSdk_->disconnect();
                auroraSdk_->release();
            }
            auroraSdkConnected_.store(false);
        }
    }   

    bool SlamwareRosSdkServer::init_(std::string& /*errMsg*/)
    {
        auroraSdkConnected_.store(false);
        params_.setBy(shared_from_this());
        RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "ip:%s, map_frame:%s",
            params_.getParameter<std::string>("ip_address").c_str(),
            params_.getParameter<std::string>("map_frame").c_str());
        {
            std::lock_guard<std::mutex> lkGuard(workDatLock_);
            workDat_ = std::make_shared<ServerWorkData>();
        }

        if(!auroraSdkConnected_.load())
        {
            loopTryConnectToAuroraSdk_();
        }

        // init all workers
        {
            serverWorkers_.clear();

            const auto defaultUpdateIntervalForNoneUpdateWorkers = std::chrono::milliseconds(1000u * 60u);

            if (0 < params_.getParameter<float>("sensor_tf_retry_period"))
            {
                auto svrWk = std::make_shared<ServerSensorTransformWorker>(this, "SensorTF",
                    sfConvFloatSecToChronoMs_(params_.getParameter<float>("sensor_tf_retry_period")));
                serverWorkers_.push_back(svrWk);
            }

            {
                auto svrWk = std::make_shared<ServerOdometryWorker>(this, "Odometry", sfConvFloatSecToChronoMs_(params_.getParameter<float>("odometry_pub_period")));
                serverWorkers_.push_back(svrWk);
            }

            if (0 < params_.getParameter<float>("robot_pose_pub_period"))
            {
                auto svrWk = std::make_shared<ServerRobotPoseWorker>(this, "RobotPose", sfConvFloatSecToChronoMs_(params_.getParameter<float>("robot_pose_pub_period")));
                serverWorkers_.push_back(svrWk);
            }

            if (0 < params_.getParameter<float>("map_update_period"))
            {
                auto svrWk = std::make_shared<ServerExploreMapUpdateWorker>(this, "ExploreMapUpdate", sfConvFloatSecToChronoMs_(params_.getParameter<float>("map_update_period")));
                serverWorkers_.push_back(svrWk);
            }

            if (0 < params_.getParameter<float>("map_pub_period"))
            {
                auto svrWk = std::make_shared<ServerExploreMapPublishWorker>(this, "ExploreMapPublish", sfConvFloatSecToChronoMs_(params_.getParameter<float>("map_pub_period")));
                serverWorkers_.push_back(svrWk);
            }

            if (0 < params_.getParameter<float>("scan_pub_period"))
            {
                auto svrWk = std::make_shared<ServerLaserScanWorker>(this, "LaserScan", sfConvFloatSecToChronoMs_(params_.getParameter<float>("scan_pub_period")));
                serverWorkers_.push_back(svrWk);
            }
            {
                auto svrWk = std::make_shared<ServerImuRawDataWorker>(this, "ServerImuRawDataWorker", sfConvFloatSecToChronoMs_(params_.getParameter<float>("imu_raw_data_period")));
                serverWorkers_.push_back(svrWk);
            }

            {
                auto svrWk = std::make_shared<RosConnectWorker>(this, "RosConnectWorker", sfConvFloatSecToChronoMs_(params_.getParameter<float>("robot_basic_state_pub_period")));
               serverWorkers_.push_back(svrWk);
            }

            {
                // add ServerSystemStatusWorker
                auto svrWk = std::make_shared<ServerSystemStatusWorker>(this, "SystemStatus", sfConvFloatSecToChronoMs_(params_.getParameter<float>("system_status_pub_period")));
                serverWorkers_.push_back(svrWk);
            }

            {
                //add ServerStereoImageWorker
                auto svrWk = std::make_shared<ServerStereoImageWorker>(this, "StereoImage", sfConvFloatSecToChronoMs_(params_.getParameter<float>("stereo_image_pub_period")));
                serverWorkers_.push_back(svrWk);
            }

            {
                //add ServerEnhancedImagingWorker
                auto svrWk = std::make_shared<ServerEnhancedImagingWorker>(this, "EnhancedImaging", sfConvFloatSecToChronoMs_(params_.getParameter<float>("enhanced_imaging_pub_period")));
                serverWorkers_.push_back(svrWk);
            }

            {
                //add ServerPointCloudWorker
                auto svrWk = std::make_shared<ServerPointCloudWorker>(this, "PointCloud", sfConvFloatSecToChronoMs_(params_.getParameter<float>("point_cloud_pub_period")));   
                serverWorkers_.push_back(svrWk);
            }
        }

        // init all subscriptions
        {
            subSyncMap_ = this->create_subscription<slamware_ros_sdk::msg::SyncMapRequest>(
                "/slamware_ros_sdk_server_node/sync_map", 1,
                std::bind(&SlamwareRosSdkServer::msgCbSyncMap_, this, std::placeholders::_1));

            subClearMap_ = this->create_subscription<slamware_ros_sdk::msg::ClearMapRequest>(
                "/slamware_ros_sdk_server_node/clear_map", 1,
                std::bind(&SlamwareRosSdkServer::msgCbClearMap_, this, std::placeholders::_1));

            subSetMapUpdate_ = this->create_subscription<slamware_ros_sdk::msg::SetMapUpdateRequest>(
                "/slamware_ros_sdk_server_node/set_map_update", 1,
                std::bind(&SlamwareRosSdkServer::msgCbSetMapUpdate_, this, std::placeholders::_1));

            subSetMapLocalization_ = this->create_subscription<slamware_ros_sdk::msg::SetMapLocalizationRequest>(
                "/slamware_ros_sdk_server_node/set_map_localization", 1,
                std::bind(&SlamwareRosSdkServer::msgCbSetMapLocalization_, this, std::placeholders::_1));

            subRelocalizationCancel_ = this->create_subscription<slamware_ros_sdk::msg::RelocalizationCancelRequest>(
                "/slamware_ros_sdk_server_node/relocalization/cancel", 1,
                std::bind(&SlamwareRosSdkServer::msgCbRelocalizationCancel_, this, std::placeholders::_1));
        }

        // init all services
        {
            srvMapWithHint_ = this->create_service<slamware_ros_sdk::srv::MapWithHint>(
                "/slamware_ros_sdk_server_node/map_with_hint",
                std::bind(&SlamwareRosSdkServer::srvCbMapWithHint_, this, std::placeholders::_1, std::placeholders::_2));

            force_pose_request_srv_ = this->create_service<slamware_ros_sdk::srv::ForcePoseRequest>(
                "/slamware_ros_sdk_server_node/force_pose",
                std::bind(&SlamwareRosSdkServer::srvCbForcePoseRequest_, this, std::placeholders::_1, std::placeholders::_2));

            freeze_localization_request_srv_ = this->create_service<slamware_ros_sdk::srv::FreezeLocalizationRequest>(
                "/slamware_ros_sdk_server_node/freeze_localization",
                std::bind(&SlamwareRosSdkServer::srvCbFreezeLocalizationRequest_, this, std::placeholders::_1, std::placeholders::_2));

            relocalization_request_srv_ = this->create_service<slamware_ros_sdk::srv::RelocalizationRequest>(
                "/slamware_ros_sdk_server_node/relocalization",
                std::bind(&SlamwareRosSdkServer::srvCbRelocalizationRequest_, this, std::placeholders::_1, std::placeholders::_2));
        }
        return true;
    }

    void SlamwareRosSdkServer::cleanup_()
    {
        if (isRunning_())
            requestStop();
        waitUntilStopped();

        disconnectAuroraSdk_();

        // de-init all publishers
        {
            serverWorkers_.clear();
        }

        force_pose_request_srv_.reset();
        freeze_localization_request_srv_.reset();
        relocalization_request_srv_.reset();
        srvMapWithHint_.reset();

        {
            std::lock_guard<std::mutex> lkGuard(workDatLock_);
            workDat_.reset();
        }
        if(raw_img_listener_ != nullptr)
            delete raw_img_listener_;
        state_.store(ServerStateNotInit);
    }

    void SlamwareRosSdkServer::workThreadFun_()
    {
        assert(ServerStateRunning == state_.load());
        RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "SlamwareRosSdkServer, work thread begin.");

        while (shouldContinueRunning_()
            && rclcpp::ok() // ros::ok()
            )
        {
            if(!auroraSdkConnected_.load())
            {
                loopTryConnectToAuroraSdk_();
                if (!auroraSdkConnected_.load())
                    continue;
            }

            try
            {
                loopWork_();
            }
            catch (const std::exception& excp)
            {
                RCLCPP_FATAL(rclcpp::get_logger("slamware ros sdk server"), "loopWork_(), exception: %s.", excp.what());
            }
            catch (...)
            {
                RCLCPP_FATAL(rclcpp::get_logger("slamware ros sdk server"), "loopWork_(), unknown exception.");
            }
            
            disconnectAuroraSdk_();

            if (shouldContinueRunning_())
            {
                const std::uint32_t maxSleepMs = (1000u * 3u);
                RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "wait %u ms to reconnect and restart work loop.", maxSleepMs);
                roughSleepWait_(maxSleepMs, 100U);
            }
        }

        RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "SlamwareRosSdkServer, work thread end.");
        state_.store(ServerStateStopped);
    }

    void SlamwareRosSdkServer::roughSleepWait_(std::uint32_t maxSleepMs, std::uint32_t onceSleepMs)
    {
        const auto durOnceSleep = std::chrono::milliseconds(onceSleepMs);
        auto tpNow = std::chrono::steady_clock::now();
        const auto maxSleepTimepoint = tpNow + std::chrono::milliseconds(maxSleepMs);
        while (shouldContinueRunning_()
            && tpNow < maxSleepTimepoint
            )
        {
            std::this_thread::sleep_for(durOnceSleep);
            tpNow = std::chrono::steady_clock::now();
        }
    }
   
    bool SlamwareRosSdkServer::reinitWorkLoop_()
    {
        const std::uint32_t cntWorkers = static_cast<std::uint32_t>(serverWorkers_.size());

        RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "reset all %u workers on work loop begin.", cntWorkers);
        for (auto it = serverWorkers_.begin(), itEnd = serverWorkers_.end(); itEnd != it; ++it)
        {
            const auto& svrWk = (*it);
            const auto wkName = svrWk->getWorkerName();
            try
            {
                svrWk->resetOnWorkLoopBegin();
            }
            catch (const std::exception& excp)
            {
                RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "worker: %s, resetOnWorkLoopBegin(), exception: %s.", wkName.c_str(), excp.what());
                return false;
            }
        }

        const std::uint32_t maxSleepMs = (1000u * 2u);
        const std::uint32_t maxLoopTryCnt = 3;
        for (std::uint32_t t = 1; (t <= maxLoopTryCnt && shouldContinueRunning_()); ++t)
        {
            std::uint32_t cntOk = 0;
            for (auto it = serverWorkers_.begin(), itEnd = serverWorkers_.end(); itEnd != it; ++it)
            {
                const auto& svrWk = (*it);
                const auto wkName = svrWk->getWorkerName();
                try
                {
                    if (svrWk->isWorkLoopInitOk())
                    {
                        ++cntOk;
                    }
                    else
                    {
                        if (svrWk->reinitWorkLoop())
                            ++cntOk;
                        else
                            RCLCPP_WARN(rclcpp::get_logger("slamware ros sdk server"), "failed to init work loop, woker: %s.", wkName.c_str());
                    }
                }
                catch (const std::exception& excp)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "worker: %s, reinitWorkLoop(), exception: %s.", wkName.c_str(), excp.what());
                }
                catch (...)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "worker: %s, reinitWorkLoop(), unknown exception.", wkName.c_str());
                }

            }
            // check if all workers are ok.            
            if (cntWorkers == cntOk)
            {
                return true;
            }
            else if (t < maxLoopTryCnt)
            {
                RCLCPP_WARN(rclcpp::get_logger("slamware ros sdk server"), "(%u / %u) cntWorkers: %u, cntOk: %u, wait %u ms to retry.", t, maxLoopTryCnt, cntWorkers, cntOk, maxSleepMs);
                roughSleepWait_(maxSleepMs, 100U);
            }
            else
            {
                RCLCPP_WARN(rclcpp::get_logger("slamware ros sdk server"), "(%u / %u) cntWorkers: %u, cntOk: %u.", t, maxLoopTryCnt, cntWorkers, cntOk);
            }
        }
        return false;
    }

    void SlamwareRosSdkServer::loopWork_()
    {
        if (reinitWorkLoop_())
        {
            RCLCPP_INFO(rclcpp::get_logger("slamware ros sdk server"), "successed to reinit all workers on work loop begin.");
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "failed or cancelled to reinit work loop.");
            return;
        }

        while (shouldContinueRunning_())
        {
            std::chrono::steady_clock::time_point minNextTriggerTimepoint = std::chrono::steady_clock::now() + std::chrono::milliseconds(100U);

            for (auto it = serverWorkers_.begin(), itEnd = serverWorkers_.end(); itEnd != it; ++it)
            {
                const auto& svrWk = (*it);
                const auto wkName = svrWk->getWorkerName();
                bool shouldReconnect = false;
                try
                {
                    svrWk->checkToPerform();
                }
                catch (const std::exception& excp)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "worker name: %s, exception: %s.", wkName.c_str(), excp.what());
                }
                catch (...)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "worker name: %s, unknown exception.", wkName.c_str());
                }

                if (shouldReconnect)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("slamware ros sdk server"), "it should reconnect to slamware.");
                    return;
                }

                const auto tmpNextTp = svrWk->getNextTimepointToTrigger();
                if (tmpNextTp < minNextTriggerTimepoint)
                    minNextTriggerTimepoint = tmpNextTp;
            }

            auto tpNow = std::chrono::steady_clock::now();
            if (tpNow <= minNextTriggerTimepoint)
            {
                const auto durSleep = std::chrono::duration_cast<std::chrono::milliseconds>(minNextTriggerTimepoint - tpNow);
                std::this_thread::sleep_for(durSleep);
            }
        }
    }

    //////////////////////////////////////////////////////////////////////////
    void SlamwareRosSdkServer::msgCbSyncMap_(const slamware_ros_sdk::msg::SyncMapRequest::SharedPtr /*msg*/)
    {
        RCLCPP_INFO(this->get_logger(), "Received sync map request");
        requestSyncMap();
    }

    void SlamwareRosSdkServer::msgCbClearMap_(const slamware_ros_sdk::msg::ClearMapRequest::SharedPtr /*msg*/)
    {
        RCLCPP_INFO(this->get_logger(), "Received clear map request");
        auto aurora = safeGetAuroraSdk();
        aurora->controller.requireMapReset();
    }

    void SlamwareRosSdkServer::msgCbSetMapUpdate_(const slamware_ros_sdk::msg::SetMapUpdateRequest::SharedPtr /*msg*/)
    {
        RCLCPP_INFO(this->get_logger(), "Received set map update request");
        auto aurora = safeGetAuroraSdk();
        aurora->controller.requireMappingMode();
    }

    void SlamwareRosSdkServer::msgCbSetMapLocalization_(const slamware_ros_sdk::msg::SetMapLocalizationRequest::SharedPtr /*msg*/)
    {
        RCLCPP_INFO(this->get_logger(), "Received set map localization request");
        auto aurora = safeGetAuroraSdk();
        aurora->controller.requirePureLocalizationMode();
    }

    void SlamwareRosSdkServer::msgCbRelocalizationCancel_(const slamware_ros_sdk::msg::RelocalizationCancelRequest::SharedPtr /*msg*/)
    {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Relocalization cancel requested");

        auto aurora = safeGetAuroraSdk();
        if (!aurora->controller.cancelRelocalization()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to cancel relocalization");
            return;
        }
        cancel_requested_.store(true);
        relocalization_active_.store(false);
    }

    bool SlamwareRosSdkServer::srvCbMapWithHint_(slamware_ros_sdk::srv::MapWithHint::Request::SharedPtr req,
                                                 slamware_ros_sdk::srv::MapWithHint::Response::SharedPtr resp)
    {
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            resp->success = false;
            resp->message = "Failed to get aurora sdk";
            return false;
        }

        const std::string mapFilePath = params_.getParameter<std::string>("map_file_path");
        if (mapFilePath.empty())
        {
            resp->success = false;
            resp->message = "map_file_path is empty";
            return false;
        }

        slamtec_aurora_sdk_errorcode_t ec = SLAMTEC_AURORA_SDK_ERRORCODE_OK;
        if (!aurora->controller.requireMapReset(SLAMTEC_AURORA_SDK_REMOTE_SERVER_DEFAULT_TIMEOUT, &ec))
        {
            std::ostringstream oss;
            oss << "Failed to request map reset, ec=" << ec;
            resp->success = false;
            resp->message = oss.str();
            return false;
        }

        slamtec_aurora_sdk_pose_se3_t hintPose;
        copyPoseMsgToAuroraPose_(req->pose, hintPose);
        slamtec_aurora_sdk_mapstorage_session_options_t options{};
        options.load.flags = SLAMTEC_AURORA_SDK_MAPSTORAGE_SESSION_OPTION_PAUSE_DURING_LOADING |
                             SLAMTEC_AURORA_SDK_MAPSTORAGE_SESSION_OPTION_HAS_RESUME_POSE;
        options.load.resume_pose_twb = hintPose;

        std::string uploadErrMsg;
        if (!uploadMapWithProgress_(aurora, mapFilePath, 120, uploadErrMsg, &options))
        {
            resp->success = false;
            resp->message = uploadErrMsg;
            return false;
        }

        resp->success = true;
        resp->message = "Map load with hint completed successfully";
        return true;
    }

    bool SlamwareRosSdkServer::srvCbForcePoseRequest_(slamware_ros_sdk::srv::ForcePoseRequest::Request::SharedPtr req,
                                                      slamware_ros_sdk::srv::ForcePoseRequest::Response::SharedPtr resp)
    {
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to get aurora sdk");
            resp->success = false;
            return false;
        }

        slamtec_aurora_sdk_pose_recovery_status_t current_status = SLAMTEC_AURORA_SDK_POSE_RECOVERY_STATUS_NONE;
        slamtec_aurora_sdk_errorcode_t ec = SLAMTEC_AURORA_SDK_ERRORCODE_OK;
        if (queryForcePoseStatus_(aurora, current_status, &ec))
        {
            if (current_status == SLAMTEC_AURORA_SDK_POSE_RECOVERY_STATUS_IN_PROGRESS)
            {
                RCLCPP_INFO(this->get_logger(), "Force pose already in progress (status=%s)", forcePoseStatusToStr_(current_status));
                resp->success = false;
                return false;
            }
        }

        slamtec_aurora_sdk_force_pose_request_t forcePoseRequest{};
        copyPoseMsgToAuroraPose_(req->pose, forcePoseRequest.pose);
        forcePoseRequest.search_radius = kForcePoseSearchRadius_;
        forcePoseRequest.max_candidates = kForcePoseMaxCandidates_;
        forcePoseRequest.map_id = kForcePoseMapId_;

        if (!aurora->controller.requireForcePose(
                forcePoseRequest,
                SLAMTEC_AURORA_SDK_REMOTE_SERVER_DEFAULT_TIMEOUT,
                &ec))
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to request force pose, ec=%d", ec);
            resp->success = false;
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "Force pose requested");
        resp->success = true;
        return true;
    }

    bool SlamwareRosSdkServer::srvCbFreezeLocalizationRequest_(slamware_ros_sdk::srv::FreezeLocalizationRequest::Request::SharedPtr req,
                                                               slamware_ros_sdk::srv::FreezeLocalizationRequest::Response::SharedPtr resp)
    {
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to get aurora sdk");
            resp->success = false;
            return false;
        }

        slamtec_aurora_sdk_mapping_flag_t current_flags = 0;
        slamtec_aurora_sdk_errorcode_t ec = SLAMTEC_AURORA_SDK_ERRORCODE_OK;
        if (queryFreezeLocalizationStatus_(aurora, current_flags, &ec))
        {
            const bool current_on = freezeLocalizationStateMeansOn_(current_flags);
            const bool transition_busy =
                (current_flags & (SLAMTEC_AURORA_SDK_MAPPING_FLAG_LOCALIZATION_FREEZING |
                                  SLAMTEC_AURORA_SDK_MAPPING_FLAG_LOCALIZATION_RESUMING)) &&
                (current_on != req->freeze);

            if (transition_busy)
            {
                RCLCPP_INFO(this->get_logger(), "Freeze localization transition already in progress");
                resp->success = false;
                return false;
            }

            if (current_on == req->freeze)
            {
                RCLCPP_INFO(this->get_logger(), "Freeze localization already %s (status=%s is_frozen=%d)",
                            req->freeze ? "on" : "off",
                            freezeLocalizationStatusToStr_(current_flags),
                            current_on ? 1 : 0);
                resp->success = true;
                return true;
            }
        }

        const slamtec_aurora_sdk_resume_options_t resumeOptions{};
        if (!aurora->controller.requestFreezeLocalization(
                req->freeze,
                resumeOptions,
                SLAMTEC_AURORA_SDK_REMOTE_SERVER_DEFAULT_TIMEOUT,
                &ec))
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to request freeze localization, ec=%d", ec);
            resp->success = false;
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "Freeze localization requested: freeze=%d", req->freeze ? 1 : 0);
        resp->success = true;
        return true;
    }

    //////////////////////////////////////////////////////////////////////////
    bool SlamwareRosSdkServer::srvCbRelocalizationRequest_(slamware_ros_sdk::srv::RelocalizationRequest::Request::SharedPtr req,
                                                           slamware_ros_sdk::srv::RelocalizationRequest::Response::SharedPtr resp)
    {
        if(relocalization_active_.load())
        {
            RCLCPP_ERROR(this->get_logger(), "Relocalization already in progress");
            resp->success = false;
            return false;
        }
        // Handle relocalization request using Aurora SDK
        auto aurora = safeGetAuroraSdk();
        aurora->controller.requireRelocalization();
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Relocalization requested");
        relocalization_active_.store(true);
        cancel_requested_.store(false);


        relocalization_future_ = std::async(std::launch::async, [this]() {
            while (true)
            {
                checkRelocalizationStatus();
                if (cancel_requested_.load() || !relocalization_active_.load())
                {
                    return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        });

        resp->success = true;
        return true;
    }

    void SlamwareRosSdkServer::checkRelocalizationStatus()
    {
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            return;
        }

        // Query the last relocalization result with non-blocking timeout to keep loop responsive
        slamtec_aurora_sdk_device_relocalization_status_t last_status = SLAMTEC_AURORA_SDK_DEVICE_RELOCALIZATION_STATUS_NONE;
        aurora->controller.getLastRelocalizationStatus(last_status);

        if (last_status == SLAMTEC_AURORA_SDK_DEVICE_RELOCALIZATION_STATUS_SUCCEED)
        {
            RCLCPP_INFO(this->get_logger(), "Relocalization succeeded");
            relocalization_active_.store(false);
        }
        else if (last_status == SLAMTEC_AURORA_SDK_DEVICE_RELOCALIZATION_STATUS_FAILED)
        {
            RCLCPP_ERROR(this->get_logger(), "Relocalization failed");
            relocalization_active_.store(false);
        }
        else if (last_status == SLAMTEC_AURORA_SDK_DEVICE_RELOCALIZATION_STATUS_IN_PROGRESS
            || last_status == SLAMTEC_AURORA_SDK_DEVICE_RELOCALIZATION_STATUS_NONE)
        {
            // still waiting; keep background loop running
        }
    }
    
    void RawImageListener::Init(SlamwareRosSdkServer* ros_sdk_server){
        auto& srvParams = ros_sdk_server->serverParams_();
        pubLeftRawImage_ = ros_sdk_server->create_publisher<sensor_msgs::msg::Image>(srvParams.getParameter<std::string>("left_image_raw_topic_name"), 5);
        pubRightRawImage_ = ros_sdk_server->create_publisher<sensor_msgs::msg::Image>(srvParams.getParameter<std::string>("right_image_raw_topic_name"), 5); 
        CameraFrameLeftId = srvParams.getParameter<std::string>("camera_left");
        CameraFrameRightId = srvParams.getParameter<std::string>("camera_right");
           

    }

    void RawImageListener::onRawCamImageData(uint64_t timestamp_ns, const RemoteImageRef& left, const RemoteImageRef& right){
        cv::Mat rawFrameL,rawFrameR;
        left.toMat(rawFrameL);
        right.toMat(rawFrameR);
        if(!rawFrameL.empty()) 
        {
            if(rawFrameL.channels()==3)
                cv::cvtColor(rawFrameL, rawFrameL, cv::COLOR_BGR2RGB);
            else if(rawFrameL.channels()==1)
                cv::cvtColor(rawFrameL, rawFrameL, cv::COLOR_GRAY2RGB);
            else
                return;
            std_msgs::msg::Header header_left;
            cv_bridge::CvImage img_bridge_left;
            header_left.frame_id = CameraFrameLeftId;
            header_left.stamp = rclcpp::Clock().now();
            img_bridge_left = cv_bridge::CvImage(header_left, sensor_msgs::image_encodings::RGB8, rawFrameL);
            sensor_msgs::msg::Image leftImage;
            img_bridge_left.toImageMsg(leftImage);
            pubLeftRawImage_->publish(leftImage);
                
        }
        if(!rawFrameR.empty())
        {
            if(rawFrameR.channels()==3)
                cv::cvtColor(rawFrameR, rawFrameR, cv::COLOR_BGR2RGB);
            else if(rawFrameR.channels()==1)
                cv::cvtColor(rawFrameR, rawFrameR, cv::COLOR_GRAY2RGB);
            else
                return;
            std_msgs::msg::Header header_right;
            cv_bridge::CvImage img_bridge_right;
            header_right.frame_id = CameraFrameRightId;
            header_right.stamp = rclcpp::Clock().now();
            img_bridge_right = cv_bridge::CvImage(header_right, sensor_msgs::image_encodings::RGB8, rawFrameR);
            sensor_msgs::msg::Image rightImage;
            img_bridge_right.toImageMsg(rightImage);
            pubRightRawImage_->publish(rightImage);
        }

    }

}
