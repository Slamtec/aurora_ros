/**
 * @file slamware_ros_sdk_server.cpp
 * @brief Implementation of the Slamware ROS SDK Server.
 */
#include "slamware_ros_sdk_server.h"

#include <cassert>
#include <stdexcept>
#include <cstdint>
#include <cmath>
#include <chrono>
#include <fstream>
#include <sstream>
#include <thread>
#include <geometry_msgs/Pose.h>
#include <sensor_msgs/Image.h>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>

namespace slamware_ros_sdk
{
    namespace
    {
        static constexpr float kForcePoseSearchRadius_ = 8.0f;
        static constexpr std::uint32_t kForcePoseMaxCandidates_ = 10U;
        static constexpr std::int32_t kForcePoseMapId_ = -1;

        static void copyPoseMsgToAuroraPose_(const geometry_msgs::Pose &src, slamtec_aurora_sdk_pose_se3_t &dst)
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

        static bool fileExists_(const std::string &path)
        {
            std::ifstream ifs(path.c_str(), std::ios::binary);
            return ifs.good();
        }

        static bool waitForMapStorageSessionInactive_(rp::standalone::aurora::RemoteSDK *aurora, int timeout_s, std::string &errMsg)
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

        static bool transferMapWithProgress_(rp::standalone::aurora::RemoteSDK *aurora,
                                             const std::string &mapfile,
                                             bool download,
                                             int timeout_s,
                                             std::string &errMsg,
                                             const slamtec_aurora_sdk_mapstorage_session_options_t *options = nullptr)
        {
            errMsg.clear();
            if (!aurora)
            {
                errMsg = "aurora sdk is not available";
                return false;
            }

            if (mapfile.empty())
            {
                errMsg = "map file path is empty";
                return false;
            }

            if (!download && !fileExists_(mapfile))
            {
                errMsg = "cannot open map file: " + mapfile;
                return false;
            }

            std::string abortErrMsg;
            if (!waitForMapStorageSessionInactive_(aurora, 5, abortErrMsg))
            {
                errMsg = abortErrMsg;
                return false;
            }

            slamtec_aurora_sdk_errorcode_t startEc = SLAMTEC_AURORA_SDK_ERRORCODE_OK;
            const bool started = options
                ? aurora->mapManager.startSession(mapfile.c_str(),
                    SLAMTEC_AURORA_SDK_MAPSTORAGE_SESSION_TYPE_UPLOAD, *options, nullptr, nullptr, &startEc)
                : download
                    ? aurora->mapManager.startDownloadSession(mapfile.c_str(), nullptr, nullptr, &startEc)
                    : aurora->mapManager.startUploadSession(mapfile.c_str(), nullptr, nullptr, &startEc);
            if (!started)
            {
                errMsg = std::string("failed to start map ") + (download ? "download" : "upload") +
                         " session, ec=" + std::to_string(static_cast<int>(startEc));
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
                    aurora->mapManager.abortSession();
                    errMsg = std::string("failed to query map ") + (download ? "download" : "upload") + " status";
                    return false;
                }
                lastStatus = status;
                hasStatus = true;
                ROS_INFO_THROTTLE(1.0, "Map %s progress: %.1f%%",
                                  download ? "download" : "upload", status.progress);

                const auto elapsedS = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - start).count();
                if ((timeout_s > 0 && elapsedS > timeout_s) || !ros::ok())
                {
                    aurora->mapManager.abortSession();
                    errMsg = ros::ok()
                        ? std::string("map ") + (download ? "download" : "upload") + " timeout"
                        : std::string("map ") + (download ? "download" : "upload") + " interrupted";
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
                oss << "map " << (download ? "download" : "upload") << " failed";
                if (hasStatus)
                {
                    oss << ", final_flags=" << static_cast<int>(lastStatus.flags)
                        << ", progress=" << lastStatus.progress;
                }
                errMsg = oss.str();
                return false;
            }

            ROS_INFO("Map %s completed successfully: %s",
                     download ? "download" : "upload", mapfile.c_str());
            return true;
        }

        static bool uploadMapWithProgress_(rp::standalone::aurora::RemoteSDK *aurora,
                                           const std::string &mapfile,
                                           int timeout_s,
                                           std::string &errMsg,
                                           const slamtec_aurora_sdk_mapstorage_session_options_t *options = nullptr)
        {
            return transferMapWithProgress_(aurora, mapfile, false, timeout_s, errMsg, options);
        }
    } // namespace

    //////////////////////////////////////////////////////////////////////////

    SlamwareRosSdkServer::SlamwareRosSdkServer()
        : state_(ServerStateNotInit),
          isStopRequested_(false),
          nh_("~"),
          relocalization_active_(false),
          cancel_requested_(false),
          raw_img_listener_(nullptr)
    {
        //
    }

    SlamwareRosSdkServer::~SlamwareRosSdkServer()
    {
        cleanup_();
    }

    bool SlamwareRosSdkServer::startRun(std::string &errMsg)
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

    std::chrono::milliseconds SlamwareRosSdkServer::sfConvFloatSecToBoostMs_(
        float fSec)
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

    bool SlamwareRosSdkServer::init_(std::string & /*errMsg*/)
    {
        params_.resetToDefault();
        params_.setBy(nh_);
        auroraSdkConnected_.store(false);
        {
            std::lock_guard<std::mutex> lkGuard(workDatLock_);
            workDat_ = std::make_shared<ServerWorkData>();
        }

        if (!auroraSdkConnected_.load())
        {
            loopTryConnectToAuroraSdk_();
        }
        // init all workers
        {
            serverWorkers_.clear();

            const auto defaultUpdateIntervalForNoneUpdateWorkers = std::chrono::milliseconds(1000u * 60u);

            if (0 < params_.sensor_tf_retry_period)
            {
                ROS_INFO("SensorTFRetry:%.4f", params_.sensor_tf_retry_period);
                auto svrWk = std::make_shared<ServerSensorTransformWorker>(this, "SensorTF", sfConvFloatSecToBoostMs_(params_.sensor_tf_retry_period));
                serverWorkers_.push_back(svrWk);
            }

            {
                auto svrWk = std::make_shared<ServerRobotDeviceInfoWorker>(this, "RobotDeviceInfo", defaultUpdateIntervalForNoneUpdateWorkers);
                serverWorkers_.push_back(svrWk);
            }
            {
                ROS_INFO("Odometry:%.4f", params_.odometry_pub_period);
                auto svrWk = std::make_shared<ServerOdometryWorker>(this, "Odometry", sfConvFloatSecToBoostMs_(params_.odometry_pub_period));
                serverWorkers_.push_back(svrWk);
            }
            if (0 < params_.robot_pose_pub_period)
            {
                ROS_INFO("RobotPose:%.4f", params_.robot_pose_pub_period);
                auto svrWk = std::make_shared<ServerRobotPoseWorker>(this, "RobotPose", sfConvFloatSecToBoostMs_(params_.robot_pose_pub_period));
                serverWorkers_.push_back(svrWk);
            }

            if (0 < params_.map_update_period)
            {
                ROS_INFO("ExploreMapUpdate:%.4f", params_.map_update_period);
                auto svrWk = std::make_shared<ServerExploreMapUpdateWorker>(this, "ExploreMapUpdate", sfConvFloatSecToBoostMs_(params_.map_update_period));
                serverWorkers_.push_back(svrWk);
            }

            if (0 < params_.map_pub_period)
            {
                ROS_INFO("ExploreMapPublish:%.4f", params_.map_pub_period);
                auto svrWk = std::make_shared<ServerExploreMapPublishWorker>(this, "ExploreMapPublish", sfConvFloatSecToBoostMs_(params_.map_pub_period));
                serverWorkers_.push_back(svrWk);
            }

            if (0 < params_.scan_pub_period)
            {
                ROS_INFO("LaserScan:%.4f", params_.scan_pub_period);
                auto svrWk = std::make_shared<ServerLaserScanWorker>(this, "LaserScan", sfConvFloatSecToBoostMs_(params_.scan_pub_period));
                serverWorkers_.push_back(svrWk);
            }

            if (0 < params_.imu_raw_data_period)
            {
                ROS_INFO("ServerImuRawDataWorker:%.4f", params_.imu_raw_data_period);
                auto svrWk = std::make_shared<ServerImuRawDataWorker>(this, "ServerImuRawDataWorker", sfConvFloatSecToBoostMs_(params_.imu_raw_data_period));
                serverWorkers_.push_back(svrWk);
            }
            /*new */
            {
                ROS_INFO("RosConnectWorker:%.4f", params_.robot_basic_state_pub_period);
                auto svrWk = std::make_shared<RosConnectWorker>(this, "RosConnectWorker", sfConvFloatSecToBoostMs_(params_.robot_basic_state_pub_period));
                serverWorkers_.push_back(svrWk);
            }

            {
                ROS_INFO("SystemStatus:%.4f", params_.system_status_pub_period);
                // add ServerSystemStatusWorker
                auto svrWk = std::make_shared<ServerSystemStatusWorker>(this, "SystemStatus", sfConvFloatSecToBoostMs_(params_.system_status_pub_period));
                serverWorkers_.push_back(svrWk);
            }

            {
                ROS_INFO("StereoImage:%.4f", params_.stereo_image_pub_period);
                // add ServerStereoImageWorker
                auto svrWk = std::make_shared<ServerStereoImageWorker>(this, "StereoImage", sfConvFloatSecToBoostMs_(params_.stereo_image_pub_period));
                serverWorkers_.push_back(svrWk);
            }

            {
                // Add ServerEnhancedImagingWorker
                auto svrWk = std::make_shared<ServerEnhancedImagingWorker>(this, "EnhancedImaging", sfConvFloatSecToBoostMs_(params_.enhanced_imaging_pub_period));
                serverWorkers_.push_back(svrWk);
               
            }

            {
                ROS_INFO("PointCloud:%.4f", params_.point_cloud_pub_period);
                // add ServerPointCloudWorker
                auto svrWk = std::make_shared<ServerPointCloudWorker>(this, "PointCloud", sfConvFloatSecToBoostMs_(params_.point_cloud_pub_period));
                serverWorkers_.push_back(svrWk);
            }
                     /**/
        }

        // init all subscriptions
        {
            subSyncMap_ = nh_.subscribe<slamware_ros_sdk::SyncMapRequest>(
                "sync_map", 1,
                &SlamwareRosSdkServer::msgCbSyncMap_, this);

            subClearMap_ = nh_.subscribe<slamware_ros_sdk::ClearMapRequest>(
                "clear_map", 1,
                &SlamwareRosSdkServer::msgCbClearMap_, this);

            subSetMapUpdate_ = nh_.subscribe<slamware_ros_sdk::SetMapUpdateRequest>(
                "set_map_update", 1,
                &SlamwareRosSdkServer::msgCbSetMapUpdate_, this);

            subSetMapLocalization_ = nh_.subscribe<slamware_ros_sdk::SetMapLocalizationRequest>(
                "set_map_localization", 1,
                &SlamwareRosSdkServer::msgCbSetMapLocalization_, this);

            subRelocalizationCancel_ = nh_.subscribe<slamware_ros_sdk::RelocalizationCancelRequest>(
                "relocalization/cancel", 1,
                &SlamwareRosSdkServer::msgCbRelocalizationCancel_, this);
        }

        // init all services
        {
            srvSyncGetStcm_ = nh_.advertiseService(
                "sync_get_stcm",
                &SlamwareRosSdkServer::srvCbSyncGetStcm_, this);

            srvSyncSetStcm_ = nh_.advertiseService(
                "sync_set_stcm",
                &SlamwareRosSdkServer::srvCbSyncSetStcm_, this);

            srvMapWithHint_ = nh_.advertiseService(
                "map_with_hint",
                &SlamwareRosSdkServer::srvCbMapWithHint_, this);

            force_pose_request_srv_ = nh_.advertiseService(
                "force_pose",
                &SlamwareRosSdkServer::srvCbForcePoseRequest_, this);

            freeze_localization_request_srv_ = nh_.advertiseService(
                "freeze_localization",
                &SlamwareRosSdkServer::srvCbFreezeLocalizationRequest_, this);

            relocalization_request_srv_ = nh_.advertiseService(
                "relocalization",
                &SlamwareRosSdkServer::srvCbRelocalizationRequest_, this);
        }

        return true;
    }

    void SlamwareRosSdkServer::cleanup_()
    {
        if (isRunning_())
            requestStop();
        waitUntilStopped();

        // de-init all services
        {
            srvSyncGetStcm_ = ros::ServiceServer();
            srvSyncSetStcm_ = ros::ServiceServer();
            srvMapWithHint_ = ros::ServiceServer();
            force_pose_request_srv_ = ros::ServiceServer();
            freeze_localization_request_srv_ = ros::ServiceServer();
            relocalization_request_srv_ = ros::ServiceServer();
        }

        // de-init all subscriptions
        {
            subSyncMap_ = ros::Subscriber();
            subClearMap_ = ros::Subscriber();

            subSetMapUpdate_ = ros::Subscriber();
            subSetMapLocalization_ = ros::Subscriber();
            subRelocalizationCancel_ = ros::Subscriber();
        }

        // de-init all publishers
        {
            serverWorkers_.clear();
        }

        {
            std::lock_guard<std::mutex> lkGuard(workDatLock_);
            workDat_.reset();
        }
        if(raw_img_listener_)
            delete raw_img_listener_;
        state_.store(ServerStateNotInit);
    }

    void SlamwareRosSdkServer::workThreadFun_()
    {
        assert(ServerStateRunning == state_.load());
        ROS_INFO("SlamwareRosSdkServer, work thread begin.");

        while (shouldContinueRunning_() && ros::ok())
        {
            if (!auroraSdkConnected_.load())
            {
                loopTryConnectToAuroraSdk_();
                if (!auroraSdkConnected_.load())
                    continue;
            }

            try
            {
                loopWork_();
            }
            catch (const std::exception &excp)
            {
                ROS_FATAL("loopWork_(), exception: %s.", excp.what());
            }
            catch (...)
            {
                ROS_FATAL("loopWork_(), unknown exception.");
            }

            disconnectAuroraSdk_();

            if (shouldContinueRunning_())
            {
                const std::uint32_t maxSleepMs = (1000u * 3u);
                ROS_INFO("wait %u ms to reconnect and restart work loop.", maxSleepMs);
                roughSleepWait_(maxSleepMs, 100U);
            }
        }

        ROS_INFO("SlamwareRosSdkServer, work thread end.");
        state_.store(ServerStateStopped);
    }

    void SlamwareRosSdkServer::roughSleepWait_(
        std::uint32_t maxSleepMs, std::uint32_t onceSleepMs)
    {
        const auto durOnceSleep = std::chrono::milliseconds(onceSleepMs);
        auto tpNow = std::chrono::steady_clock::now();
        const auto maxSleepTimepoint = tpNow + std::chrono::milliseconds(maxSleepMs);
        while (shouldContinueRunning_() && tpNow < maxSleepTimepoint)
        {
            std::this_thread::sleep_for(durOnceSleep);
            tpNow = std::chrono::steady_clock::now();
        }
    }

    bool SlamwareRosSdkServer::reinitWorkLoop_()
    {
        const std::uint32_t cntWorkers = static_cast<std::uint32_t>(serverWorkers_.size());

        ROS_INFO("reset all %u workers on work loop begin.", cntWorkers);
        for (auto it = serverWorkers_.begin(), itEnd = serverWorkers_.end(); itEnd != it; ++it)
        {
            const auto &svrWk = (*it);
            const auto wkName = svrWk->getWorkerName();
            try
            {
                svrWk->resetOnWorkLoopBegin();
            }
            catch (const std::exception &excp)
            {
                ROS_ERROR("worker: %s, resetOnWorkLoopBegin(), exception: %s.", wkName.c_str(), excp.what());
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
                const auto &svrWk = (*it);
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
                            ROS_WARN("failed to init work loop, worker: %s.", wkName.c_str());
                    }
                }
                catch (const std::exception &excp)
                {
                    ROS_ERROR("worker: %s, reinitWorkLoop(), exception: %s.", wkName.c_str(), excp.what());
                }
                catch (...)
                {
                    ROS_ERROR("worker: %s, reinitWorkLoop(), unknown exception.", wkName.c_str());
                }
            }
            // check if all workers are ok.
            if (cntWorkers == cntOk)
            {
                return true;
            }
            else if (t < maxLoopTryCnt)
            {
                ROS_WARN("(%u / %u) cntWorkers: %u, cntOk: %u, wait %u ms to retry.", t, maxLoopTryCnt, cntWorkers, cntOk, maxSleepMs);
                roughSleepWait_(maxSleepMs, 100U);
            }
            else
            {
                ROS_WARN("(%u / %u) cntWorkers: %u, cntOk: %u.", t, maxLoopTryCnt, cntWorkers, cntOk);
            }
        }
        return false;
    }

    void SlamwareRosSdkServer::loopWork_()
    {

        if (reinitWorkLoop_())
        {
            ROS_INFO("successed to reinit all workers on work loop begin.");
        }
        else
        {
            ROS_ERROR("failed or cancelled to reinit work loop.");
            return;
        }

        while (shouldContinueRunning_())
        {
            std::chrono::steady_clock::time_point minNextTriggerTimepoint = std::chrono::steady_clock::now() + std::chrono::milliseconds(100U);

            for (auto it = serverWorkers_.begin(), itEnd = serverWorkers_.end(); itEnd != it; ++it)
            {
                const auto &svrWk = (*it);
                const auto wkName = svrWk->getWorkerName();
                bool shouldReconnect = false;
                try
                {
                    auto tpStart = std::chrono::steady_clock::now();
                    svrWk->checkToPerform();
                    auto tpEnd = std::chrono::steady_clock::now();
                    auto ts = std::chrono::duration_cast<std::chrono::milliseconds>(tpEnd - tpStart).count();
                    if (ts > 100)
                        ROS_INFO("worker(%s) time cost: %ld", wkName.c_str(), ts);
                }

                catch (const std::exception &excp)
                {
                    ROS_ERROR("worker name: %s, exception: %s.", wkName.c_str(), excp.what());
                }
                catch (...)
                {
                    ROS_ERROR("worker name: %s, unknown exception.", wkName.c_str());
                }

                if (shouldReconnect)
                {
                    ROS_ERROR("it should reconnect to slamware.");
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

    template <class MsgT>
    ros::Subscriber SlamwareRosSdkServer::subscribe_T_(const std::string &msgTopic, std::uint32_t queueSize, typename msg_cb_help_t<MsgT>::msg_cb_perform_fun_t mfpCbPerform)
    {
        typedef msg_cb_help_t<MsgT> TheMsgCbHelpT;

        typename TheMsgCbHelpT::ros_cb_fun_t rosCbFun(
            std::bind(&SlamwareRosSdkServer::msgCbWrapperFun_T_<MsgT>, this, mfpCbPerform, msgTopic, _1));
        return nh_.subscribe(msgTopic, queueSize, rosCbFun);
    }

    void SlamwareRosSdkServer::msgCbSyncMap_(
        const SyncMapRequest::ConstPtr & /*msg*/)
    {
        requestSyncMap();
    }

    void SlamwareRosSdkServer::msgCbClearMap_(
        const ClearMapRequest::ConstPtr &msg)
    {
        auto aurora = safeGetAuroraSdk();
        aurora->controller.requireMapReset();
    }

    void SlamwareRosSdkServer::msgCbSetMapUpdate_(
        const SetMapUpdateRequest::ConstPtr &msg)
    {
        auto aurora = safeGetAuroraSdk();
        aurora->controller.requireMappingMode();
    }

    void SlamwareRosSdkServer::msgCbSetMapLocalization_(
        const SetMapLocalizationRequest::ConstPtr &msg)
    {
        auto aurora = safeGetAuroraSdk();
        aurora->controller.requirePureLocalizationMode();
    }

    bool SlamwareRosSdkServer::srvCbSyncGetStcm_(
        SyncGetStcm::Request &req, SyncGetStcm::Response &resp)
    {
        std::string errMsg;
        resp.success = transferMapWithProgress_(
            safeGetAuroraSdk(), req.mapfile, true,
            params_.map_transfer_timeout_s, errMsg);
        resp.message = resp.success ? "Map downloaded successfully" : errMsg;

        // Returning true delivers the structured failure response to the ROS
        // caller.  Operation success is carried by resp.success.
        return true;
    }

    bool SlamwareRosSdkServer::srvCbSyncSetStcm_(
        SyncSetStcm::Request &req, SyncSetStcm::Response &resp)
    {
        auto aurora = safeGetAuroraSdk();
        std::string errMsg;
        resp.success = transferMapWithProgress_(
            aurora, req.mapfile, false,
            params_.map_transfer_timeout_s, errMsg);
        resp.message = resp.success ? "Map uploaded successfully" : errMsg;

        if (resp.success)
        {
            requestSyncMap();
            aurora->controller.requireMappingMode();
        }

        return true;
    }

    bool SlamwareRosSdkServer::srvCbMapWithHint_(
        MapWithHint::Request &req, MapWithHint::Response &resp)
    {
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            resp.success = false;
            resp.message = "Failed to get aurora sdk";
            return false;
        }

        if (params_.map_file_path.empty())
        {
            resp.success = false;
            resp.message = "map_file_path is empty";
            return false;
        }

        slamtec_aurora_sdk_errorcode_t ec = SLAMTEC_AURORA_SDK_ERRORCODE_OK;
        if (!aurora->controller.requireMapReset(SLAMTEC_AURORA_SDK_REMOTE_SERVER_DEFAULT_TIMEOUT, &ec))
        {
            std::ostringstream oss;
            oss << "Failed to request map reset, ec=" << ec;
            resp.success = false;
            resp.message = oss.str();
            return false;
        }

        slamtec_aurora_sdk_pose_se3_t hintPose;
        copyPoseMsgToAuroraPose_(req.pose, hintPose);
        slamtec_aurora_sdk_mapstorage_session_options_t options{};
        options.load.flags = SLAMTEC_AURORA_SDK_MAPSTORAGE_SESSION_OPTION_PAUSE_DURING_LOADING |
                             SLAMTEC_AURORA_SDK_MAPSTORAGE_SESSION_OPTION_HAS_RESUME_POSE;
        options.load.resume_pose_twb = hintPose;

        std::string uploadErrMsg;
        if (!uploadMapWithProgress_(aurora, params_.map_file_path,
                                    params_.map_transfer_timeout_s, uploadErrMsg, &options))
        {
            resp.success = false;
            resp.message = uploadErrMsg;
            return false;
        }

        resp.success = true;
        resp.message = "Map load with hint completed successfully";
        return true;
    }

    bool SlamwareRosSdkServer::discoverAndSelectAuroraDevice(rp::standalone::aurora::RemoteSDK *sdk, rp::standalone::aurora::SDKServerConnectionDesc &selectedDeviceDesc)
    {
        std::vector<rp::standalone::aurora::SDKServerConnectionDesc> serverList;
        size_t count = sdk->getDiscoveredServers(serverList, 32);
        if (count == 0)
        {
            ROS_ERROR("No aurora devices found");
            return false;
        }

        ROS_INFO("Found %zu aurora devices", count);
        for (size_t i = 0; i < count; i++)
        {
            ROS_INFO("Device %zu", i);
            for (size_t j = 0; j < serverList[i].size(); ++j)
            {
                auto &connectionOption = serverList[i][j];
                ROS_INFO("  option %zu: %s", j, connectionOption.toLocatorString().c_str());
            }
        }

        // Select the first device
        selectedDeviceDesc = serverList[0];
        ROS_INFO("Selected first device: %s", selectedDeviceDesc[0].toLocatorString().c_str());
        return true;
    }

    void SlamwareRosSdkServer::loopTryConnectToAuroraSdk_()
    {
        std::uint32_t tryCnt = 1;
        while (shouldContinueRunning_())
        {
            {
                ROS_INFO("Trying to connect to Aurora, tryCnt: %u.", tryCnt);
                connectAuroraSdk_();
                if (auroraSdkConnected_.load())
                {
                    ROS_INFO("Connected to Aurora, OK, tryCnt: %u.", tryCnt);
                    return;
                }

                int reconnWaitMs;
                if (!nh_.getParam("reconn_wait_ms", reconnWaitMs))
                {
                    reconnWaitMs = 3000; // default value
                }
                ROS_ERROR("Failed to connect to Aurora, tryCnt: %u, waiting %d ms to retry.", tryCnt, reconnWaitMs);
            }

            int reconnWaitMs;
            nh_.getParam("reconn_wait_ms", reconnWaitMs);
            const std::uint32_t maxSleepMs = (0 <= reconnWaitMs ? (std::uint32_t)reconnWaitMs : 0U);
            roughSleepWait_(maxSleepMs, 100U);
            ++tryCnt;
        }
    }

    void SlamwareRosSdkServer::connectAuroraSdk_()
    {
        SDKConfig config = SDKConfig();
        if(params_.no_preview_image)
            config.setCreationFlags(SLAMTEC_AURORA_SDK_SESSION_FLAG_NO_PREVIEW_IMAGE_SUBSCRIPTION);
        if(raw_img_listener_ == nullptr)
        {
            raw_img_listener_= new RawImageListener();
            raw_img_listener_->Init(this);
        }    
        auroraSdk_ = rp::standalone::aurora::RemoteSDK::CreateSession(raw_img_listener_,config);
        if (auroraSdk_ == nullptr)
        {
            ROS_ERROR("Failed to create Aurora SDK session.");
            return;
        }

        std::string ip;
        int port;
        if (!nh_.getParam("ip_address", ip))
        {
            ip = "127.0.0.1"; // default IP
        }
        if (!nh_.getParam("robot_port", port))
        {
            port = 1445; // default port
        }

        rp::standalone::aurora::SDKServerConnectionDesc selectedDeviceDesc;
        const char *connectionString = !ip.empty() ? ip.c_str() : nullptr;

        if (connectionString == nullptr)
        {
            ROS_INFO("Device connection string not provided, trying to discover Aurora devices...");
            std::this_thread::sleep_for(std::chrono::seconds(5));

            if (!discoverAndSelectAuroraDevice(auroraSdk_, selectedDeviceDesc))
            {
                ROS_ERROR("Failed to discover Aurora devices");
                return;
            }
        }
        else
        {
            selectedDeviceDesc = rp::standalone::aurora::SDKServerConnectionDesc(connectionString);
            ROS_INFO("Selected device: %s", selectedDeviceDesc[0].toLocatorString().c_str());
        }

        // Connect to the selected device
        ROS_INFO("Connecting to the selected device...");
        if (!auroraSdk_->connect(selectedDeviceDesc))
        {
            ROS_ERROR("Failed to connect to the selected device");
            return;
        }
        ROS_INFO("Connected to the selected device");
        auroraSdk_->controller.setMapDataSyncing(true);
        auroraSdkConnected_.store(true);

        LIDAR2DGridMapGenerationOptions genOption;
        if (!auroraSdk_->lidar2DMapBuilder.startPreviewMapBackgroundUpdate(genOption))
        {
            ROS_ERROR("Failed to start preview map update");
        }
        auroraSdkConnected_.store(true);
        //start raw image stream according to config
        auroraSdk_->controller.setRawDataSubscription(params_.raw_image_on); 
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

    void SlamwareRosSdkServer::msgCbRelocalizationCancel_(
        const RelocalizationCancelRequest::ConstPtr &msg)
    {
        // Handle relocalization cancel using Aurora SDK
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            ROS_ERROR("Failed to get aurora sdk");
            return;
        }
        if (!aurora->controller.cancelRelocalization())
        {
            ROS_ERROR("Failed to cancel relocalization");
            return;
        }
        ROS_INFO("Relocalization cancel requested");

        cancel_requested_.store(true);
        relocalization_active_.store(false);
    }

    bool SlamwareRosSdkServer::srvCbForcePoseRequest_(
        slamware_ros_sdk::ForcePoseRequest::Request &req,
        slamware_ros_sdk::ForcePoseRequest::Response &resp)
    {
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            ROS_ERROR("Failed to get aurora sdk");
            resp.success = false;
            return false;
        }

        slamtec_aurora_sdk_pose_recovery_status_t current_status = SLAMTEC_AURORA_SDK_POSE_RECOVERY_STATUS_NONE;
        slamtec_aurora_sdk_errorcode_t ec = SLAMTEC_AURORA_SDK_ERRORCODE_OK;
        if (queryForcePoseStatus_(aurora, current_status, &ec))
        {
            if (current_status == SLAMTEC_AURORA_SDK_POSE_RECOVERY_STATUS_IN_PROGRESS)
            {
                ROS_INFO("Force pose already in progress (status=%s)", forcePoseStatusToStr_(current_status));
                resp.success = false;
                return false;
            }
        }

        slamtec_aurora_sdk_force_pose_request_t forcePoseRequest{};
        copyPoseMsgToAuroraPose_(req.pose, forcePoseRequest.pose);
        forcePoseRequest.search_radius = kForcePoseSearchRadius_;
        forcePoseRequest.max_candidates = kForcePoseMaxCandidates_;
        forcePoseRequest.map_id = kForcePoseMapId_;

        if (!aurora->controller.requireForcePose(
                forcePoseRequest,
                SLAMTEC_AURORA_SDK_REMOTE_SERVER_DEFAULT_TIMEOUT,
                &ec))
        {
            ROS_ERROR("Failed to request force pose, ec=%d", ec);
            resp.success = false;
            return false;
        }

        ROS_INFO("Force pose requested");
        resp.success = true;
        return true;
    }

    bool SlamwareRosSdkServer::srvCbFreezeLocalizationRequest_(
        slamware_ros_sdk::FreezeLocalizationRequest::Request &req,
        slamware_ros_sdk::FreezeLocalizationRequest::Response &resp)
    {
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            ROS_ERROR("Failed to get aurora sdk");
            resp.success = false;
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
                (current_on != req.freeze);

            if (transition_busy)
            {
                ROS_INFO("Freeze localization transition already in progress");
                resp.success = false;
                return false;
            }

            if (current_on == req.freeze)
            {
                ROS_INFO("Freeze localization already %s (status=%s is_frozen=%d)",
                         req.freeze ? "on" : "off",
                         freezeLocalizationStatusToStr_(current_flags),
                         current_on ? 1 : 0);
                resp.success = true;
                return true;
            }
        }

        const slamtec_aurora_sdk_resume_options_t resumeOptions{};
        if (!aurora->controller.requestFreezeLocalization(
                req.freeze,
                resumeOptions,
                SLAMTEC_AURORA_SDK_REMOTE_SERVER_DEFAULT_TIMEOUT,
                &ec))
        {
            ROS_ERROR("Failed to request freeze localization, ec=%d", ec);
            resp.success = false;
            return false;
        }

        ROS_INFO("Freeze localization requested: freeze=%d", req.freeze ? 1 : 0);
        resp.success = true;
        return true;
    }

    bool SlamwareRosSdkServer::srvCbRelocalizationRequest_(
        slamware_ros_sdk::RelocalizationRequest::Request &req,
        slamware_ros_sdk::RelocalizationRequest::Response &resp)
    {
        if (relocalization_active_.load())
        {
            ROS_INFO("Relocalization already in progress");
            resp.success = false;
            return false;
        }
        // Handle relocalization request using Aurora SDK
        auto aurora = safeGetAuroraSdk();
        if (!aurora)
        {
            ROS_ERROR("Failed to get aurora sdk");
            resp.success = false;
            return false;
        }
        aurora->controller.requireRelocalization();
        ROS_INFO("Relocalization requested");
        relocalization_active_.store(true);
        cancel_requested_.store(false);

        relocalization_future_ = std::async(std::launch::async, [this]()
                                            {
            while (true)
            {
                checkRelocalizationStatus();
                if (cancel_requested_.load() || !relocalization_active_.load())
                {
                    return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            } });

        resp.success = true;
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
            ROS_INFO("Relocalization succeeded");
            relocalization_active_.store(false);
        }
        else if (last_status == SLAMTEC_AURORA_SDK_DEVICE_RELOCALIZATION_STATUS_FAILED)
        {
            ROS_INFO("Relocalization failed");
            relocalization_active_.store(false);
        }
        else if (last_status == SLAMTEC_AURORA_SDK_DEVICE_RELOCALIZATION_STATUS_IN_PROGRESS
            || last_status == SLAMTEC_AURORA_SDK_DEVICE_RELOCALIZATION_STATUS_NONE)
        {
            // still waiting; keep background loop running
        }
    }

    void RawImageListener::Init(SlamwareRosSdkServer* ros_sdk_server){
        auto srvParams = ros_sdk_server->serverParams_();
        auto nhRos = ros_sdk_server->rosNodeHandle_();
        pubLeftRawImage_ = nhRos.advertise<sensor_msgs::Image>(srvParams.left_image_raw_topic_name, 5);
        pubRightRawImage_ = nhRos.advertise<sensor_msgs::Image>(srvParams.right_image_raw_topic_name, 5); 
        CameraFrameLeftId = srvParams.camera_left;
        CameraFrameRightId = srvParams.camera_right;
           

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
            std_msgs::Header header_left;
            cv_bridge::CvImage img_bridge_left;
            header_left.frame_id = CameraFrameLeftId;
            header_left.stamp = ros::Time::now();
            img_bridge_left = cv_bridge::CvImage(header_left, sensor_msgs::image_encodings::RGB8, rawFrameL);
            sensor_msgs::Image leftImage;
            img_bridge_left.toImageMsg(leftImage);
            pubLeftRawImage_.publish(leftImage);
                
        }
        if(!rawFrameR.empty())
        {
            if(rawFrameR.channels()==3)
                cv::cvtColor(rawFrameR, rawFrameR, cv::COLOR_BGR2RGB);
            else if(rawFrameR.channels()==1)
                cv::cvtColor(rawFrameR, rawFrameR, cv::COLOR_GRAY2RGB);
            else
                return;
            std_msgs::Header header_right;
            cv_bridge::CvImage img_bridge_right;
            header_right.frame_id = CameraFrameRightId;
            header_right.stamp = ros::Time::now();
            img_bridge_right = cv_bridge::CvImage(header_right, sensor_msgs::image_encodings::RGB8, rawFrameR);
            sensor_msgs::Image rightImage;
            img_bridge_right.toImageMsg(rightImage);
            pubRightRawImage_.publish(rightImage);
        }

    }
    
}
