
#pragma once

#include "server_worker_base.h"

#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/srv/get_map.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <slamware_ros_sdk/msg/relocalization_status.hpp>
#include <slamware_ros_sdk/msg/force_pose_status.hpp>
#include <slamware_ros_sdk/msg/freeze_localization_status.hpp>
#include <slamware_ros_sdk/msg/system_status.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/empty.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <aurora_pubsdk_inc.h>
#include <optional>
#include <chrono>
#include <opencv2/opencv.hpp>

using namespace rp::standalone::aurora;

namespace slamware_ros_sdk {

    //////////////////////////////////////////////////////////////////////////
    class ServerSensorTransformWorker : public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase super_t;

        ServerSensorTransformWorker(SlamwareRosSdkServer *pRosSdkServer,
            const std::string &wkName, const std::chrono::milliseconds &triggerInterval);
        bool reinitWorkLoop() override;

    protected:
        void doPerform() override;

    private:
        std::unique_ptr<tf2_ros::StaticTransformBroadcaster> staticTfBroadcaster_;
        bool published_ = false;
    };

    //////////////////////////////////////////////////////////////////////////
    class ServerOdometryWorker: public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase super_t;

    public:
        ServerOdometryWorker(SlamwareRosSdkServer *pRosSdkServer
        , const std::string &wkName
        , const std::chrono::milliseconds &triggerInterval);
        virtual ~ServerOdometryWorker();
        virtual bool reinitWorkLoop();

    protected:
        virtual void doPerform();
        double getYawFromQuaternion(const geometry_msgs::msg::Quaternion &quat);

    private:
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdometry_;
        geometry_msgs::msg::PoseStamped lastPoseStamped_;
        bool firstPoseReceived_;
    };

    //////////////////////////////////////////////////////////////////////////


    class ServerRobotPoseWorker: public ServerWorkerBase
    {
    public:
        ServerRobotPoseWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~ServerRobotPoseWorker();

    protected:
        virtual void doPerform();

    private:
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pubRobotPose_;
        uint64_t lastTimestamp_;
    };

    //////////////////////////////////////////////////////////////////////////

    class ServerExploreMapUpdateWorker: public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase          super_t;

    public:
        ServerExploreMapUpdateWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~ServerExploreMapUpdateWorker();

        virtual bool reinitWorkLoop();

    protected:
        virtual void doPerform();

    private:

        void requestReinitMap_();
        bool checkToReinitMap_(rp::standalone::aurora::RemoteSDK *sdk, const ServerWorkData_Ptr& wkDat);

        bool checkRecvResolution_(float recvResolution, const ServerWorkData_Ptr& wkDat);

        bool updateMapInCellIdxRect_(const rp::standalone::aurora::OccupancyGridMap2DRef& prevMap
            , const utils::RectangleF& reqRect
            , const ServerWorkData_Ptr& wkDat
            );

        bool syncWholeMap_(const ServerParams& srvParams
            , rp::standalone::aurora::RemoteSDK *sdk
            , const ServerWorkData_Ptr& wkDat
            );

        bool updateMapNearRobot_(const ServerParams& srvParams
            , rp::standalone::aurora::RemoteSDK *sdk
            , const ServerWorkData_Ptr& wkDat
            );

    private:
        bool shouldReinitMap_;
        bool hasSyncedWholeMap_;
        rclcpp::Time mapInitTime_;
    };

    //////////////////////////////////////////////////////////////////////////

    class ServerExploreMapPublishWorker: public ServerWorkerBase
    {
    public:
        ServerExploreMapPublishWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~ServerExploreMapPublishWorker();

    protected:
        virtual void doPerform();

    private:
        rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pubMapDat_;
        rclcpp::Publisher<nav_msgs::msg::MapMetaData>::SharedPtr pubMapInfo_;
    };

    //////////////////////////////////////////////////////////////////////////

    class ServerLaserScanWorker: public ServerWorkerBase
    {
    public:
        ServerLaserScanWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~ServerLaserScanWorker();

    protected:
        virtual void doPerform();

    private:
      void fillRangeMinMaxInMsg_(
          const std::vector<slamtec_aurora_sdk_lidar_scan_point_t> &laserPoints,
          sensor_msgs::msg::LaserScan &msgScan) const;

      float calcAngleInNegativePiToPi_(float angle) const;

      std::uint32_t
      calcCompensateDestIndexBySrcAngle_(float srcAngle,
                                         bool isAnglesReverse) const;
      bool isSrcAngleMoreCloseThanOldSrcAngle_(float srcAngle, float destAngle,
                                               float oldSrcAngle) const;
      void compensateAndfillRangesInMsg_(
          const std::vector<slamtec_aurora_sdk_lidar_scan_point_t> &laserPoints,
          bool isClockwise, bool isLaserDataReverse,
          sensor_msgs::msg::LaserScan &msgScan) const;
      void compensateAndfillRangeInMsg_(
          const slamtec_aurora_sdk_lidar_scan_point_t &laserPoint,
          bool isClockwise, sensor_msgs::msg::LaserScan &msgScan,
          std::vector<float> &tmpSrcAngles) const;
      void fillOriginalRangesInMsg_(
          const std::vector<slamtec_aurora_sdk_lidar_scan_point_t> &laserPoints,
          bool isLaserDataReverse, sensor_msgs::msg::LaserScan &msgScan) const;
      void fillOriginalRangeInMsg_(
          const slamtec_aurora_sdk_lidar_scan_point_t &laserPoint, int index,
          sensor_msgs::msg::LaserScan &msgScan) const;

    private:
        std::uint32_t compensatedAngleCnt_;
        float absAngleIncrement_;

        rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pubLaserScan_;
        std::uint64_t latestLidarStartTimestamp_;
    };

    class ServerSystemStatusWorker: public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase super_t;
        
    public:
        ServerSystemStatusWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~ServerSystemStatusWorker();

        virtual bool reinitWorkLoop();

    protected:
        virtual void doPerform();

    private:
        rclcpp::Publisher<slamware_ros_sdk::msg::SystemStatus>::SharedPtr pubSystemStatus_;
        rclcpp::Publisher<slamware_ros_sdk::msg::RelocalizationStatus>::SharedPtr pubRelocalizaitonStatus_;
        rclcpp::Publisher<slamware_ros_sdk::msg::ForcePoseStatus>::SharedPtr pubForcePoseStatus_;
        rclcpp::Publisher<slamware_ros_sdk::msg::FreezeLocalizationStatus>::SharedPtr pubFreezeLocalizationStatus_;
        std::optional<slamtec_aurora_sdk_device_status_t> lastDeviceStatus_;
        std::optional<slamtec_aurora_sdk_relocalization_status_type_t> lastRelocalizationStatus_;
    };   

    //////////////////////////////////////////////////////////////////////////

    class ServerStereoImageWorker: public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase super_t;
        
    public:
        ServerStereoImageWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~ServerStereoImageWorker();

        virtual bool reinitWorkLoop();

    protected:
        virtual void doPerform();

    private:
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubLeftImage_;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubRightImage_;
        //publish key points
        // rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pubLefKeyPoints_;
        // rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pubRightKeyPoints_;

        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubStereoKeyPoints_;
        uint64_t lastTimestamp_;
        uint64_t lastPreviewTimestamp_{0};

        void publishCameraPreview_();
    };

    //////////////////////////////////////////////////////////////////////////

    class ServerEnhancedImagingWorker: public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase super_t;
        
    public:
        ServerEnhancedImagingWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~ServerEnhancedImagingWorker();

        virtual bool reinitWorkLoop();

    protected:
        virtual void doPerform();

    private:
        // Helper functions
        void processDepthCamera(const std_msgs::msg::Header& header);
        void processSemanticSegmentation(const std_msgs::msg::Header& header);
        cv::Mat createCameraOverlay(const cv::Mat& cameraImage, const cv::Mat& colorizedSegMap);
        cv::Mat colorizeSegmentationMap(const cv::Mat& segMap);
        void generateClassColors(int numClasses);
        
        // Depth camera publishers
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubDepthImage_;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubDepthColorized_;
        
        // Semantic segmentation publishers
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubSemanticSegmentation_;

        std::vector<cv::Vec3b> classColors_;
        
        // Status flags
        bool depthCameraSupported_;
        bool semanticSegmentationSupported_;
        bool isInitialized_;

        //store the latest timestamp of received image
        uint64_t depth_lastTimestamp_;
        uint64_t segmentation_lastTimestamp_;
    };

    // // lef riht camera info pub
    // class ServerStereoCameraInfoWorker: public ServerWorkerBase
    // {
    // public:
    //     typedef ServerWorkerBase super_t;
        
    // public:
    //     ServerStereoCameraInfoWorker(SlamwareRosSdkServer* pRosSdkServer
    //         , const std::string& wkName
    //         , const std::chrono::milliseconds& triggerInterval
    //         );
    //     virtual ~ServerStereoCameraInfoWorker();

    //     virtual bool reinitWorkLoop();

    // protected:
    //     virtual void doPerform();

    // private:
    //     rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pubLeftCameraInfo_;
    //     rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pubRightCameraInfo_;
    // };

    class ServerImuRawDataWorker: public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase super_t;
        
    public:
        ServerImuRawDataWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~ServerImuRawDataWorker();

        virtual bool reinitWorkLoop();

    protected:
        virtual void doPerform();

    private:
        uint64_t lastTimestamp_;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pubImuRawData_;
        _Float32 acc_scale_;
        _Float32 gyro_scale_;

    };

    class ServerPointCloudWorker : public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase super_t;

    public:
        ServerPointCloudWorker(SlamwareRosSdkServer *pRosSdkServer, const std::string &wkName, const std::chrono::milliseconds &triggerInterval);
        virtual ~ServerPointCloudWorker();

        virtual bool reinitWorkLoop();

    protected:
        virtual void doPerform();

    private:
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubPointCloud_;
    };

    //////////////////////////////////////////////////////////////////////////
    
    class RosConnectWorker: public ServerWorkerBase
    {
    public:
        typedef ServerWorkerBase super_t;
        
    public:
        RosConnectWorker(SlamwareRosSdkServer* pRosSdkServer
            , const std::string& wkName
            , const std::chrono::milliseconds& triggerInterval
            );
        virtual ~RosConnectWorker();

        virtual bool reinitWorkLoop();

    protected:
        virtual void doPerform();

    private:
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubRosConnect_;
        
    };

    //////////////////////////////////////////////////////////////////////////
    
}
