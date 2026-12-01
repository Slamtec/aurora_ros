/**
 * @file point_manager_node.cpp
 * @brief Point registry and name-based force wrapper for slamware_ros_sdk.
 */

#include <slamware_ros_sdk/slamware_ros_sdk_client.h>

#include <slamware_ros_sdk/ForcePoint.h>
#include <slamware_ros_sdk/ForcePoseStatus.h>
#include <slamware_ros_sdk/ListPoints.h>
#include <slamware_ros_sdk/PointAdd.h>
#include <slamware_ros_sdk/PointEntry.h>
#include <slamware_ros_sdk/PointRemove.h>
#include <slamware_ros_sdk/PointRename.h>
#include <slamware_ros_sdk/MapPoint.h>

#include <geometry_msgs/PoseStamped.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <cstdio>
#include <ctime>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif

namespace slamware_ros_sdk
{
namespace
{
    static const char *kForcePoseNoneStr = "ForcePoseNone";
    static const char *kForcePoseInProgressStr = "ForcePoseInProgress";
    static const char *kForcePoseSucceedStr = "ForcePoseSucceed";
    static const char *kForcePoseFailedStr = "ForcePoseFailed";

    struct PointRecord
    {
        geometry_msgs::Pose pose;
        std::uint64_t timestamp_ns = 0;
    };

    static std::string trim(std::string s)
    {
        const std::string whitespace = " \t\r\n";
        const std::size_t start = s.find_first_not_of(whitespace);
        if (start == std::string::npos)
        {
            return std::string();
        }
        const std::size_t end = s.find_last_not_of(whitespace);
        return s.substr(start, end - start + 1);
    }

    static std::vector<std::string> splitTokens(const std::string &line)
    {
        std::istringstream iss(line);
        std::vector<std::string> out;
        std::string tok;
        while (iss >> tok)
        {
            out.push_back(tok);
        }
        return out;
    }

    static std::uint64_t nowUnixTimestampNs()
    {
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch())
                .count());
    }

    static std::string formatUnixTimestampNsUtc(std::uint64_t tsNs)
    {
        const std::time_t secs = static_cast<std::time_t>(tsNs / 1000000000ULL);
        const std::uint64_t subNs = tsNs % 1000000000ULL;

        std::tm tmUtc{};
#ifdef _WIN32
        gmtime_s(&tmUtc, &secs);
#else
        gmtime_r(&secs, &tmUtc);
#endif

        char buf[64];
        if (std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tmUtc) == 0)
        {
            return std::string("1970-01-01 00:00:00.000000000 UTC");
        }

        std::ostringstream oss;
        oss << buf << "." << std::setw(9) << std::setfill('0') << subNs << " UTC";
        return oss.str();
    }

    static std::string dirnameOfPath(const std::string &path)
    {
        const std::size_t pos = path.find_last_of("/\\");
        if (pos == std::string::npos)
        {
            return std::string();
        }
        return path.substr(0, pos);
    }

    static bool directoryExists(const std::string &path)
    {
        if (path.empty())
        {
            return true;
        }
#ifdef _WIN32
        struct _stat info;
        return (_stat(path.c_str(), &info) == 0) && ((info.st_mode & _S_IFDIR) != 0);
#else
        struct stat info;
        return (stat(path.c_str(), &info) == 0) && S_ISDIR(info.st_mode);
#endif
    }

    static bool createDirectoryOnce(const std::string &path)
    {
        if (path.empty() || directoryExists(path))
        {
            return true;
        }
#ifdef _WIN32
        return (_mkdir(path.c_str()) == 0) || directoryExists(path);
#else
        return (mkdir(path.c_str(), 0755) == 0) || directoryExists(path);
#endif
    }

    static bool ensureDirectoryRecursive(const std::string &path)
    {
        if (path.empty() || directoryExists(path))
        {
            return true;
        }

        const std::size_t pos = path.find_last_of("/\\");
        if (pos != std::string::npos)
        {
            const std::string parent = path.substr(0, pos);
            if (!ensureDirectoryRecursive(parent))
            {
                return false;
            }
        }

        return createDirectoryOnce(path);
    }

    static bool ensureParentDirectory(const std::string &filePath)
    {
        const std::string parent = dirnameOfPath(filePath);
        return parent.empty() || ensureDirectoryRecursive(parent);
    }

    static bool isForcePoseStatusTerminal(const std::string &status)
    {
        return status == kForcePoseSucceedStr || status == kForcePoseFailedStr;
    }

    static bool parsePointLine(const std::vector<std::string> &tokens, std::string &nameOut, PointRecord &recordOut)
    {
        if (tokens.size() != 9 && tokens.size() != 10)
        {
            return false;
        }

        try
        {
            std::size_t idx = 0;
            nameOut = tokens[idx++];
            if (nameOut.empty())
            {
                return false;
            }

            if (tokens.size() == 10)
            {
                // Backward compatibility with the old demo format:
                // name map_id timestamp_ns tx ty tz qw qx qy qz
                ++idx; // ignore map_id
                recordOut.timestamp_ns = static_cast<std::uint64_t>(std::stoull(tokens[idx++]));
            }
            else
            {
                // New format:
                // name tx ty tz qw qx qy qz timestamp_ns
                recordOut.timestamp_ns = 0;
            }

            recordOut.pose.position.x = std::stod(tokens[idx++]);
            recordOut.pose.position.y = std::stod(tokens[idx++]);
            recordOut.pose.position.z = std::stod(tokens[idx++]);
            recordOut.pose.orientation.w = std::stod(tokens[idx++]);
            recordOut.pose.orientation.x = std::stod(tokens[idx++]);
            recordOut.pose.orientation.y = std::stod(tokens[idx++]);
            recordOut.pose.orientation.z = std::stod(tokens[idx++]);

            if (tokens.size() == 9)
            {
                recordOut.timestamp_ns = static_cast<std::uint64_t>(std::stoull(tokens[idx++]));
            }

            return true;
        }
        catch (...)
        {
            return false;
        }
    }

    static bool writePointsFile(const std::string &filePath, const std::map<std::string, PointRecord> &points, std::string &errMsg)
    {
        errMsg.clear();

        if (!ensureParentDirectory(filePath))
        {
            errMsg = "failed to create parent directory for " + filePath;
            return false;
        }

        const std::string tempPath = filePath + ".tmp";
        {
            std::ofstream ofs(tempPath.c_str(), std::ios::trunc);
            if (!ofs.is_open())
            {
                errMsg = "failed to open temp point file: " + tempPath;
                return false;
            }

            ofs << "# name tx ty tz qw qx qy qz timestamp_ns\n";
            ofs.setf(std::ios::fixed);
            ofs << std::setprecision(9);

            for (const auto &item : points)
            {
                const std::string &name = item.first;
                const PointRecord &rec = item.second;
                ofs << name << " "
                    << rec.pose.position.x << " "
                    << rec.pose.position.y << " "
                    << rec.pose.position.z << " "
                    << rec.pose.orientation.w << " "
                    << rec.pose.orientation.x << " "
                    << rec.pose.orientation.y << " "
                    << rec.pose.orientation.z << " "
                    << rec.timestamp_ns << "\n";
            }

            if (!ofs.good())
            {
                errMsg = "failed while writing temp point file: " + tempPath;
                return false;
            }
        }

        std::remove(filePath.c_str());
        if (std::rename(tempPath.c_str(), filePath.c_str()) != 0)
        {
            std::remove(tempPath.c_str());
            errMsg = "failed to rename temp point file to: " + filePath;
            return false;
        }

        return true;
    }

    static bool loadPointsFile(const std::string &filePath, std::map<std::string, PointRecord> &points, std::string &errMsg, bool createIfMissing)
    {
        errMsg.clear();
        points.clear();

        if (!ensureParentDirectory(filePath))
        {
            errMsg = "failed to create parent directory for " + filePath;
            return false;
        }

        std::ifstream ifs(filePath.c_str());
        if (!ifs.is_open())
        {
            if (!createIfMissing)
            {
                errMsg = "failed to open point file: " + filePath;
                return false;
            }

            if (!writePointsFile(filePath, points, errMsg))
            {
                return false;
            }
            return true;
        }

        std::string line;
        std::size_t lineNo = 0;
        while (std::getline(ifs, line))
        {
            ++lineNo;
            const std::string stripped = trim(line);
            if (stripped.empty() || stripped[0] == '#')
            {
                continue;
            }

            const std::vector<std::string> tokens = splitTokens(stripped);
            std::string name;
            PointRecord record;
            if (!parsePointLine(tokens, name, record))
            {
                ROS_WARN("point file: skip bad line %zu: %s", lineNo, stripped.c_str());
                continue;
            }

            if (record.timestamp_ns == 0)
            {
                // If an old/new line omits timestamp, stamp it now so the point remains usable.
                record.timestamp_ns = nowUnixTimestampNs();
            }

            points[name] = record;
        }

        return true;
    }

} // namespace

class PointManagerNode
{
public:
    PointManagerNode()
        : nh_(),
          pnh_("~"),
          force_timeout_s_(10),
          has_latest_pose_(false),
          has_force_status_(false)
    {
    }

    bool init()
    {
        pnh_.param<std::string>("server_node_name", server_node_name_, std::string("slamware_ros_sdk_server_node"));
        pnh_.param<std::string>("robot_pose_topic", robot_pose_topic_, std::string("/slamware_ros_sdk_server_node/robot_pose"));
        pnh_.param<std::string>("force_pose_status_topic", force_pose_status_topic_, std::string("/slamware_ros_sdk_server_node/force_pose_status"));
        pnh_.param<std::string>("points_file_path", points_file_path_, std::string("data/points.txt"));
        pnh_.param("force_timeout_s", force_timeout_s_, 10);

        sdk_client_.reset(new SlamwareRosSdkClient(nh_, server_node_name_.c_str()));

        std::string errMsg;
        if (!loadPointsFile(points_file_path_, points_, errMsg, true))
        {
            ROS_ERROR("Failed to load point file: %s", errMsg.c_str());
            return false;
        }
        ROS_INFO("Point file ready: %s, points=%zu", points_file_path_.c_str(), points_.size());

        robot_pose_sub_ = nh_.subscribe(robot_pose_topic_, 1, &PointManagerNode::robotPoseCb_, this);
        force_status_sub_ = nh_.subscribe(force_pose_status_topic_, 1, &PointManagerNode::forceStatusCb_, this);

        srv_list_points_ = pnh_.advertiseService("list_points", &PointManagerNode::srvListPoints_, this);
        srv_add_point_ = pnh_.advertiseService("point_add", &PointManagerNode::srvAddPoint_, this);
        srv_remove_point_ = pnh_.advertiseService("point_rm", &PointManagerNode::srvRemovePoint_, this);
        srv_rename_point_ = pnh_.advertiseService("point_rename", &PointManagerNode::srvRenamePoint_, this);
        srv_force_point_ = pnh_.advertiseService("force_point", &PointManagerNode::srvForcePoint_, this);
        srv_map_point_ = pnh_.advertiseService("map", &PointManagerNode::srvMapPoint_, this);

        ROS_INFO("Point manager ready. robot_pose_topic=%s force_status_topic=%s",
                 robot_pose_topic_.c_str(), force_pose_status_topic_.c_str());
        return true;
    }

    void spin()
    {
        ros::AsyncSpinner spinner(2);
        spinner.start();
        ros::waitForShutdown();
    }

private:
    struct PointSnapshot
    {
        std::string name;
        PointRecord record;
    };

    static bool isForceStatusTerminal_(const std::string &status)
    {
        return isForcePoseStatusTerminal(status);
    }

    static std::string makePointSummary_(const std::string &name, const PointRecord &record)
    {
        std::ostringstream oss;
        oss << "point '" << name << "' ts=" << formatUnixTimestampNsUtc(record.timestamp_ns);
        return oss.str();
    }

    static void fillPointEntry_(const std::string &name, const PointRecord &record, slamware_ros_sdk::PointEntry &entry)
    {
        entry.name = name;
        entry.pose = record.pose;
        entry.timestamp_ns = record.timestamp_ns;
        entry.timestamp_utc = formatUnixTimestampNsUtc(record.timestamp_ns);
    }

    void robotPoseCb_(const geometry_msgs::PoseStampedConstPtr &msg)
    {
        if (!msg)
        {
            return;
        }
        std::lock_guard<std::mutex> lock(pose_mutex_);
        latest_pose_ = *msg;
        has_latest_pose_ = true;
    }

    void forceStatusCb_(const slamware_ros_sdk::ForcePoseStatus::ConstPtr &msg)
    {
        if (!msg)
        {
            return;
        }
        std::lock_guard<std::mutex> lock(force_status_mutex_);
        latest_force_status_ = msg->status;
        latest_force_status_stamp_ns_ = msg->timestamp_ns;
        has_force_status_ = true;
    }

    bool captureCurrentPose_(geometry_msgs::Pose &poseOut, std::uint64_t &timestampNsOut) const
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (!has_latest_pose_)
        {
            return false;
        }

        poseOut = latest_pose_.pose;
        timestampNsOut = nowUnixTimestampNs();
        return true;
    }

    bool listPointsSnapshot_(std::vector<PointSnapshot> &out) const
    {
        std::lock_guard<std::mutex> lock(points_mutex_);
        out.clear();
        out.reserve(points_.size());
        for (const auto &item : points_)
        {
            PointSnapshot snap;
            snap.name = item.first;
            snap.record = item.second;
            out.push_back(snap);
        }
        return true;
    }

    bool addPoint_(const std::string &name, std::string &messageOut)
    {
        messageOut.clear();
        const std::string cleanName = trim(name);
        if (cleanName.empty())
        {
            messageOut = "point name is empty";
            return false;
        }

        geometry_msgs::Pose pose;
        std::uint64_t timestampNs = 0;
        if (!captureCurrentPose_(pose, timestampNs))
        {
            messageOut = "no robot_pose has been received yet";
            return false;
        }

        PointRecord record;
        record.pose = pose;
        record.timestamp_ns = timestampNs;

        bool updated = false;
        std::string errMsg;
        {
            std::lock_guard<std::mutex> lock(points_mutex_);
            updated = (points_.find(cleanName) != points_.end());
            points_[cleanName] = record;

            if (!writePointsFile(points_file_path_, points_, errMsg))
            {
                messageOut = "point stored in memory but failed to save file: " + errMsg;
                return false;
            }
        }

        std::ostringstream oss;
        oss << (updated ? "updated" : "added") << " " << makePointSummary_(cleanName, record);
        messageOut = oss.str();
        return true;
    }

    bool removePoint_(const std::string &name, std::string &messageOut)
    {
        messageOut.clear();
        const std::string cleanName = trim(name);
        if (cleanName.empty())
        {
            messageOut = "point name is empty";
            return false;
        }

        bool existed = false;
        std::string errMsg;
        {
            std::lock_guard<std::mutex> lock(points_mutex_);
            std::map<std::string, PointRecord>::iterator it = points_.find(cleanName);
            if (it != points_.end())
            {
                points_.erase(it);
                existed = true;
            }

            if (!existed)
            {
                messageOut = "point not found: " + cleanName;
                return false;
            }

            if (!writePointsFile(points_file_path_, points_, errMsg))
            {
                messageOut = "point removed in memory but failed to save file: " + errMsg;
                return false;
            }
        }

        messageOut = "removed point '" + cleanName + "'";
        return true;
    }

    bool renamePoint_(const std::string &oldName, const std::string &newName, std::string &messageOut)
    {
        messageOut.clear();
        const std::string cleanOld = trim(oldName);
        const std::string cleanNew = trim(newName);
        if (cleanOld.empty() || cleanNew.empty())
        {
            messageOut = "old_name/new_name is empty";
            return false;
        }
        if (cleanOld == cleanNew)
        {
            messageOut = "old_name and new_name are the same";
            return false;
        }

        std::string errMsg;
        {
            std::lock_guard<std::mutex> lock(points_mutex_);
            std::map<std::string, PointRecord>::iterator oldIt = points_.find(cleanOld);
            if (oldIt == points_.end())
            {
                messageOut = "point not found: " + cleanOld;
                return false;
            }
            if (points_.find(cleanNew) != points_.end())
            {
                messageOut = "target point already exists: " + cleanNew;
                return false;
            }
            const PointRecord record = oldIt->second;
            points_.erase(oldIt);
            points_[cleanNew] = record;

            if (!writePointsFile(points_file_path_, points_, errMsg))
            {
                messageOut = "point renamed in memory but failed to save file: " + errMsg;
                return false;
            }
        }

        messageOut = "renamed point '" + cleanOld + "' -> '" + cleanNew + "'";
        return true;
    }

    bool waitForForcePoseTerminal_(const std::string &baselineStatus, bool hasBaselineStatus, std::string &finalStatusOut) const
    {
        const auto start = std::chrono::steady_clock::now();
        bool sawProgress = false;
        bool sawStateTransition = !hasBaselineStatus;

        while (ros::ok())
        {
            std::string currentStatus;
            bool hasStatus = false;
            {
                std::lock_guard<std::mutex> lock(force_status_mutex_);
                currentStatus = latest_force_status_;
                hasStatus = has_force_status_;
            }

            if (hasStatus)
            {
                if (currentStatus == kForcePoseInProgressStr)
                {
                    sawProgress = true;
                }

                if (hasBaselineStatus && currentStatus != baselineStatus)
                {
                    sawStateTransition = true;
                }

                if (isForceStatusTerminal_(currentStatus) && (sawProgress || sawStateTransition))
                {
                    finalStatusOut = currentStatus;
                    return currentStatus == kForcePoseSucceedStr;
                }
            }

            const auto elapsedS = std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::steady_clock::now() - start).count();
            if (elapsedS >= force_timeout_s_)
            {
                finalStatusOut = currentStatus;
                return false;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        return false;
    }

    bool forcePoint_(const std::string &name, std::string &messageOut)
    {
        messageOut.clear();
        const std::string cleanName = trim(name);
        if (cleanName.empty())
        {
            messageOut = "point name is empty";
            return false;
        }

        PointRecord record;
        {
            std::lock_guard<std::mutex> lock(points_mutex_);
            std::map<std::string, PointRecord>::const_iterator it = points_.find(cleanName);
            if (it == points_.end())
            {
                messageOut = "point not found: " + cleanName;
                return false;
            }
            record = it->second;
        }

        std::string baselineStatus;
        bool hasBaseline = false;
        {
            std::lock_guard<std::mutex> lock(force_status_mutex_);
            if (has_force_status_)
            {
                baselineStatus = latest_force_status_;
                hasBaseline = true;
            }
        }

        if (hasBaseline && baselineStatus == kForcePoseInProgressStr)
        {
            messageOut = "force pose already in progress";
            return false;
        }

        std::string errMsg;
        if (!sdk_client_->requestForcePose(record.pose, errMsg))
        {
            messageOut = "failed to request force pose: " + errMsg;
            return false;
        }

        std::string finalStatus;
        const bool ok = waitForForcePoseTerminal_(baselineStatus, hasBaseline, finalStatus);

        std::ostringstream oss;
        oss << "point '" << cleanName << "' ts=" << formatUnixTimestampNsUtc(record.timestamp_ns) << " final_status=";
        if (finalStatus.empty())
        {
            oss << "unknown";
        }
        else
        {
            oss << finalStatus;
        }
        oss << " result=" << (ok ? "OK" : "FAIL");
        messageOut = oss.str();
        return ok;
    }

    bool mapPoint_(const std::string &name, std::string &messageOut)
    {
        messageOut.clear();
        const std::string cleanName = trim(name);
        if (cleanName.empty())
        {
            messageOut = "point name is empty";
            return false;
        }

        PointRecord record;
        {
            std::lock_guard<std::mutex> lock(points_mutex_);
            std::map<std::string, PointRecord>::const_iterator it = points_.find(cleanName);
            if (it == points_.end())
            {
                messageOut = "point not found: " + cleanName;
                return false;
            }
            record = it->second;
        }

        std::string errMsg;
        if (!sdk_client_->requestMapWithHint(record.pose, errMsg))
        {
            messageOut = "failed to request map with hint: " + errMsg;
            return false;
        }

        std::ostringstream oss;
        oss << "mapped with hint point '" << cleanName << "' ts="
            << formatUnixTimestampNsUtc(record.timestamp_ns);
        messageOut = oss.str();
        return true;
    }

    bool srvListPoints_(slamware_ros_sdk::ListPoints::Request & /*req*/, slamware_ros_sdk::ListPoints::Response &resp)
    {
        std::vector<PointSnapshot> points;
        listPointsSnapshot_(points);

        resp.points.clear();
        resp.points.reserve(points.size());
        for (const auto &item : points)
        {
            slamware_ros_sdk::PointEntry entry;
            fillPointEntry_(item.name, item.record, entry);
            resp.points.push_back(entry);
        }
        resp.success = true;
        std::ostringstream oss;
        oss << "points=" << resp.points.size();
        resp.message = oss.str();
        return true;
    }

    bool srvAddPoint_(slamware_ros_sdk::PointAdd::Request &req, slamware_ros_sdk::PointAdd::Response &resp)
    {
        resp.success = addPoint_(req.name, resp.message);
        return true;
    }

    bool srvRemovePoint_(slamware_ros_sdk::PointRemove::Request &req, slamware_ros_sdk::PointRemove::Response &resp)
    {
        resp.success = removePoint_(req.name, resp.message);
        return true;
    }

    bool srvRenamePoint_(slamware_ros_sdk::PointRename::Request &req, slamware_ros_sdk::PointRename::Response &resp)
    {
        resp.success = renamePoint_(req.old_name, req.new_name, resp.message);
        return true;
    }

    bool srvForcePoint_(slamware_ros_sdk::ForcePoint::Request &req, slamware_ros_sdk::ForcePoint::Response &resp)
    {
        resp.success = forcePoint_(req.name, resp.message);
        return true;
    }

    bool srvMapPoint_(slamware_ros_sdk::MapPoint::Request &req, slamware_ros_sdk::MapPoint::Response &resp)
    {
        resp.success = mapPoint_(req.name, resp.message);
        return true;
    }

private:
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    std::unique_ptr<SlamwareRosSdkClient> sdk_client_;

    std::string server_node_name_;
    std::string robot_pose_topic_;
    std::string force_pose_status_topic_;
    std::string points_file_path_;
    int force_timeout_s_;

    mutable std::mutex points_mutex_;
    std::map<std::string, PointRecord> points_;

    mutable std::mutex pose_mutex_;
    geometry_msgs::PoseStamped latest_pose_;
    bool has_latest_pose_;

    mutable std::mutex force_status_mutex_;
    std::string latest_force_status_;
    std::uint64_t latest_force_status_stamp_ns_ = 0;
    bool has_force_status_;

    ros::Subscriber robot_pose_sub_;
    ros::Subscriber force_status_sub_;
    ros::ServiceServer srv_list_points_;
    ros::ServiceServer srv_add_point_;
    ros::ServiceServer srv_remove_point_;
    ros::ServiceServer srv_rename_point_;
    ros::ServiceServer srv_force_point_;
    ros::ServiceServer srv_map_point_;
};

} // namespace slamware_ros_sdk

int main(int argc, char **argv)
{
    ros::init(argc, argv, "slamware_ros_sdk_point_manager_node");

    slamware_ros_sdk::PointManagerNode node;
    if (!node.init())
    {
        ROS_FATAL("Failed to initialize point manager node");
        return 1;
    }

    node.spin();
    return 0;
}
