#include "rclcpp/rclcpp.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <slamware_ros_sdk/msg/force_pose_status.hpp>
#include <slamware_ros_sdk/msg/point_entry.hpp>
#include <slamware_ros_sdk/srv/force_point.hpp>
#include <slamware_ros_sdk/srv/list_points.hpp>
#include <slamware_ros_sdk/srv/map_point.hpp>
#include <slamware_ros_sdk/srv/point_add.hpp>
#include <slamware_ros_sdk/srv/point_remove.hpp>
#include <slamware_ros_sdk/srv/point_rename.hpp>

#include <slamware_ros_sdk/slamware_ros_sdk_client.h>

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
static const char *kForcePoseInProgressStr = "ForcePoseInProgress";
static const char *kForcePoseSucceedStr = "ForcePoseSucceed";
static const char *kForcePoseFailedStr = "ForcePoseFailed";

struct PointRecord
{
    geometry_msgs::msg::Pose pose;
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
            ++idx;
            recordOut.timestamp_ns = static_cast<std::uint64_t>(std::stoull(tokens[idx++]));
        }
        else
        {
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
            RCLCPP_WARN(rclcpp::get_logger("slamware ros sdk point manager"), "point file: skip bad line %zu: %s", lineNo, stripped.c_str());
            continue;
        }

        if (record.timestamp_ns == 0)
        {
            record.timestamp_ns = nowUnixTimestampNs();
        }

        points[name] = record;
    }

    return true;
}

} // namespace

class PointManagerNode : public rclcpp::Node
{
public:
    PointManagerNode()
        : rclcpp::Node("slamware_ros_sdk_point_manager_node")
        , force_timeout_s_(10)
        , has_latest_pose_(false)
        , has_force_status_(false)
    {
    }

    bool init()
    {
        declare_parameter<std::string>("server_node_name", "slamware_ros_sdk_server_node");
        declare_parameter<std::string>("robot_pose_topic", "/slamware_ros_sdk_server_node/robot_pose");
        declare_parameter<std::string>("force_pose_status_topic", "/slamware_ros_sdk_server_node/force_pose_status");
        declare_parameter<std::string>("points_file_path", "data/points.txt");
        declare_parameter<int>("force_timeout_s", 10);

        get_parameter("server_node_name", server_node_name_);
        get_parameter("robot_pose_topic", robot_pose_topic_);
        get_parameter("force_pose_status_topic", force_pose_status_topic_);
        get_parameter("points_file_path", points_file_path_);
        get_parameter("force_timeout_s", force_timeout_s_);

        sdk_client_ = std::make_unique<SlamwareRosSdkClient>(server_node_name_.c_str());

        std::string errMsg;
        if (!loadPointsFile(points_file_path_, points_, errMsg, true))
        {
            RCLCPP_ERROR(get_logger(), "Failed to load point file: %s", errMsg.c_str());
            return false;
        }
        RCLCPP_INFO(get_logger(), "Point file ready: %s, points=%zu", points_file_path_.c_str(), points_.size());

        callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

        rclcpp::SubscriptionOptions sub_options;
        sub_options.callback_group = callback_group_;
        robot_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            robot_pose_topic_, rclcpp::QoS(1),
            std::bind(&PointManagerNode::robotPoseCb_, this, std::placeholders::_1),
            sub_options);
        force_status_sub_ = create_subscription<slamware_ros_sdk::msg::ForcePoseStatus>(
            force_pose_status_topic_, rclcpp::QoS(1),
            std::bind(&PointManagerNode::forceStatusCb_, this, std::placeholders::_1),
            sub_options);

        const std::string service_prefix = std::string("/") + get_name() + "/";
        srv_list_points_ = create_service<slamware_ros_sdk::srv::ListPoints>(
            service_prefix + "list_points",
            std::bind(&PointManagerNode::srvListPoints_, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            callback_group_);
        srv_add_point_ = create_service<slamware_ros_sdk::srv::PointAdd>(
            service_prefix + "point_add",
            std::bind(&PointManagerNode::srvAddPoint_, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            callback_group_);
        srv_remove_point_ = create_service<slamware_ros_sdk::srv::PointRemove>(
            service_prefix + "point_rm",
            std::bind(&PointManagerNode::srvRemovePoint_, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            callback_group_);
        srv_rename_point_ = create_service<slamware_ros_sdk::srv::PointRename>(
            service_prefix + "point_rename",
            std::bind(&PointManagerNode::srvRenamePoint_, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            callback_group_);
        srv_force_point_ = create_service<slamware_ros_sdk::srv::ForcePoint>(
            service_prefix + "force_point",
            std::bind(&PointManagerNode::srvForcePoint_, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            callback_group_);
        srv_map_point_ = create_service<slamware_ros_sdk::srv::MapPoint>(
            service_prefix + "map",
            std::bind(&PointManagerNode::srvMapPoint_, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            callback_group_);

        RCLCPP_INFO(get_logger(), "Point manager ready. robot_pose_topic=%s force_status_topic=%s",
                    robot_pose_topic_.c_str(), force_pose_status_topic_.c_str());
        return true;
    }

private:
    struct PointSnapshot
    {
        std::string name;
        PointRecord record;
    };

    static bool isForcePoseStatusTerminal_(const std::string &status)
    {
        return isForcePoseStatusTerminal(status);
    }

    static std::string makePointSummary_(const std::string &name, const PointRecord &record)
    {
        std::ostringstream oss;
        oss << "point '" << name << "' ts=" << formatUnixTimestampNsUtc(record.timestamp_ns);
        return oss.str();
    }

    static void fillPointEntry_(const std::string &name, const PointRecord &record, slamware_ros_sdk::msg::PointEntry &entry)
    {
        entry.name = name;
        entry.pose = record.pose;
        entry.timestamp_ns = record.timestamp_ns;
        entry.timestamp_utc = formatUnixTimestampNsUtc(record.timestamp_ns);
    }

    void robotPoseCb_(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
    {
        if (!msg)
        {
            return;
        }
        std::lock_guard<std::mutex> lock(pose_mutex_);
        latest_pose_ = *msg;
        has_latest_pose_ = true;
    }

    void forceStatusCb_(const slamware_ros_sdk::msg::ForcePoseStatus::ConstSharedPtr msg)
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

    bool captureCurrentPose_(geometry_msgs::msg::Pose &poseOut, std::uint64_t &timestampNsOut) const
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

        geometry_msgs::msg::Pose pose;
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

        while (rclcpp::ok())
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

                if (isForcePoseStatusTerminal_(currentStatus) && (sawProgress || sawStateTransition))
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

    bool srvListPoints_(slamware_ros_sdk::srv::ListPoints::Request::SharedPtr /*req*/,
                        slamware_ros_sdk::srv::ListPoints::Response::SharedPtr resp)
    {
        std::vector<PointSnapshot> points;
        listPointsSnapshot_(points);

        resp->points.clear();
        resp->points.reserve(points.size());
        for (const auto &item : points)
        {
            slamware_ros_sdk::msg::PointEntry entry;
            fillPointEntry_(item.name, item.record, entry);
            resp->points.push_back(entry);
        }
        resp->success = true;
        std::ostringstream oss;
        oss << "points=" << resp->points.size();
        resp->message = oss.str();
        return true;
    }

    bool srvAddPoint_(slamware_ros_sdk::srv::PointAdd::Request::SharedPtr req,
                      slamware_ros_sdk::srv::PointAdd::Response::SharedPtr resp)
    {
        resp->success = addPoint_(req->name, resp->message);
        return true;
    }

    bool srvRemovePoint_(slamware_ros_sdk::srv::PointRemove::Request::SharedPtr req,
                         slamware_ros_sdk::srv::PointRemove::Response::SharedPtr resp)
    {
        resp->success = removePoint_(req->name, resp->message);
        return true;
    }

    bool srvRenamePoint_(slamware_ros_sdk::srv::PointRename::Request::SharedPtr req,
                         slamware_ros_sdk::srv::PointRename::Response::SharedPtr resp)
    {
        resp->success = renamePoint_(req->old_name, req->new_name, resp->message);
        return true;
    }

    bool srvForcePoint_(slamware_ros_sdk::srv::ForcePoint::Request::SharedPtr req,
                        slamware_ros_sdk::srv::ForcePoint::Response::SharedPtr resp)
    {
        resp->success = forcePoint_(req->name, resp->message);
        return true;
    }

    bool srvMapPoint_(slamware_ros_sdk::srv::MapPoint::Request::SharedPtr req,
                      slamware_ros_sdk::srv::MapPoint::Response::SharedPtr resp)
    {
        resp->success = mapPoint_(req->name, resp->message);
        return true;
    }

private:
    std::unique_ptr<SlamwareRosSdkClient> sdk_client_;
    rclcpp::CallbackGroup::SharedPtr callback_group_;

    std::string server_node_name_;
    std::string robot_pose_topic_;
    std::string force_pose_status_topic_;
    std::string points_file_path_;
    int force_timeout_s_;

    mutable std::mutex points_mutex_;
    std::map<std::string, PointRecord> points_;

    mutable std::mutex pose_mutex_;
    geometry_msgs::msg::PoseStamped latest_pose_;
    bool has_latest_pose_;

    mutable std::mutex force_status_mutex_;
    std::string latest_force_status_;
    std::uint64_t latest_force_status_stamp_ns_ = 0;
    bool has_force_status_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_sub_;
    rclcpp::Subscription<slamware_ros_sdk::msg::ForcePoseStatus>::SharedPtr force_status_sub_;
    rclcpp::Service<slamware_ros_sdk::srv::ListPoints>::SharedPtr srv_list_points_;
    rclcpp::Service<slamware_ros_sdk::srv::PointAdd>::SharedPtr srv_add_point_;
    rclcpp::Service<slamware_ros_sdk::srv::PointRemove>::SharedPtr srv_remove_point_;
    rclcpp::Service<slamware_ros_sdk::srv::PointRename>::SharedPtr srv_rename_point_;
    rclcpp::Service<slamware_ros_sdk::srv::ForcePoint>::SharedPtr srv_force_point_;
    rclcpp::Service<slamware_ros_sdk::srv::MapPoint>::SharedPtr srv_map_point_;
};

} // namespace slamware_ros_sdk

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<slamware_ros_sdk::PointManagerNode>();
    if (!node->init())
    {
        RCLCPP_FATAL(node->get_logger(), "Failed to initialize point manager node");
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    exec.add_node(node);
    exec.spin();

    rclcpp::shutdown();
    return 0;
}
