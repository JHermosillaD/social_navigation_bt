#include "social_navigation_bt/conditions.h"
#include <cmath>

// IsAnyHumanPresent
IsAnyHumanPresent::IsAnyHumanPresent(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("data_timeout", data_timeout_, 1.0);
    pose_sub_ = nh_.subscribe("/uv_human/base_link_pose", 10, &IsAnyHumanPresent::poseCallback, this);
}

void IsAnyHumanPresent::poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    human_x_   = msg->pose.position.x;
    human_y_   = msg->pose.position.y;
    last_time_ = msg->header.stamp;
    has_data_  = true;
}

BT::NodeStatus IsAnyHumanPresent::tick()
{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!has_data_ || (ros::Time::now() - last_time_).toSec() > data_timeout_) {
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}

// IsHumanApproaching
IsHumanApproaching::IsHumanApproaching(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config) {
    ros::NodeHandle pnh("~");
    pnh.param("approach_velocity", approach_velocity_, -0.05);
    vel_sub_ = nh_.subscribe("/uv_human/absolute_velocity", 10, &IsHumanApproaching::velCallback, this);
}

void IsHumanApproaching::velCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(vel_mutex_);
    absolute_velocity_ = msg->twist.linear.x;
    last_time_ = msg->header.stamp;
    has_data_ = true;
}

BT::NodeStatus IsHumanApproaching::tick() {
    std::lock_guard<std::mutex> lock(vel_mutex_);
    if (!has_data_ || (ros::Time::now() - last_time_).toSec() > 1.0) {
        return BT::NodeStatus::FAILURE;
    }
    if (absolute_velocity_ < approach_velocity_) {
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
}

// IsHumanInRegion
IsHumanInRegion::IsHumanInRegion(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("r1_max",             zone_params_.r1_max,             zone_params_.r1_max);
    pnh.param("r2_max",             zone_params_.r2_max,             zone_params_.r2_max);
    pnh.param("r3_max",             zone_params_.r3_max,             zone_params_.r3_max);
    pnh.param("central_half_angle", zone_params_.central_half_angle, zone_params_.central_half_angle);
    pnh.param("lateral_max_angle",  zone_params_.lateral_max_angle,  zone_params_.lateral_max_angle);
    pnh.param("data_timeout",       data_timeout_,                   1.0);
    pose_sub_ = nh_.subscribe("/uv_human/base_link_pose", 10, &IsHumanInRegion::poseCallback, this);
}

void IsHumanInRegion::poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    human_x_   = msg->pose.position.x;
    human_y_   = msg->pose.position.y;
    last_time_ = msg->header.stamp;
    has_data_  = true;
}

BT::NodeStatus IsHumanInRegion::tick() {
    std::string region_str;
    if (!getInput<std::string>("region", region_str)) {
        return BT::NodeStatus::FAILURE;
    }
    social_nav::Region query = social_nav::regionFromString(region_str);
    if (query == social_nav::Region::NONE) {
        return BT::NodeStatus::FAILURE;
    }
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!has_data_ || (ros::Time::now() - last_time_).toSec() > data_timeout_) {
        return BT::NodeStatus::FAILURE;
    }
    
    double dpsi = 0.0;
    getInput<double>("frame_yaw", dpsi); 
    
    double x0 = std::cos(dpsi) * human_x_ - std::sin(dpsi) * human_y_;
    double y0 = std::sin(dpsi) * human_x_ + std::cos(dpsi) * human_y_;

    social_nav::Region detected = social_nav::classifyPoint(x0, y0, zone_params_);
    return (detected == query) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// IsHumanStill
IsHumanStill::IsHumanStill(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("stationary_velocity", stationary_velocity_, 0.3);
    vel_sub_ = nh_.subscribe("/uv_human/absolute_velocity", 10, &IsHumanStill::velCallback, this);
}

void IsHumanStill::velCallback(const geometry_msgs::TwistStamped::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(vel_mutex_);
    absolute_velocity_ = msg->twist.linear.x;
    last_time_ = msg->header.stamp;
    has_data_ = true;
}

BT::NodeStatus IsHumanStill::tick()
{
    std::lock_guard<std::mutex> lock(vel_mutex_);
    if (!has_data_ || (ros::Time::now() - last_time_).toSec() > 1.0) {
        return BT::NodeStatus::FAILURE;
    }
    if (std::abs(absolute_velocity_) < stationary_velocity_) {
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
}

// IsRegionClear
IsRegionClear::IsRegionClear(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("r1_max",             zone_params_.r1_max,             zone_params_.r1_max);
    pnh.param("r2_max",             zone_params_.r2_max,             zone_params_.r2_max);
    pnh.param("r3_max",             zone_params_.r3_max,             zone_params_.r3_max);
    pnh.param("central_half_angle", zone_params_.central_half_angle, zone_params_.central_half_angle);
    pnh.param("lateral_max_angle",  zone_params_.lateral_max_angle,  zone_params_.lateral_max_angle);
    pnh.param("data_timeout",       data_timeout_,                   1.0);
    pose_sub_ = nh_.subscribe("/uv_human/base_link_pose", 10, &IsRegionClear::poseCallback, this);
}

void IsRegionClear::poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    human_x_   = msg->pose.position.x;
    human_y_   = msg->pose.position.y;
    last_time_ = msg->header.stamp;
    has_data_  = true;
}

BT::NodeStatus IsRegionClear::tick() {
    std::string region_str;
    if (!getInput<std::string>("region", region_str)) {
        return BT::NodeStatus::FAILURE;
    }
    social_nav::Region query = social_nav::regionFromString(region_str);
    if (query == social_nav::Region::NONE) {
        return BT::NodeStatus::FAILURE;
    }
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!has_data_ || (ros::Time::now() - last_time_).toSec() > data_timeout_) {
        return BT::NodeStatus::SUCCESS;
    }
    social_nav::Region detected = social_nav::classifyPoint(human_x_, human_y_, zone_params_);
    return (detected != query) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ==========================================
// IsHumanOnSide
// ==========================================
IsHumanOnSide::IsHumanOnSide(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config) {
    pose_sub_ = nh_.subscribe("/uv_human/base_link_pose", 10, &IsHumanOnSide::poseCallback, this);
}

void IsHumanOnSide::poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    human_y_   = msg->pose.position.y;
    last_time_ = msg->header.stamp;
    has_data_  = true;
}

BT::NodeStatus IsHumanOnSide::tick() {
    std::string side;
    if (!getInput<std::string>("side", side)) return BT::NodeStatus::FAILURE;

    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!has_data_ || (ros::Time::now() - last_time_).toSec() > 1.0) {
        return BT::NodeStatus::FAILURE;
    }

    // Dead-band of 15cm to prevent flickering. Positive Y is Left, Negative Y is Right.
    if (side == "left" && human_y_ > 0.15) return BT::NodeStatus::SUCCESS;
    if (side == "right" && human_y_ < -0.15) return BT::NodeStatus::SUCCESS;
    
    return BT::NodeStatus::FAILURE;
}

// IsSideClear
IsSideClear::IsSideClear(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config) {
    ros::NodeHandle pnh("~");
    pnh.param("side_clearance", side_clearance_, 0.50);
    scan_sub_ = nh_.subscribe("/scan", 10, &IsSideClear::scanCallback, this);
}

void IsSideClear::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    last_scan_ = *msg;
    has_scan_  = true;
}

BT::NodeStatus IsSideClear::tick() {
    std::string side;
    if (!getInput<std::string>("side", side)) return BT::NodeStatus::FAILURE;

    std::lock_guard<std::mutex> lock(scan_mutex_);
    if (!has_scan_ || (ros::Time::now() - last_scan_.header.stamp).toSec() > 1.0) {
        ROS_WARN("[IsSideClear] Stale or missing laser data.");
        return BT::NodeStatus::FAILURE;
    }

    double min_dist = 999.0;
    for (size_t i = 0; i < last_scan_.ranges.size(); ++i) {
        double angle = last_scan_.angle_min + i * last_scan_.angle_increment;
        // Check Left (+30 to +90 deg) or Right (-90 to -30 deg)
        if ((side == "left" && angle >= 0.52 && angle <= 1.57) || 
            (side == "right" && angle >= -1.57 && angle <= -0.52)) {
            double r = last_scan_.ranges[i];
            if (std::isfinite(r) && r > last_scan_.range_min && r < last_scan_.range_max) {
                min_dist = std::min(min_dist, r);
            }
        }
    }

    return (min_dist > side_clearance_) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}