#include "social_navigation_bt/ishumanapproaching.h"

IsHumanApproaching::IsHumanApproaching(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config) {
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

    if (absolute_velocity_ < approach_velocity_threshold_) {
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::FAILURE;
}