#include "social_navigation_bt/reversinarc.h"
#include <cmath>

ReverseInArc::ReverseInArc(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("arc_speed",        arc_speed_,        -0.15);
    pnh.param("arc_angular_rate", arc_angular_rate_,  0.25);
    pnh.param("arc_duration",     arc_duration_,      2.0);
    pnh.param("safety_clearance", safety_clearance_,  0.35);

    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    scan_sub_    = nh_.subscribe("/scan", 10, &ReverseInArc::scanCallback, this);
}

void ReverseInArc::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    last_scan_ = *msg;
    has_scan_  = true;
}

double ReverseInArc::getMinRearDistance() {
    double min_dist = 999.0;
    for (size_t i = 0; i < last_scan_.ranges.size(); ++i) {
        double angle = last_scan_.angle_min + i * last_scan_.angle_increment;
        if (std::abs(angle) > 2.356) {
            double r = last_scan_.ranges[i];
            if (r > last_scan_.range_min && r < last_scan_.range_max && std::isfinite(r)) {
                min_dist = std::min(min_dist, r);
            }
        }
    }
    return min_dist;
}

void ReverseInArc::publishStop() {
    cmd_vel_pub_.publish(geometry_msgs::Twist());
}

BT::NodeStatus ReverseInArc::onStart() {
    std::string direction;
    if (!getInput<std::string>("direction", direction)) {
        ROS_ERROR("[ReverseInArc] Missing required input port 'direction'.");
        return BT::NodeStatus::FAILURE;
    }

    if (direction == "R_IV") {
        angular_sign_ = -1.0;
    } else if (direction == "R_V") {
        angular_sign_ =  1.0;
    } else {
        return BT::NodeStatus::FAILURE;
    }

    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (!has_scan_) {
            return BT::NodeStatus::FAILURE;
        }
        if (getMinRearDistance() <= safety_clearance_) {
            ROS_WARN("[ReverseInArc] Rear obstacle too close (%.2f m) - not reversing.", getMinRearDistance());
            return BT::NodeStatus::SUCCESS;
        }
    }

    start_time_ = ros::Time::now();
    ROS_INFO("[ReverseInArc] Starting arc toward %s.", direction.c_str());
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ReverseInArc::onRunning() {
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (getMinRearDistance() <= safety_clearance_) {
            publishStop();
            ROS_INFO("[ReverseInArc] Rear obstacle reached - stopping arc.");
            return BT::NodeStatus::SUCCESS;
        }
    }

    if ((ros::Time::now() - start_time_).toSec() >= arc_duration_) {
        publishStop();
        ROS_INFO("[ReverseInArc] Arc maneuver complete.");
        return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::Twist cmd;
    cmd.linear.x  = arc_speed_;
    cmd.angular.z = angular_sign_ * arc_angular_rate_;
    cmd_vel_pub_.publish(cmd);
    return BT::NodeStatus::RUNNING;
}

void ReverseInArc::onHalted() {
    publishStop();
    ROS_INFO("[ReverseInArc] Halted - zeroing cmd_vel.");
}