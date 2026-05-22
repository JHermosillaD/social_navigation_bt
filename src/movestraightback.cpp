#include "social_navigation_bt/movestraightback.h"
#include <cmath>

MoveStraightBack::MoveStraightBack(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
{
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    scan_sub_ = nh_.subscribe("/scan", 10, &MoveStraightBack::scanCallback, this);
}

void MoveStraightBack::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(scan_mutex_);
    last_scan_ = *msg;
    has_scan_ = true;
}

double MoveStraightBack::getMinRearDistance()
{
    double min_dist = 999.0;
    for (size_t i = 0; i < last_scan_.ranges.size(); ++i) {
        double angle = last_scan_.angle_min + i * last_scan_.angle_increment;
        if (angle > 2.356 || angle < -2.356) {
            double r = last_scan_.ranges[i];
            if (r > last_scan_.range_min && r < last_scan_.range_max && !std::isnan(r) && !std::isinf(r)) {
                if (r < min_dist) {
                    min_dist = r;
                }
            }
        }
    }
    return min_dist;
}

BT::NodeStatus MoveStraightBack::onStart()
{
    std::lock_guard<std::mutex> lock(scan_mutex_);

    if (!has_scan_) {
        return BT::NodeStatus::FAILURE;
    }

    double rear_clearance = getMinRearDistance();
    if (rear_clearance <= safety_clearance_) {
        return BT::NodeStatus::SUCCESS;
    }

    maneuver_duration_ = back_distance_ / std::abs(back_speed_);
    start_time_ = ros::Time::now();

    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus MoveStraightBack::onRunning()
{
    std::lock_guard<std::mutex> lock(scan_mutex_);
    
    double rear_clearance = getMinRearDistance();

    if (rear_clearance <= safety_clearance_) {
        cmd_vel_pub_.publish(geometry_msgs::Twist());
        return BT::NodeStatus::SUCCESS; 
    }

    if ((ros::Time::now() - start_time_).toSec() >= maneuver_duration_) {
        cmd_vel_pub_.publish(geometry_msgs::Twist());
        return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::Twist cmd;
    cmd.linear.x = back_speed_;
    cmd_vel_pub_.publish(cmd);

    return BT::NodeStatus::RUNNING;
}

void MoveStraightBack::onHalted()
{
    cmd_vel_pub_.publish(geometry_msgs::Twist());
}