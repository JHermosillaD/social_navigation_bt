#include "social_navigation_bt/movestraightback.h"

MoveStraightBack::MoveStraightBack(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("back_distance",    back_distance_,    0.25);
    pnh.param("back_speed",       back_speed_,      -0.10);
    pnh.param("safety_clearance", safety_clearance_, 0.35);

    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    scan_sub_    = nh_.subscribe("/scan", 10, &MoveStraightBack::scanCallback, this);
    odom_sub_    = nh_.subscribe("/odom", 10, &MoveStraightBack::odomCallback, this);
}

void MoveStraightBack::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(scan_mutex_);
    last_scan_ = *msg;
    has_scan_  = true;
}

void MoveStraightBack::odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;
    has_odom_  = true;
}

double MoveStraightBack::getMinRearDistance()
{
    double min_dist = 999.0;
    for (size_t i = 0; i < last_scan_.ranges.size(); ++i) {
        const double angle = last_scan_.angle_min + i * last_scan_.angle_increment;
        if (std::abs(angle) > 2.356) {          // rear ±135 °
            const double r = last_scan_.ranges[i];
            if (std::isfinite(r) && r > last_scan_.range_min && r < last_scan_.range_max)
                min_dist = std::min(min_dist, r);
        }
    }
    return min_dist;
}

BT::NodeStatus MoveStraightBack::onStart()
{
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (!has_scan_) {
            ROS_WARN("[MoveStraightBack] No laser scan yet – aborting.");
            return BT::NodeStatus::FAILURE;
        }
        if (getMinRearDistance() <= safety_clearance_) {
            ROS_WARN("[MoveStraightBack] Rear obstacle at %.2f m – skipping.", getMinRearDistance());
            return BT::NodeStatus::SUCCESS;
        }
    }
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_odom_) {
            ROS_WARN("[MoveStraightBack] No odometry yet – aborting.");
            return BT::NodeStatus::FAILURE;
        }
        start_x_ = current_x_;
        start_y_ = current_y_;
    }

    ROS_INFO("[MoveStraightBack] Starting: target distance %.2f m.", back_distance_);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus MoveStraightBack::onRunning()
{
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (getMinRearDistance() <= safety_clearance_) {
            cmd_vel_pub_.publish(geometry_msgs::Twist());
            ROS_INFO("[MoveStraightBack] Rear obstacle reached – stopping.");
            return BT::NodeStatus::SUCCESS;
        }
    }

    double travelled = 0.0;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        const double dx = current_x_ - start_x_;
        const double dy = current_y_ - start_y_;
        travelled = std::sqrt(dx * dx + dy * dy);
    }

    if (travelled >= back_distance_) {
        cmd_vel_pub_.publish(geometry_msgs::Twist());
        ROS_INFO("[MoveStraightBack] Target distance reached (%.3f m).", travelled);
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
    ROS_INFO("[MoveStraightBack] Halted – zeroing cmd_vel.");
}