#include "social_navigation_bt/reversinarc.h"

ReverseInArc::ReverseInArc(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("arc_speed",         arc_speed_,        -0.15);
    pnh.param("arc_angular_rate",  arc_angular_rate_,  0.25);
    pnh.param("arc_distance",      arc_distance_,      0.30);
    pnh.param("arc_yaw_delta",     arc_yaw_delta_,     0.50);
    pnh.param("safety_clearance",  safety_clearance_,  0.35);

    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    scan_sub_    = nh_.subscribe("/scan", 10, &ReverseInArc::scanCallback, this);
    odom_sub_    = nh_.subscribe("/odom", 10, &ReverseInArc::odomCallback, this);
}

void ReverseInArc::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    last_scan_ = *msg;
    has_scan_  = true;
}

void ReverseInArc::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_x_   = msg->pose.pose.position.x;
    current_y_   = msg->pose.pose.position.y;
    current_yaw_ = tf2::getYaw(msg->pose.pose.orientation);
    has_odom_    = true;
}

double ReverseInArc::getMinRearDistance() {
    double min_dist = 999.0;
    for (size_t i = 0; i < last_scan_.ranges.size(); ++i) {
        const double angle = last_scan_.angle_min + i * last_scan_.angle_increment;
        if (std::abs(angle) > 2.356) {
            const double r = last_scan_.ranges[i];
            if (std::isfinite(r) && r > last_scan_.range_min && r < last_scan_.range_max)
                min_dist = std::min(min_dist, r);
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
    if (direction == "R_IV")      angular_sign_ = -1.0;
    else if (direction == "R_V")  angular_sign_ =  1.0;
    else {
        ROS_ERROR("[ReverseInArc] Unknown direction '%s'.", direction.c_str());
        return BT::NodeStatus::FAILURE;
    }

    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (!has_scan_) {
            ROS_WARN("[ReverseInArc] No laser scan yet – aborting.");
            return BT::NodeStatus::FAILURE;
        }
        if (getMinRearDistance() <= safety_clearance_) {
            ROS_WARN("[ReverseInArc] Rear obstacle too close (%.2f m) – not reversing.", getMinRearDistance());
            return BT::NodeStatus::SUCCESS;
        }
    }
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_odom_) {
            ROS_WARN("[ReverseInArc] No odometry yet – aborting.");
            return BT::NodeStatus::FAILURE;
        }
        start_x_   = current_x_;
        start_y_   = current_y_;
        start_yaw_ = current_yaw_;
    }

    ROS_INFO("[ReverseInArc] Starting arc toward %s.", direction.c_str());
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ReverseInArc::onRunning() {
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (getMinRearDistance() <= safety_clearance_) {
            publishStop();
            ROS_INFO("[ReverseInArc] Rear obstacle reached – stopping arc.");
            return BT::NodeStatus::SUCCESS;
        }
    }

    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        const double dx   = current_x_ - start_x_;
        const double dy   = current_y_ - start_y_;
        const double dist = std::sqrt(dx * dx + dy * dy);

        // Normalise
        double dyaw = current_yaw_ - start_yaw_;
        while (dyaw >  M_PI) dyaw -= 2.0 * M_PI;
        while (dyaw < -M_PI) dyaw += 2.0 * M_PI;

        if (dist >= arc_distance_ || std::abs(dyaw) >= arc_yaw_delta_) {
            publishStop();
            ROS_INFO("[ReverseInArc] Arc complete (dist=%.3f m, Δyaw=%.3f rad).", dist, dyaw);
            return BT::NodeStatus::SUCCESS;
        }
    }

    geometry_msgs::Twist cmd;
    cmd.linear.x  = arc_speed_;
    cmd.angular.z = angular_sign_ * arc_angular_rate_;
    cmd_vel_pub_.publish(cmd);
    return BT::NodeStatus::RUNNING;
}

void ReverseInArc::onHalted() {
    publishStop();
    ROS_INFO("[ReverseInArc] Halted – zeroing cmd_vel.");
}