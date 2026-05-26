#include "social_navigation_bt/rotateinplace.h"

RotateInPlace::RotateInPlace(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("rotate_speed",      rotate_speed_,      0.30);
    pnh.param("rotate_yaw_target", rotate_yaw_target_, M_PI / 4.0);

    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    odom_sub_    = nh_.subscribe("/odom", 10, &RotateInPlace::odomCallback, this);
}

void RotateInPlace::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_yaw_ = tf2::getYaw(msg->pose.pose.orientation);
    has_odom_    = true;
}

void RotateInPlace::publishStop() {
    cmd_vel_pub_.publish(geometry_msgs::Twist());
}

BT::NodeStatus RotateInPlace::onStart() {
    std::string target;
    if (!getInput<std::string>("target", target)) {
        return BT::NodeStatus::FAILURE;
    }
    if (target == "R_IV")      angular_sign_ =  1.0;
    else if (target == "R_V")  angular_sign_ = -1.0;
    else {
        ROS_ERROR("[RotateInPlace] Unknown target '%s'.", target.c_str());
        return BT::NodeStatus::FAILURE;
    }

    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_odom_) {
            ROS_WARN("[RotateInPlace] No odometry yet – aborting.");
            return BT::NodeStatus::FAILURE;
        }
        start_yaw_ = current_yaw_;
    }

    ROS_INFO("[RotateInPlace] Rotating to face %s (target Δyaw=%.2f rad).",
             target.c_str(), rotate_yaw_target_);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus RotateInPlace::onRunning() {
    std::lock_guard<std::mutex> lock(odom_mutex_);

    // Normalise
    double dyaw = current_yaw_ - start_yaw_;
    while (dyaw >  M_PI) dyaw -= 2.0 * M_PI;
    while (dyaw < -M_PI) dyaw += 2.0 * M_PI;

    if (std::abs(dyaw) >= rotate_yaw_target_) {
        publishStop();
        ROS_INFO("[RotateInPlace] Rotation complete (Δyaw=%.3f rad).", dyaw);
        return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::Twist cmd;
    cmd.angular.z = angular_sign_ * rotate_speed_;
    cmd_vel_pub_.publish(cmd);
    return BT::NodeStatus::RUNNING;
}

void RotateInPlace::onHalted() {
    publishStop();
    ROS_INFO("[RotateInPlace] Halted – zeroing cmd_vel.");
}