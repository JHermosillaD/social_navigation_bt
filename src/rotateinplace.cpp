#include "social_navigation_bt/rotateinplace.h"

RotateInPlace::RotateInPlace(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("rotate_speed",    rotate_speed_,    0.30);
    pnh.param("rotate_duration", rotate_duration_, 3.0);
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
}

void RotateInPlace::publishStop() {
    cmd_vel_pub_.publish(geometry_msgs::Twist());
}

BT::NodeStatus RotateInPlace::onStart() {
    std::string target;
    if (!getInput<std::string>("target", target)) {
        return BT::NodeStatus::FAILURE;
    }

    if (target == "R_IV") {
        angular_sign_ =  1.0;
    } else if (target == "R_V") {
        angular_sign_ = -1.0;
    } else {
        return BT::NodeStatus::FAILURE;
    }

    start_time_ = ros::Time::now();
    ROS_INFO("[RotateInPlace] Rotating to face %s.", target.c_str());
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus RotateInPlace::onRunning() {
    if ((ros::Time::now() - start_time_).toSec() >= rotate_duration_) {
        publishStop();
        ROS_INFO("[RotateInPlace] Rotation complete.");
        return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::Twist cmd;
    cmd.angular.z = angular_sign_ * rotate_speed_;
    cmd_vel_pub_.publish(cmd);
    return BT::NodeStatus::RUNNING;
}

void RotateInPlace::onHalted() {
    publishStop();
    ROS_INFO("[RotateInPlace] Halted - zeroing cmd_vel.");
}