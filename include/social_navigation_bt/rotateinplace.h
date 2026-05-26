#pragma once

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <tf2/utils.h>
#include <mutex>
#include <cmath>

class RotateInPlace : public BT::StatefulActionNode {
public:
    RotateInPlace(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::InputPort<std::string>("target") };
    }
    BT::NodeStatus onStart()   override;
    BT::NodeStatus onRunning() override;
    void           onHalted()  override;

private:
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void publishStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber odom_sub_;

    std::mutex odom_mutex_;
    bool   has_odom_    = false;
    double start_yaw_   = 0.0;
    double current_yaw_ = 0.0;

    double angular_sign_   = 0.0;
    double rotate_speed_   = 0.30;   // rad/s
    double rotate_yaw_target_ = M_PI / 4.0;  // 45 ° by default; override via ROS param
};