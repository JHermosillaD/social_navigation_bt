#pragma once

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <mutex>
#include <cmath>

class ReverseInArc : public BT::StatefulActionNode {
public:
    ReverseInArc(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::InputPort<std::string>("direction") };
    }
    BT::NodeStatus onStart()   override;
    BT::NodeStatus onRunning() override;
    void           onHalted()  override;

private:
    void   scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg);
    void   odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    double getMinRearDistance();
    void   publishStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber scan_sub_;
    ros::Subscriber odom_sub_;

    // laser
    std::mutex             scan_mutex_;
    sensor_msgs::LaserScan last_scan_;
    bool has_scan_ = false;

    // odometry
    std::mutex odom_mutex_;
    bool   has_odom_    = false;
    double start_yaw_   = 0.0;
    double current_yaw_ = 0.0;
    double start_x_     = 0.0;
    double start_y_     = 0.0;
    double current_x_   = 0.0;
    double current_y_   = 0.0;

    double angular_sign_    = 0.0;
    double arc_speed_       = -0.15;
    double arc_angular_rate_ = 0.25;
    double arc_distance_    = 0.30;   // metres of linear travel to complete the arc
    double arc_yaw_delta_   = 0.50;   // radians of heading change to complete the arc
    double safety_clearance_ = 0.35;
};