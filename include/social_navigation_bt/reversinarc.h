#pragma once

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <mutex>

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
    double getMinRearDistance();
    void   publishStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber scan_sub_;

    std::mutex             scan_mutex_;
    sensor_msgs::LaserScan last_scan_;
    bool has_scan_ = false;

    ros::Time start_time_;
    double    angular_sign_  = 0.0;
    double arc_speed_        = -0.15;
    double arc_angular_rate_ =  0.25;
    double arc_duration_     =  2.0;
    double safety_clearance_ =  0.35;
};