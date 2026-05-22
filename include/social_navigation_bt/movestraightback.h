#ifndef MOVESTRAIGHTBACK_H
#define MOVESTRAIGHTBACK_H

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <mutex>

class MoveStraightBack : public BT::StatefulActionNode
{
public:
    MoveStraightBack(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg);
    double getMinRearDistance();

    ros::NodeHandle nh_;
    ros::Publisher cmd_vel_pub_;
    ros::Subscriber scan_sub_;

    std::mutex scan_mutex_;
    sensor_msgs::LaserScan last_scan_;
    bool has_scan_ = false;

    ros::Time start_time_;
    double maneuver_duration_ = 0.0;
    double back_distance_     = 0.25;
    double back_speed_        = -0.10;  
    double safety_clearance_  = 0.35; 
};

#endif