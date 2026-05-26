#ifndef MOVESTRAIGHTBACK_H
#define MOVESTRAIGHTBACK_H

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <mutex>
#include <cmath>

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
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    double getMinRearDistance();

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
    bool       has_odom_   = false;
    double     start_x_    = 0.0;
    double     start_y_    = 0.0;
    double     current_x_  = 0.0;
    double     current_y_  = 0.0;

    double back_distance_    = 0.25;   // metres to travel
    double back_speed_       = -0.10;  // m/s (negative = backward)
    double safety_clearance_ = 0.35;   // metres
};

#endif