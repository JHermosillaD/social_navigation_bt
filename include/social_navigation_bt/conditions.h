#pragma once

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/LaserScan.h>
#include <mutex>
#include "social_navigation_bt/utils.h"

class IsAnyHumanPresent : public BT::ConditionNode {
public:
    IsAnyHumanPresent(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override;
private:
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    std::mutex      pose_mutex_;
    bool      has_data_  = false;
    double    human_x_   = 0.0;
    double    human_y_   = 0.0;
    ros::Time last_time_;
    social_nav::ZoneParams zone_params_;
    double data_timeout_ = 1.0;
};

class IsHumanApproaching : public BT::ConditionNode {
public:
    IsHumanApproaching(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override;
private:
    void velCallback(const geometry_msgs::TwistStamped::ConstPtr& msg);
    ros::NodeHandle nh_;
    ros::Subscriber vel_sub_;
    std::mutex      vel_mutex_;
    bool      has_data_          = false;
    double    absolute_velocity_ = 0.0;
    ros::Time last_time_;
    double approach_velocity_ = -0.05;
};

class IsHumanInRegion : public BT::ConditionNode {
public:
    IsHumanInRegion(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { 
            BT::InputPort<std::string>("region"),
            BT::InputPort<double>("frame_yaw")
        };
    }
    BT::NodeStatus tick() override;
private:
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    std::mutex      pose_mutex_;
    bool      has_data_  = false;
    double    human_x_   = 0.0;
    double    human_y_   = 0.0;
    ros::Time last_time_;
    social_nav::ZoneParams zone_params_;
    double data_timeout_ = 1.0;
};

class IsHumanStill : public BT::ConditionNode {
public:
    IsHumanStill(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override;
private:
    void velCallback(const geometry_msgs::TwistStamped::ConstPtr& msg);
    ros::NodeHandle nh_;
    ros::Subscriber vel_sub_;
    std::mutex      vel_mutex_;
    bool      has_data_          = false;
    double    absolute_velocity_ = 0.0;
    ros::Time last_time_;
    double stationary_velocity_ = 0.3;
};

class IsRegionClear : public BT::ConditionNode {
public:
    IsRegionClear(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::InputPort<std::string>("region") };
    }
    BT::NodeStatus tick() override;
private:
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    std::mutex      pose_mutex_;
    bool      has_data_  = false;
    double    human_x_   = 0.0;
    double    human_y_   = 0.0;
    ros::Time last_time_;
    social_nav::ZoneParams zone_params_;
    double data_timeout_ = 1.0;
};

// ADDED: Checks if human is biased to the left or right
class IsHumanOnSide : public BT::ConditionNode {
public:
    IsHumanOnSide(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::InputPort<std::string>("side") };
    }
    BT::NodeStatus tick() override;
private:
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    std::mutex      pose_mutex_;
    bool      has_data_  = false;
    double    human_y_   = 0.0;
    ros::Time last_time_;
};

// ADDED: Uses the laser to check if the hallway sides are clear of walls/obstacles
class IsSideClear : public BT::ConditionNode {
public:
    IsSideClear(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::InputPort<std::string>("side") };
    }
    BT::NodeStatus tick() override;
private:
    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg);
    ros::NodeHandle nh_;
    ros::Subscriber scan_sub_;
    std::mutex             scan_mutex_;
    sensor_msgs::LaserScan last_scan_;
    bool has_scan_ = false;
    double side_clearance_ = 0.50;
};