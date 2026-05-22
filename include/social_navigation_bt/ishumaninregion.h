#pragma once

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/PoseStamped.h>
#include <mutex>
#include "social_navigation_bt/zone_geometry.h"

class IsHumanInRegion : public BT::ConditionNode {
public:
    IsHumanInRegion(const std::string& name, const BT::NodeConfig& config);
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