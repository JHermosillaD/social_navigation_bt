#ifndef ISHUMANAPPROACHING_H
#define ISHUMANAPPROACHING_H

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/TwistStamped.h>
#include <mutex>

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

    double approach_velocity_threshold_ = -0.15;
};

#endif