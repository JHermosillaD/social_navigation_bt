#ifndef STOPBASE_H
#define STOPBASE_H

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/Twist.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>

class StopBase : public BT::SyncActionNode
{
public:
    StopBase(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override;

private:
    ros::NodeHandle nh_;
    ros::Publisher cmd_vel_pub_;
    actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> ac_;
};

#endif