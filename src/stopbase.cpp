#include "social_navigation_bt/stopbase.h"

StopBase::StopBase(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config),
      ac_("move_base", true)
{
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
}

BT::NodeStatus StopBase::tick()
{
    if (ac_.isServerConnected()) {
        auto state = ac_.getState();
        if (state == actionlib::SimpleClientGoalState::ACTIVE ||
            state == actionlib::SimpleClientGoalState::PENDING) 
        {
            ROS_INFO("[StopBase] Cancelling active navigation goal.");
            ac_.cancelAllGoals();
        }
    }
    geometry_msgs::Twist stop_msg;
    stop_msg.linear.x = 0.0;
    stop_msg.linear.y = 0.0;
    stop_msg.linear.z = 0.0;
    stop_msg.angular.x = 0.0;
    stop_msg.angular.y = 0.0;
    stop_msg.angular.z = 0.0;
    cmd_vel_pub_.publish(stop_msg);

    return BT::NodeStatus::SUCCESS;
}