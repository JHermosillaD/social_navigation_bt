#pragma once
#include <behaviortree_cpp/behavior_tree.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>

class NavigateToGoal : public BT::StatefulActionNode {
public:
    NavigateToGoal(const std::string& name, const BT::NodeConfig& config)
        : BT::StatefulActionNode(name, config),
          ac_("move_base", true)
    {
        ros::NodeHandle nh;
        goal_sub_ = nh.subscribe("/move_base_simple/goal", 1, &NavigateToGoal::goalCallback, this);

        if (!ac_.waitForServer(ros::Duration(5.0)))
            ROS_WARN("[NavigateToGoal] move_base not available yet.");
    }

    static BT::PortsList providedPorts() { return {}; }

    BT::NodeStatus onStart() override {
        if (!has_goal_) {
            ROS_INFO_THROTTLE(5.0, "[NavigateToGoal] Waiting for a navigation goal...");
            return BT::NodeStatus::RUNNING;
        }
        sendCurrentGoal();
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        if (!has_goal_) return BT::NodeStatus::RUNNING;

        auto state = ac_.getState();
        if (state == actionlib::SimpleClientGoalState::SUCCEEDED) {
            ROS_INFO("[NavigateToGoal] Goal reached.");
            has_goal_ = false;
            return BT::NodeStatus::SUCCESS;
        }
        if (state == actionlib::SimpleClientGoalState::ABORTED ||
            state == actionlib::SimpleClientGoalState::REJECTED) {
            ROS_WARN("[NavigateToGoal] Goal failed: %s", state.getText().c_str());
            has_goal_ = false;
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        ac_.cancelGoal();
        ROS_INFO("[NavigateToGoal] Navigation paused (human detected).");
    }

private:
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_goal_.target_pose = *msg;
        has_goal_ = true;
        ROS_INFO("[NavigateToGoal] New goal received.");
    }

    void sendCurrentGoal() {
        current_goal_.target_pose.header.stamp = ros::Time::now();
        ac_.sendGoal(current_goal_);
        ROS_INFO("[NavigateToGoal] Sending goal to move_base.");
    }

    using MoveBaseClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;

    MoveBaseClient               ac_;
    ros::Subscriber              goal_sub_;
    move_base_msgs::MoveBaseGoal current_goal_;
    bool                         has_goal_ = false;
};