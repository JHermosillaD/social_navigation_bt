#pragma once

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/Twist.h>
#include <mutex>

class RotateInPlace : public BT::StatefulActionNode {
public:
    RotateInPlace(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::InputPort<std::string>("target") };
    }
    BT::NodeStatus onStart()   override;
    BT::NodeStatus onRunning() override;
    void           onHalted()  override;

private:
    void publishStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Time start_time_;
    double    angular_sign_ = 0.0;
    double rotate_speed_    = 0.30;
    double rotate_duration_ = 3.0;
};
