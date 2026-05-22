#pragma once

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <actionlib/client/simple_action_client.h>
#include <sound_play/SoundRequestAction.h>

class PlayAudio : public BT::StatefulActionNode {
public:
    PlayAudio(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::InputPort<std::string>("message") };
    }
    BT::NodeStatus onStart()   override;
    BT::NodeStatus onRunning() override;
    void           onHalted()  override;

private:
    using SoundClient = actionlib::SimpleActionClient<sound_play::SoundRequestAction>;

    ros::NodeHandle nh_;
    SoundClient     ac_;
    float volume_ = 1.0f;
};