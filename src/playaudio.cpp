#include "social_navigation_bt/playaudio.h"
#include <sound_play/SoundRequest.h>

PlayAudio::PlayAudio(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config),
      ac_("sound_play", true)
{
    ros::NodeHandle pnh("~");
    double vol = 1.0, timeout = 3.0;
    pnh.param("speech_volume",             vol,     1.0);
    pnh.param("soundplay_connect_timeout", timeout, 3.0);
    volume_ = static_cast<float>(vol);

    if (ac_.waitForServer(ros::Duration(timeout))) {
        ROS_INFO("[PlayAudio] Connected to sound_play action server.");
    }
}

BT::NodeStatus PlayAudio::onStart() {
    std::string message;
    if (!getInput<std::string>("message", message)) {
        return BT::NodeStatus::FAILURE;
    }
    if (!ac_.isServerConnected()) {
        return BT::NodeStatus::SUCCESS;
    }

    sound_play::SoundRequestGoal goal;
    goal.sound_request.sound   = sound_play::SoundRequest::SAY;
    goal.sound_request.command = sound_play::SoundRequest::PLAY_ONCE;
    goal.sound_request.volume  = volume_;
    goal.sound_request.arg     = message;
    goal.sound_request.arg2    = "";
    ac_.sendGoal(goal);

    ROS_INFO("[PlayAudio] Speech dispatched: \"%s\"", message.c_str());
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus PlayAudio::onRunning() {
    auto state = ac_.getState();
    if (state == actionlib::SimpleClientGoalState::SUCCEEDED ||
        state == actionlib::SimpleClientGoalState::PREEMPTED ||
        state == actionlib::SimpleClientGoalState::ABORTED)
    {
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
}

void PlayAudio::onHalted() {
    ac_.cancelGoal();
    ROS_DEBUG("[PlayAudio] Goal cancelled.");
}