#pragma once

#include <ros/ros.h>
#include <behaviortree_cpp/behavior_tree.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud.h> // ADDED FOR SONAR
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <mutex>
#include <memory>
#include <cmath>
#include <sound_play/SoundRequestAction.h>
#include "social_navigation_bt/utils.h"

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

class MoveStraightBack : public BT::StatefulActionNode
{
public:
    MoveStraightBack(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::OutputPort<double>("actual_dist") }; // EXPORT DISTANCE
    }
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;
private:
    void sonarCallback(const sensor_msgs::PointCloud::ConstPtr& msg); // SWITCHED TO SONAR
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    double getMinRearDistance();
    void drainAndStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber sonar_sub_;
    ros::Subscriber odom_sub_;

    std::mutex              sonar_mutex_;
    sensor_msgs::PointCloud last_sonar_;
    bool has_sonar_ = false;

    std::mutex odom_mutex_;
    bool       has_odom_   = false;
    double     start_x_    = 0.0;
    double     start_y_    = 0.0;
    double     current_x_  = 0.0;
    double     current_y_  = 0.0;

    double back_distance_    = 0.25;
    double back_speed_       = -0.10;
    double safety_clearance_ = 0.35;
    VelocityRamp ramp_;
};

class MoveStraightForward : public BT::StatefulActionNode
{
public:
    MoveStraightForward(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { BT::InputPort<double>("target_dist") }; // IMPORT DISTANCE
    }
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;
private:
    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg);
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    double getMinFrontDistance();
    void drainAndStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber scan_sub_;
    ros::Subscriber odom_sub_;

    std::mutex             scan_mutex_;
    sensor_msgs::LaserScan last_scan_;
    bool has_scan_ = false;

    std::mutex odom_mutex_;
    bool       has_odom_   = false;
    double     start_x_    = 0.0;
    double     start_y_    = 0.0;
    double     current_x_  = 0.0;
    double     current_y_  = 0.0;

    double forward_distance_ = 0.25;  
    double forward_speed_    = 0.10;
    double safety_clearance_ = 0.35;   
    VelocityRamp ramp_;
};

class ForwardInArc : public BT::StatefulActionNode {
public:
    ForwardInArc(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return { 
            BT::InputPort<std::string>("direction"),
            BT::InputPort<double>("target_dist"),
            BT::InputPort<double>("target_yaw")
        };
    }
    BT::NodeStatus onStart()   override;
    BT::NodeStatus onRunning() override;
    void           onHalted()  override;
private:
    void   scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg);
    void   odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    double getMinFrontDistance();
    void   drainAndStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber scan_sub_;
    ros::Subscriber odom_sub_;

    std::mutex             scan_mutex_;
    sensor_msgs::LaserScan last_scan_;
    bool has_scan_ = false;

    std::mutex odom_mutex_;
    bool   has_odom_    = false;
    double start_yaw_   = 0.0;
    double current_yaw_ = 0.0;
    double start_x_     = 0.0;
    double start_y_     = 0.0;
    double current_x_   = 0.0;
    double current_y_   = 0.0;

    double angular_sign_     = 0.0;
    double arc_speed_        = 0.30;
    double arc_angular_rate_ = 0.25;
    double arc_distance_     = 0.30;   
    double arc_yaw_delta_    = 0.50;   
    double safety_clearance_ = 0.35;
    VelocityRamp ramp_;
};

class ReverseInArc : public BT::StatefulActionNode {
public:
    ReverseInArc(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<std::string>("direction"),
            BT::OutputPort<double>("actual_dist"),
            BT::OutputPort<double>("actual_yaw"),
            BT::OutputPort<double>("signed_yaw")
        };
    }
    BT::NodeStatus onStart()   override;
    BT::NodeStatus onRunning() override;
    void           onHalted()  override;
private:
    void   sonarCallback(const sensor_msgs::PointCloud::ConstPtr& msg); // SONAR
    void   odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    double getMinRearDistance();
    void   drainAndStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber sonar_sub_;
    ros::Subscriber odom_sub_;

    std::mutex              sonar_mutex_;
    sensor_msgs::PointCloud last_sonar_;
    bool has_sonar_ = false;

    std::mutex odom_mutex_;
    bool   has_odom_    = false;
    double start_yaw_   = 0.0;
    double current_yaw_ = 0.0;
    double start_x_     = 0.0;
    double start_y_     = 0.0;
    double current_x_   = 0.0;
    double current_y_   = 0.0;

    double angular_sign_    = 0.0;
    double arc_speed_       = -0.15;
    double arc_angular_rate_ = 0.25;
    double arc_distance_    = 0.30;   
    double arc_yaw_delta_   = 0.50;   
    double safety_clearance_ = 0.35;
    VelocityRamp ramp_;
};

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
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void publishStop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber odom_sub_;
    std::mutex odom_mutex_;
    bool   has_odom_    = false;
    double start_yaw_   = 0.0;
    double current_yaw_ = 0.0;
    double angular_sign_   = 0.0;
    double rotate_speed_   = 0.30;
    double rotate_yaw_target_ = M_PI / 4.0;
};

class DriveStraightConstant : public BT::StatefulActionNode
{
public:
    DriveStraightConstant(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<double>("speed", 0.2, "Constant forward linear velocity"),
            BT::BidirectionalPort<double>("remaining_distance", "Tracks leftover mission distance")
        };
    }
    BT::NodeStatus onStart()   override;
    BT::NodeStatus onRunning() override;
    void           onHalted()  override;
private:
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg);
    double getMinFrontDistance();
    void cmdVelTimerCb(const ros::TimerEvent&);
    void publishVelocity(double vx);
    void stop();

    ros::NodeHandle nh_;
    ros::Publisher  cmd_vel_pub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber scan_sub_;
    ros::Timer      cmd_timer_;

    double speed_    = 0.2;
    double distance_ = 0.0;
    double safety_clearance_ = 0.40;

    mutable std::mutex odom_mutex_;
    double start_x_    = 0.0;
    double start_y_    = 0.0;
    double current_x_  = 0.0;
    double current_y_  = 0.0;
    bool   odom_ready_ = false;
    bool is_running_ = false;

    double initial_yaw_     = 0.0;
    double current_yaw_     = 0.0;
    bool   has_initial_yaw_ = false;

    std::mutex scan_mutex_;
    sensor_msgs::LaserScan last_scan_;
    bool has_scan_ = false;
};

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
        if (!has_goal_) return BT::NodeStatus::RUNNING;
        sendCurrentGoal();
        return BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus onRunning() override {
        if (!has_goal_) return BT::NodeStatus::RUNNING;
        auto state = ac_.getState();
        if (state == actionlib::SimpleClientGoalState::SUCCEEDED) {
            has_goal_ = false;
            return BT::NodeStatus::SUCCESS;
        }
        if (state == actionlib::SimpleClientGoalState::ABORTED || state == actionlib::SimpleClientGoalState::REJECTED) {
            has_goal_ = false;
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override { ac_.cancelGoal(); }
private:
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_goal_.target_pose = *msg;
        has_goal_ = true;
    }
    void sendCurrentGoal() {
        current_goal_.target_pose.header.stamp = ros::Time::now();
        ac_.sendGoal(current_goal_);
    }
    using MoveBaseClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;
    MoveBaseClient               ac_;
    ros::Subscriber              goal_sub_;
    move_base_msgs::MoveBaseGoal current_goal_;
    bool                         has_goal_ = false;
};

class DisablePTU : public BT::SyncActionNode {
public:
    DisablePTU(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override;
};