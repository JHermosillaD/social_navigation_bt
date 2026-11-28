#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/PoseStamped.h>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <mutex>

#include "social_navigation_bt/actions.h"
#include "social_navigation_bt/conditions.h"

class PTUManager {
public:
    PTUManager(ros::NodeHandle& nh, double timeout = 1.0)
        : data_timeout_(timeout)
    {
        pose_sub_  = nh.subscribe("/uv_human/base_link_pose", 10, &PTUManager::poseCallback, this);
        ptu_pub_   = nh.advertise<std_msgs::Bool>("/ptu/tracking_state", 1, true);
        ptu_active_ = false;
        publishState(false);
    }

    ~PTUManager() {
        publishState(false);
        ROS_INFO("[PTUManager] Head tracking DISABLED on shutdown.");
    }

    void update() {
        std::lock_guard<std::mutex> lock(mutex_);
        bool human_visible = has_data_ && (ros::Time::now() - last_time_).toSec() <= data_timeout_;

        if (human_visible != ptu_active_) {
            ptu_active_ = human_visible;
            publishState(ptu_active_);
            ROS_INFO("[PTUManager] Head tracking %s.", ptu_active_ ? "ENABLED" : "DISABLED");
        }
    }

    void disable() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ptu_active_) {
            ptu_active_ = false;
            publishState(false);
            ROS_INFO("[PTUManager] Head tracking DISABLED on shutdown.");
        }
    }

private:
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        last_time_ = msg->header.stamp;
        has_data_  = true;
    }

    void publishState(bool enable) {
        std_msgs::Bool msg;
        msg.data = enable;
        ptu_pub_.publish(msg);
    }

    ros::Subscriber pose_sub_;
    ros::Publisher  ptu_pub_;
    std::mutex      mutex_;

    bool      has_data_   = false;
    bool      ptu_active_ = false;
    ros::Time last_time_;
    double    data_timeout_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "social_nav_bt_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    BT::BehaviorTreeFactory factory;

    // Conditions
    factory.registerNodeType<IsHumanInRegion>("IsHumanInRegion");
    factory.registerNodeType<IsRegionClear>("IsRegionClear");
    factory.registerNodeType<IsHumanStill>("IsHumanStill");
    factory.registerNodeType<IsHumanApproaching>("IsHumanApproaching");
    factory.registerNodeType<IsAnyHumanPresent>("IsAnyHumanPresent");
    factory.registerNodeType<IsHumanOnSide>("IsHumanOnSide");
    factory.registerNodeType<IsSideClear>("IsSideClear");
    
    // Actions
    factory.registerNodeType<StopBase>("StopBase");
    factory.registerNodeType<MoveStraightBack>("MoveStraightBack");
    factory.registerNodeType<MoveStraightForward>("MoveStraightForward");
    factory.registerNodeType<ForwardInArc>("ForwardInArc");
    factory.registerNodeType<ReverseInArc>("ReverseInArc");
    factory.registerNodeType<RotateInPlace>("RotateInPlace");
    factory.registerNodeType<DriveStraightConstant>("DriveStraightConstant");
    factory.registerNodeType<PlayAudio>("PlayAudio");
    factory.registerNodeType<NavigateToGoal>("NavigateToGoal");
    factory.registerNodeType<DisablePTU>("DisablePTU");

    BT::ReactiveFallback::EnableException(false);
    std::string xml_path;
    if (!pnh.getParam("tree_path", xml_path)) {
        ROS_ERROR("[social_nav_bt] Required param '~tree_path' not set. Exiting.");
        return 1;
    }

    auto blackboard = BT::Blackboard::create();
    blackboard->set("mission_dist", 4.0);

    BT::Tree tree;
    try {
        tree = factory.createTreeFromFile(xml_path, blackboard);
    } catch (const std::exception& e) {
        ROS_ERROR("[social_nav_bt] Failed to load BT from '%s': %s", xml_path.c_str(), e.what());
        return 1;
    }

    BT::StdCoutLogger logger(tree);
    logger.enableTransitionToIdle(false);

    double ptu_timeout = 1.0;
    pnh.param("ptu_data_timeout", ptu_timeout, 1.0);
    PTUManager ptu_manager(nh, ptu_timeout);

    double tick_rate = 10.0;
    pnh.param("tick_rate_hz", tick_rate, 10.0);
    ros::Rate loop_rate(tick_rate);

    ROS_INFO("[social_nav_bt] Waiting for initial /scan and /odom messages...");
    ros::topic::waitForMessage<sensor_msgs::LaserScan>("/scan", nh);
    ros::topic::waitForMessage<nav_msgs::Odometry>("/odom", nh);
    ROS_INFO("[social_nav_bt] Sensors active. Social navigation BT running at %.0f Hz.", tick_rate);

    while (ros::ok()) {
        ros::spinOnce();
        ptu_manager.update();
        tree.tickOnce();
        loop_rate.sleep();
    }

    tree.haltTree();
    ptu_manager.disable();
    return 0;
}