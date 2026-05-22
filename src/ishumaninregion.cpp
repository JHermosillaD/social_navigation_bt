#include "social_navigation_bt/ishumaninregion.h"

IsHumanInRegion::IsHumanInRegion(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config)
{
    ros::NodeHandle pnh("~");
    pnh.param("r1_max",             zone_params_.r1_max,             0.50);
    pnh.param("r2_max",             zone_params_.r2_max,             1.20);
    pnh.param("r3_max",             zone_params_.r3_max,             3.00);
    pnh.param("central_half_angle", zone_params_.central_half_angle, M_PI / 6.0);
    pnh.param("lateral_max_angle",  zone_params_.lateral_max_angle,  M_PI / 2.0);
    pnh.param("data_timeout",       data_timeout_,                   1.0);

    pose_sub_ = nh_.subscribe("/uv_human/base_link_pose", 10, &IsHumanInRegion::poseCallback, this);
}

void IsHumanInRegion::poseCallback(
    const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    human_x_   = msg->pose.position.x;
    human_y_   = msg->pose.position.y;
    last_time_ = msg->header.stamp;
    has_data_  = true;
}

BT::NodeStatus IsHumanInRegion::tick() {
    std::string region_str;
    if (!getInput<std::string>("region", region_str)) {
        return BT::NodeStatus::FAILURE;
    }

    social_nav::Region query = social_nav::regionFromString(region_str);
    if (query == social_nav::Region::NONE) {
        return BT::NodeStatus::FAILURE;
    }

    std::lock_guard<std::mutex> lock(pose_mutex_);

    if (!has_data_ || (ros::Time::now() - last_time_).toSec() > data_timeout_) {
        return BT::NodeStatus::FAILURE;
    }

    social_nav::Region detected = social_nav::classifyPoint(human_x_, human_y_, zone_params_);

    return (detected == query) ? BT::NodeStatus::SUCCESS
                               : BT::NodeStatus::FAILURE;
}
