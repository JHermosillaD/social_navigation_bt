#include "social_navigation_bt/actions.h"
#include <sound_play/SoundRequest.h>
#include <algorithm> // Required for std::clamp

// ==========================================
// StopBase
// ==========================================
StopBase::StopBase(const std::string& name, const BT::NodeConfig& config) : BT::SyncActionNode(name, config), ac_("move_base", true) {
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
}
BT::NodeStatus StopBase::tick() {
    if (ac_.isServerConnected()) {
        auto state = ac_.getState();
        if (state == actionlib::SimpleClientGoalState::ACTIVE || state == actionlib::SimpleClientGoalState::PENDING) ac_.cancelAllGoals();
    }
    geometry_msgs::Twist stop_msg;
    cmd_vel_pub_.publish(stop_msg);
    return BT::NodeStatus::SUCCESS;
}

// ==========================================
// MoveStraightBack
// ==========================================
MoveStraightBack::MoveStraightBack(const std::string& name, const BT::NodeConfig& config) : BT::StatefulActionNode(name, config) {
    ros::NodeHandle pnh("~");
    pnh.param("back_distance",    back_distance_,    0.25);
    pnh.param("back_speed",       back_speed_,       -0.10);
    pnh.param("safety_clearance", safety_clearance_, 0.35);
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    sonar_sub_   = nh_.subscribe("/RosAria/sonar", 10, &MoveStraightBack::sonarCallback, this);
    odom_sub_    = nh_.subscribe("/odom", 10, &MoveStraightBack::odomCallback, this);
}
void MoveStraightBack::sonarCallback(const sensor_msgs::PointCloud::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(sonar_mutex_);
    last_sonar_ = *msg;
    has_sonar_  = true;
}
void MoveStraightBack::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;
    has_odom_  = true;
}
double MoveStraightBack::getMinRearDistance() {
    double min_dist = 999.0;
    for (const auto& p : last_sonar_.points) {
        if (p.x < 0.0) { 
            double d = std::hypot(p.x, p.y);
            min_dist = std::min(min_dist, d);
        }
    }
    return min_dist;
}
void MoveStraightBack::drainAndStop() {
    ramp_.reset();
    cmd_vel_pub_.publish(geometry_msgs::Twist());
}
BT::NodeStatus MoveStraightBack::onStart() {
    {
        std::lock_guard<std::mutex> lock(sonar_mutex_);
        if (!has_sonar_) return BT::NodeStatus::FAILURE;
        if (getMinRearDistance() <= safety_clearance_) {
            setOutput("actual_dist", 0.0);
            return BT::NodeStatus::SUCCESS;
        }
    }
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_odom_) return BT::NodeStatus::FAILURE;
        start_x_ = current_x_;
        start_y_ = current_y_;
    }
    ramp_.reset();
    return BT::NodeStatus::RUNNING;
}
BT::NodeStatus MoveStraightBack::onRunning() {
    double travelled = 0.0;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        travelled = std::hypot(current_x_ - start_x_, current_y_ - start_y_);
    }

    {
        std::lock_guard<std::mutex> lock(sonar_mutex_);
        if (!has_sonar_ || (ros::Time::now() - last_sonar_.header.stamp).toSec() > 0.5 || getMinRearDistance() <= safety_clearance_ || travelled >= back_distance_) {
            drainAndStop();
            setOutput("actual_dist", travelled); 
            return BT::NodeStatus::SUCCESS;
        }
    }

    ramp_.step(back_speed_, 0.0);
    geometry_msgs::Twist cmd;
    cmd.linear.x = ramp_.vx;
    cmd_vel_pub_.publish(cmd);
    return BT::NodeStatus::RUNNING;
}
void MoveStraightBack::onHalted() { drainAndStop(); }

// ==========================================
// MoveStraightForward
// ==========================================
MoveStraightForward::MoveStraightForward(const std::string& name, const BT::NodeConfig& config) : BT::StatefulActionNode(name, config) {
    ros::NodeHandle pnh("~");
    pnh.param("forward_distance", forward_distance_, 0.25);
    pnh.param("forward_speed",    forward_speed_,    0.10);
    pnh.param("safety_clearance", safety_clearance_, 0.35);
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    scan_sub_    = nh_.subscribe("/scan", 10, &MoveStraightForward::scanCallback, this);
    odom_sub_    = nh_.subscribe("/odom", 10, &MoveStraightForward::odomCallback, this);
}
void MoveStraightForward::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    last_scan_ = *msg;
    has_scan_  = true;
}
void MoveStraightForward::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;
    has_odom_  = true;
}
double MoveStraightForward::getMinFrontDistance() {
    double min_dist = 999.0;
    for (size_t i = 0; i < last_scan_.ranges.size(); ++i) {
        if (std::abs(last_scan_.angle_min + i * last_scan_.angle_increment) < 0.785) {          
            double r = last_scan_.ranges[i];
            if (std::isfinite(r) && r > last_scan_.range_min && r < last_scan_.range_max)
                min_dist = std::min(min_dist, r);
        }
    }
    return min_dist;
}
void MoveStraightForward::drainAndStop() {
    ramp_.reset();
    cmd_vel_pub_.publish(geometry_msgs::Twist());
}
BT::NodeStatus MoveStraightForward::onStart() {
    auto has_target = getInput<double>("target_dist", forward_distance_);
    if (has_target && forward_distance_ <= 0.001) return BT::NodeStatus::SUCCESS;

    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (!has_scan_ || (ros::Time::now() - last_scan_.header.stamp).toSec() > 0.5) return BT::NodeStatus::FAILURE;
        if (getMinFrontDistance() <= safety_clearance_) return BT::NodeStatus::FAILURE; 
    }
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_odom_) return BT::NodeStatus::FAILURE;
        start_x_ = current_x_;
        start_y_ = current_y_;
    }
    ramp_.reset();
    return BT::NodeStatus::RUNNING;
}
BT::NodeStatus MoveStraightForward::onRunning() {
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (getMinFrontDistance() <= safety_clearance_) {
            drainAndStop();
            // Safer undo: Wait actively instead of aborting the maneuver
            return BT::NodeStatus::RUNNING; 
        }
    }

    double travelled = 0.0;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        travelled = std::hypot(current_x_ - start_x_, current_y_ - start_y_);
    }

    if (travelled >= forward_distance_) {
        drainAndStop();
        return BT::NodeStatus::SUCCESS;
    }

    ramp_.step(forward_speed_, 0.0);
    geometry_msgs::Twist cmd;
    cmd.linear.x = ramp_.vx;
    cmd_vel_pub_.publish(cmd);
    return BT::NodeStatus::RUNNING;
}
void MoveStraightForward::onHalted() { drainAndStop(); }

// ==========================================
// ForwardInArc
// ==========================================
ForwardInArc::ForwardInArc(const std::string& name, const BT::NodeConfig& config) : BT::StatefulActionNode(name, config) {
    ros::NodeHandle pnh("~");
    pnh.param("arc/speed",         arc_speed_,         0.15);
    pnh.param("arc/angular_rate",  arc_angular_rate_,  0.90);
    pnh.param("arc/yaw_delta",     arc_yaw_delta_,     1.0);
    pnh.param("safety_clearance",  safety_clearance_,  0.35);

    if (arc_angular_rate_ > 1e-6) arc_distance_ = (std::abs(arc_speed_) / arc_angular_rate_) * arc_yaw_delta_;
    else arc_distance_ = 0.35;

    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    scan_sub_    = nh_.subscribe("/scan", 10, &ForwardInArc::scanCallback, this);
    odom_sub_    = nh_.subscribe("/odom", 10, &ForwardInArc::odomCallback, this);
}
void ForwardInArc::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(scan_mutex_); last_scan_ = *msg; has_scan_ = true;
}
void ForwardInArc::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_x_ = msg->pose.pose.position.x; current_y_ = msg->pose.pose.position.y;
    current_yaw_ = tf2::getYaw(msg->pose.pose.orientation); has_odom_ = true;
}
double ForwardInArc::getMinFrontDistance() {
    double min_dist = 999.0;
    for (size_t i = 0; i < last_scan_.ranges.size(); ++i) {
        if (std::abs(last_scan_.angle_min + i * last_scan_.angle_increment) < 0.785) {
            double r = last_scan_.ranges[i];
            if (std::isfinite(r) && r > last_scan_.range_min && r < last_scan_.range_max) min_dist = std::min(min_dist, r);
        }
    }
    return min_dist;
}
void ForwardInArc::drainAndStop() { ramp_.reset(); cmd_vel_pub_.publish(geometry_msgs::Twist()); }
BT::NodeStatus ForwardInArc::onStart() {
    std::string direction;
    if (!getInput<std::string>("direction", direction)) return BT::NodeStatus::FAILURE;
    if (direction == "R_IV") angular_sign_ = 1.0; else if (direction == "R_V") angular_sign_ = -1.0; else return BT::NodeStatus::FAILURE;

    auto has_dist = getInput<double>("target_dist", arc_distance_);
    auto has_yaw  = getInput<double>("target_yaw", arc_yaw_delta_);
    if (has_dist && arc_distance_ <= 0.001) return BT::NodeStatus::SUCCESS;

    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (!has_scan_ || getMinFrontDistance() <= safety_clearance_) return BT::NodeStatus::FAILURE;
    }
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_odom_) return BT::NodeStatus::FAILURE;
        start_x_ = current_x_; start_y_ = current_y_; start_yaw_ = current_yaw_;
    }
    ramp_.reset(); return BT::NodeStatus::RUNNING;
}
BT::NodeStatus ForwardInArc::onRunning() {
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (getMinFrontDistance() <= safety_clearance_) { 
            drainAndStop(); 
            // Safer undo: Wait actively instead of aborting the maneuver
            return BT::NodeStatus::RUNNING; 
        }
    }
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        double dist = std::hypot(current_x_ - start_x_, current_y_ - start_y_);
        double dyaw = current_yaw_ - start_yaw_;
        while (dyaw > M_PI) dyaw -= 2.0 * M_PI; while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
        if (dist >= arc_distance_ || std::abs(dyaw) >= arc_yaw_delta_) { drainAndStop(); return BT::NodeStatus::SUCCESS; }
    }
    ramp_.step(arc_speed_, angular_sign_ * arc_angular_rate_);
    geometry_msgs::Twist cmd; cmd.linear.x = ramp_.vx; cmd.angular.z = ramp_.wz;
    cmd_vel_pub_.publish(cmd); return BT::NodeStatus::RUNNING;
}
void ForwardInArc::onHalted() { drainAndStop(); }

// ==========================================
// ReverseInArc
// ==========================================
ReverseInArc::ReverseInArc(const std::string& name, const BT::NodeConfig& config) : BT::StatefulActionNode(name, config) {
    ros::NodeHandle pnh("~");
    pnh.param("arc/speed",         arc_speed_,         0.15);
    pnh.param("arc/angular_rate",  arc_angular_rate_,  0.90);
    pnh.param("arc/yaw_delta",     arc_yaw_delta_,     1.0);
    pnh.param("safety_clearance",  safety_clearance_,  0.35);

    arc_speed_ = -std::abs(arc_speed_);
    if (arc_angular_rate_ > 1e-6) arc_distance_ = (std::abs(arc_speed_) / arc_angular_rate_) * arc_yaw_delta_;
    else arc_distance_ = 0.35;

    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    sonar_sub_   = nh_.subscribe("/RosAria/sonar", 10, &ReverseInArc::sonarCallback, this);
    odom_sub_    = nh_.subscribe("/odom", 10, &ReverseInArc::odomCallback, this);
}
void ReverseInArc::sonarCallback(const sensor_msgs::PointCloud::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(sonar_mutex_); last_sonar_ = *msg; has_sonar_ = true;
}
void ReverseInArc::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_x_ = msg->pose.pose.position.x; current_y_ = msg->pose.pose.position.y;
    current_yaw_ = tf2::getYaw(msg->pose.pose.orientation); has_odom_ = true;
}
double ReverseInArc::getMinRearDistance() {
    double min_dist = 999.0;
    for (const auto& p : last_sonar_.points) {
        if (p.x < 0.0) { 
            double d = std::hypot(p.x, p.y);
            min_dist = std::min(min_dist, d);
        }
    }
    return min_dist;
}
void ReverseInArc::drainAndStop() { ramp_.reset(); cmd_vel_pub_.publish(geometry_msgs::Twist()); }
BT::NodeStatus ReverseInArc::onStart() {
    std::string direction;
    if (!getInput<std::string>("direction", direction)) return BT::NodeStatus::FAILURE;
    if (direction == "R_IV") angular_sign_ = -1.0; else if (direction == "R_V") angular_sign_ = 1.0; else return BT::NodeStatus::FAILURE;

    {
        std::lock_guard<std::mutex> lock(sonar_mutex_);
        if (!has_sonar_) return BT::NodeStatus::FAILURE;
        if (getMinRearDistance() <= safety_clearance_) {
            setOutput("actual_dist", 0.0);
            setOutput("actual_yaw", 0.0);
            setOutput("signed_yaw", 0.0); // Frame rotation fix
            return BT::NodeStatus::SUCCESS;
        }
    }
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!has_odom_) return BT::NodeStatus::FAILURE;
        start_x_ = current_x_; start_y_ = current_y_; start_yaw_ = current_yaw_;
    }
    ramp_.reset(); return BT::NodeStatus::RUNNING;
}
BT::NodeStatus ReverseInArc::onRunning() {
    double dist = 0.0, dyaw = 0.0;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        dist = std::hypot(current_x_ - start_x_, current_y_ - start_y_);
        dyaw = current_yaw_ - start_yaw_;
        while (dyaw > M_PI) dyaw -= 2.0 * M_PI; while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
    }

    {
        std::lock_guard<std::mutex> lock(sonar_mutex_);
        // Fail-safe: treats stale sonar data (>0.5s) as a blocked path
        if (!has_sonar_ || (ros::Time::now() - last_sonar_.header.stamp).toSec() > 0.5 || getMinRearDistance() <= safety_clearance_ || dist >= arc_distance_ || std::abs(dyaw) >= arc_yaw_delta_) {
            drainAndStop();
            setOutput("actual_dist", dist);
            setOutput("actual_yaw", std::abs(dyaw));
            setOutput("signed_yaw", dyaw); // Frame rotation fix
            return BT::NodeStatus::SUCCESS;
        }
    }

    ramp_.step(arc_speed_, angular_sign_ * arc_angular_rate_);
    geometry_msgs::Twist cmd; cmd.linear.x = ramp_.vx; cmd.angular.z = ramp_.wz;
    cmd_vel_pub_.publish(cmd); return BT::NodeStatus::RUNNING;
}
void ReverseInArc::onHalted() { drainAndStop(); }

// ==========================================
// RotateInPlace
// ==========================================
RotateInPlace::RotateInPlace(const std::string& name, const BT::NodeConfig& config) : BT::StatefulActionNode(name, config) {
    ros::NodeHandle pnh("~");
    pnh.param("rotate_speed",      rotate_speed_,      0.15);
    pnh.param("rotate_yaw_target", rotate_yaw_target_, M_PI / 4.0);
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    odom_sub_    = nh_.subscribe("/odom", 10, &RotateInPlace::odomCallback, this);
}
void RotateInPlace::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_yaw_ = tf2::getYaw(msg->pose.pose.orientation); has_odom_ = true;
}
void RotateInPlace::publishStop() { cmd_vel_pub_.publish(geometry_msgs::Twist()); }
BT::NodeStatus RotateInPlace::onStart() {
    std::string target;
    if (!getInput<std::string>("target", target)) return BT::NodeStatus::FAILURE;
    if (target == "R_IV") angular_sign_ = 1.0; else if (target == "R_V") angular_sign_ = -1.0; else return BT::NodeStatus::FAILURE;
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (!has_odom_) return BT::NodeStatus::FAILURE;
    start_yaw_ = current_yaw_;
    return BT::NodeStatus::RUNNING;
}
BT::NodeStatus RotateInPlace::onRunning() {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    double dyaw = current_yaw_ - start_yaw_;
    while (dyaw > M_PI) dyaw -= 2.0 * M_PI; while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
    if (std::abs(dyaw) >= rotate_yaw_target_) { publishStop(); return BT::NodeStatus::SUCCESS; }
    geometry_msgs::Twist cmd; cmd.angular.z = angular_sign_ * rotate_speed_;
    cmd_vel_pub_.publish(cmd); return BT::NodeStatus::RUNNING;
}
void RotateInPlace::onHalted() { publishStop(); }

// ==========================================
// DriveStraightConstant
// ==========================================
DriveStraightConstant::DriveStraightConstant(const std::string& name, const BT::NodeConfig& config) : BT::StatefulActionNode(name, config) {
    ros::NodeHandle pnh("~");
    pnh.param("safety_clearance", safety_clearance_, 0.40);
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    odom_sub_ = nh_.subscribe("/odom", 10, &DriveStraightConstant::odomCallback, this);
    scan_sub_ = nh_.subscribe("/scan", 10, &DriveStraightConstant::scanCallback, this);
}
void DriveStraightConstant::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(scan_mutex_); last_scan_ = *msg; has_scan_ = true;
}
double DriveStraightConstant::getMinFrontDistance() {
    double min_dist = 999.0;
    for (size_t i = 0; i < last_scan_.ranges.size(); ++i) {
        if (std::abs(last_scan_.angle_min + i * last_scan_.angle_increment) < 0.785) {          
            double r = last_scan_.ranges[i];
            if (std::isfinite(r) && r > last_scan_.range_min && r < last_scan_.range_max) min_dist = std::min(min_dist, r);
        }
    }
    return min_dist;
}
BT::NodeStatus DriveStraightConstant::onStart() {
    if (!getInput<double>("speed", speed_)) speed_ = 0.2;
    auto has_port = getInput<double>("remaining_distance", distance_);
    if (!has_port) distance_ = -1.0; else if (distance_ <= 0.001) { stop(); return BT::NodeStatus::SUCCESS; }

    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        start_x_ = current_x_; start_y_ = current_y_;
        if (!has_initial_yaw_) {
            initial_yaw_ = current_yaw_; has_initial_yaw_ = true;
        }
    }
    if (distance_ > 0.0) ROS_INFO("[DriveStraightConstant] Resuming: %.3f m remaining at %.2f m/s.", distance_, speed_);
    else ROS_INFO("[DriveStraightConstant] Open-loop mode: %.2f m/s forever.", speed_); 

    is_running_ = true;
    cmd_timer_  = nh_.createTimer(ros::Duration(1.0 / 20.0), &DriveStraightConstant::cmdVelTimerCb, this);
    return BT::NodeStatus::RUNNING;
}
BT::NodeStatus DriveStraightConstant::onRunning() {
    if (distance_ < 0.0) return BT::NodeStatus::RUNNING;
    double traveled = 0.0;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        traveled = std::hypot(current_x_ - start_x_, current_y_ - start_y_);
    }
    if (traveled >= distance_) {
        is_running_ = false; cmd_timer_.stop(); stop();
        setOutput("remaining_distance", 0.0); return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
}
void DriveStraightConstant::onHalted() {
    is_running_ = false; cmd_timer_.stop(); stop();
    double cx, cy;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        cx = current_x_; cy = current_y_;
    }
    double traveled  = std::hypot(cx - start_x_, cy - start_y_);
    setOutput("remaining_distance", std::max(0.0, distance_ - traveled));
}
void DriveStraightConstant::cmdVelTimerCb(const ros::TimerEvent&) { if (is_running_) publishVelocity(speed_); }
void DriveStraightConstant::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    current_x_ = msg->pose.pose.position.x; current_y_ = msg->pose.pose.position.y;
    current_yaw_ = tf2::getYaw(msg->pose.pose.orientation); odom_ready_ = true;
}
void DriveStraightConstant::publishVelocity(double vx) {
    bool obstacle_ahead = false;
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (!has_scan_ || 
            (ros::Time::now() - last_scan_.header.stamp).toSec() > 0.5 || 
            getMinFrontDistance() <= safety_clearance_) {
            obstacle_ahead = true;
        }
    }
    geometry_msgs::Twist cmd; 
    cmd.linear.y = 0.0; cmd.linear.z = 0.0; cmd.angular.x = 0.0; cmd.angular.y = 0.0;

    if (obstacle_ahead) {
        cmd.linear.x = 0.0; 
        cmd.angular.z = 0.0;
    } else {
        cmd.linear.x = vx;
        if (has_initial_yaw_ && std::abs(vx) > 0.001) {
            std::lock_guard<std::mutex> lock(odom_mutex_);
            double yaw_error = initial_yaw_ - current_yaw_;
            while (yaw_error > M_PI) yaw_error -= 2.0 * M_PI; 
            while (yaw_error < -M_PI) yaw_error += 2.0 * M_PI;
            cmd.angular.z = std::clamp(0.8 * yaw_error, -0.4, 0.4); 
        } else {
            cmd.angular.z = 0.0;
        }
    }
    cmd_vel_pub_.publish(cmd);
}
void DriveStraightConstant::stop() { publishVelocity(0.0); }

// ==========================================
// PlayAudio
// ==========================================
PlayAudio::PlayAudio(const std::string& name, const BT::NodeConfig& config) : BT::StatefulActionNode(name, config), ac_("sound_play", true) {
    ros::NodeHandle pnh("~");
    double vol = 1.0, timeout = 3.0;
    pnh.param("speech_volume", vol, 1.0); pnh.param("soundplay_connect_timeout", timeout, 3.0);
    volume_ = static_cast<float>(vol);
}
BT::NodeStatus PlayAudio::onStart() {
    std::string message;
    if (!getInput<std::string>("message", message)) return BT::NodeStatus::FAILURE;
    if (!ac_.isServerConnected()) return BT::NodeStatus::SUCCESS;
    sound_play::SoundRequestGoal goal;
    goal.sound_request.sound = sound_play::SoundRequest::SAY;
    goal.sound_request.command = sound_play::SoundRequest::PLAY_ONCE;
    goal.sound_request.volume = volume_; goal.sound_request.arg = message; goal.sound_request.arg2 = "";
    ac_.sendGoal(goal); return BT::NodeStatus::RUNNING;
}
BT::NodeStatus PlayAudio::onRunning() {
    if (ac_.getState().isDone()) return BT::NodeStatus::SUCCESS;
    return BT::NodeStatus::RUNNING;
}
void PlayAudio::onHalted() { ac_.cancelGoal(); }

// ==========================================
// DisablePTU
// ==========================================
DisablePTU::DisablePTU(const std::string& name, const BT::NodeConfig& config) : BT::SyncActionNode(name, config) {}
BT::NodeStatus DisablePTU::tick() { return BT::NodeStatus::SUCCESS; }