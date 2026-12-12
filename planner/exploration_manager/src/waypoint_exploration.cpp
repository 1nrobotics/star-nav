#include "exploration_manager/waypoint_exploration.h"

namespace exploration_manager {

void WaypointExploration::init(const snr::Node& nh) {
  nh_ = nh;

  // Load parameters
  snr::param("exploration/center_x", exploration_center_(0), 0.0);
  snr::param("exploration/center_y", exploration_center_(1), 0.0);
  snr::param("exploration/width", exploration_width_, 9.0);
  snr::param("exploration/height", exploration_height_, 9.0);
  snr::param("exploration/altitude", exploration_altitude_, 1.0);
  snr::param("exploration/line_spacing", line_spacing_, 3.0);
  snr::param("fsm/waypoint_timeout", waypoint_timeout_, 30.0);
  snr::param("fsm/waypoint_tolerance", waypoint_tolerance_, 0.5);
  snr::param("fsm/stall_radius", stall_radius_, 1.5);
  snr::param("fsm/stall_time", stall_time_, 3.0);
  snr::param("fsm/replan_time", replan_time_, 0.05);

  SNR_INFO("[WaypointExploration] Loaded parameters:");
  SNR_INFO("  exploration/center: [%.2f, %.2f]", exploration_center_(0), exploration_center_(1));
  SNR_INFO("  exploration/size: %.2f x %.2f m", exploration_width_, exploration_height_);
  SNR_INFO("  exploration/altitude: %.2f m", exploration_altitude_);
  SNR_INFO("  exploration/line_spacing: %.2f m", line_spacing_);
  SNR_INFO("  fsm/waypoint_timeout: %.2f s", waypoint_timeout_);
  SNR_INFO("  fsm/waypoint_tolerance: %.2f m", waypoint_tolerance_);
  SNR_INFO("  fsm/replan_time: %.2f s", replan_time_);

  // Initialize state
  state_ = INIT;
  exploration_triggered_ = false;
  have_odom_ = false;
  have_waypoints_ = false;
  current_waypoint_idx_ = 0;

  // State strings
  state_str_.assign({"INIT", "WAIT_TRIGGER", "GENERATE_WAYPOINTS", "PLAN_TO_WAYPOINT", "EXEC_WAYPOINT", "FINISH"});

  // Publishers
  goal_pub_ = nh.advertise<geometry_msgs::msg::PoseStamped>("/move_base_simple/goal", 10);
  state_pub_ = nh.advertise<std_msgs::msg::String>("/exploration/state", 10);
  params_pub_ = nh.advertise<std_msgs::msg::String>("/exploration/parameters", 1, true); // latched
  waypoints_pub_ = nh.advertise<visualization_msgs::msg::MarkerArray>("exploration/waypoints", 1, true); // latched

  // Publish parameters for GCS
  std_msgs::msg::String params_msg;
  char buffer[256];
  sprintf(buffer, "Center: (%.1f, %.1f) Size: %.1fx%.1f Spacing: %.1f",
          exploration_center_(0), exploration_center_(1), exploration_width_, exploration_height_, line_spacing_);
  params_msg.data = buffer;
  params_pub_.publish(params_msg);

  // Subscribers
  odom_sub_ = nh.subscribe("/mavros/local_position/odom", 10, &WaypointExploration::odometryCallback, this);
  trigger_sub_ = nh.subscribe("/exploration/trigger", 10, &WaypointExploration::triggerCallback, this);
  finish_sub_ = nh.subscribe("/exploration/finish", 10, &WaypointExploration::finishCallback, this);

  // FSM timer
  fsm_timer_ = nh.timer(replan_time_, [this] { fsmCallback(); });

  SNR_INFO("[WaypointExploration] Initialized");
  SNR_INFO("  - Exploration area: %.1fx%.1f m at [%.1f, %.1f]",
           exploration_width_, exploration_height_,
           exploration_center_(0), exploration_center_(1));
  SNR_INFO("  - Line spacing: %.2f m, Timeout: %.1f s", line_spacing_, waypoint_timeout_);
}

void WaypointExploration::fsmCallback() {
  switch (state_) {
    case INIT:
      initState();
      break;
    case WAIT_TRIGGER:
      waitTriggerState();
      break;
    case GENERATE_WAYPOINTS:
      generateWaypointsState();
      break;
    case PLAN_TO_WAYPOINT:
      planToWaypointState();
      break;
    case EXEC_WAYPOINT:
      execWaypointState();
      break;
    case FINISH:
      finishState();
      break;
  }

  visualizeState();
}

void WaypointExploration::initState() {
  if (!have_odom_) {
    SNR_WARN_THROTTLE(5.0, "[WaypointExploration] Waiting for odometry...");
    return;
  }

  transitState(WAIT_TRIGGER, "initState");
}

void WaypointExploration::waitTriggerState() {
  // Wait for exploration trigger
  if (exploration_triggered_) {
    SNR_INFO("[WaypointExploration] Exploration triggered!");
    transitState(GENERATE_WAYPOINTS, "waitTriggerState");
  }
}

void WaypointExploration::generateWaypointsState() {
  // Generate lawnmower waypoints
  generateLawnmowerWaypoints();

  if (waypoints_.empty()) {
    SNR_WARN("[WaypointExploration] No valid waypoints generated!");
    transitState(FINISH, "generateWaypointsState");
    return;
  }

  have_waypoints_ = true;
  current_waypoint_idx_ = 0;
  publishWaypoints();

  SNR_INFO("[WaypointExploration] Generated %lu waypoints, starting with waypoint 0", waypoints_.size());
  transitState(PLAN_TO_WAYPOINT, "generateWaypointsState");
}

void WaypointExploration::planToWaypointState() {
  if (!have_waypoints_ || current_waypoint_idx_ >= (int)waypoints_.size()) {
    SNR_INFO("[WaypointExploration] All waypoints completed!");
    transitState(FINISH, "planToWaypointState");
    return;
  }

  target_pt_ = waypoints_[current_waypoint_idx_];

  // Publish the goal; its heading is along positive x
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "world";
  goal.header.stamp = snr::now();
  goal.pose.position.x = target_pt_(0);
  goal.pose.position.y = target_pt_(1);
  goal.pose.position.z = target_pt_(2);
  goal.pose.orientation.w = 1.0;

  goal_pub_.publish(goal);
  waypoint_start_time_ = snr::now();
  stopped_since_ = snr::Time();

  SNR_INFO("[WaypointExploration] Planning to waypoint %d: [%.2f, %.2f, %.2f]",
           current_waypoint_idx_, target_pt_(0), target_pt_(1), target_pt_(2));

  transitState(EXEC_WAYPOINT, "planToWaypointState");
}

void WaypointExploration::execWaypointState() {
  double dist_to_goal = (odom_pos_ - target_pt_).norm();
  
  // Detailed distance analysis
  double dx = odom_pos_(0) - target_pt_(0);
  double dy = odom_pos_(1) - target_pt_(1);
  double dz = odom_pos_(2) - target_pt_(2);
  double horizontal_dist = sqrt(dx*dx + dy*dy);

  // Log progress towards waypoint (throttled to 5Hz for debug)
  SNR_DEBUG_THROTTLE(5.0, "[WaypointExploration] Waypoint %d progress: "
                     "Current [%.2f, %.2f, %.2f] -> Target [%.2f, %.2f, %.2f] | "
                     "Distance: %.3f m (H:%.3f, V:%.3f) | Tolerance: %.2f m",
                     current_waypoint_idx_,
                     odom_pos_(0), odom_pos_(1), odom_pos_(2),
                     target_pt_(0), target_pt_(1), target_pt_(2),
                     dist_to_goal, horizontal_dist, fabs(dz), waypoint_tolerance_);

  // Check if reached waypoint
  if (dist_to_goal < waypoint_tolerance_) {
    SNR_INFO("[WaypointExploration] SUCCESS: Reached waypoint %d! Final distance: %.3f m (H:%.3f, V:%.3f)",
             current_waypoint_idx_, dist_to_goal, horizontal_dist, fabs(dz));
    current_waypoint_idx_++;
    transitState(PLAN_TO_WAYPOINT, "execWaypointState");
    return;
  }

  // A waypoint next to an obstacle lies in the planner's inflated map, so
  // the planner ends its trajectory short of it, up to about the inflation
  // away. Stopped close to it counts as reached instead of waiting for the
  // timeout.
  const snr::Time now = snr::now();
  if (dist_to_goal < stall_radius_ && odom_vel_.norm() < 0.1) {
    if (stopped_since_.is_zero()) {
      stopped_since_ = now;
    } else if ((now - stopped_since_).seconds() > stall_time_) {
      SNR_INFO("[WaypointExploration] SUCCESS: Reached waypoint %d, stopped %.3f m short (next to an obstacle?)",
               current_waypoint_idx_, dist_to_goal);
      current_waypoint_idx_++;
      transitState(PLAN_TO_WAYPOINT, "execWaypointState");
      return;
    }
  } else {
    stopped_since_ = snr::Time();
  }

  // Check timeout
  double elapsed = (now - waypoint_start_time_).seconds();
  if (elapsed > waypoint_timeout_) {
    SNR_WARN("[WaypointExploration] TIMEOUT: Waypoint %d timeout (%.1fs)! Distance: %.3f m (H:%.3f, V:%.3f). Moving to next waypoint.",
             current_waypoint_idx_, elapsed, dist_to_goal, horizontal_dist, fabs(dz));
    current_waypoint_idx_++;
    transitState(PLAN_TO_WAYPOINT, "execWaypointState");
    return;
  }
}

void WaypointExploration::finishState() {
  // Reset state
  exploration_triggered_ = false;
  have_waypoints_ = false;
  current_waypoint_idx_ = 0;
  waypoints_.clear();

  SNR_INFO("[WaypointExploration] Exploration finished, returning to WAIT_TRIGGER");
  transitState(WAIT_TRIGGER, "finishState");
}

void WaypointExploration::generateLawnmowerWaypoints() {
  waypoints_.clear();

  SNR_INFO("[WaypointExploration] Generating lawnmower waypoints:");
  SNR_INFO("  Coordinate system: X=forward/backward, Y=left/right");
  SNR_INFO("  Center: [%.2f, %.2f]", exploration_center_(0), exploration_center_(1));
  SNR_INFO("  Size: %.2f x %.2f m", exploration_width_, exploration_height_);

  // Calculate rectangle bounds
  double half_width = exploration_width_ / 2.0;
  double half_height = exploration_height_ / 2.0;

  double min_x = exploration_center_(0) - half_width;  // backward
  double max_x = exploration_center_(0) + half_width;  // forward
  double min_y = exploration_center_(1) - half_height; // right
  double max_y = exploration_center_(1) + half_height; // left

  SNR_INFO("  Bounds: forward[%.2f, %.2f], left[%.2f, %.2f]", min_x, max_x, min_y, max_y);

  // Add lead-in waypoints for smooth approach from origin (0,0)
  // (0,0) → (max_x - 1.5, max_y) → (max_x - 0.5, max_y) → (max_x, max_y - 0.5)
  const double offset1 = line_spacing_ * 0.5;   // 1.5m for 3m spacing
  const double offset2 = line_spacing_ / 6.0;   // 0.5m for 3m spacing
  
  Eigen::Vector3d leadin1(max_x - offset1, max_y, exploration_altitude_);
  waypoints_.push_back(leadin1);
  SNR_INFO("  Lead-in 1: [%.2f, %.2f, %.2f]", leadin1(0), leadin1(1), leadin1(2));
  
  Eigen::Vector3d leadin2(max_x - offset2, max_y, exploration_altitude_);
  waypoints_.push_back(leadin2);
  SNR_INFO("  Lead-in 2: [%.2f, %.2f, %.2f]", leadin2(0), leadin2(1), leadin2(2));
  
  Eigen::Vector3d leadin3(max_x, max_y - offset2, exploration_altitude_);
  waypoints_.push_back(leadin3);
  SNR_INFO("  Lead-in 3: [%.2f, %.2f, %.2f]", leadin3(0), leadin3(1), leadin3(2));
  
  bool scan_left_to_right = true;
  double current_x = max_x;
  int row_count = 0;

  while (current_x >= min_x) {
    SNR_INFO("  Row %d: x=%.2f, direction=%s", 
             row_count, current_x, scan_left_to_right ? "left-to-right" : "right-to-left");
    
    if (scan_left_to_right) {
      // Scan from left to right
      Eigen::Vector3d start_wp(current_x, max_y, exploration_altitude_);
      Eigen::Vector3d end_wp(current_x, min_y, exploration_altitude_);
      
      waypoints_.push_back(start_wp);
      SNR_INFO("    Start: [%.2f, %.2f, %.2f]", start_wp(0), start_wp(1), start_wp(2));
      
      waypoints_.push_back(end_wp);
      SNR_INFO("    End: [%.2f, %.2f, %.2f]", end_wp(0), end_wp(1), end_wp(2));
    } else {
      // Scan from right to left
      Eigen::Vector3d start_wp(current_x, min_y, exploration_altitude_);
      Eigen::Vector3d end_wp(current_x, max_y, exploration_altitude_);
      
      waypoints_.push_back(start_wp);
      SNR_INFO("    Start: [%.2f, %.2f, %.2f]", start_wp(0), start_wp(1), start_wp(2));
      
      waypoints_.push_back(end_wp);
      SNR_INFO("    End: [%.2f, %.2f, %.2f]", end_wp(0), end_wp(1), end_wp(2));
    }

    current_x -= line_spacing_;
    scan_left_to_right = !scan_left_to_right;
    row_count++;
    
    if (row_count > 100) {
      SNR_ERROR("[WaypointExploration] Too many rows generated, breaking!");
      break;
    }
  }

  // Add return home waypoint
  waypoints_.push_back(Eigen::Vector3d(exploration_center_(0), exploration_center_(1), exploration_altitude_));
  SNR_INFO("  Added return home: [%.2f, %.2f, %.2f]", exploration_center_(0), exploration_center_(1), exploration_altitude_);

  SNR_INFO("[WaypointExploration] Generated %lu waypoints", waypoints_.size());
}

void WaypointExploration::transitState(EXPL_STATE new_state, std::string pos_call) {
  std::string state_str = state_str_[int(state_)];
  state_ = new_state;
  SNR_INFO("[WaypointExploration] %s -> %s (%s)", state_str.c_str(), state_str_[int(new_state)].c_str(), pos_call.c_str());
}

void WaypointExploration::visualizeState() {
  std_msgs::msg::String state_msg;
  state_msg.data = state_str_[int(state_)];
  state_pub_.publish(state_msg);
}

// The mission's waypoints as spheres, for RViz and the simulator's viewer.
void WaypointExploration::publishWaypoints() {
  visualization_msgs::msg::MarkerArray markers;
  for (size_t i = 0; i < waypoints_.size(); ++i) {
    visualization_msgs::msg::Marker sphere;
    sphere.header.frame_id = "world";
    sphere.header.stamp = snr::now();
    sphere.ns = "waypoints";
    sphere.id = i;
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.action = visualization_msgs::msg::Marker::ADD;
    sphere.pose.position.x = waypoints_[i](0);
    sphere.pose.position.y = waypoints_[i](1);
    sphere.pose.position.z = waypoints_[i](2);
    sphere.pose.orientation.w = 1.0;
    sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.2;
    sphere.color.r = 0.2;
    sphere.color.g = 0.5;
    sphere.color.b = 1.0;
    sphere.color.a = 0.6;
    markers.markers.push_back(sphere);
  }
  waypoints_pub_.publish(markers);
}

void WaypointExploration::odometryCallback(const nav_msgs::msg::Odometry& msg) {
  odom_pos_(0) = msg.pose.pose.position.x;
  odom_pos_(1) = msg.pose.pose.position.y;
  odom_pos_(2) = msg.pose.pose.position.z;

  odom_vel_(0) = msg.twist.twist.linear.x;
  odom_vel_(1) = msg.twist.twist.linear.y;
  odom_vel_(2) = msg.twist.twist.linear.z;

  have_odom_ = true;
}

void WaypointExploration::triggerCallback(const geometry_msgs::msg::PoseStamped& msg) {
  if (!exploration_triggered_) {
    exploration_triggered_ = true;
    SNR_INFO("[WaypointExploration] Exploration triggered via topic");
  }
}

void WaypointExploration::finishCallback(const std_msgs::msg::Empty& msg) {
  SNR_INFO("[WaypointExploration] Manual finish command received");
  transitState(FINISH, "finishCallback");
}

} // namespace exploration_manager