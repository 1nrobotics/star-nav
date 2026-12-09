#ifndef _WAYPOINT_EXPLORATION_H_
#define _WAYPOINT_EXPLORATION_H_

#include <Eigen/Eigen>
#include <iostream>
#include <vector>
#include <string>
#include <memory>
#include <star_nav_ros/ros.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/empty.hpp>
#include <nav_msgs/msg/odometry.hpp>

using std::shared_ptr;
using std::vector;
using std::string;

namespace exploration_manager {

class WaypointExploration {
public:
  WaypointExploration() {}
  ~WaypointExploration() {}

  void init(const snr::Node& nh);

  // ROS callbacks
  void odometryCallback(const nav_msgs::msg::Odometry& msg);
  void triggerCallback(const geometry_msgs::msg::PoseStamped& msg);
  void finishCallback(const std_msgs::msg::Empty& msg);

  // Main FSM loop
  void fsmCallback();

private:
  enum EXPL_STATE {
    INIT,
    WAIT_TRIGGER,
    GENERATE_WAYPOINTS,
    PLAN_TO_WAYPOINT,
    EXEC_WAYPOINT,
    FINISH
  };

  // State handlers
  void initState();
  void waitTriggerState();
  void generateWaypointsState();
  void planToWaypointState();
  void execWaypointState();
  void finishState();

  // Utility functions
  void transitState(EXPL_STATE new_state, std::string pos_call);
  void visualizeState();
  void publishWaypoints();

  // Waypoint generation
  void generateLawnmowerWaypoints();

  // ROS
  snr::Node nh_;
  snr::Timer fsm_timer_;
  snr::Publisher<geometry_msgs::msg::PoseStamped> goal_pub_;
  snr::Publisher<std_msgs::msg::String> state_pub_;
  snr::Publisher<std_msgs::msg::String> params_pub_;
  snr::Publisher<visualization_msgs::msg::MarkerArray> waypoints_pub_;
  snr::Subscriber odom_sub_;
  snr::Subscriber trigger_sub_;
  snr::Subscriber finish_sub_;

  // State
  EXPL_STATE state_;
  bool exploration_triggered_;

  // Odometry
  bool have_odom_;
  Eigen::Vector3d odom_pos_;
  Eigen::Vector3d odom_vel_;

  // Waypoints
  vector<Eigen::Vector3d> waypoints_;
  bool have_waypoints_;
  int current_waypoint_idx_;
  Eigen::Vector3d target_pt_;
  snr::Time waypoint_start_time_;
  double waypoint_timeout_;
  double waypoint_tolerance_;  // a waypoint is reached within this distance (m)
  double stall_radius_;        // ... or within this one once the vehicle has stopped (m)
  double stall_time_;          // stopped for this long (s)
  snr::Time stopped_since_;    // zero while moving

  // Parameters
  Eigen::Vector2d exploration_center_;  // x, y
  double exploration_width_;
  double exploration_height_;
  double exploration_altitude_;
  double line_spacing_;
  double replan_time_;

  // State strings for visualization
  std::vector<std::string> state_str_;
};

} // namespace exploration_manager

#endif