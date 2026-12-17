#include <star_nav_ros/ros.h>
#include <memory>
#include "exploration_manager/waypoint_exploration.h"

using namespace exploration_manager;

int main(int argc, char** argv) {
  snr::init(argc, argv, "exploration_node");
  snr::Node nh("~");

  SNR_INFO("========================================");
  SNR_INFO("       Waypoint Exploration Node        ");
  SNR_INFO("========================================");

  // Create waypoint exploration
  auto waypoint_exploration = std::make_shared<WaypointExploration>();
  waypoint_exploration->init(nh);

  SNR_INFO("Waypoint exploration initialized");

  snr::spin();

  return 0;
}
