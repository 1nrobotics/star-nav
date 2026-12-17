// star_nav_ros: transforms sent to /tf (tf2_ros), in one header.
//
// This file is the ROS 1 side of ros2/include/star_nav_ros/tf.h, which says
// what the names are for and how they are used. The two files have the same
// names with the same meaning. A package that includes this header depends
// on tf2_ros and geometry_msgs.

#ifndef STAR_NAV_ROS_TF_H
#define STAR_NAV_ROS_TF_H

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <star_nav_ros/ros.h>

namespace snr
{
class TransformBroadcaster
{
public:
    TransformBroadcaster() { detail::need(); }
    void send(const geometry_msgs::msg::TransformStamped& transform) { b_.sendTransform(transform); }

private:
    tf2_ros::TransformBroadcaster b_;
};
}  // namespace snr

#endif  // STAR_NAV_ROS_TF_H
