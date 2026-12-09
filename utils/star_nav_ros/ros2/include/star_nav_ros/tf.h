// star_nav_ros: transforms sent to /tf (tf2_ros), in one header.
//
//   snr::TransformBroadcaster tf;      // after snr::init()
//   geometry_msgs::msg::TransformStamped t;
//   t.header.stamp = snr::now(); t.header.frame_id = "world"; t.child_frame_id = "base";
//   tf.send(t);
//
// A package that includes this header depends on tf2_ros and geometry_msgs.
//
// This file is the ROS 2 side; ros1/include/star_nav_ros/tf.h is the ROS 1
// side, with the same names.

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
    TransformBroadcaster() : b_(snr::node()) {}
    void send(const geometry_msgs::msg::TransformStamped& transform) { b_.sendTransform(transform); }

private:
    tf2_ros::TransformBroadcaster b_;
};
}  // namespace snr

#endif  // STAR_NAV_ROS_TF_H
