// star_nav_ros: two topics taken as pairs (message_filters), in one header.
//
// A depth image is of use with the pose the camera had when it was taken.
// The two come on two topics; an ApproximateSync gives the callback the two
// messages whose stamps are nearest (message_filters' ApproximateTime):
//
//   snr::SyncSubscriber<sensor_msgs::msg::Image> depth(nh, "depth", 50);
//   snr::SyncSubscriber<nav_msgs::msg::Odometry> odom(nh, "odom", 100);
//   snr::ApproximateSync<sensor_msgs::msg::Image, nav_msgs::msg::Odometry> sync(
//       100, depth, odom, [&](const sensor_msgs::msg::Image& image, const nav_msgs::msg::Odometry& odom) {});
//
// The subscribers are made before the ApproximateSync and are there for as
// long as it is. A package that includes this header depends on
// message_filters.
//
// This file is the ROS 2 side; ros1/include/star_nav_ros/sync.h is the ROS 1
// side, with the same names.

#ifndef STAR_NAV_ROS_SYNC_H
#define STAR_NAV_ROS_SYNC_H

#include <functional>
#include <memory>
#include <string>
#include <utility>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <star_nav_ros/ros.h>

namespace snr
{
// One of the topics of a pair. Its messages go to the ApproximateSync it is
// given to, and nowhere else
template <class M>
class SyncSubscriber
{
public:
    SyncSubscriber(const Node& node, const std::string& topic, size_t depth, Qos kind = Qos::Reliable)
        : s_(snr::node(), node.resolve(topic), profile(depth, kind))
    {
    }

    message_filters::Subscriber<M>& filter() { return s_; }

private:
    static rmw_qos_profile_t profile(size_t depth, Qos kind)
    {
        rmw_qos_profile_t qos = rmw_qos_profile_default;
        qos.depth = depth > 0 ? depth : 1;
        if (kind == Qos::Sensor) qos.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
        if (kind == Qos::Latched) qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
        return qos;
    }

    message_filters::Subscriber<M> s_;
};

// callback(const A&, const B&) for the pairs of two topics. `queue`: how
// many messages of each topic wait for their partner
template <class A, class B>
class ApproximateSync
{
public:
    using Callback = std::function<void(const A&, const B&)>;

    ApproximateSync(size_t queue, SyncSubscriber<A>& a, SyncSubscriber<B>& b, Callback callback)
        : sync_(Policy(static_cast<uint32_t>(queue)), a.filter(), b.filter())
    {
        std::function<void(const std::shared_ptr<const A>&, const std::shared_ptr<const B>&)> f =
            [callback](const std::shared_ptr<const A>& first, const std::shared_ptr<const B>& second) {
                callback(*first, *second);
            };
        // bind, as rclcpp code does: the synchronizer calls with nine
        // arguments, and bind drops the seven that stand for no topic
        sync_.registerCallback(std::bind(f, std::placeholders::_1, std::placeholders::_2));
    }

private:
    using Policy = message_filters::sync_policies::ApproximateTime<A, B>;
    message_filters::Synchronizer<Policy> sync_;
};
}  // namespace snr

#endif  // STAR_NAV_ROS_SYNC_H
