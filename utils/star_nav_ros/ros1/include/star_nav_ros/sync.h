// star_nav_ros: two topics taken as pairs (message_filters), in one header.
//
// This file is the ROS 1 side of ros2/include/star_nav_ros/sync.h, which
// says what the names are for and how they are used. The two files have the
// same names with the same meaning. A package that includes this header
// depends on message_filters.

#ifndef STAR_NAV_ROS_SYNC_H
#define STAR_NAV_ROS_SYNC_H

#include <functional>
#include <string>
#include <utility>

#include <boost/bind/bind.hpp>
#include <boost/function.hpp>
#include <boost/shared_ptr.hpp>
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
    SyncSubscriber(const Node& node, const std::string& topic, size_t depth, Qos = Qos::Reliable)
        : s_(handle(node, topic), local(node, topic), static_cast<uint32_t>(depth),
             ros::TransportHints().tcpNoDelay())
    {
    }

    message_filters::Subscriber<M>& filter() { return s_; }

private:
    // "~" and what is below it are the private handle's names, as in Node
    static ros::NodeHandle& handle(const Node& node, const std::string& topic)
    {
        detail::need();
        const std::string name = node.resolve(topic);
        return (!name.empty() && name[0] == '~') ? *detail::own() : *detail::handle();
    }

    static std::string local(const Node& node, const std::string& topic)
    {
        const std::string name = node.resolve(topic);
        if (name.size() >= 2 && name[0] == '~' && name[1] == '/') return name.substr(2);
        return name;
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
        boost::function<void(const boost::shared_ptr<A const>&, const boost::shared_ptr<B const>&)> f =
            [callback](const boost::shared_ptr<A const>& first, const boost::shared_ptr<B const>& second) {
                callback(*first, *second);
            };
        // bind, as roscpp code does: the synchronizer calls with nine
        // arguments, and bind drops the seven that stand for no topic
        sync_.registerCallback(boost::bind(f, boost::placeholders::_1, boost::placeholders::_2));
    }

private:
    using Policy = message_filters::sync_policies::ApproximateTime<A, B>;
    message_filters::Synchronizer<Policy> sync_;
};
}  // namespace snr

#endif  // STAR_NAV_ROS_SYNC_H
