// star_nav_ros: the calls Star Nav's C++ nodes make of ROS, in one header.
//
// This file is the ROS 1 side (roscpp) of ros2/include/star_nav_ros/ros.h,
// which says what the names are for and how they are used. The two files
// have the same names with the same meaning; a node includes
// <star_nav_ros/ros.h> and the build gives it the one of the ROS it is built
// for.
//
// Messages are written by their ROS 2 names in the nodes. Under ROS 1 the
// headers of this directory give those names to the ROS 1 types:
// <nav_msgs/msg/odometry.hpp> is nav_msgs::msg::Odometry = nav_msgs::Odometry
// (make_shims.py writes them).

#ifndef STAR_NAV_ROS_ROS_H
#define STAR_NAV_ROS_ROS_H

#define STAR_NAV_ROS_VERSION 1

#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <boost/shared_ptr.hpp>
#include <ros/ros.h>

namespace snr
{
// A header's stamp, as the messages have it
using Stamp = ros::Time;
// A length of time, as the messages have it (a marker's lifetime)
using Span = ros::Duration;

class Duration
{
public:
    Duration() = default;
    explicit Duration(double seconds) : ns_(static_cast<int64_t>(std::llround(seconds * 1e9))) {}
    Duration(const Span& span) : ns_(span.toNSec()) {}  // NOLINT
    static Duration nanoseconds(int64_t ns)
    {
        Duration d;
        d.ns_ = ns;
        return d;
    }
    operator Span() const  // NOLINT
    {
        Span span;
        span.fromNSec(ns_);
        return span;
    }
    double seconds() const { return 1e-9 * static_cast<double>(ns_); }
    int64_t nanoseconds() const { return ns_; }
    Duration operator+(const Duration& o) const { return nanoseconds(ns_ + o.ns_); }
    Duration operator-(const Duration& o) const { return nanoseconds(ns_ - o.ns_); }
    Duration operator*(double k) const { return Duration(seconds() * k); }
    bool operator<(const Duration& o) const { return ns_ < o.ns_; }
    bool operator>(const Duration& o) const { return ns_ > o.ns_; }
    bool operator<=(const Duration& o) const { return ns_ <= o.ns_; }
    bool operator>=(const Duration& o) const { return ns_ >= o.ns_; }
    bool operator==(const Duration& o) const { return ns_ == o.ns_; }
    bool operator!=(const Duration& o) const { return ns_ != o.ns_; }

private:
    int64_t ns_ = 0;
};

// A time on the node's clock (the simulator's with use_sim_time). 0 until set
class Time
{
public:
    Time() = default;
    explicit Time(double seconds) : ns_(static_cast<int64_t>(std::llround(seconds * 1e9))) {}
    Time(const Stamp& stamp) : ns_(static_cast<int64_t>(stamp.toNSec())) {}  // NOLINT: a stamp is a time
    static Time nanoseconds(int64_t ns)
    {
        Time t;
        t.ns_ = ns;
        return t;
    }
    operator Stamp() const  // NOLINT
    {
        Stamp stamp;
        stamp.fromNSec(static_cast<uint64_t>(ns_ > 0 ? ns_ : 0));
        return stamp;
    }
    double seconds() const { return 1e-9 * static_cast<double>(ns_); }
    int64_t nanoseconds() const { return ns_; }
    bool is_zero() const { return ns_ == 0; }
    Duration operator-(const Time& o) const { return Duration::nanoseconds(ns_ - o.ns_); }
    Time operator+(const Duration& d) const { return nanoseconds(ns_ + d.nanoseconds()); }
    Time operator-(const Duration& d) const { return nanoseconds(ns_ - d.nanoseconds()); }
    Time& operator+=(const Duration& d)
    {
        ns_ += d.nanoseconds();
        return *this;
    }
    bool operator<(const Time& o) const { return ns_ < o.ns_; }
    bool operator>(const Time& o) const { return ns_ > o.ns_; }
    bool operator<=(const Time& o) const { return ns_ <= o.ns_; }
    bool operator>=(const Time& o) const { return ns_ >= o.ns_; }
    bool operator==(const Time& o) const { return ns_ == o.ns_; }
    bool operator!=(const Time& o) const { return ns_ != o.ns_; }

private:
    int64_t ns_ = 0;
};

// Seconds of a header's stamp
inline double seconds(const Stamp& stamp)
{
    return stamp.toSec();
}

namespace detail
{
// The node's handles: its namespace's, and its own ("~")
inline std::unique_ptr<ros::NodeHandle>& handle()
{
    static std::unique_ptr<ros::NodeHandle> the_handle;
    return the_handle;
}

inline std::unique_ptr<ros::NodeHandle>& own()
{
    static std::unique_ptr<ros::NodeHandle> the_handle;
    return the_handle;
}

inline ros::NodeHandle& need()
{
    if (!handle()) throw std::runtime_error("snr::init() has not been called");
    return *handle();
}

inline std::string topic_name(const std::string& prefix, const std::string& topic)
{
    if (prefix.empty() || (!topic.empty() && topic[0] == '/')) return topic;
    return prefix + "/" + topic;
}
}  // namespace detail

// -- The process's node -----------------------------------------------------

// One node in a process, made here. The name can be replaced by a launch file
inline void init(int argc, char** argv, const std::string& name)
{
    ros::init(argc, argv, name);
    detail::handle() = std::make_unique<ros::NodeHandle>();
    detail::own() = std::make_unique<ros::NodeHandle>("~");
}

// The roscpp handle, for what this header does not cover
inline ros::NodeHandle& node()
{
    return detail::need();
}

inline bool ok()
{
    return ros::ok();
}

inline void shutdown()
{
    ros::shutdown();
}

// Callbacks, one at a time, until the node is shut down
inline void spin()
{
    ros::spin();
}

// The callbacks that are due, and back
inline void spin_some()
{
    ros::spinOnce();
}

// Now, on the node's clock
inline Time now()
{
    return Time(ros::Time::now());
}

// Seconds of this computer's clock, whatever the node's clock is
inline double wall_seconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Waits on this computer's clock
inline void sleep(double seconds)
{
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

// Waits on the node's clock (the simulator's with use_sim_time), as
// ros::Duration(seconds).sleep()
inline void sleep_clock(double seconds)
{
    ros::Duration(seconds).sleep();
}

// Whether the node's clock is a simulator's (/clock)
inline bool sim_time()
{
    return ros::Time::isSimTime();
}

inline std::string node_name()
{
    return ros::this_node::getName();
}

// -- Parameters -------------------------------------------------------------

// The node's parameter, or the fallback when it was not given
template <class T>
T param(const std::string& name, const T& fallback)
{
    detail::need();
    T value = fallback;
    detail::own()->param(name, value, fallback);
    return value;
}

inline std::string param(const std::string& name, const char* fallback)
{
    return param<std::string>(name, std::string(fallback));
}

// roscpp's nh.param(name, value, fallback)
template <class T, class U>
void param(const std::string& name, T& value, const U& fallback)
{
    value = param<T>(name, static_cast<T>(fallback));
}

inline void param(const std::string& name, std::string& value, const char* fallback)
{
    value = param<std::string>(name, std::string(fallback));
}

// roscpp's nh.getParam(name, value): the value stays as it is when the
// parameter was not given. True when it was given
template <class T>
bool get_param(const std::string& name, T& value)
{
    detail::need();
    return detail::own()->getParam(name, value);
}

// Gives the node's parameter a value, for what reads it afterwards (a test
// that makes its object more than once)
template <class T>
void set_param(const std::string& name, const T& value)
{
    detail::need();
    detail::own()->setParam(name, value);
}

// -- Topics and timers ------------------------------------------------------

template <class M>
class Publisher
{
public:
    Publisher() = default;
    explicit Publisher(ros::Publisher p) : p_(std::move(p)), set_(true) {}
    void publish(const M& message) const
    {
        if (set_) p_.publish(message);
    }
    size_t subscribers() const { return set_ ? p_.getNumSubscribers() : 0; }
    explicit operator bool() const { return set_; }

private:
    ros::Publisher p_;
    bool set_ = false;
};

class Subscriber
{
public:
    Subscriber() = default;
    explicit Subscriber(ros::Subscriber s) : s_(std::move(s)), set_(true) {}
    size_t publishers() const { return set_ ? s_.getNumPublishers() : 0; }
    void shutdown()
    {
        s_.shutdown();
        set_ = false;
    }
    explicit operator bool() const { return set_; }

private:
    ros::Subscriber s_;
    bool set_ = false;
};

class Timer
{
public:
    Timer() = default;
    explicit Timer(ros::Timer t) : t_(std::move(t)), set_(true) {}
    explicit Timer(ros::WallTimer t) : w_(std::move(t)), set_(true), wall_(true) {}
    void stop()
    {
        if (!set_) return;
        if (wall_) w_.stop();
        else t_.stop();
    }
    void start()
    {
        if (!set_) return;
        if (wall_) w_.start();
        else t_.start();
    }
    explicit operator bool() const { return set_; }

private:
    ros::Timer t_;
    ros::WallTimer w_;
    bool set_ = false;
    bool wall_ = false;
};

// How a subscription takes its messages. roscpp has one way: the three are
// the same here, and a latched topic's last message comes by itself
enum class Qos
{
    Reliable,
    Sensor,
    Latched,
};

// Where topic names are resolved: Node() as given (the node's namespace),
// Node("~") under the node's name, Node("~/a") or Node("a") below that
class Node
{
public:
    Node() = default;
    explicit Node(const std::string& ns) : prefix_(ns) {}

    // The same place, one name further down
    Node sub(const std::string& ns) const { return Node(detail::topic_name(prefix_, ns)); }

    std::string resolve(const std::string& topic) const { return detail::topic_name(prefix_, topic); }

    // latched: who subscribes later gets the last message
    template <class M>
    Publisher<M> advertise(const std::string& topic, size_t depth, bool latched = false) const
    {
        return Publisher<M>(handle().template advertise<M>(local(topic), depth, latched));
    }

    // callback(const M&)
    template <class M, class F>
    Subscriber subscribe(const std::string& topic, size_t depth, F&& callback, Qos = Qos::Reliable) const
    {
        std::function<void(const M&)> f = std::forward<F>(callback);
        boost::function<void(const boost::shared_ptr<M const>&)> g =
            [f](const boost::shared_ptr<M const>& message) { f(*message); };
        return Subscriber(handle().template subscribe<M>(local(topic), depth, g, ros::VoidConstPtr(),
                                                         ros::TransportHints().tcpNoDelay()));
    }

    // roscpp's nh.subscribe(topic, depth, &Class::method, this)
    template <class M, class C>
    Subscriber subscribe(const std::string& topic, size_t depth, void (C::*method)(const M&), C* object,
                         Qos kind = Qos::Reliable) const
    {
        return subscribe<M>(topic, depth, [object, method](const M& m) { (object->*method)(m); }, kind);
    }

    // Every `period` seconds of the node's clock (the simulator's with
    // use_sim_time)
    Timer timer(double period, std::function<void()> callback) const
    {
        return Timer(detail::need().createTimer(ros::Duration(period),
                                                [callback](const ros::TimerEvent&) { callback(); }));
    }

    // Every `period` seconds of this computer's clock
    Timer wall_timer(double period, std::function<void()> callback) const
    {
        return Timer(detail::need().createWallTimer(ros::WallDuration(period),
                                                    [callback](const ros::WallTimerEvent&) { callback(); }));
    }

private:
    // "~" and what is below it are the private handle's names
    ros::NodeHandle& handle() const
    {
        detail::need();
        return (!prefix_.empty() && prefix_[0] == '~') ? *detail::own() : *detail::handle();
    }

    std::string local(const std::string& topic) const
    {
        const std::string name = resolve(topic);
        if (name.size() >= 2 && name[0] == '~' && name[1] == '/') return name.substr(2);
        return name;
    }

    std::string prefix_;
};

// A loop at a rate, on the node's clock (the simulator's with use_sim_time)
class Rate
{
public:
    explicit Rate(double hz) : rate_(hz) {}
    void sleep() { rate_.sleep(); }

private:
    ros::Rate rate_;
};
}  // namespace snr

// -- The log ----------------------------------------------------------------

#define SNR_DEBUG(...) ROS_DEBUG(__VA_ARGS__)
#define SNR_INFO(...) ROS_INFO(__VA_ARGS__)
#define SNR_WARN(...) ROS_WARN(__VA_ARGS__)
#define SNR_ERROR(...) ROS_ERROR(__VA_ARGS__)
#define SNR_FATAL(...) ROS_FATAL(__VA_ARGS__)
#define SNR_DEBUG_STREAM(args) ROS_DEBUG_STREAM(args)
#define SNR_INFO_STREAM(args) ROS_INFO_STREAM(args)
#define SNR_WARN_STREAM(args) ROS_WARN_STREAM(args)
#define SNR_ERROR_STREAM(args) ROS_ERROR_STREAM(args)
#define SNR_FATAL_STREAM(args) ROS_FATAL_STREAM(args)
#define SNR_INFO_ONCE(...) ROS_INFO_ONCE(__VA_ARGS__)
#define SNR_WARN_ONCE(...) ROS_WARN_ONCE(__VA_ARGS__)
#define SNR_ERROR_ONCE(...) ROS_ERROR_ONCE(__VA_ARGS__)
#define SNR_DEBUG_THROTTLE(seconds, ...) ROS_DEBUG_THROTTLE(seconds, __VA_ARGS__)
#define SNR_INFO_THROTTLE(seconds, ...) ROS_INFO_THROTTLE(seconds, __VA_ARGS__)
#define SNR_WARN_THROTTLE(seconds, ...) ROS_WARN_THROTTLE(seconds, __VA_ARGS__)
#define SNR_ERROR_THROTTLE(seconds, ...) ROS_ERROR_THROTTLE(seconds, __VA_ARGS__)

#endif  // STAR_NAV_ROS_ROS_H
