// star_nav_ros: the calls Star Nav's C++ nodes make of ROS, in one header.
//
// The nodes of this repository use little of ROS: parameters, topics,
// timers, the time and the log. They make these calls through the names of
// this header (namespace snr) and not through roscpp or rclcpp, so that what
// differs between ROS 1 and ROS 2 is in one file. This file is the ROS 2
// side (rclcpp); ros1/include/star_nav_ros/ros.h is the ROS 1 side (roscpp),
// with the same names. The build gives a node the one of the ROS it is built
// for.
//
//   int main(int argc, char** argv) {
//     snr::init(argc, argv, "my_node");        // one node in a process
//     snr::Node nh;                            // topics as given
//     snr::Node pnh("~");                      // topics under the node's name
//     double rate = snr::param("rate", 20.0);  // the node's own parameter
//     auto pub = nh.advertise<nav_msgs::msg::Odometry>("odom", 10);
//     auto sub = nh.subscribe<nav_msgs::msg::Path>("path", 1, [&](const nav_msgs::msg::Path& p) {});
//     auto timer = nh.timer(0.05, [&] { ... });   // on ROS time
//     snr::spin();
//   }
//
// What code written on it keeps to:
//   - messages by their ROS 2 names: #include <nav_msgs/msg/odometry.hpp>,
//     nav_msgs::msg::Odometry;
//   - a callback takes the message by const reference;
//   - time is snr::Time and snr::Duration; a header's stamp is assigned from
//     and to an snr::Time (msg.header.stamp = snr::now());
//   - a parameter is the node's own (ROS 1: private). An integer given for a
//     number with a fraction is taken, as roscpp did. A name with a group,
//     "fsm/replan_time", is "fsm.replan_time" under ROS 2.

#ifndef STAR_NAV_ROS_ROS_H
#define STAR_NAV_ROS_ROS_H

#define STAR_NAV_ROS_VERSION 2

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include <builtin_interfaces/msg/duration.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>

namespace snr
{
// A header's stamp, as the messages have it
using Stamp = builtin_interfaces::msg::Time;
// A length of time, as the messages have it (a marker's lifetime)
using Span = builtin_interfaces::msg::Duration;

class Duration
{
public:
    Duration() = default;
    explicit Duration(double seconds) : ns_(static_cast<int64_t>(std::llround(seconds * 1e9))) {}
    Duration(const Span& span)  // NOLINT
        : ns_(static_cast<int64_t>(span.sec) * 1000000000LL + static_cast<int64_t>(span.nanosec))
    {
    }
    static Duration nanoseconds(int64_t ns)
    {
        Duration d;
        d.ns_ = ns;
        return d;
    }
    operator Span() const  // NOLINT
    {
        Span span;
        const int64_t sec = ns_ >= 0 ? ns_ / 1000000000LL : -((-ns_ + 999999999LL) / 1000000000LL);
        span.sec = static_cast<int32_t>(sec);
        span.nanosec = static_cast<uint32_t>(ns_ - sec * 1000000000LL);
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
    Time(const Stamp& stamp)  // NOLINT: a stamp is a time
        : ns_(static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec))
    {
    }
    static Time nanoseconds(int64_t ns)
    {
        Time t;
        t.ns_ = ns;
        return t;
    }
    operator Stamp() const  // NOLINT
    {
        Stamp stamp;
        stamp.sec = static_cast<int32_t>(ns_ / 1000000000LL);
        stamp.nanosec = static_cast<uint32_t>(ns_ % 1000000000LL);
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
    return Time(stamp).seconds();
}

namespace detail
{
// The process's node. An inline function's static: one for the program and
// the libraries it loads
inline rclcpp::Node::SharedPtr& node()
{
    static rclcpp::Node::SharedPtr the_node;
    return the_node;
}

inline rclcpp::Node& need()
{
    if (!node()) throw std::runtime_error("snr::init() has not been called");
    return *node();
}

// What the handles (Publisher, Subscriber, Timer) hold of rclcpp. A handle
// that is a global of the program outlives the middleware's own globals, and
// a publisher destroyed after them crashes: when the program exits, what is
// still held is let go first, and the node after it (roscpp's handles are
// safe as globals; these are too)
struct Held
{
    std::weak_ptr<void> slot;
    void (*drop)(void*);
};

struct HeldList
{
    std::mutex mutex;
    std::vector<Held> all;
    size_t tidy_at = 64;
};

inline HeldList& held_list()
{
    static HeldList list;
    return list;
}

template <class E>
std::shared_ptr<std::shared_ptr<E>> hold(std::shared_ptr<E> entity)
{
    auto slot = std::make_shared<std::shared_ptr<E>>(std::move(entity));
    HeldList& list = held_list();
    std::lock_guard<std::mutex> lock(list.mutex);
    if (list.all.size() >= list.tidy_at)
    {
        // Handles that are gone: a node that makes and drops many
        list.all.erase(std::remove_if(list.all.begin(), list.all.end(), [](const Held& h) { return h.slot.expired(); }),
                       list.all.end());
        list.tidy_at = std::max<size_t>(64, 2 * list.all.size());
    }
    list.all.push_back(Held{slot, [](void* s) { static_cast<std::shared_ptr<E>*>(s)->reset(); }});
    return slot;
}

inline void release_all()
{
    HeldList& list = held_list();
    std::vector<Held> all;
    {
        std::lock_guard<std::mutex> lock(list.mutex);
        all.swap(list.all);
    }
    for (const Held& h : all)
    {
        if (std::shared_ptr<void> slot = h.slot.lock()) h.drop(slot.get());
    }
    node().reset();
}

// The parameter's value as T, whatever type it was given in: a launch file
// writes 1 for 1.0, and roscpp took that
template <class T>
T convert(const rclcpp::Parameter& p, const T& fallback, const std::string& name)
{
    using rclcpp::ParameterType;
    const ParameterType type = p.get_type();
    if constexpr (std::is_same_v<T, bool>)
    {
        if (type == ParameterType::PARAMETER_BOOL) return p.as_bool();
        if (type == ParameterType::PARAMETER_INTEGER) return p.as_int() != 0;
        if (type == ParameterType::PARAMETER_STRING) return p.as_string() == "true" || p.as_string() == "1";
    }
    else if constexpr (std::is_integral_v<T>)
    {
        if (type == ParameterType::PARAMETER_INTEGER) return static_cast<T>(p.as_int());
        if (type == ParameterType::PARAMETER_DOUBLE) return static_cast<T>(std::llround(p.as_double()));
        if (type == ParameterType::PARAMETER_BOOL) return static_cast<T>(p.as_bool());
    }
    else if constexpr (std::is_floating_point_v<T>)
    {
        if (type == ParameterType::PARAMETER_DOUBLE) return static_cast<T>(p.as_double());
        if (type == ParameterType::PARAMETER_INTEGER) return static_cast<T>(p.as_int());
    }
    else if constexpr (std::is_same_v<T, std::string>)
    {
        if (type == ParameterType::PARAMETER_STRING) return p.as_string();
        if (type != ParameterType::PARAMETER_NOT_SET) return p.value_to_string();
    }
    else if constexpr (std::is_same_v<T, std::vector<double>>)
    {
        if (type == ParameterType::PARAMETER_DOUBLE_ARRAY) return p.as_double_array();
        if (type == ParameterType::PARAMETER_INTEGER_ARRAY)
        {
            const auto values = p.as_integer_array();
            return std::vector<double>(values.begin(), values.end());
        }
    }
    else if constexpr (std::is_same_v<T, std::vector<std::string>>)
    {
        if (type == ParameterType::PARAMETER_STRING_ARRAY) return p.as_string_array();
    }
    else
    {
        static_assert(sizeof(T) == 0, "snr::param: a type this header does not know");
    }
    if (type != ParameterType::PARAMETER_NOT_SET)
    {
        RCLCPP_WARN(need().get_logger(), "parameter '%s' is of a type that is not the one asked for: the default is used",
                    name.c_str());
    }
    return fallback;
}

template <class T>
rclcpp::ParameterValue value_of(const T& v)
{
    if constexpr (std::is_same_v<T, bool>) return rclcpp::ParameterValue(v);
    else if constexpr (std::is_integral_v<T>) return rclcpp::ParameterValue(static_cast<int64_t>(v));
    else if constexpr (std::is_floating_point_v<T>) return rclcpp::ParameterValue(static_cast<double>(v));
    else return rclcpp::ParameterValue(v);
}

// ROS 2 writes a parameter's group with a dot: roscpp's "fsm/replan_time" is
// "fsm.replan_time" here, in the node and in what a launch file sets
inline std::string param_name(std::string name)
{
    std::replace(name.begin(), name.end(), '/', '.');
    return name;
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
    if (!rclcpp::ok()) rclcpp::init(argc, argv);
    // The list first: it is still there when release_all() runs
    detail::held_list();
    detail::node() = std::make_shared<rclcpp::Node>(name);
    static bool registered = false;
    if (!registered)
    {
        registered = true;
        std::atexit(detail::release_all);
    }
}

// The rclcpp node, for what this header does not cover (message_filters)
inline rclcpp::Node::SharedPtr node()
{
    detail::need();
    return detail::node();
}

inline bool ok()
{
    return rclcpp::ok();
}

inline void shutdown()
{
    rclcpp::shutdown();
}

// Callbacks, one at a time, until the node is shut down
inline void spin()
{
    if (!rclcpp::ok()) return;
    try
    {
        rclcpp::spin(node());
    }
    catch (const rclcpp::exceptions::RCLError&)
    {
        if (rclcpp::ok()) throw;
    }
}

// The callbacks that are due, and back. After a Ctrl-C it does nothing, as
// in roscpp: rclcpp throws when the signal came since the loop asked ok()
inline void spin_some()
{
    if (!rclcpp::ok()) return;
    try
    {
        rclcpp::spin_some(node());
    }
    catch (const rclcpp::exceptions::RCLError&)
    {
        if (rclcpp::ok()) throw;
    }
}

// Now, on the node's clock
inline Time now()
{
    return Time::nanoseconds(detail::need().now().nanoseconds());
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
    if (!rclcpp::ok()) return;
    detail::need().get_clock()->sleep_for(rclcpp::Duration::from_seconds(seconds));
}

// Whether the node's clock is a simulator's (/clock)
inline bool sim_time()
{
    return detail::need().get_parameter("use_sim_time").as_bool();
}

inline std::string node_name()
{
    return detail::need().get_fully_qualified_name();
}

// -- Parameters -------------------------------------------------------------

// The node's parameter, or the fallback when it was not given
template <class T>
T param(const std::string& given, const T& fallback)
{
    rclcpp::Node& n = detail::need();
    const std::string name = detail::param_name(given);
    if (!n.has_parameter(name))
    {
        rcl_interfaces::msg::ParameterDescriptor any;
        any.dynamic_typing = true;
        n.declare_parameter(name, detail::value_of(fallback), any);
    }
    return detail::convert<T>(n.get_parameter(name), fallback, name);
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
    value = param<T>(name, value);
    rclcpp::Node& n = detail::need();
    return n.get_node_parameters_interface()->get_parameter_overrides().count(detail::param_name(name)) > 0;
}

// Gives the node's parameter a value, for what reads it afterwards (a test
// that makes its object more than once)
template <class T>
void set_param(const std::string& given, const T& value)
{
    rclcpp::Node& n = detail::need();
    const std::string name = detail::param_name(given);
    if (n.has_parameter(name))
    {
        n.set_parameter(rclcpp::Parameter(name, detail::value_of(value)));
        return;
    }
    rcl_interfaces::msg::ParameterDescriptor any;
    any.dynamic_typing = true;
    n.declare_parameter(name, detail::value_of(value), any);
}

// -- Topics and timers ------------------------------------------------------

template <class M>
class Publisher
{
public:
    Publisher() = default;
    explicit Publisher(typename rclcpp::Publisher<M>::SharedPtr p) : p_(detail::hold(std::move(p))) {}
    void publish(const M& message) const
    {
        if (*this) (*p_)->publish(message);
    }
    size_t subscribers() const { return *this ? (*p_)->get_subscription_count() : 0; }
    explicit operator bool() const { return p_ && *p_; }

private:
    std::shared_ptr<typename rclcpp::Publisher<M>::SharedPtr> p_;
};

class Subscriber
{
public:
    Subscriber() = default;
    explicit Subscriber(rclcpp::SubscriptionBase::SharedPtr s) : s_(detail::hold(std::move(s))) {}
    size_t publishers() const { return *this ? (*s_)->get_publisher_count() : 0; }
    void shutdown() { s_.reset(); }
    explicit operator bool() const { return s_ && *s_; }

private:
    std::shared_ptr<rclcpp::SubscriptionBase::SharedPtr> s_;
};

class Timer
{
public:
    Timer() = default;
    explicit Timer(rclcpp::TimerBase::SharedPtr t) : t_(detail::hold(std::move(t))) {}
    void stop()
    {
        if (*this) (*t_)->cancel();
    }
    void start()
    {
        if (*this) (*t_)->reset();
    }
    explicit operator bool() const { return t_ && *t_; }

private:
    std::shared_ptr<rclcpp::TimerBase::SharedPtr> t_;
};

// How a subscription takes its messages
enum class Qos
{
    Reliable,  // every message, as roscpp (the default)
    Sensor,    // the newest; takes from publishers of either kind (a sensor's driver)
    Latched,   // and the last one sent before the subscription was made;
               // takes nothing from a publisher that is not latched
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
        rclcpp::QoS qos(rclcpp::KeepLast(depth > 0 ? depth : 1));
        if (latched) qos.transient_local();
        return Publisher<M>(detail::need().create_publisher<M>(resolve(topic), qos));
    }

    // callback(const M&)
    template <class M, class F>
    Subscriber subscribe(const std::string& topic, size_t depth, F&& callback, Qos kind = Qos::Reliable) const
    {
        rclcpp::QoS qos(rclcpp::KeepLast(depth > 0 ? depth : 1));
        if (kind == Qos::Sensor) qos.best_effort();
        if (kind == Qos::Latched) qos.transient_local();
        std::function<void(const M&)> f = std::forward<F>(callback);
        return Subscriber(detail::need().create_subscription<M>(
            resolve(topic), qos, [f](const std::shared_ptr<const M>& message) { f(*message); }));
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
        rclcpp::Node& n = detail::need();
        return Timer(rclcpp::create_timer(&n, n.get_clock(), rclcpp::Duration::from_seconds(period),
                                          std::move(callback)));
    }

    // Every `period` seconds of this computer's clock
    Timer wall_timer(double period, std::function<void()> callback) const
    {
        return Timer(detail::need().create_wall_timer(std::chrono::duration<double>(period), std::move(callback)));
    }

private:
    std::string prefix_;
};

// A loop at a rate, on the node's clock (the simulator's with use_sim_time),
// as ros::Rate. A loop that is late does not hurry to catch up
class Rate
{
public:
    explicit Rate(double hz) : period_(1.0 / hz), sim_(sim_time()) {}
    void sleep()
    {
        const Time start = now();
        // The first time, and when the clock went back (a simulator started again)
        if (next_.is_zero() || start + period_ < next_) next_ = start;
        next_ += period_;
        if (start > next_)
        {
            next_ = start;
            return;
        }
        while (ok())
        {
            const double left = (next_ - now()).seconds();
            if (left <= 0.0) break;
            // A simulator's clock is not this computer's: looked at again soon
            snr::sleep(sim_ ? std::min(left, 0.001) : left);
        }
    }

private:
    Duration period_;
    bool sim_;
    Time next_;
};
}  // namespace snr

// -- The log ----------------------------------------------------------------
// printf's form, as ROS_INFO, and the stream's, as ROS_INFO_STREAM

#define SNR_LOGGER (::snr::detail::need().get_logger())
#define SNR_DEBUG(...) RCLCPP_DEBUG(SNR_LOGGER, __VA_ARGS__)
#define SNR_INFO(...) RCLCPP_INFO(SNR_LOGGER, __VA_ARGS__)
#define SNR_WARN(...) RCLCPP_WARN(SNR_LOGGER, __VA_ARGS__)
#define SNR_ERROR(...) RCLCPP_ERROR(SNR_LOGGER, __VA_ARGS__)
#define SNR_FATAL(...) RCLCPP_FATAL(SNR_LOGGER, __VA_ARGS__)
#define SNR_DEBUG_STREAM(args) RCLCPP_DEBUG_STREAM(SNR_LOGGER, args)
#define SNR_INFO_STREAM(args) RCLCPP_INFO_STREAM(SNR_LOGGER, args)
#define SNR_WARN_STREAM(args) RCLCPP_WARN_STREAM(SNR_LOGGER, args)
#define SNR_ERROR_STREAM(args) RCLCPP_ERROR_STREAM(SNR_LOGGER, args)
#define SNR_FATAL_STREAM(args) RCLCPP_FATAL_STREAM(SNR_LOGGER, args)
// Once in the process
#define SNR_INFO_ONCE(...) RCLCPP_INFO_ONCE(SNR_LOGGER, __VA_ARGS__)
#define SNR_WARN_ONCE(...) RCLCPP_WARN_ONCE(SNR_LOGGER, __VA_ARGS__)
#define SNR_ERROR_ONCE(...) RCLCPP_ERROR_ONCE(SNR_LOGGER, __VA_ARGS__)
// At most once in `seconds` of this computer's clock
#define SNR_THROTTLE_CLOCK (*::snr::detail::throttle_clock())
#define SNR_DEBUG_THROTTLE(seconds, ...) \
    RCLCPP_DEBUG_THROTTLE(SNR_LOGGER, SNR_THROTTLE_CLOCK, static_cast<int64_t>((seconds)*1000), __VA_ARGS__)
#define SNR_INFO_THROTTLE(seconds, ...) \
    RCLCPP_INFO_THROTTLE(SNR_LOGGER, SNR_THROTTLE_CLOCK, static_cast<int64_t>((seconds)*1000), __VA_ARGS__)
#define SNR_WARN_THROTTLE(seconds, ...) \
    RCLCPP_WARN_THROTTLE(SNR_LOGGER, SNR_THROTTLE_CLOCK, static_cast<int64_t>((seconds)*1000), __VA_ARGS__)
#define SNR_ERROR_THROTTLE(seconds, ...) \
    RCLCPP_ERROR_THROTTLE(SNR_LOGGER, SNR_THROTTLE_CLOCK, static_cast<int64_t>((seconds)*1000), __VA_ARGS__)

namespace snr
{
namespace detail
{
inline rclcpp::Clock* throttle_clock()
{
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return &clock;
}
}  // namespace detail
}  // namespace snr

#endif  // STAR_NAV_ROS_ROS_H
