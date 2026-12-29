// Thin ROS bridge for the standalone MuJoCo simulator.
//
// Receives state, depth and world messages from the simulator over ZeroMQ and
// republishes them with the topics and conventions of the original kinematic
// simulator, and forwards the planner's position command back.
//
//   simulator --state--> nav_msgs/Odometry          odom
//             --depth--> sensor_msgs/Image (16UC1)  depth
//                        geometry_msgs/PoseStamped  camera_pose
//             --image--> sensor_msgs/Image (rgb8)   image (the depth camera's
//                        view in colour, when the simulator renders it)
//             --lidar--> sensor_msgs/PointCloud2    lidar_cloud (world frame)
//                        geometry_msgs/PoseStamped  lidar_pose
//             --world--> sensor_msgs/PointCloud2    global_cloud (latched)
//                        visualization_msgs/MarkerArray  obstacles (latched,
//                        exact geometry for RViz and accuracy tests)
//                        std_msgs/UInt32            contacts
//             --hands--> sensor_msgs/MultiDOFJointState  hands/state (where
//                        the fingertips are, world frame)
//                        sensor_msgs/JointState     hands/opening (m between
//                        the fingers)
//             --object-> geometry_msgs/PoseStamped  objects/<name> (the true
//                        poses of the simulator's --task)
//   simulator <--cmd---- quadrotor_msgs/PositionCommand  pos_cmd
//             <--vel---- geometry_msgs/TwistStamped      cmd_vel (ground
//                        robots: body-frame velocity from a planner that
//                        steers the robot itself)
//             <--reach-- trajectory_msgs/MultiDOFJointTrajectory  hands/goal
//                        (its first point: where the hands are to be, and
//                        when; frame world, or base: the robot carries them
//                        and walks. No point: back to where it carries them)
//             <--grip--- sensor_msgs/JointState     hands/grip (openings, m)
//             <--draw--- nav_msgs/Path              plan_path, route_path
//                        visualization_msgs/Marker  plan_marker (line strip)
//                        sensor_msgs/PointCloud2    candidate_paths
//                        visualization_msgs/MarkerArray  waypoint_markers
//                        (the planner's paths, shown in the simulator's
//                        viewer and recording)
//
// With use_sim_time the bridge also publishes /clock from the simulator, so
// the planning stack runs on simulated time and stays consistent with the
// physics even when the simulator runs slower than real time.

#include <atomic>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

#include <zmq.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/multi_dof_joint_state.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <star_nav_ros/ros.h>

#include "protocol.h"

namespace mujoco_bridge {

class Bridge {
 public:
  explicit Bridge(const snr::Node& nh) : nh_(nh) {
    snr::param("state_address", state_address_, "tcp://127.0.0.1:5555");
    snr::param("cmd_address", cmd_address_, "tcp://127.0.0.1:5556");
    snr::param("world_frame", world_frame_, "world");
    snr::param("camera_frame", camera_frame_, "camera");
    snr::param("cloud_resolution", cloud_resolution_, 0.1);
    // Ring geometry in the simulator (scene.RING_SEGMENTS, scene.RING_TUBE).
    snr::param("ring_segments", ring_segments_, 24);
    snr::param("ring_tube", ring_tube_, 0.04);

    odom_pub_ = nh.advertise<nav_msgs::msg::Odometry>("odom", 50);
    depth_pub_ = nh.advertise<sensor_msgs::msg::Image>("depth", 5);
    pose_pub_ = nh.advertise<geometry_msgs::msg::PoseStamped>("camera_pose", 5);
    image_pub_ = nh.advertise<sensor_msgs::msg::Image>("image", 2);
    cloud_pub_ = nh.advertise<sensor_msgs::msg::PointCloud2>("global_cloud", 1, true);
    contacts_pub_ = nh.advertise<std_msgs::msg::UInt32>("contacts", 1, true);
    obstacles_pub_ = nh.advertise<visualization_msgs::msg::MarkerArray>("obstacles", 1, true);
    lidar_pub_ = nh.advertise<sensor_msgs::msg::PointCloud2>("lidar_cloud", 5);
    lidar_pose_pub_ = nh.advertise<geometry_msgs::msg::PoseStamped>("lidar_pose", 5);
    sim_time_ = snr::sim_time();
    if (sim_time_) clock_pub_ = nh.advertise<rosgraph_msgs::msg::Clock>("/clock", 10);
    cmd_sub_ = nh.subscribe("pos_cmd", 10, &Bridge::onCommand, this);
    vel_sub_ = nh.subscribe("cmd_vel", 10, &Bridge::onVelocity, this);
    hands_pub_ = nh.advertise<sensor_msgs::msg::MultiDOFJointState>("hands/state", 5);
    opening_pub_ = nh.advertise<sensor_msgs::msg::JointState>("hands/opening", 5);
    reach_sub_ = nh.subscribe("hands/goal", 5, &Bridge::onReach, this);
    grip_sub_ = nh.subscribe("hands/grip", 5, &Bridge::onGrip, this);
    // The planner's paths, drawn in the simulator's viewer and recording.
    // Points in another frame than the world's are taken as in the robot's
    // (heading only, like CMU's "vehicle" frame). draw_height, if set, puts
    // every point at that height from the robot's body: a ground robot's
    // paths on the ground under it.
    snr::param("draw_height", draw_height_, draw_height_);
    snr::param("candidate_resolution", candidate_resolution_, 0.08);
    plan_path_sub_ = nh.subscribe<nav_msgs::msg::Path>(
        "plan_path", 2, [this](const nav_msgs::msg::Path& path) { onPath(path, kDrawPlan); });
    route_path_sub_ = nh.subscribe<nav_msgs::msg::Path>(
        "route_path", 2, [this](const nav_msgs::msg::Path& path) { onPath(path, kDrawRoute); });
    plan_marker_sub_ = nh.subscribe("plan_marker", 2, &Bridge::onPlanMarker, this);
    candidates_sub_ = nh.subscribe("candidate_paths", 1, &Bridge::onCandidates, this);
    // The mission's waypoints (exploration_manager's markers, latched). Sent
    // again every second: the simulator may start after they are published.
    waypoints_sub_ =
        nh.subscribe("waypoint_markers", 1, &Bridge::onWaypoints, this, snr::Qos::Latched);
    waypoints_timer_ = nh.wall_timer(1.0, [this] { sendWaypoints(); });

    ctx_ = zmq_ctx_new();
    sub_ = zmq_socket(ctx_, ZMQ_SUB);
    for (const char* topic : {kTopicState, kTopicDepth, kTopicLidar, kTopicWorld, kTopicImage,
                              kTopicHands, kTopicObject}) {
      zmq_setsockopt(sub_, ZMQ_SUBSCRIBE, topic, std::strlen(topic));
    }
    int hwm = 20;
    zmq_setsockopt(sub_, ZMQ_RCVHWM, &hwm, sizeof(hwm));
    pub_ = zmq_socket(ctx_, ZMQ_PUB);
    if (zmq_connect(sub_, state_address_.c_str()) != 0 ||
        zmq_connect(pub_, cmd_address_.c_str()) != 0) {
      SNR_FATAL("[mujoco_bridge] cannot connect: %s", zmq_strerror(zmq_errno()));
      snr::shutdown();
      return;
    }
    SNR_INFO("[mujoco_bridge] simulator at %s, commands to %s",
             state_address_.c_str(), cmd_address_.c_str());
    running_ = true;
    thread_ = std::thread(&Bridge::receiveLoop, this);
  }

  ~Bridge() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    {
      std::lock_guard<std::mutex> lock(pub_mutex_);
      zmq_close(pub_);
    }
    zmq_close(sub_);
    zmq_ctx_term(ctx_);
  }

 private:
  // -- simulator -> ROS ------------------------------------------------------

  void receiveLoop() {
    zmq_pollitem_t item{sub_, 0, ZMQ_POLLIN, 0};
    std::vector<char> topic(16), payload;
    double last_rx = snr::wall_seconds();
    bool warned = false;
    while (running_ && snr::ok()) {
      if (zmq_poll(&item, 1, 100) <= 0) {
        if (!warned && snr::wall_seconds() - last_rx > 3.0) {
          SNR_WARN("[mujoco_bridge] no data from the simulator at %s yet",
                   state_address_.c_str());
          warned = true;
        }
        continue;
      }
      if (!receive(topic, payload)) continue;
      last_rx = snr::wall_seconds();
      warned = false;
      const std::string name(topic.data());
      if (name == kTopicState) {
        onState(payload);
      } else if (name == kTopicDepth) {
        onDepth(payload);
      } else if (name == kTopicLidar) {
        onLidar(payload);
      } else if (name == kTopicWorld) {
        onWorld(payload);
      } else if (name == kTopicImage) {
        onImage(payload);
      } else if (name == kTopicHands) {
        onHands(payload);
      } else if (name == kTopicObject) {
        onObject(payload);
      }
    }
  }

  // Reads one two-frame message. Returns false on malformed input.
  bool receive(std::vector<char>& topic, std::vector<char>& payload) {
    zmq_msg_t frame;
    zmq_msg_init(&frame);
    if (zmq_msg_recv(&frame, sub_, 0) < 0) return false;
    const size_t n = std::min<size_t>(zmq_msg_size(&frame), topic.size() - 1);
    std::memcpy(topic.data(), zmq_msg_data(&frame), n);
    topic[n] = '\0';
    bool more = zmq_msg_more(&frame);
    zmq_msg_close(&frame);
    if (!more) return false;
    zmq_msg_init(&frame);
    zmq_msg_recv(&frame, sub_, 0);
    payload.assign(static_cast<char*>(zmq_msg_data(&frame)),
                   static_cast<char*>(zmq_msg_data(&frame)) + zmq_msg_size(&frame));
    more = zmq_msg_more(&frame);
    zmq_msg_close(&frame);
    while (more) {  // drain unexpected extra frames
      zmq_msg_init(&frame);
      zmq_msg_recv(&frame, sub_, 0);
      more = zmq_msg_more(&frame);
      zmq_msg_close(&frame);
    }
    return true;
  }

  template <typename T>
  bool checkHeader(const std::vector<char>& payload, const char* what, T* out) {
    if (payload.size() < sizeof(T)) {
      SNR_WARN_THROTTLE(5.0, "[mujoco_bridge] short %s message", what);
      return false;
    }
    std::memcpy(out, payload.data(), sizeof(T));
    if (out->version != kProtocolVersion) {
      SNR_ERROR_THROTTLE(5.0, "[mujoco_bridge] %s protocol version %u, expected %u",
                         what, out->version, kProtocolVersion);
      return false;
    }
    return true;
  }

  // Maps simulator time onto ROS time. With /use_sim_time the simulator is the
  // clock; otherwise it is assumed to run in real time and is offset to now.
  snr::Time stamp(double sim_t) {
    if (sim_time_) {
      const snr::Time t(sim_t);
      const bool jumped_back = t + snr::Duration(1.0) < last_clock_;
      if (jumped_back) SNR_WARN("[mujoco_bridge] simulator time jumped back (restarted?)");
      if (t > last_clock_ || jumped_back) {
        rosgraph_msgs::msg::Clock clock;
        clock.clock = t;
        clock_pub_.publish(clock);
        last_clock_ = t;
      }
      return t;
    }
    const double now = snr::now().seconds();
    if (!have_offset_ || std::fabs(now - (sim_t + offset_)) > 0.2) {
      if (have_offset_) SNR_WARN("[mujoco_bridge] resynchronising simulator clock");
      offset_ = now - sim_t;
      have_offset_ = true;
    }
    return snr::Time(sim_t + offset_);
  }

  void onState(const std::vector<char>& payload) {
    StateMsg s;
    if (!checkHeader(payload, "state", &s)) return;
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      std::copy(s.pos, s.pos + 3, pos_);
      yaw_ = std::atan2(2.0 * (s.quat[0] * s.quat[3] + s.quat[1] * s.quat[2]),
                        1.0 - 2.0 * (s.quat[2] * s.quat[2] + s.quat[3] * s.quat[3]));
    }
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp(s.t);
    odom.header.frame_id = world_frame_;
    odom.child_frame_id = "base";
    odom.pose.pose.position.x = s.pos[0];
    odom.pose.pose.position.y = s.pos[1];
    odom.pose.pose.position.z = s.pos[2];
    odom.pose.pose.orientation.w = s.quat[0];
    odom.pose.pose.orientation.x = s.quat[1];
    odom.pose.pose.orientation.y = s.quat[2];
    odom.pose.pose.orientation.z = s.quat[3];
    // Linear velocity in the world frame, like the kinematic simulator.
    odom.twist.twist.linear.x = s.vel[0];
    odom.twist.twist.linear.y = s.vel[1];
    odom.twist.twist.linear.z = s.vel[2];
    odom.twist.twist.angular.x = s.omega[0];
    odom.twist.twist.angular.y = s.omega[1];
    odom.twist.twist.angular.z = s.omega[2];
    odom_pub_.publish(odom);

    if (s.contacts != last_contacts_) {
      if (s.contacts > last_contacts_) {
        SNR_WARN_THROTTLE(1.0, "[mujoco_bridge] robot collision (%u contact steps)",
                          s.contacts);
      }
      last_contacts_ = s.contacts;
      std_msgs::msg::UInt32 c;
      c.data = s.contacts;
      contacts_pub_.publish(c);
    }
  }

  static std::string nameOf(const char (&raw)[16]) {
    return std::string(raw, std::find(raw, raw + sizeof(raw), '\0'));
  }

  void onHands(const std::vector<char>& payload) {
    HandsHeader h;
    if (!checkHeader(payload, "hands", &h)) return;
    if (payload.size() != sizeof(h) + size_t(h.count) * sizeof(HandMsg)) {
      SNR_WARN_THROTTLE(5.0, "[mujoco_bridge] hands size mismatch");
      return;
    }
    sensor_msgs::msg::MultiDOFJointState state;
    state.header.stamp = stamp(h.t);
    state.header.frame_id = world_frame_;
    sensor_msgs::msg::JointState opening;
    opening.header = state.header;
    for (uint32_t i = 0; i < h.count; ++i) {
      HandMsg hand;
      std::memcpy(&hand, payload.data() + sizeof(h) + i * sizeof(hand), sizeof(hand));
      geometry_msgs::msg::Transform t;
      t.translation.x = hand.pos[0];
      t.translation.y = hand.pos[1];
      t.translation.z = hand.pos[2];
      t.rotation.w = hand.quat[0];
      t.rotation.x = hand.quat[1];
      t.rotation.y = hand.quat[2];
      t.rotation.z = hand.quat[3];
      state.joint_names.push_back(nameOf(hand.name));
      state.transforms.push_back(t);
      opening.name.push_back(state.joint_names.back());
      opening.position.push_back(hand.opening);
    }
    hands_pub_.publish(state);
    opening_pub_.publish(opening);
  }

  // One topic per object: another source of its pose (a detector on the
  // camera's images) can take the place of the simulator's.
  void onObject(const std::vector<char>& payload) {
    ObjectMsg o;
    if (!checkHeader(payload, "object", &o)) return;
    const std::string name = nameOf(o.name);
    auto found = object_pubs_.find(name);
    if (found == object_pubs_.end()) {
      found = object_pubs_.emplace(
          name, nh_.advertise<geometry_msgs::msg::PoseStamped>("objects/" + name, 5)).first;
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp(o.t);
    pose.header.frame_id = world_frame_;
    pose.pose.position.x = o.pos[0];
    pose.pose.position.y = o.pos[1];
    pose.pose.position.z = o.pos[2];
    pose.pose.orientation.w = o.quat[0];
    pose.pose.orientation.x = o.quat[1];
    pose.pose.orientation.y = o.quat[2];
    pose.pose.orientation.z = o.quat[3];
    found->second.publish(pose);
  }

  void onDepth(const std::vector<char>& payload) {
    DepthHeader h;
    if (!checkHeader(payload, "depth", &h)) return;
    const size_t bytes = size_t(h.width) * h.height * sizeof(uint16_t);
    if (payload.size() != sizeof(h) + bytes) {
      SNR_WARN_THROTTLE(5.0, "[mujoco_bridge] depth size mismatch");
      return;
    }
    const snr::Time t = stamp(h.t);
    sensor_msgs::msg::Image img;
    img.header.stamp = t;
    img.header.frame_id = camera_frame_;
    img.width = h.width;
    img.height = h.height;
    img.encoding = sensor_msgs::image_encodings::TYPE_16UC1;
    img.is_bigendian = 0;
    img.step = h.width * sizeof(uint16_t);
    img.data.assign(payload.begin() + sizeof(h), payload.end());

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = t;
    pose.header.frame_id = world_frame_;
    pose.pose.position.x = h.pos[0];
    pose.pose.position.y = h.pos[1];
    pose.pose.position.z = h.pos[2];
    pose.pose.orientation.w = h.quat[0];
    pose.pose.orientation.x = h.quat[1];
    pose.pose.orientation.y = h.quat[2];
    pose.pose.orientation.z = h.quat[3];

    pose_pub_.publish(pose);
    depth_pub_.publish(img);
  }

  void onImage(const std::vector<char>& payload) {
    ImageHeader h;
    if (!checkHeader(payload, "image", &h)) return;
    const size_t bytes = size_t(h.width) * h.height * 3;
    if (payload.size() != sizeof(h) + bytes) {
      SNR_WARN_THROTTLE(5.0, "[mujoco_bridge] image size mismatch");
      return;
    }
    sensor_msgs::msg::Image img;
    img.header.stamp = stamp(h.t);
    img.header.frame_id = camera_frame_;
    img.width = h.width;
    img.height = h.height;
    img.encoding = sensor_msgs::image_encodings::RGB8;
    img.is_bigendian = 0;
    img.step = h.width * 3;
    img.data.assign(payload.begin() + sizeof(h), payload.end());
    image_pub_.publish(img);
  }

  // Publishes the scan in the world frame, transformed with the sensor pose at
  // the time of the scan (what a lidar-inertial odometry front end provides).
  void onLidar(const std::vector<char>& payload) {
    LidarHeader h;
    if (!checkHeader(payload, "lidar", &h)) return;
    if (payload.size() != sizeof(h) + size_t(h.count) * 3 * sizeof(float)) {
      SNR_WARN_THROTTLE(5.0, "[mujoco_bridge] lidar size mismatch");
      return;
    }
    const snr::Time t = stamp(h.t);
    const double w = h.quat[0], x = h.quat[1], y = h.quat[2], z = h.quat[3];
    const double r[3][3] = {
        {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
        {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
        {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = t;
    cloud.header.frame_id = world_frame_;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(h.count);
    sensor_msgs::PointCloud2Iterator<float> it(cloud, "x");
    const char* data = payload.data() + sizeof(h);
    for (uint32_t i = 0; i < h.count; ++i, ++it) {
      float p[3];
      std::memcpy(p, data + i * sizeof(p), sizeof(p));
      for (int k = 0; k < 3; ++k) {
        it[k] = float(h.pos[k] + r[k][0] * p[0] + r[k][1] * p[1] + r[k][2] * p[2]);
      }
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = t;
    pose.header.frame_id = world_frame_;
    pose.pose.position.x = h.pos[0];
    pose.pose.position.y = h.pos[1];
    pose.pose.position.z = h.pos[2];
    pose.pose.orientation.w = w;
    pose.pose.orientation.x = x;
    pose.pose.orientation.y = y;
    pose.pose.orientation.z = z;

    lidar_pose_pub_.publish(pose);
    lidar_pub_.publish(cloud);
  }

  void onWorld(const std::vector<char>& payload) {
    WorldHeader h;
    if (!checkHeader(payload, "world", &h)) return;
    if (payload.size() != sizeof(h) + h.count * sizeof(ObstacleMsg)) {
      SNR_WARN_THROTTLE(5.0, "[mujoco_bridge] world size mismatch");
      return;
    }
    if (payload == last_world_) return;  // unchanged; cloud is latched
    last_world_ = payload;

    std::vector<float> pts;  // x, y, z triples
    const double res = cloud_resolution_;
    for (uint32_t i = 0; i < h.count; ++i) {
      ObstacleMsg o;
      std::memcpy(&o, payload.data() + sizeof(h) + i * sizeof(o), sizeof(o));
      if (o.kind == kPillar) {
        const int n = int(std::ceil(o.a / res));
        for (int ix = -n; ix <= n; ++ix) {
          for (int iy = -n; iy <= n; ++iy) {
            const double dx = ix * res, dy = iy * res;
            if (dx * dx + dy * dy > o.a * o.a) continue;
            for (double z = 0.5 * res; z < o.b; z += res) {
              pts.insert(pts.end(), {float(o.x + dx), float(o.y + dy), float(z)});
            }
          }
        }
      } else if (o.kind == kRing) {
        const double c = std::cos(o.yaw), s = std::sin(o.yaw);
        for (double ang = 0.0; ang < 2.0 * M_PI; ang += 0.5 * res) {
          const double ly = o.a * std::cos(ang), lz = o.b * std::sin(ang);
          pts.insert(pts.end(), {float(o.x - s * ly), float(o.y + c * ly),
                                 float(o.z + lz)});
        }
      }
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = snr::now();
    cloud.header.frame_id = world_frame_;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size() / 3);
    sensor_msgs::PointCloud2Iterator<float> it(cloud, "x");
    for (size_t i = 0; i < pts.size(); i += 3, ++it) {
      it[0] = pts[i];
      it[1] = pts[i + 1];
      it[2] = pts[i + 2];
    }
    cloud_pub_.publish(cloud);
    publishObstacles(payload, h.count);
    SNR_INFO("[mujoco_bridge] world: %u obstacles, %zu cloud points", h.count,
             pts.size() / 3);
  }

  // Pillars as cylinders; rings as the same closed polyline of capsules the
  // simulator builds (marker width = tube diameter).
  void publishObstacles(const std::vector<char>& payload, uint32_t count) {
    visualization_msgs::msg::MarkerArray arr;
    for (uint32_t i = 0; i < count; ++i) {
      ObstacleMsg o;
      std::memcpy(&o, payload.data() + sizeof(WorldHeader) + i * sizeof(o), sizeof(o));
      visualization_msgs::msg::Marker m;
      m.header.frame_id = world_frame_;
      m.header.stamp = snr::now();
      m.id = int(i);
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.color.a = 1.0;
      if (o.kind == kPillar) {
        m.ns = "pillar";
        m.type = visualization_msgs::msg::Marker::CYLINDER;
        m.pose.position.x = o.x;
        m.pose.position.y = o.y;
        m.pose.position.z = o.b / 2.0;
        m.scale.x = m.scale.y = 2.0 * o.a;
        m.scale.z = o.b;
        m.color.r = 0.35, m.color.g = 0.55, m.color.b = 0.3;
      } else {
        m.ns = "ring";
        m.type = visualization_msgs::msg::Marker::LINE_STRIP;
        m.scale.x = 2.0 * ring_tube_;
        m.color.r = 0.85, m.color.g = 0.55, m.color.b = 0.2;
        const double c = std::cos(o.yaw), s = std::sin(o.yaw);
        for (int k = 0; k <= ring_segments_; ++k) {
          const double ang = 2.0 * M_PI * k / ring_segments_;
          const double ly = o.a * std::cos(ang), lz = o.b * std::sin(ang);
          geometry_msgs::msg::Point p;
          p.x = o.x - s * ly;
          p.y = o.y + c * ly;
          p.z = o.z + lz;
          m.points.push_back(p);
        }
      }
      arr.markers.push_back(m);
    }
    obstacles_pub_.publish(arr);
  }

  // -- ROS -> simulator ------------------------------------------------------

  void onCommand(const quadrotor_msgs::msg::PositionCommand& msg) {
    CmdMsg c{};
    c.version = kProtocolVersion;
    c.t = snr::seconds(msg.header.stamp);
    c.pos[0] = msg.position.x;
    c.pos[1] = msg.position.y;
    c.pos[2] = msg.position.z;
    c.vel[0] = msg.velocity.x;
    c.vel[1] = msg.velocity.y;
    c.vel[2] = msg.velocity.z;
    c.acc[0] = msg.acceleration.x;
    c.acc[1] = msg.acceleration.y;
    c.acc[2] = msg.acceleration.z;
    c.yaw = msg.yaw;
    c.yaw_rate = msg.yaw_dot;
    std::lock_guard<std::mutex> lock(pub_mutex_);
    zmq_send(pub_, kTopicCmd, std::strlen(kTopicCmd), ZMQ_SNDMORE);
    zmq_send(pub_, &c, sizeof(c), 0);
  }

  void onVelocity(const geometry_msgs::msg::TwistStamped& msg) {
    VelMsg v{};
    v.version = kProtocolVersion;
    v.t = snr::seconds(msg.header.stamp);
    v.forward = msg.twist.linear.x;
    v.sideways = msg.twist.linear.y;
    v.turn = msg.twist.angular.z;
    std::lock_guard<std::mutex> lock(pub_mutex_);
    zmq_send(pub_, kTopicVel, std::strlen(kTopicVel), ZMQ_SNDMORE);
    zmq_send(pub_, &v, sizeof(v), 0);
  }

  static bool setName(const std::string& name, HandMsg* hand) {
    if (name.size() > sizeof(hand->name)) return false;
    std::copy(name.begin(), name.end(), hand->name);
    return true;
  }

  template <typename Header>
  void sendHands(const char* topic, const Header& h, const std::vector<HandMsg>& hands) {
    std::vector<char> payload(sizeof(h) + hands.size() * sizeof(HandMsg));
    std::memcpy(payload.data(), &h, sizeof(h));
    if (!hands.empty()) {
      std::memcpy(payload.data() + sizeof(h), hands.data(), hands.size() * sizeof(HandMsg));
    }
    std::lock_guard<std::mutex> lock(pub_mutex_);
    zmq_send(pub_, topic, std::strlen(topic), ZMQ_SNDMORE);
    zmq_send(pub_, payload.data(), payload.size(), 0);
  }

  void onReach(const trajectory_msgs::msg::MultiDOFJointTrajectory& msg) {
    ReachHeader h{};
    h.version = kProtocolVersion;
    h.t = snr::seconds(msg.header.stamp);
    h.seconds = 1.5;  // for a goal without a point: back to the robot's side
    const std::string& frame = msg.header.frame_id;
    if (frame != world_frame_ && frame != "base") {
      SNR_WARN_THROTTLE(1.0, "[mujoco_bridge] hands/goal in the frame '%s': %s or base",
                        frame.c_str(), world_frame_.c_str());
      return;
    }
    h.frame = frame == world_frame_ ? kFrameWorld : kFrameBody;
    std::vector<HandMsg> hands;
    if (!msg.points.empty()) {
      const auto& point = msg.points.front();
      h.seconds = snr::Duration(point.time_from_start).seconds();
      if (point.transforms.size() != msg.joint_names.size()) {
        SNR_WARN_THROTTLE(1.0, "[mujoco_bridge] hands/goal: %zu names, %zu poses",
                          msg.joint_names.size(), point.transforms.size());
        return;
      }
      for (size_t i = 0; i < point.transforms.size(); ++i) {
        const auto& t = point.transforms[i];
        HandMsg hand{};
        if (!setName(msg.joint_names[i], &hand)) return;
        hand.pos[0] = t.translation.x;
        hand.pos[1] = t.translation.y;
        hand.pos[2] = t.translation.z;
        hand.quat[0] = t.rotation.w;
        hand.quat[1] = t.rotation.x;
        hand.quat[2] = t.rotation.y;
        hand.quat[3] = t.rotation.z;
        hands.push_back(hand);
      }
    }
    h.count = uint32_t(hands.size());
    sendHands(kTopicReach, h, hands);
  }

  void onGrip(const sensor_msgs::msg::JointState& msg) {
    if (msg.name.size() != msg.position.size()) return;
    HandsHeader h{};
    h.version = kProtocolVersion;
    h.t = snr::seconds(msg.header.stamp);
    std::vector<HandMsg> hands;
    for (size_t i = 0; i < msg.name.size(); ++i) {
      HandMsg hand{};
      if (!setName(msg.name[i], &hand)) return;
      hand.quat[0] = 1.0;
      hand.opening = msg.position[i];
      hands.push_back(hand);
    }
    h.count = uint32_t(hands.size());
    sendHands(kTopicGrip, h, hands);
  }

  // Draws points of one frame on a layer of the simulator's overlay.
  class Drawing {
   public:
    // on_ground: at draw_height from the robot, if that is set.
    Drawing(Bridge* bridge, const std::string& frame, bool on_ground = true)
        : bridge_(bridge), on_ground_(on_ground) {
      world_ = frame.empty() || frame == bridge->world_frame_;
      std::lock_guard<std::mutex> lock(bridge->pose_mutex_);
      std::copy(bridge->pos_, bridge->pos_ + 3, pos_);
      cos_ = std::cos(bridge->yaw_);
      sin_ = std::sin(bridge->yaw_);
    }

    void add(double x, double y, double z) {
      if (!world_) {
        const double bx = x, by = y;
        x = pos_[0] + cos_ * bx - sin_ * by;
        y = pos_[1] + sin_ * bx + cos_ * by;
        z += pos_[2];
      }
      if (on_ground_ && std::isfinite(bridge_->draw_height_)) {
        z = pos_[2] + bridge_->draw_height_;
      }
      for (double v : {x, y, z}) points_.push_back(float(v));
    }

    void send(DrawLayer layer) {
      DrawHeader h{kProtocolVersion, layer, uint32_t(points_.size() / 3)};
      std::vector<char> payload(sizeof(h) + points_.size() * sizeof(float));
      std::memcpy(payload.data(), &h, sizeof(h));
      if (!points_.empty()) {
        std::memcpy(payload.data() + sizeof(h), points_.data(),
                    points_.size() * sizeof(float));
      }
      std::lock_guard<std::mutex> lock(bridge_->pub_mutex_);
      zmq_send(bridge_->pub_, kTopicDraw, std::strlen(kTopicDraw), ZMQ_SNDMORE);
      zmq_send(bridge_->pub_, payload.data(), payload.size(), 0);
    }

   private:
    Bridge* bridge_;
    bool on_ground_;
    bool world_;
    double pos_[3], cos_, sin_;
    std::vector<float> points_;
  };

  void onPath(const nav_msgs::msg::Path& msg, DrawLayer layer) {
    Drawing drawing(this, msg.header.frame_id);
    for (const auto& p : msg.poses) {
      drawing.add(p.pose.position.x, p.pose.position.y, p.pose.position.z);
    }
    drawing.send(layer);
  }

  // EGO-Planner's optimal_list: its line strip (the sphere list repeats it).
  void onPlanMarker(const visualization_msgs::msg::Marker& msg) {
    if (msg.type != visualization_msgs::msg::Marker::LINE_STRIP) return;
    Drawing drawing(this, msg.header.frame_id);
    for (const auto& p : msg.points) drawing.add(p.x, p.y, p.z);
    drawing.send(kDrawPlan);
  }

  // CMU's free_paths: the points of every path it could take. One point per
  // candidate_resolution cell is enough to show them.
  void onCandidates(const sensor_msgs::msg::PointCloud2& msg) {
    Drawing drawing(this, msg.header.frame_id);
    std::unordered_set<int64_t> seen;
    sensor_msgs::PointCloud2ConstIterator<float> it(msg, "x");
    for (; it != it.end(); ++it) {
      const int64_t ix = int64_t(std::floor(it[0] / candidate_resolution_));
      const int64_t iy = int64_t(std::floor(it[1] / candidate_resolution_));
      if (!seen.insert(ix * 100003 + iy).second) continue;
      drawing.add(it[0], it[1], it[2]);
    }
    drawing.send(kDrawCandidates);
  }

  // The mission's waypoints: the spheres of the markers, where they are (a
  // ground robot's are at its body's height).
  void onWaypoints(const visualization_msgs::msg::MarkerArray& msg) {
    {
      std::lock_guard<std::mutex> lock(waypoints_mutex_);
      waypoints_.clear();
      for (const auto& m : msg.markers) {
        if (m.type != visualization_msgs::msg::Marker::SPHERE) continue;
        if (m.action != visualization_msgs::msg::Marker::ADD) continue;
        waypoints_.push_back(m.pose.position);
      }
    }
    sendWaypoints();
  }

  void sendWaypoints() {
    Drawing drawing(this, world_frame_, false);
    {
      std::lock_guard<std::mutex> lock(waypoints_mutex_);
      if (waypoints_.empty()) return;
      for (const auto& p : waypoints_) drawing.add(p.x, p.y, p.z);
    }
    drawing.send(kDrawWaypoints);
  }

  snr::Node nh_;
  std::string state_address_, cmd_address_, world_frame_, camera_frame_;
  double cloud_resolution_ = 0.1;

  snr::Publisher<nav_msgs::msg::Odometry> odom_pub_;
  snr::Publisher<sensor_msgs::msg::Image> depth_pub_, image_pub_;
  snr::Publisher<geometry_msgs::msg::PoseStamped> pose_pub_, lidar_pose_pub_;
  snr::Publisher<sensor_msgs::msg::PointCloud2> cloud_pub_, lidar_pub_;
  snr::Publisher<std_msgs::msg::UInt32> contacts_pub_;
  snr::Publisher<visualization_msgs::msg::MarkerArray> obstacles_pub_;
  snr::Publisher<rosgraph_msgs::msg::Clock> clock_pub_;
  snr::Publisher<sensor_msgs::msg::MultiDOFJointState> hands_pub_;
  snr::Publisher<sensor_msgs::msg::JointState> opening_pub_;
  std::map<std::string, snr::Publisher<geometry_msgs::msg::PoseStamped>> object_pubs_;
  snr::Subscriber reach_sub_, grip_sub_;
  int ring_segments_ = 24;
  double ring_tube_ = 0.04;
  snr::Subscriber cmd_sub_, vel_sub_;
  snr::Subscriber plan_path_sub_, route_path_sub_, plan_marker_sub_, candidates_sub_;
  snr::Subscriber waypoints_sub_;
  snr::Timer waypoints_timer_;
  std::mutex waypoints_mutex_;
  std::vector<geometry_msgs::msg::Point> waypoints_;
  double draw_height_ = std::nan("");
  double candidate_resolution_ = 0.08;
  std::mutex pose_mutex_;  // the robot's last pose, for the drawings
  double pos_[3] = {0.0, 0.0, 0.0};
  double yaw_ = 0.0;

  void* ctx_ = nullptr;
  void* sub_ = nullptr;
  void* pub_ = nullptr;
  std::mutex pub_mutex_;
  std::atomic<bool> running_{false};
  std::thread thread_;

  bool sim_time_ = false;
  snr::Time last_clock_;
  bool have_offset_ = false;
  double offset_ = 0.0;
  uint32_t last_contacts_ = UINT32_MAX;  // publish the first value
  std::vector<char> last_world_;
};

}  // namespace mujoco_bridge

int main(int argc, char** argv) {
  snr::init(argc, argv, "mujoco_bridge");
  mujoco_bridge::Bridge bridge{snr::Node()};
  snr::spin();
  return 0;
}
