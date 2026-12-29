// Wire protocol shared with the MuJoCo simulator.
// Mirrors mujoco_sim/star_nav_mujoco/protocol.py; keep both in sync.
#pragma once

#include <cstdint>

namespace mujoco_bridge {

constexpr uint16_t kProtocolVersion = 5;

constexpr char kTopicState[] = "state";
constexpr char kTopicDepth[] = "depth";
constexpr char kTopicLidar[] = "lidar";
constexpr char kTopicWorld[] = "world";
constexpr char kTopicImage[] = "image";
constexpr char kTopicCmd[] = "cmd";
constexpr char kTopicVel[] = "vel";
constexpr char kTopicDraw[] = "draw";
constexpr char kTopicHands[] = "hands";
constexpr char kTopicObject[] = "object";
constexpr char kTopicReach[] = "reach";
constexpr char kTopicGrip[] = "grip";

#pragma pack(push, 1)

struct StateMsg {
  uint16_t version;
  uint16_t pad0;
  double t;
  double pos[3];
  double quat[4];   // w, x, y, z
  double vel[3];    // world frame
  double omega[3];  // body frame
  uint32_t contacts;
  uint32_t pad1;
};

// Followed by width * height uint16 depth values in millimetres.
struct DepthHeader {
  uint16_t version;
  uint16_t width;
  uint16_t height;
  uint16_t pad0;
  double t;
  double pos[3];   // optical frame in world
  double quat[4];  // w, x, y, z
  float fx, fy, cx, cy;
};

// Followed by count * 3 float32 x, y, z in the sensor frame (x forward, z up).
struct LidarHeader {
  uint16_t version;
  uint16_t beams;
  uint32_t count;
  double t;
  double pos[3];   // sensor origin in world
  double quat[4];  // w, x, y, z
};

// Followed by width * height * 3 uint8 red, green, blue (row-major, top row
// first): the colour image of the depth camera's view.
struct ImageHeader {
  uint16_t version;
  uint16_t width;
  uint16_t height;
  uint16_t pad0;
  double t;
};

// Followed by `count` ObstacleMsg records.
struct WorldHeader {
  uint16_t version;
  uint16_t pad0;
  uint32_t count;
};

enum ObstacleKind : uint8_t { kPillar = 0, kRing = 1 };

struct ObstacleMsg {
  uint8_t kind;
  uint8_t pad[3];
  float x, y, z;
  float a, b;  // pillar: radius, height; ring: semi-axes
  float yaw;
};

struct CmdMsg {
  uint16_t version;
  uint16_t pad0;
  uint32_t pad1;
  double t;
  double pos[3];
  double vel[3];
  double acc[3];
  double yaw;
  double yaw_rate;
};

// Body-frame velocity for a ground robot.
struct VelMsg {
  uint16_t version;
  uint16_t pad0;
  uint32_t pad1;
  double t;
  double forward;   // m/s
  double sideways;  // m/s, to the left
  double turn;      // rad/s, counter-clockwise
};

// A path of the planner's to show in the viewer. Followed by count * 3
// float32 x, y, z in the world frame.
enum DrawLayer : uint16_t {
  kDrawPlan = 0,
  kDrawRoute = 1,
  kDrawCandidates = 2,
  kDrawWaypoints = 3
};

struct DrawHeader {
  uint16_t version;
  uint16_t layer;
  uint32_t count;
};

// Followed by `count` HandMsg records: the state of a robot's hands, and
// (grip) the openings its hands are to have.
struct HandsHeader {
  uint16_t version;
  uint16_t pad0;
  uint32_t count;
  double t;
};

struct HandMsg {
  char name[16];   // zeros at the end
  double pos[3];   // of the fingertips
  double quat[4];  // w, x, y, z
  double opening;  // m between the fingers
};

struct ObjectMsg {
  uint16_t version;
  uint16_t pad0;
  uint32_t pad1;
  double t;
  char name[16];
  double pos[3];
  double quat[4];  // w, x, y, z
};

enum HandsFrame : uint16_t { kFrameWorld = 0, kFrameBody = 1 };

// Followed by `count` HandMsg records: where the hands are to be in `seconds`.
struct ReachHeader {
  uint16_t version;
  uint16_t frame;
  uint32_t count;
  double t;
  double seconds;
};

#pragma pack(pop)

static_assert(sizeof(StateMsg) == 124, "StateMsg layout");
static_assert(sizeof(DepthHeader) == 88, "DepthHeader layout");
static_assert(sizeof(LidarHeader) == 72, "LidarHeader layout");
static_assert(sizeof(WorldHeader) == 8, "WorldHeader layout");
static_assert(sizeof(ImageHeader) == 16, "ImageHeader layout");
static_assert(sizeof(ObstacleMsg) == 28, "ObstacleMsg layout");
static_assert(sizeof(CmdMsg) == 104, "CmdMsg layout");
static_assert(sizeof(VelMsg) == 40, "VelMsg layout");
static_assert(sizeof(DrawHeader) == 8, "DrawHeader layout");
static_assert(sizeof(HandsHeader) == 16, "HandsHeader layout");
static_assert(sizeof(HandMsg) == 80, "HandMsg layout");
static_assert(sizeof(ObjectMsg) == 88, "ObjectMsg layout");
static_assert(sizeof(ReachHeader) == 24, "ReachHeader layout");

}  // namespace mujoco_bridge
