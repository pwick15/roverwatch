// roverwatch safety supervisor core: plain C++17, no ROS.
//
// Sits between an untrusted planner and the wheels. Every tick it takes the
// planner's latest command plus sensor data and returns a command that obeys
// the safety requirements in spec.md (SR-xx), with reason codes for every
// change it made.
//
// Design rules (spec): fixed time step, deterministic (time is an input, never
// read from a clock), and no memory allocation in step(), so the same code
// could run on a microcontroller.
#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace roverwatch {

constexpr double kInf = std::numeric_limits<double>::infinity();

struct Velocity {
  double linear = 0.0;   // m/s, forward positive
  double angular = 0.0;  // rad/s, counter-clockwise positive
};

struct Pose {
  double x = 0.0, y = 0.0;  // m, map frame
  double theta = 0.0;       // rad
};

// A 2D LiDAR scan in the robot's frame (the LiDAR sits at the robot's centre).
// Borrowed, not copied: `ranges` points into the caller's buffer, which keeps
// step() allocation-free. Same conventions as sensor_msgs/LaserScan.
struct Scan {
  double stamp = -kInf;  // s, same clock as Inputs::now
  double angle_min = 0.0, angle_increment = 0.0;  // rad
  double range_min = 0.0, range_max = 0.0;        // m
  const float* ranges = nullptr;
  std::size_t count = 0;
};

// The known static walls, as an occupancy grid (row-major, row 0 at origin_y),
// like nav_msgs/OccupancyGrid. Used only to tell walls from likely people.
struct Map {
  double origin_x = 0.0, origin_y = 0.0;  // m, map frame position of cell (0, 0)
  double resolution = 0.05;               // m per cell
  int width = 0, height = 0;              // cells
  std::vector<std::uint8_t> occupied;     // width * height, nonzero = wall
};

struct Inputs {
  double now = 0.0;  // s
  Velocity command;  // planner's latest request
  double command_stamp = -kInf;  // s, when that request arrived
  Scan scan;
  Velocity measured;  // from odometry
  Pose pose;          // robot in the map frame
};

// Why the supervisor changed a command. A bitmask: several can apply at once.
enum Reason : std::uint32_t {
  kPlannerTimeout = 1u << 0,  // SR-05 no command recently
  kScanStale = 1u << 1,       // SR-06 newest scan too old
  kScanInvalid = 1u << 2,     // SR-06 scan empty or too many bad readings
  kCollisionGuard = 1u << 3,  // SR-10 any obstacle within stopping distance
  kPersonTooClose = 1u << 4,  // SR-02 likely person inside protective distance
  kPersonSlowdown = 1u << 5,  // SR-01 speed capped near a likely person
  kSpeedLimit = 1u << 6,      // SR-03 request above max speed
  kAccelLimit = 1u << 7,      // SR-04 change too sudden
  kRecovering = 1u << 8,      // SR-09 cause gone, waiting out recovery time
};
constexpr int kReasonCount = 9;
const char* reason_name(Reason reason);  // e.g. "PERSON_TOO_CLOSE"

struct Output {
  Velocity command;            // what to send to the wheels
  std::uint32_t reasons = 0;   // 0 = passed through unchanged (SR-08 logs the rest)
  double nearest_obstacle = kInf;  // m, gap to anything in the robot's path
  double nearest_person = kInf;    // m, gap to the nearest likely person ahead
};

// Starting values from spec.md; "robot spec" values match nav2.yaml.
struct Config {
  double dt = 0.05;  // s, step() must be called at this rate

  double max_linear = 0.5;         // m/s     SR-03
  double max_angular = 1.0;        // rad/s   SR-03
  double max_accel = 1.0;          // m/s^2   SR-04, speeding up
  double brake_decel = 1.5;        // m/s^2   SR-04, slowing down; a_brake in the stopping distance
  double max_angular_accel = 3.2;  // rad/s^2 SR-04

  double robot_radius = 0.2;  // m
  // Stopping distance = v * reaction_time + v^2 / (2 * brake_decel). Reaction
  // time covers scan age (10 Hz), our tick (20 Hz) and motor response.
  double reaction_time = 0.2;  // s

  double collision_margin = 0.1;     // m, SR-10: stop at stopping distance + this
  double protective_distance = 0.5;  // m, SR-02: stop at stopping distance + this
  double slowdown_distance = 2.0;    // m, SR-01: full speed beyond this
  double map_tolerance = 0.1;        // m, a hit this close to a mapped wall is wall

  double command_timeout = 0.2;        // s, SR-05
  double scan_timeout = 0.2;           // s, SR-06
  double max_invalid_fraction = 0.05;  // SR-06, share of NaN/negative readings tolerated
  double recovery_time = 1.0;          // s, SR-09
};

class Supervisor {
 public:
  // Allocates once, here: the map is copied and its walls widened by
  // map_tolerance so step() can check a point with one lookup.
  Supervisor(const Config& config, const Map& map);

  // One control tick. Call every config.dt seconds.
  Output step(const Inputs& in);

 private:
  struct Distances {
    double obstacle = kInf;
    double person = kInf;
  };
  Distances measure(const Inputs& in, double direction) const;
  bool is_wall(double x, double y) const;

  Config config_;
  Map walls_;                 // map with walls widened by map_tolerance
  Velocity last_output_;      // for acceleration limits
  double last_full_stop_ = -kInf;    // last tick an input fault forced a full stop
  double last_linear_stop_ = -kInf;  // last tick an obstacle forced a linear stop
};

}  // namespace roverwatch
