#include "roverwatch_core/supervisor.hpp"

#include <algorithm>
#include <cmath>

namespace roverwatch {

namespace {

double clamp_abs(double value, double limit) { return std::clamp(value, -limit, limit); }

// Move `from` towards `to` by at most `up` per tick when speeding up and at
// most `down` when slowing down (or reversing).
double rate_limit(double from, double to, double up, double down) {
  const bool speeding_up = std::abs(to) > std::abs(from) && (from == 0.0 || (to > 0) == (from > 0));
  const double step = speeding_up ? up : down;
  return from + std::clamp(to - from, -step, step);
}

}  // namespace

const char* reason_name(Reason reason) {
  switch (reason) {
    case kPlannerTimeout: return "PLANNER_TIMEOUT";
    case kScanStale: return "SCAN_STALE";
    case kScanInvalid: return "SCAN_INVALID";
    case kCollisionGuard: return "COLLISION_GUARD";
    case kPersonTooClose: return "PERSON_TOO_CLOSE";
    case kPersonSlowdown: return "PERSON_SLOWDOWN";
    case kSpeedLimit: return "SPEED_LIMIT";
    case kAccelLimit: return "ACCEL_LIMIT";
    case kRecovering: return "RECOVERING";
  }
  return "UNKNOWN";
}

Supervisor::Supervisor(const Config& config, const Map& map) : config_(config), walls_(map) {
  // Widen every wall cell by map_tolerance, so a LiDAR hit a few cm off a wall
  // (noise, small pose error) still counts as wall.
  const int r = static_cast<int>(std::ceil(config.map_tolerance / map.resolution));
  std::fill(walls_.occupied.begin(), walls_.occupied.end(), 0);
  for (int y = 0; y < map.height; ++y) {
    for (int x = 0; x < map.width; ++x) {
      if (!map.occupied[y * map.width + x]) continue;
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int nx = x + dx, ny = y + dy;
          if (dx * dx + dy * dy > r * r || nx < 0 || ny < 0 || nx >= map.width || ny >= map.height) continue;
          walls_.occupied[ny * map.width + nx] = 1;
        }
      }
    }
  }
}

bool Supervisor::is_wall(double x, double y) const {
  const int cx = static_cast<int>(std::floor((x - walls_.origin_x) / walls_.resolution));
  const int cy = static_cast<int>(std::floor((y - walls_.origin_y) / walls_.resolution));
  if (cx < 0 || cy < 0 || cx >= walls_.width || cy >= walls_.height) return false;  // off the map: unexpected
  return walls_.occupied[cy * walls_.width + cx] != 0;
}

// Gaps from the robot's edge to the nearest LiDAR hit ahead, in the direction
// of travel (+1 forward, -1 reverse). Behind the robot doesn't matter: it isn't
// going there. Turning on the spot needs no check, since the robot is round.
Supervisor::Distances Supervisor::measure(const Inputs& in, double direction) const {
  Distances d;
  const Scan& scan = in.scan;
  const double cos_t = std::cos(in.pose.theta), sin_t = std::sin(in.pose.theta);
  for (std::size_t i = 0; i < scan.count; ++i) {
    const double range = scan.ranges[i];
    if (!(range >= scan.range_min && range < scan.range_max)) continue;  // no hit, or bad reading
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double ahead = direction * range * std::cos(angle);  // along the direction of travel
    const double side = range * std::sin(angle);
    if (ahead <= 0.0) continue;

    // Tier 1, any obstacle: only hits in the strip the robot will sweep through.
    if (std::abs(side) < config_.robot_radius + config_.collision_margin) {
      d.obstacle = std::min(d.obstacle, ahead - config_.robot_radius);
    }

    // Tier 2, likely people: any hit ahead that isn't a known wall. People move,
    // so this looks at the whole half-plane ahead, not just the strip.
    const double map_x = in.pose.x + range * std::cos(angle) * cos_t - side * sin_t;
    const double map_y = in.pose.y + range * std::cos(angle) * sin_t + side * cos_t;
    if (!is_wall(map_x, map_y)) {
      d.person = std::min(d.person, range - config_.robot_radius);
    }
  }
  return d;
}

Output Supervisor::step(const Inputs& in) {
  const Config& c = config_;
  Output out;
  Velocity cmd = in.command;
  bool full_stop = false;    // stop everything: inputs can't be trusted
  bool linear_stop = false;  // stop driving, turning allowed: something ahead

  // SR-05: planner gone quiet.
  if (in.now - in.command_stamp > c.command_timeout) {
    full_stop = true;
    out.reasons |= kPlannerTimeout;
  }

  // SR-06: LiDAR stale or garbage. Without it, distances can't be trusted.
  bool scan_usable = true;
  if (in.now - in.scan.stamp > c.scan_timeout) {
    scan_usable = false;
    out.reasons |= kScanStale;
  } else {
    std::size_t invalid = 0;
    for (std::size_t i = 0; i < in.scan.count; ++i) {
      if (std::isnan(in.scan.ranges[i]) || in.scan.ranges[i] < 0.0f) ++invalid;
    }
    if (in.scan.count == 0 || invalid > c.max_invalid_fraction * static_cast<double>(in.scan.count)) {
      scan_usable = false;
      out.reasons |= kScanInvalid;
    }
  }
  if (!scan_usable) full_stop = true;

  // SR-03: hard speed limits.
  const Velocity requested = cmd;
  cmd.linear = clamp_abs(cmd.linear, c.max_linear);
  cmd.angular = clamp_abs(cmd.angular, c.max_angular);
  if (cmd.linear != requested.linear || cmd.angular != requested.angular) out.reasons |= kSpeedLimit;

  // SR-10, SR-02, SR-01: obstacles and people ahead.
  if (scan_usable) {
    const double direction = cmd.linear < 0.0 ? -1.0 : 1.0;
    const Distances d = measure(in, direction);
    out.nearest_obstacle = d.obstacle;
    out.nearest_person = d.person;

    const double v = std::abs(in.measured.linear);
    const double stopping = v * c.reaction_time + v * v / (2.0 * c.brake_decel);
    const double person_stop = c.protective_distance + stopping;

    if (cmd.linear != 0.0) {
      if (d.obstacle < stopping + c.collision_margin) {
        linear_stop = true;
        out.reasons |= kCollisionGuard;
      }
      if (d.person < person_stop) {
        linear_stop = true;
        out.reasons |= kPersonTooClose;
      } else if (d.person < c.slowdown_distance) {
        // Full speed at slowdown_distance, falling linearly to zero at the stop line.
        const double span = c.slowdown_distance - person_stop;  // <= 0 only at absurd speeds: then stop
        const double cap = span > 0.0 ? c.max_linear * (d.person - person_stop) / span : 0.0;
        if (std::abs(cmd.linear) > cap) {
          cmd.linear = direction * cap;
          out.reasons |= kPersonSlowdown;
        }
      }
    }
  }

  // SR-09: once stopped, stay stopped until the cause has been gone a while,
  // so a flickering fault can't make the robot lurch on and off.
  if (full_stop) last_full_stop_ = in.now;
  if (linear_stop) last_linear_stop_ = in.now;
  if (!full_stop && in.now - last_full_stop_ < c.recovery_time) {
    full_stop = true;
    out.reasons |= kRecovering;
  }
  if (!linear_stop && in.now - last_linear_stop_ < c.recovery_time) {
    linear_stop = true;
    out.reasons |= kRecovering;
  }
  if (full_stop) cmd = Velocity{};
  if (linear_stop) cmd.linear = 0.0;

  // SR-04: limit acceleration. Stops happen here too, at brake_decel, which is
  // the braking the stopping distance above assumes.
  Velocity limited;
  limited.linear = rate_limit(last_output_.linear, cmd.linear, c.max_accel * c.dt, c.brake_decel * c.dt);
  limited.angular = rate_limit(last_output_.angular, cmd.angular, c.max_angular_accel * c.dt,
                               c.max_angular_accel * c.dt);
  if (limited.linear != cmd.linear || limited.angular != cmd.angular) out.reasons |= kAccelLimit;

  out.command = limited;
  last_output_ = limited;
  return out;
}

}  // namespace roverwatch
