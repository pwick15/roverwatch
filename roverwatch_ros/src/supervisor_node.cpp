// ROS 2 wrapper around roverwatch_core: glue only, no safety logic here.
//
// Sits between the planner and the wheels:
//   cmd_vel_request (Twist, planner) --> [supervisor] --> robot/cmd_vel (TwistStamped, wheels)
// and reads robot/scan, robot/odom, map and TF (map -> base_link) for its inputs.
// Every tick it publishes supervisor/status with what it did and why (SR-08).
//
// enabled:=false is the "no supervisor" baseline: commands go straight through,
// exactly like a plain relay, but status is still computed and published, so
// runs without the supervisor log what it would have done.
#include <cmath>
#include <memory>
#include <optional>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "roverwatch_core/supervisor.hpp"
#include "roverwatch_msgs/msg/supervisor_status.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace {

using geometry_msgs::msg::Twist;
using geometry_msgs::msg::TwistStamped;
using roverwatch_msgs::msg::SupervisorStatus;

Twist to_twist(const roverwatch::Velocity& v) {
  Twist t;
  t.linear.x = v.linear;
  t.angular.z = v.angular;
  return t;
}

class SupervisorNode : public rclcpp::Node {
 public:
  SupervisorNode() : Node("supervisor"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    enabled_ = declare_parameter("enabled", true);
    // Every threshold is a parameter, defaulting to the core's (spec) values.
    auto param = [this](const char* name, double& field) { field = declare_parameter(name, field); };
    param("dt", config_.dt);
    param("max_linear", config_.max_linear);
    param("max_angular", config_.max_angular);
    param("max_accel", config_.max_accel);
    param("brake_decel", config_.brake_decel);
    param("max_angular_accel", config_.max_angular_accel);
    param("robot_radius", config_.robot_radius);
    param("reaction_time", config_.reaction_time);
    param("collision_margin", config_.collision_margin);
    param("protective_distance", config_.protective_distance);
    param("slowdown_distance", config_.slowdown_distance);
    param("map_tolerance", config_.map_tolerance);
    param("command_timeout", config_.command_timeout);
    param("scan_timeout", config_.scan_timeout);
    param("max_invalid_fraction", config_.max_invalid_fraction);
    param("recovery_time", config_.recovery_time);

    cmd_pub_ = create_publisher<TwistStamped>("robot/cmd_vel", 10);
    status_pub_ = create_publisher<SupervisorStatus>("supervisor/status", 10);

    cmd_sub_ = create_subscription<Twist>("cmd_vel_request", 10, [this](Twist::ConstSharedPtr msg) {
      command_ = *msg;
      command_stamp_ = now().seconds();
      if (!enabled_) publish_command(*msg);  // baseline: forward immediately, like a relay
    });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "robot/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { scan_ = msg; });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "robot/odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { measured_ = msg->twist.twist; });
    // The map is published once and latched (transient local), so late joiners get it.
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", rclcpp::QoS(1).transient_local().reliable(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) { on_map(*msg); });

    // Fixed rate on ROS time, which is the simulator's clock here (use_sim_time).
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(config_.dt), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "supervisor %s", enabled_ ? "enabled" : "disabled (logging only)");
  }

 private:
  void on_map(const nav_msgs::msg::OccupancyGrid& msg) {
    roverwatch::Map map;
    map.origin_x = msg.info.origin.position.x;
    map.origin_y = msg.info.origin.position.y;
    map.resolution = msg.info.resolution;
    map.width = static_cast<int>(msg.info.width);
    map.height = static_cast<int>(msg.info.height);
    map.occupied.resize(msg.data.size());
    for (std::size_t i = 0; i < msg.data.size(); ++i) map.occupied[i] = msg.data[i] >= 50;  // 100 = wall, -1 = unknown
    supervisor_.emplace(config_, map);
    RCLCPP_INFO(get_logger(), "map received (%d x %d)", map.width, map.height);
  }

  void tick() {
    if (!supervisor_) {
      if (enabled_) publish_command(Twist{});  // no map yet: hold still
      return;
    }

    roverwatch::Inputs in;
    in.now = now().seconds();
    in.command = {command_.linear.x, command_.angular.z};
    in.command_stamp = command_stamp_;
    in.measured = {measured_.linear.x, measured_.angular.z};
    if (scan_) {
      in.scan.stamp = rclcpp::Time(scan_->header.stamp).seconds();
      in.scan.angle_min = scan_->angle_min;
      in.scan.angle_increment = scan_->angle_increment;
      in.scan.range_min = scan_->range_min;
      in.scan.range_max = scan_->range_max;
      in.scan.ranges = scan_->ranges.data();
      in.scan.count = scan_->ranges.size();
    }  // no scan yet: stamp stays -inf, so the core stops (SR-06)
    try {
      const auto tf = tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
      const auto& q = tf.transform.rotation;
      const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      pose_ = {tf.transform.translation.x, tf.transform.translation.y, yaw};
    } catch (const tf2::TransformException&) {
      // Keep the last pose. A stale pose only misplaces walls, which tier 2
      // treats as possible people: more caution, not less.
    }
    in.pose = pose_;

    const roverwatch::Output out = supervisor_->step(in);
    if (enabled_) publish_command(to_twist(out.command));

    SupervisorStatus status;
    status.header.stamp = now();
    status.enabled = enabled_;
    status.requested = command_;
    status.output = to_twist(out.command);
    status.reasons = out.reasons;
    for (int i = 0; i < roverwatch::kReasonCount; ++i) {
      const auto reason = static_cast<roverwatch::Reason>(1u << i);
      if (out.reasons & reason) status.reason_names.emplace_back(roverwatch::reason_name(reason));
    }
    status.nearest_obstacle = out.nearest_obstacle;
    status.nearest_person = out.nearest_person;
    status_pub_->publish(status);
  }

  void publish_command(const Twist& twist) {
    TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.twist = twist;
    cmd_pub_->publish(msg);
  }

  bool enabled_ = true;
  roverwatch::Config config_;
  std::optional<roverwatch::Supervisor> supervisor_;  // created once the map arrives

  Twist command_;
  double command_stamp_ = -roverwatch::kInf;
  Twist measured_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  roverwatch::Pose pose_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<SupervisorStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SupervisorNode>());
  rclcpp::shutdown();
  return 0;
}
