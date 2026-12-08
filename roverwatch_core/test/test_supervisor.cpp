// Unit tests for the supervisor core: at least one per requirement in spec.md.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <new>
#include <random>
#include <vector>

#include "roverwatch_core/supervisor.hpp"

// Count heap allocations, to prove step() makes none. Replacing the global
// operator new is allowed by the standard and only affects this test binary.
static bool g_counting = false;
static int g_allocations = 0;
void* operator new(std::size_t size) {
  if (g_counting) ++g_allocations;
  if (void* p = std::malloc(size ? size : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace roverwatch {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadius = 0.2;  // robot radius: a hit at range r leaves a gap of r - kRadius

// A robot at the origin facing +x, a fresh command and a fresh, empty scan
// (360 beams, 1 degree apart, nothing in range).
struct World {
  std::vector<float> ranges = std::vector<float>(360, INFINITY);
  Inputs in;

  World() {
    in.now = in.command_stamp = in.scan.stamp = 10.0;
    in.scan.angle_min = -kPi;
    in.scan.angle_increment = 2.0 * kPi / 360.0;
    in.scan.range_min = 0.0;
    in.scan.range_max = 10.0;
  }
  // Put a LiDAR hit `range` metres away, `degrees` left of straight ahead.
  void hit(double degrees, double range) {
    const long i = std::lround(degrees + 180.0) % 360;
    ranges[static_cast<std::size_t>(i)] = static_cast<float>(range);
  }
  void request(double linear, double angular = 0.0) { in.command = {linear, angular}; }
  // Advance one tick with everything fresh.
  void tick() { in.now = in.command_stamp = in.scan.stamp = in.now + 0.05; }
  const Inputs& inputs() {
    in.scan.ranges = ranges.data();
    in.scan.count = ranges.size();
    return in;
  }
};

// Instant acceleration, so tests of other rules see their effect in one tick.
Config instant() {
  Config c;
  c.max_accel = c.max_angular_accel = 1e9;
  return c;
}

// A 10 x 10 m map centred on the robot with one wall along x = wall_x.
Map wall_at_x(double wall_x) {
  Map m;
  m.origin_x = m.origin_y = -5.0;
  m.resolution = 0.05;
  m.width = m.height = 200;
  m.occupied.assign(200 * 200, 0);
  const int col = static_cast<int>(std::floor((wall_x - m.origin_x) / m.resolution));
  for (int row = 0; row < m.height; ++row) m.occupied[row * m.width + col] = 1;
  return m;
}

const Map kNoWalls{};  // every hit counts as a likely person

bool has(const Output& out, Reason r) { return (out.reasons & r) != 0; }

// ---- SR-01: speed cap scales down with distance to the nearest person ----

TEST(SR01_PersonSlowdown, FullSpeedWhenPersonFarAway) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.hit(0, kRadius + 3.0);
  w.request(0.5);
  const Output out = s.step(w.inputs());
  EXPECT_DOUBLE_EQ(out.command.linear, 0.5);
  EXPECT_EQ(out.reasons, 0u);
}

TEST(SR01_PersonSlowdown, CapsSpeedNearPerson) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.hit(0, kRadius + 1.0);  // 1 m gap; stop line at 0.5 m, full speed at 2.0 m
  w.request(0.5);
  const Output out = s.step(w.inputs());
  EXPECT_NEAR(out.command.linear, 0.5 * (1.0 - 0.5) / (2.0 - 0.5), 1e-6);  // ranges are float32
  EXPECT_TRUE(has(out, kPersonSlowdown));
}

TEST(SR01_PersonSlowdown, CapFallsAsPersonGetsCloser) {
  double previous = INFINITY;
  for (double gap = 1.9; gap > 0.55; gap -= 0.1) {
    Supervisor s(instant(), kNoWalls);
    World w;
    w.hit(0, kRadius + gap);
    w.request(0.5);
    const double speed = s.step(w.inputs()).command.linear;
    EXPECT_LT(speed, previous) << "gap " << gap;
    previous = speed;
  }
}

TEST(SR01_PersonSlowdown, IgnoresPeopleBehindWhenDrivingForward) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.hit(180, kRadius + 0.3);
  w.request(0.5);
  EXPECT_DOUBLE_EQ(s.step(w.inputs()).command.linear, 0.5);
}

// ---- SR-02: stop when a person is inside the protective distance ----

TEST(SR02_PersonTooClose, StopsButStillAllowsTurning) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.hit(0, kRadius + 0.4);  // inside 0.5 m
  w.request(0.5, 0.8);
  const Output out = s.step(w.inputs());
  EXPECT_DOUBLE_EQ(out.command.linear, 0.0);
  EXPECT_DOUBLE_EQ(out.command.angular, 0.8);  // round robot: turning can't hit anyone
  EXPECT_TRUE(has(out, kPersonTooClose));
}

TEST(SR02_PersonTooClose, ProtectiveDistanceGrowsWithSpeed) {
  // 0.6 m gap: fine when stopped, too close at 0.5 m/s, whose stopping
  // distance (0.5 * 0.2 + 0.5^2 / 3 = 0.18 m) pushes the stop line to 0.68 m.
  for (double speed : {0.0, 0.5}) {
    Supervisor s(instant(), kNoWalls);
    World w;
    w.hit(0, kRadius + 0.6);
    w.in.measured.linear = speed;
    w.request(0.3);
    EXPECT_EQ(has(s.step(w.inputs()), kPersonTooClose), speed > 0.0) << "speed " << speed;
  }
}

TEST(SR02_PersonTooClose, StopsReversingTowardsPersonBehind) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.hit(180, kRadius + 0.3);
  w.request(-0.3);
  EXPECT_DOUBLE_EQ(s.step(w.inputs()).command.linear, 0.0);
}

// ---- Two tiers: walls on the map aren't people ----

TEST(Tiers, MappedWallDoesNotSlowTheRobot) {
  Supervisor s(instant(), wall_at_x(1.2));
  World w;
  w.hit(0, 1.2);  // the wall, 1 m gap: a person here would cap the speed
  w.request(0.5);
  const Output out = s.step(w.inputs());
  EXPECT_DOUBLE_EQ(out.command.linear, 0.5);
  EXPECT_EQ(out.nearest_person, kInf);
}

TEST(Tiers, UnmappedObstacleIsTreatedAsPerson) {
  Supervisor s(instant(), wall_at_x(3.0));
  World w;
  w.hit(0, 1.2);  // nothing mapped here
  w.request(0.5);
  EXPECT_TRUE(has(s.step(w.inputs()), kPersonSlowdown));
}

TEST(Tiers, LocalisationErrorFailsSafe) {
  // The robot thinks it's 0.3 m further along than it is, so the wall hit lands
  // off the mapped wall. It must count as a person (slow down), not vanish.
  Supervisor s(instant(), wall_at_x(1.2));
  World w;
  w.in.pose.x = 0.3;
  w.hit(0, 1.2);
  w.request(0.5);
  EXPECT_TRUE(has(s.step(w.inputs()), kPersonSlowdown));
}

// ---- SR-03: never exceed max linear and angular speed ----

TEST(SR03_SpeedLimit, ClampsBothAxes) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(2.0, -3.0);
  const Output out = s.step(w.inputs());
  EXPECT_DOUBLE_EQ(out.command.linear, 0.5);
  EXPECT_DOUBLE_EQ(out.command.angular, -1.0);
  EXPECT_TRUE(has(out, kSpeedLimit));
}

TEST(SR03_SpeedLimit, PassesSafeCommandUnchanged) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(0.3, 0.5);
  const Output out = s.step(w.inputs());
  EXPECT_DOUBLE_EQ(out.command.linear, 0.3);
  EXPECT_DOUBLE_EQ(out.command.angular, 0.5);
  EXPECT_EQ(out.reasons, 0u);
}

// ---- SR-04: limit acceleration and deceleration ----

TEST(SR04_AccelLimit, RampsUpAtMaxAccel) {
  Supervisor s(Config{}, kNoWalls);
  World w;
  w.request(0.5);
  const Output first = s.step(w.inputs());
  EXPECT_NEAR(first.command.linear, 1.0 * 0.05, 1e-12);  // max_accel * dt
  EXPECT_TRUE(has(first, kAccelLimit));
  Output out = first;
  for (int i = 0; i < 9; ++i) {
    w.tick();
    out = s.step(w.inputs());
  }
  EXPECT_NEAR(out.command.linear, 0.5, 1e-12);  // 10 ticks = 0.5 s to full speed
}

TEST(SR04_AccelLimit, BrakesAtBrakeDecel) {
  Supervisor s(Config{}, kNoWalls);
  World w;
  w.request(0.5);
  for (int i = 0; i < 10; ++i, w.tick()) s.step(w.inputs());
  w.request(0.0);
  EXPECT_NEAR(s.step(w.inputs()).command.linear, 0.5 - 1.5 * 0.05, 1e-12);  // brake_decel * dt
}

// ---- SR-05: stop if the planner goes quiet ----

TEST(SR05_PlannerTimeout, StopsWhenCommandsStop) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(0.5, 0.5);
  w.in.command_stamp = w.in.now - 0.25;
  const Output out = s.step(w.inputs());
  EXPECT_DOUBLE_EQ(out.command.linear, 0.0);
  EXPECT_DOUBLE_EQ(out.command.angular, 0.0);
  EXPECT_TRUE(has(out, kPlannerTimeout));
}

TEST(SR05_PlannerTimeout, AcceptsRecentCommand) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(0.5);
  w.in.command_stamp = w.in.now - 0.15;
  EXPECT_DOUBLE_EQ(s.step(w.inputs()).command.linear, 0.5);
}

// ---- SR-06: stop if LiDAR data is stale or invalid ----

TEST(SR06_Scan, StopsOnStaleScan) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(0.5);
  w.in.scan.stamp = w.in.now - 0.25;
  const Output out = s.step(w.inputs());
  EXPECT_DOUBLE_EQ(out.command.linear, 0.0);
  EXPECT_TRUE(has(out, kScanStale));
}

TEST(SR06_Scan, StopsOnEmptyScan) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(0.5);
  w.ranges.clear();
  EXPECT_TRUE(has(s.step(w.inputs()), kScanInvalid));
}

TEST(SR06_Scan, StopsWhenManyReadingsAreGarbage) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(0.5);
  for (std::size_t i = 0; i < w.ranges.size(); i += 2) w.ranges[i] = NAN;
  EXPECT_TRUE(has(s.step(w.inputs()), kScanInvalid));
}

TEST(SR06_Scan, ToleratesAFewBadReadings) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(0.5);
  w.ranges[7] = NAN;
  w.ranges[200] = -1.0f;
  EXPECT_DOUBLE_EQ(s.step(w.inputs()).command.linear, 0.5);
}

// ---- SR-08: every change to a command comes with a reason ----

// Random inputs (fixed seed, so reproducible) including faults of every kind.
struct RandomInputs {
  std::mt19937 rng{42};
  World w;
  Inputs next(const Velocity& last_output) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    w.tick();
    w.request(u(rng) * 2.0 - 1.0, u(rng) * 4.0 - 2.0);
    if (u(rng) < 0.05) w.in.command_stamp -= 0.3;
    if (u(rng) < 0.05) w.in.scan.stamp -= 0.3;
    for (float& r : w.ranges) {
      const double p = u(rng);
      r = p < 0.01 ? NAN : p < 0.7 ? INFINITY : static_cast<float>(0.2 + u(rng) * 4.0);
    }
    w.in.measured = last_output;
    w.in.pose = {u(rng) - 0.5, u(rng) - 0.5, u(rng) * 6.0};
    return w.inputs();
  }
};

TEST(SR08_Reasons, NeverChangesACommandSilently) {
  Supervisor s(Config{}, wall_at_x(1.0));
  RandomInputs gen;
  Velocity last;
  for (int i = 0; i < 5000; ++i) {
    const Inputs in = gen.next(last);
    const Output out = s.step(in);
    const bool changed = out.command.linear != in.command.linear || out.command.angular != in.command.angular;
    EXPECT_EQ(changed, out.reasons != 0u) << "tick " << i;
    last = out.command;
  }
}

TEST(SR08_Reasons, EveryReasonHasAName) {
  for (int i = 0; i < kReasonCount; ++i) {
    EXPECT_STRNE(reason_name(static_cast<Reason>(1u << i)), "UNKNOWN");
  }
}

// ---- SR-09: recover only after the fault has been clear for a while ----

TEST(SR09_Recovery, WaitsOutRecoveryTimeAfterFaultClears) {
  Supervisor s(instant(), kNoWalls);
  World w;
  w.request(0.5);
  w.in.command_stamp = w.in.now - 0.25;  // one tick of planner timeout
  EXPECT_DOUBLE_EQ(s.step(w.inputs()).command.linear, 0.0);

  for (int i = 1; i <= 19; ++i) {  // fault gone, still holding through 0.95 s
    w.tick();
    const Output out = s.step(w.inputs());
    EXPECT_DOUBLE_EQ(out.command.linear, 0.0) << "tick " << i;
    EXPECT_TRUE(has(out, kRecovering));
  }
  for (int i = 0; i < 2; ++i) w.tick();  // 1.05 s: released
  EXPECT_DOUBLE_EQ(s.step(w.inputs()).command.linear, 0.5);
}

// ---- SR-10: stop before hitting any obstacle in the path, walls included ----

TEST(SR10_CollisionGuard, StopsBeforeAWallAhead) {
  Supervisor s(instant(), wall_at_x(0.25));
  World w;
  w.hit(0, 0.25);  // 5 cm gap, inside the 10 cm margin
  w.request(0.3);
  const Output out = s.step(w.inputs());
  EXPECT_DOUBLE_EQ(out.command.linear, 0.0);
  EXPECT_TRUE(has(out, kCollisionGuard));
  EXPECT_FALSE(has(out, kPersonTooClose));  // it's a mapped wall, not a person
}

TEST(SR10_CollisionGuard, MarginGrowsWithSpeed) {
  // 0.2 m gap: fine when stopped, too close at 0.5 m/s (0.18 m stopping + 0.1 m).
  for (double speed : {0.0, 0.5}) {
    Supervisor s(instant(), wall_at_x(0.4));
    World w;
    w.hit(0, 0.4);
    w.in.measured.linear = speed;
    w.request(0.3);
    EXPECT_EQ(has(s.step(w.inputs()), kCollisionGuard), speed > 0.0) << "speed " << speed;
  }
}

TEST(SR10_CollisionGuard, IgnoresWallAlongsidePath) {
  // Driving parallel to a wall 0.15 m from the robot's side: not in its path.
  Supervisor s(instant(), kNoWalls);
  World w;
  for (int deg = 10; deg <= 170; ++deg) w.hit(deg, 0.35 / std::sin(deg * kPi / 180.0));
  w.request(0.3);
  EXPECT_FALSE(has(s.step(w.inputs()), kCollisionGuard));
}

// ---- Design rules: deterministic, no allocation in step() ----

TEST(Design, SameInputsGiveSameOutputs) {
  Supervisor a(Config{}, wall_at_x(1.0)), b(Config{}, wall_at_x(1.0));
  RandomInputs gen_a, gen_b;
  Velocity last_a, last_b;
  for (int i = 0; i < 2000; ++i) {
    const Output oa = a.step(gen_a.next(last_a));
    const Output ob = b.step(gen_b.next(last_b));
    ASSERT_EQ(oa.command.linear, ob.command.linear);
    ASSERT_EQ(oa.command.angular, ob.command.angular);
    ASSERT_EQ(oa.reasons, ob.reasons);
    last_a = oa.command;
    last_b = ob.command;
  }
}

TEST(Design, StepNeverAllocates) {
  Supervisor s(Config{}, wall_at_x(1.0));
  RandomInputs gen;
  Velocity last;
  int allocations = 0;
  for (int i = 0; i < 2000; ++i) {
    const Inputs in = gen.next(last);  // generating inputs may allocate; step() may not
    g_allocations = 0;
    g_counting = true;
    last = s.step(in).command;
    g_counting = false;
    allocations += g_allocations;
  }
  EXPECT_EQ(allocations, 0);
}

}  // namespace
}  // namespace roverwatch
