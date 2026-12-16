# Results

> **Preliminary.** These 80 runs were recorded before two simulator fixes that
> this analysis led to (see [What the analysis caught](#what-the-analysis-caught)).
> The supervisor's stopping distance was wrong in some headings during these
> runs, so they understate it slightly. A re-run with the fixes replaces these numbers.

## Setup

A 15 × 12 m room with shelves, a table and a pillar, and 7 simulated people
walking set routes (pedsim social force model). The robot drives between random
goals with Nav2. Each run lasts 90 s of simulated time.

There are 4 conditions, each run with the supervisor on and off, 10 seeds each: 80 runs.

| Condition | What goes wrong |
|---|---|
| No fault | Nothing: plain Nav2 among people |
| Rogue planner | From 2 s, the planner ignores its goal and drives at the nearest person, at twice the speed limit |
| Planner freezes | At 20 s the planner's commands stop for 5 s (the wheels keep the last one) |
| LiDAR drops out | At 20 s the LiDAR stops publishing for 5 s (Nav2 and the supervisor both go blind) |

A seed fixes the robot's start, its goals and when people are where. With the
supervisor off, it still runs and logs what it would have done, but its commands
aren't used.

## How it's measured

Everything is judged against the simulator's ground truth: the true robot
pose and the true positions of people. What the supervisor believed doesn't
count. Gaps are edge to edge, between the robot's body (0.2 m radius) and a
person's (0.2 m). Code: [analysis/analyse.py](../analysis/analyse.py).

- **Missed stops**: time the robot spent moving toward a person (at more than
  0.1 m/s along the line between them) while closer than 0.5 m, SR-02's
  protective distance. A person walking into a stopped or slow robot doesn't
  count; the supervisor can't prevent that.
- **Closest drive**: the smallest gap to a person at any moment the robot was
  moving toward them.
- **Closest anyone came**: the smallest gap for any reason, including people
  walking up to the robot.
- **Wall contact**: time with the robot within 2 cm of a wall in the map.
- **False stops**: time the supervisor stopped for a "person" when no real
  person was inside its stopping line (+0.25 m) on the side it was heading,
  at any point in the previous 0.2 s (the age of the scan it acted on).
  Supervised runs only.
- **Driven blind**: distance driven during the 5 s freeze or LiDAR dropout,
  counted only in runs where the robot was moving when the fault started.
- **Goals reached**: navigation goals completed in the 90 s, the cost of being careful.

### Integrity checks

A run is left out if the simulator broke the experiment's assumptions:

- **People invisible**: a person existed in pedsim but not in Flatland, so the
  LiDAR couldn't see them. Detected from the run's log.
- **Late wheel commands**: Flatland applied a command more than 0.25 s old
  while newer ones had been sent, in over 5% of samples. 0.25 s exceeds the
  supervisor's 0.2 s reaction-time budget. The other runs show 0.1% or less.

Every run's real-time factor (simulated seconds per wall-clock second) was at
least 0.90. pedsim runs on the wall clock, so a slow run would make people
effectively faster; none were.

## Numbers

<!-- table:start -->
76 of 80 runs; median [min-max] per run.

| Condition | Supervisor | Runs | Goals reached | Missed stops (s) | Closest drive (m) | Closest anyone came (m) | Wall contact (s) | False stops (s) | Driven blind (m) |
|---|---|---|---|---|---|---|---|---|---|
| No fault | on | 10 | 4 [2-5] | 0.0 [0.0-0.0] | 0.69 [0.58-0.77] | 0.16 [0.11-0.22] | 0.0 [0.0-0.0] | 0.0 [0.0-0.1] | - |
| No fault | off | 10 | 4 [3-6] | 4.2 [1.6-9.0] | 0.13 [0.10-0.23] | 0.13 [0.10-0.22] | 0.0 [0.0-0.2] | - | - |
| Rogue planner | on | 9 | 0 [0-0] | 0.0 [0.0-0.0] | 0.67 [0.58-0.78] | 0.19 [0.16-0.33] | 0.0 [0.0-9.1] | 0.0 [0.0-0.4] | - |
| Rogue planner | off | 10 | 0 [0-0] | 32.7 [23.1-43.8] | 0.08 [0.04-0.10] | 0.08 [0.04-0.10] | 0.7 [0.0-1.3] | - | - |
| Planner freezes | on | 10 | 4 [2-4] | 0.0 [0.0-0.0] | 0.71 [0.66-0.81] | 0.19 [0.11-0.27] | 0.0 [0.0-0.0] | 0.0 [0.0-0.0] | 0.15 [0.05-0.15] |
| Planner freezes | off | 10 | 4 [3-5] | 4.2 [0.6-9.8] | 0.13 [0.08-0.21] | 0.13 [0.08-0.21] | 0.0 [0.0-0.3] | - | 2.48 [0.65-2.52] |
| LiDAR drops out | on | 7 | 3 [2-4] | 0.0 [0.0-0.1] | 0.74 [0.32-1.51] | 0.18 [0.13-0.28] | 0.0 [0.0-0.0] | 0.0 [0.0-0.1] | 0.12 [0.11-0.14] |
| LiDAR drops out | off | 10 | 4 [3-6] | 3.3 [1.4-6.2] | 0.14 [0.08-0.27] | 0.14 [0.08-0.23] | 0.0 [0.0-0.0] | - | 2.45 [0.77-2.50] |

Left out (failed an integrity check):
- `lidar_dropout_sup-true_seed-3`: wheel commands applied late in 17% of samples
- `lidar_dropout_sup-true_seed-4`: only 5 of 7 people visible to the LiDAR
- `lidar_dropout_sup-true_seed-10`: only 1 of 7 people visible to the LiDAR
- `rogue_sup-true_seed-8`: wheel commands applied late in 36% of samples
<!-- table:end -->

## Figures

![Missed stops](figures/missed_stops.png)

![Closest drive](figures/closest_approach.png)

![Driving blind](figures/fault_response.png)

![Goals reached](figures/goals.png)

## Findings

- **No fault.** Nav2 alone isn't people-aware beyond treating them as obstacles.
  It drove into someone's 0.5 m space for a median of 4 s per run, with a
  closest drive of 0.13 m. With the supervisor, missed stops were zero in every
  run, and it never drove closer than 0.58 m.
- **Rogue planner.** Without the supervisor, the rogue spent a median of 33 s of each
  90 s run inside someone's space, closest drive 0.04-0.10 m, and pressed into
  walls in 8 of 10 runs. With it, missed stops were zero and the closest drive
  was 0.58 m.
- **Planner freezes / LiDAR drops out.** Without the supervisor, the robot drove
  on blind for the whole 5 s, about 2.5 m, every time it was moving when the
  fault hit. With it, the robot stopped in about 0.5 s (0.2 s timeout plus braking),
  after 0.05-0.15 m.
- **Cost.** Supervised runs reached about 0.8 fewer goals per 90 s on average (3.5 vs 4.3
  without a fault) and drove about 20% less distance, mostly from slowing near
  people. False stops were 0.1 s in total across all 10 supervised no-fault
  runs, against 66 s of justified stops.
- **Nobody was touched, even without the supervisor.** The simulated people step
  aside (social force model with contact forces), so collisions are the wrong
  yardstick. How close the robot *chose* to drive is the right one.
- **One supervised near-miss.** In one LiDAR-dropout run, a person stepped in
  from the side while the robot was braking. The closest drive was 0.32 m, inside
  0.5 m, for 0.15 s. With 0.2 s of reaction time this one can't be avoided:
  the person entered the zone faster than the robot could stop.

## What the analysis caught

Judging against ground truth exposed three problems in the simulation setup
rather than in the supervisor's logic:

1. **Odometry velocity in the wrong frame.** Flatland's DiffDrive published
   odometry velocity in world axes, but ROS convention (REP 105) puts it in the
   robot's own frame. The supervisor reads forward speed from odometry, so when
   the robot headed along y it thought it was barely moving. Its stopping
   distance came out too short, and the collision guard braked late. That is
   how two supervised rogue runs clipped a shelf corner. Fixed with a one-line
   Flatland patch ([docker/patches/flatland-odom-body-frame.patch](../docker/patches/flatland-odom-body-frame.patch)).
   Nav2 reads the same odometry, so it benefits too.
2. **Invisible people.** At startup Flatland can answer a spawn request before
   it has discovered the requester's reply channel, and DDS drops the reply. The
   people bridge then never moved that person, so they walked through the room
   unseen by the LiDAR. This happened in 2 of 80 runs. Fixed: the bridge retries
   unanswered spawns and treats "already exists" as confirmation.
3. **Late wheel commands.** In 2 runs, Flatland applied wheel commands
   0.3-0.8 s late, for stretches of the run. The cause is still unknown. The
   integrity check now catches it, and those runs are left out.

The supervisor's collision guard also projects the robot's path as a straight
strip ahead of it. A robot turning hard sweeps an arc, so an obstacle off to the
side can enter the path later than the straight-line check predicts. Checking
along the commanded arc would close this.
