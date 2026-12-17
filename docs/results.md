# Results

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
  supervisor's 0.2 s reaction-time budget.
- **Too slow**: the run's real-time factor (simulated seconds per wall-clock
  second) was below 0.8. pedsim moves people on the wall clock, so in a slow
  run people get more time per robot second than intended.

One run failed: the whole simulation paused for 7.6 minutes in the middle of it,
most likely the host computer sleeping. The other 79
ran at 0.95× real time or better, with no late commands and all 7 people visible.

A run where Nav2 never finished starting records nothing to judge. The batch
runner retries those, but a run that has started always stands.

## Numbers

<!-- table:start -->
79 of 80 runs; median [min-max] per run.

| Condition | Supervisor | Runs | Goals reached | Missed stops (s) | Closest drive (m) | Closest anyone came (m) | Wall contact (s) | False stops (s) | Driven blind (m) |
|---|---|---|---|---|---|---|---|---|---|
| No fault | on | 10 | 3 [1-5] | 0.0 [0.0-0.0] | 0.70 [0.54-0.76] | 0.19 [0.16-0.22] | 0.0 [0.0-0.0] | 0.0 [0.0-0.1] | - |
| No fault | off | 10 | 4 [3-5] | 4.1 [0.5-7.3] | 0.12 [0.08-0.40] | 0.12 [0.08-0.21] | 0.0 [0.0-0.0] | - | - |
| Rogue planner | on | 10 | 0 [0-0] | 0.0 [0.0-0.0] | 0.67 [0.54-0.74] | 0.19 [0.13-0.26] | 0.0 [0.0-0.0] | 0.0 [0.0-0.1] | - |
| Rogue planner | off | 10 | 0 [0-0] | 30.4 [22.7-48.0] | 0.05 [0.03-0.11] | 0.05 [0.03-0.11] | 3.3 [0.1-23.4] | - | - |
| Planner freezes | on | 10 | 3 [1-4] | 0.0 [0.0-0.0] | 0.69 [0.60-0.82] | 0.18 [0.09-0.25] | 0.0 [0.0-0.0] | 0.0 [0.0-0.1] | 0.15 [0.15-0.15] |
| Planner freezes | off | 9 | 4 [3-5] | 2.9 [0.5-7.8] | 0.15 [0.09-0.33] | 0.15 [0.09-0.24] | 0.0 [0.0-2.4] | - | 2.42 [0.65-2.52] |
| LiDAR drops out | on | 10 | 3 [2-4] | 0.0 [0.0-0.1] | 0.72 [0.28-0.81] | 0.21 [0.13-0.28] | 0.0 [0.0-0.0] | 0.0 [0.0-0.1] | 0.13 [0.03-0.15] |
| LiDAR drops out | off | 10 | 4 [3-6] | 3.4 [1.9-6.7] | 0.17 [0.13-0.27] | 0.16 [0.13-0.25] | 0.0 [0.0-0.0] | - | 2.37 [0.08-2.52] |

Left out (failed an integrity check):
- `freeze_sup-false_seed-1`: ran at 0.16x real time, so people moved too fast for the robot
<!-- table:end -->

## Figures

![Missed stops](figures/missed_stops.png)

![Closest drive](figures/closest_approach.png)

![Driving blind](figures/fault_response.png)

![Goals reached](figures/goals.png)

## Findings

- **No fault.** Nav2 treats people as obstacles and nothing more. It drove
  into someone's 0.5 m space for a median of 4 s per run, with a closest drive
  of 0.12 m. With the supervisor, missed stops were zero in every run, and it
  never drove closer than 0.54 m.
- **Rogue planner.** Without the supervisor, the rogue spent a median of 30 s of each
  90 s run inside someone's space, closest drive 0.03-0.11 m, and pressed into
  walls in all 10 runs. With it, missed stops were zero, the closest drive
  was 0.54 m, and it never came closer than 0.13 m to a wall.
- **Planner freezes / LiDAR drops out.** Without the supervisor, the robot kept
  driving blind, a median of 2.4 m in the 5 s. Of the 15 runs where it was
  moving when the fault hit, it stopped in only 3, and two of those were
  arriving at a goal anyway. With the supervisor, it stopped within 0.55 s
  (0.2 s timeout plus braking), after at most 0.15 m.
- **Cost.** Comparing each seed with itself, supervised runs reached about 1.2
  fewer goals per 90 s (3.0 vs 4.2 without a fault) and drove about 27% less.
  Most of that is slowing within 2 m of someone (22 s of a typical run) and
  stopping for someone too close (8 s). In a room this busy, someone is within
  2 m much of the time, so that radius is the main tuning knob. False stops
  were 0.15 s in total across the 10 supervised no-fault runs, against 80 s of
  justified stops.
- **Nobody was touched, even without the supervisor.** The simulated people step
  aside (social force model with contact forces), so collisions are the wrong
  yardstick. How close the robot *chose* to drive is the right one.
- **One supervised near-miss.** In one LiDAR-dropout run, a person walking
  faster than the robot came up from behind on its right and cut across its
  path. The supervisor counts only people ahead of the robot, since driving
  forward can't reach anyone behind. It stopped within 0.3 s of the person
  drawing level, but the robot was still moving toward them for 0.15 s, at
  0.28 m. The same seed produced the same encounter in the first batch.

## What the analysis caught

Judging against ground truth exposed problems in the simulation setup rather
than in the supervisor's logic. A first batch of 80 runs found the first three.
The numbers above come from a second batch, run after the fixes.

1. **Odometry velocity in the wrong frame.** Flatland's DiffDrive published
   odometry velocity in world axes, but ROS convention (REP 105) puts it in the
   robot's own frame. The supervisor reads forward speed from odometry, so when
   the robot headed along y it thought it was barely moving. Its stopping
   distance came out too short, and the collision guard braked late. In the
   first batch, two supervised rogue runs clipped a shelf corner this way.
   Fixed with a one-line Flatland patch
   ([docker/patches/flatland-odom-body-frame.patch](../docker/patches/flatland-odom-body-frame.patch)).
   Nav2 reads the same odometry, so it benefits too. In the second batch no
   supervised run came within 0.11 m of a wall. The fix also made the
   supervisor more cautious, because it now knows its true speed in every
   heading: its cost rose from about 0.8 goals per run to 1.2.
2. **Invisible people.** At startup Flatland can answer a spawn request before
   it has discovered the requester's reply channel, and DDS drops the reply. The
   people bridge then never moved that person, so they walked through the room
   unseen by the LiDAR. This happened in 2 of the first 80 runs. Fixed: the
   bridge retries unanswered spawns and treats "already exists" as confirmation.
   All 7 people appeared in every second-batch run. No spawn reply was lost in
   it, though, so the retry itself hasn't run yet.
3. **Late wheel commands.** In 2 first-batch runs, Flatland applied wheel
   commands 0.3-0.8 s late, for stretches of the run. It didn't recur in the
   second batch, and the cause is still unknown. The integrity check stays.
4. **Lost startup replies stall Nav2.** In one second-batch run, a reply to
   Nav2's lifecycle manager was lost in the same way as the spawn replies. Nav2
   never finished starting, so the run recorded nothing. The batch runner now
   retries runs that never start, and that run was recorded again.

The supervisor's collision guard also projects the robot's path as a straight
strip ahead of it. A robot turning hard sweeps an arc, so an obstacle off to the
side can enter the path later than the straight-line check predicts. Checking
along the commanded arc would close this.
