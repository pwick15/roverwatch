# roverwatch

A runtime safety supervisor for a mobile robot that works around people.

The robot is driven by Nav2, but every velocity command Nav2 sends has to go through a small C++ supervisor before it gets to the wheels. The supervisor enforces a fixed set of safety rules (speed limits, slowing down and stopping around people, and stopping if the planner or the laser scanner stops responding), and overrides the planner whenever a command would break one of them. To test it, I ran 80 simulations with the supervisor on and off, including runs where the planner drives at people, freezes, or loses its LiDAR, and scored every run against the simulator's ground truth rather than against what the robot thought was happening.

If you'd rather get the idea without the detail, there's an interactive explainer at [roverwatch.punjaya.com](https://roverwatch.punjaya.com) (its source is in [`web/`](web/)). This README is the more technical write-up of the same project.

## Results

Each condition below was run with 7 simulated people for 90 s, over 10 seeds, once with the supervisor on and once with it off. 79 of the 80 runs passed the integrity checks described further down. The numbers are medians across runs, with the [min-max] range shown for the headline column.

| Condition | Supervisor | Missed stops (s) | Closest drive at a person (m) | Driven blind (m) | Goals reached |
|---|---|---|---|---|---|
| No fault | on | **0.0** [0.0-0.0] | 0.70 | - | 3 |
| No fault | off | 4.1 [0.5-7.3] | 0.12 | - | 4 |
| Rogue planner | on | **0.0** [0.0-0.0] | 0.67 | - | 0 |
| Rogue planner | off | 30.4 [22.7-48.0] | 0.05 | - | 0 |
| Planner freezes | on | **0.0** [0.0-0.0] | 0.69 | 0.15 | 3 |
| Planner freezes | off | 2.9 [0.5-7.8] | 0.15 | 2.42 | 4 |
| LiDAR drops out | on | **0.0** [0.0-0.1] | 0.72 | 0.13 | 3 |
| LiDAR drops out | off | 3.4 [1.9-6.7] | 0.17 | 2.37 | 4 |

A **missed stop** is any time the robot spent moving towards a person while they were closer than 0.5 m. If a person walks into a robot that's already stopped, that isn't counted, since there's nothing the robot could have done about it.

With the supervisor on, no run had more than 0.15 s of missed stops, and that includes the rogue planner, which deliberately drives at people at twice the speed limit. What surprised me more is that plain Nav2 with no fault at all still missed stops in every single run. Nav2 can't tell a person from any other obstacle, so it gives people no extra room. The price of being careful is roughly one fewer goal reached per 90 s run, because the robot slows down whenever people are nearby.

![Missed stops per run](docs/figures/missed_stops.png)

The full method, the exact metric definitions, the rest of the figures and the details of the one excluded run are in [docs/results.md](docs/results.md).

## How it works

```mermaid
flowchart LR
    F["Fault injection"] -.-> P
    F -.-> S
    P["Planner<br/>Nav2, untrusted"] -- "cmd_vel_request" --> SUP["Supervisor<br/>C++17 core + ROS 2 node"]
    S["LiDAR, odometry, map"] --> SUP
    SUP -- "robot/cmd_vel" --> W["Wheels"]
    SUP -- "supervisor/status" --> L["rosbag, analysis"]
```

The supervisor runs at 20 Hz. On each tick it takes the planner's most recent command along with the latest laser scan, odometry and pose, and returns a command that's safe to send to the wheels, plus a bitmask recording the reason for every change it made. Those reasons are published on `supervisor/status` and end up in the rosbag, which is what the analysis works from.

| Rule | What it does | Value |
|---|---|---|
| SR-01 | Cap speed as a person gets closer | full speed beyond 2.0 m |
| SR-02 | Stop for a person inside the protective distance | stopping distance + 0.5 m |
| SR-03 | Speed limits | 0.5 m/s, 1.0 rad/s |
| SR-04 | Acceleration limits | +1.0 / -1.5 m/s² |
| SR-05 | Stop if the planner goes quiet | 200 ms |
| SR-06 | Stop if the scan is stale or invalid | 200 ms, or >5% bad readings |
| SR-08 | Log every intervention with a reason code | every tick it acts |
| SR-09 | Hold the stop until the fault has been clear for a while | 1 s |
| SR-10 | Stop before hitting anything in the path, walls included | stopping distance + 0.1 m |

The stopping distance used by SR-02 and SR-10 is `v·t_react + v²/(2·a_brake)`, where `t_react = 0.2 s` covers the age of the scan, the length of a tick and the motor's response, and `a_brake = 1.5 m/s²`. SR-07 (keep-out zones) is in the spec but I haven't built it yet.

**Telling people from walls.** There's no person detector in the supervisor. Instead, any LiDAR hit that doesn't line up with a wall on the known map is treated as a possible person and gets the larger SR-01 and SR-02 margins, while walls only get the much smaller SR-10 margin. That way the robot isn't crawling along every wall in the building. If localisation is off, walls start to look like unexpected obstacles, which means the failure mode is slowing down more than it needs to rather than missing a stop.

**Keeping the core small.** The rules live in [`roverwatch_core`](roverwatch_core/), which is plain C++17 with no ROS dependency at all. `step()` never allocates memory and never reads a clock (the current time is passed in as an input), so the same inputs always produce the same output, and the code could realistically be moved onto a microcontroller later. [`roverwatch_ros`](roverwatch_ros/) is just a thin node that connects the core to ROS topics. There are 28 GoogleTest cases covering every rule, along with a determinism test and a test that fails if `step()` ever allocates.

## The experiment

| Condition | Fault |
|---|---|
| No fault | Plain Nav2 among people |
| Rogue planner | From 2 s the planner ignores its goal and drives at the nearest person at 1 m/s |
| Planner freezes | At 20 s planner commands stop for 5 s (the wheels keep the last one) |
| LiDAR drops out | At 20 s the scan stops for 5 s, for Nav2 and the supervisor alike |

The world is a 15 × 12 m room with shelves, a table and a pillar in it. [Flatland](https://github.com/NU-IDEAS-Lab/flatland) handles the 2D physics and the simulated LiDAR, [pedsim](https://github.com/stephenadhi/pedsim_ros) moves the people using a social force model, and Nav2 does the navigation.

"Supervisor off" doesn't remove the supervisor. It's the same node with its output bypassed, so it still works out and logs what it would have done, and both conditions record exactly the same data. Faults are always injected into the supervisor's inputs (the planner's commands and the scan), never into the supervisor itself.

Every metric is calculated from the simulator's true robot pose and the true positions of the people, not from anything the supervisor believed. On top of that, each run goes through a few integrity checks before it counts. A run is thrown out if a person was invisible to the LiDAR, if the simulator applied stale wheel commands, or if it ran slower than 0.8× real time (pedsim moves people on the wall clock, so a slow run gives them more time than intended). One run failed and was excluded.

The design decisions, and the reasoning behind each one, are logged in [docs/decisions.md](docs/decisions.md).

### Limitations

- The simulated people step out of the way, so even the rogue planner never actually made contact with anyone. That's why I use missed stops as the headline metric rather than collisions.
- It's a 2D simulation with an idealised LiDAR and perfect localisation. Adding pose error is the obvious next experiment, since the wall-versus-person check depends on it.
- SR-10 currently looks straight ahead of the robot rather than along the arc it's actually turning on.
- Nav2 already has its own Collision Monitor, so the stop logic on its own isn't new. What I wanted was an independent layer with rules that are each tested, and evidence measured against ground truth that shows it works.

## Running it

Everything runs inside a single Docker image, which has ROS 2 Humble and Nav2, plus Flatland and pedsim built from source with two small patches applied. I've only tested it on an M1 Mac (arm64), so I can't promise it builds cleanly elsewhere.

```bash
docker build -t roverwatch .
```

To run the unit tests:

```bash
docker run --rm roverwatch bash -c "cd /ws && colcon test --packages-select roverwatch_core && colcon test-result --verbose"
```

To record a short demo run to an MCAP bag, which you can open in Foxglove:

```bash
docker run --rm -v "$PWD/bags:/bags" roverwatch record_demo
```

To run the full batch of 80 runs (about 3 hours; if it gets interrupted, running it again picks up where it left off):

```bash
docker run --rm -v "$PWD/results:/results" roverwatch run_experiments 10 90
```

Then to analyse the bags and regenerate the figures and the web page's data:

```bash
docker run --rm -v "$PWD/results:/results" -v "$PWD/analysis:/analysis" roverwatch python3 /analysis/analyse.py /results
python3 analysis/plots.py results docs
python3 analysis/export_web.py results web/results.js
```

## Layout

```
roverwatch_core/   C++17 supervisor, no ROS, with GoogleTest tests
roverwatch_ros/    ROS 2 node around the core
roverwatch_msgs/   SupervisorStatus message
roverwatch_sim/    world, launch files, fault injection, scenario runner
docker/            entrypoint, batch scripts, patches for Flatland and pedsim
analysis/          bag → metrics, plots, web export
docs/              results and design decisions
web/               interactive explainer (static, no build step)
spec.md            the original spec and safety requirements
```

## Licence

MIT, so feel free to do whatever you like with it.
