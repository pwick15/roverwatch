# roverwatch: spec

A runtime safety supervisor for a mobile robot. A simple, independent C++ layer sits between the robot's planner and its wheels, enforces safety limits around people, and logs every time it steps in. We attack it on purpose and measure how well it held up.

## Design goals

The stop logic alone isn't new (Nav2 already has a Collision Monitor). The value is in the evidence and how it's presented:

- **Evidence over claims:** every safety requirement has a test, faults are injected on purpose, and results are measured against simulator ground truth.
- **Code quality:** a small, readable C++ core with no ROS dependency, clear module boundaries and unit tests. ROS stays a thin wrapper.
- **Reproducible:** one Docker setup runs the full experiment from scratch.
- **Readable results:** a few plots and a short write-up a non-specialist can follow in five minutes.
- **A demo anyone can open:** a browser replay with nothing to install.

## Scenario

A wheeled robot drives around a room going to waypoints while simulated people walk around. Nav2 is the planner and sends velocity commands. Every command passes through the supervisor before reaching the wheels.

Things that go wrong:

- The planner asks for full speed near a person
- The planner freezes and commands stop arriving
- The LiDAR returns stale, delayed or garbage readings
- A person steps out from behind an obstacle

The supervisor must keep the robot safe in all of these without stopping so often that the robot is useless.

```mermaid
flowchart LR
    F["Fault injection"] -.-> P
    F -.-> S
    P["Planner<br/>Nav2, untrusted"] -- "requested command" --> SUP["Supervisor<br/>trusted"]
    S["Sensors<br/>LiDAR, odometry"] -- "distances" --> SUP
    SUP -- "safe command" --> W["Wheels"]
    SUP -- "reason codes" --> L["Log and analysis"]
```

Every command passes through the supervisor. Faults are injected into the planner and the sensors, never into the supervisor.

## Stack

| Part            | Choice                                       | Notes                                                                                                                                                                         |
| --------------- | -------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Messaging       | ROS 2 (Humble or Jazzy)                      | Whichever runs most easily on the M1 setup                                                                                                                                    |
| Planner         | Nav2                                         | Plays the untrusted controller                                                                                                                                                |
| 2D simulator    | Flatland + pedsim                            | pedsim moves people with a published pedestrian model, so they aren't hand-scripted. Check both build on current ROS 2 first. Fallback: Stage, or a small hand-written 2D sim |
| Supervisor core | C++17 library, no ROS dependency, GoogleTest | The safety rules are the business logic                                                                                                                                       |
| ROS wrapper     | Thin C++ node around the core                | Glue only                                                                                                                                                                     |
| Tooling         | Python                                       | Fault injection, scenario runner, log analysis, plots                                                                                                                         |

Package name: `roverwatch` (underscores only if it ever needs splitting, e.g. `roverwatch_core`, `roverwatch_ros`).

## Supervisor requirements (draft)

Each requirement gets an ID and at least one unit test. Thresholds are starting values to tune.

| ID    | Requirement                                                       | Starting value               |
| ----- | ----------------------------------------------------------------- | ---------------------------- |
| SR-01 | Speed cap scales down with distance to the nearest person         | Full speed beyond 2.0 m      |
| SR-02 | Stop when a person is inside the protective distance              | 0.5 m plus stopping distance |
| SR-03 | Never exceed max linear and angular speed                         | Robot spec                   |
| SR-04 | Limit acceleration and deceleration                               | Robot spec                   |
| SR-05 | Stop if no planner command arrives within the timeout             | 200 ms                       |
| SR-06 | Stop if LiDAR data is stale or invalid (NaN, out of range, empty) | 200 ms                       |
| SR-07 | Never enter a keep-out zone (after v1)                            | Polygons from config         |
| SR-08 | Log every intervention with a reason code and timestamp           | Every tick it acts           |
| SR-09 | Recover to normal only after the fault has cleared for a set time | 1 s                          |
| SR-10 | Stop before hitting any obstacle in the robot's path, walls included | Stopping distance + 0.1 m |

Stopping distance: `d = v * t_react + v^2 / (2 * a_brake)`.

Two tiers of obstacle. The LiDAR can't tell a person from a wall, so:

- **Any obstacle** (walls included) only triggers the small collision guard, SR-10. It uses raw LiDAR distances, so it doesn't depend on localisation.
- **A likely person** is a LiDAR hit that doesn't match a wall on the known map. Only these get the larger SR-01 and SR-02 margins, so walls don't slow the robot everywhere. Bad localisation makes walls look unexpected, which errs towards extra slowing, not missed stops. The real risk is a person standing against a wall; the ground-truth metrics measure it.

Design rules for the core: fixed time step, deterministic, no memory allocation in the control loop, so the same code could later run on an STM32.

## Experiments

Every tick logs two things:

- what the supervisor saw (noisy simulated LiDAR)
- ground truth from the simulator (where people really were)

Faults: LiDAR dropout, delayed data, noise, planner freeze, and a rogue planner that drives at people (optionally an LLM issuing commands).

Stage 2, after the main set: localisation error (pose off by 5 to 20 cm). The main set runs with perfect localisation as a controlled baseline; stage 2 measures how much worse the people tier gets on a realistically localised robot.

Run many randomised scenarios with and without the supervisor.

| Metric                          | Meaning                                                       |
| ------------------------------- | ------------------------------------------------------------- |
| Closest approach (ground truth) | Did it actually stay safe                                     |
| Missed stops                    | Moving while someone was in the danger zone. The critical one |
| False stops                     | Stopped when nobody was really there                          |
| Interventions by reason         | How often and why it stepped in                               |
| Task completion time            | What safety cost in usefulness                                |

## Presentation

- Interactive replay dashboard as a static site on Cloudflare Pages under punjaya.com: scrub runs, watch robot and people, see interventions and reasons, view plots. No live server.
- Open-source repo with a Docker setup so anyone can reproduce results.
- README plus one short write-up post. One paragraph on the AI-control analogy: trusted monitor over an untrusted controller.

## Environment

- MacBook Air M1, 8 GB: ROS 2 in Docker or an Ubuntu ARM VM, headless. 2D sim only. No Gazebo 3D, no Isaac Sim.
- Home PC (from about mid-December): Gazebo runs, STM32 port of the core.

## Plan

0. **First milestone, before any supervisor code:** ROS 2 and the 2D simulator running headless in Docker on the M1, with the robot driving to a waypoint through Nav2 and simulated people walking around, and a rosbag recorded. This is the biggest risk, so it comes first. If Flatland or pedsim won't build, switch to the fallback simulator here rather than later.
1. Core day: supervisor core + unit tests, one simulated scenario, basic plots
2. Optional day: more fault types, LLM rogue planner, replay site, write-up
3. Later, home PC: Gazebo, STM32 port, comparison against Nav2's Collision Monitor

## Possible extensions (phase two)

Phase one stress-tests the supervisor against faults. These add genuine experiments on top, roughly easiest first.

1. **Degraded sensing.** Sweep LiDAR noise, delay and dropout rate, and find where each supervisor design starts missing stops. Output: a breakdown curve per design.
2. **Prediction versus reaction.** Compare a supervisor that reacts to where people are now with one that predicts where they'll be in the next second (for example, constant-velocity prediction). Question: does prediction cut near-misses without adding false stops?
3. **An untrusted AI planner.** Replace Nav2 with a learned policy or an LLM issuing drive commands, including a deliberately adversarial version that tries to get close to people. Measure how much safety the supervisor buys and what it costs in task time. This is the AI-control setup (trusted monitor, untrusted capable controller) in a physical setting.
