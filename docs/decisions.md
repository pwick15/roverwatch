# Design decisions

The choices that shaped roverwatch, and why. Newest last.

## Simulation

**ROS 2 Humble, in Docker.** ROS 2 targets Ubuntu, and the only ROS 2 ports of Flatland and pedsim are for Humble. Docker makes the whole setup one reproducible build on an M1 Mac.

**Flatland + pedsim, not Gazebo.** A 2D physics sim with a simulated LiDAR is enough for a planar safety supervisor, runs on an 8 GB laptop, and pedsim moves people with a published pedestrian model instead of hand-written scripts.

**Patched pedsim with contact forces.** Its steering model (Moussaïd–Helbing 2009) fades out for things beside you and has no contact term, so people walked straight through the robot: 107 to 172 contacts per test run, whatever the force settings. A patch adds the body forces from Helbing, Farkas & Vicsek (2000). Result: zero contacts, normal walking. People walking into a robot isn't a realistic failure, and it would have polluted the safety results.

**One script generates both simulators' walls.** Flatland needs an image, pedsim needs line segments. Generating both from one description means they can't drift apart.

**Perfect localisation as the baseline.** Flatland's odometry doesn't drift, so a fixed map-to-odom transform replaces AMCL. This isolates the supervisor's behaviour from localisation error, which is then added on purpose as its own experiment.

## Supervisor

**The supervisor owns the only path to the wheels.** Nav2's commands reach the robot only through it (topic names make sure nothing else connects). An untrusted planner can't bypass it.

**Core in plain C++17 with no ROS; ROS is a thin wrapper.** The safety logic is the valuable part, so it's testable on its own and portable (the design target is a microcontroller).

**Fixed time step, time as an input, no allocation in the loop.** Deterministic: same inputs, same outputs, so any run can be replayed exactly. The tests prove both determinism and zero allocation.

**Runs on its own timer, not on incoming commands.** Otherwise it couldn't notice the planner going silent.

**Two tiers of obstacle.** The LiDAR can't tell a person from a wall. Treating everything as a person makes the robot crawl near walls, and tuning margins to fit a room isn't generic. So any obstacle gets a small collision guard (needs no map or localisation), and only hits that don't match the map get the larger person margins. Bad localisation makes walls look unexpected, which errs towards extra slowing, not missed stops.

**Only obstacles in the direction of travel count, and turning is always allowed when stopped for an obstacle.** The robot is round, so turning on the spot can't hit anything, and it lets the planner turn away.

**Margins grow with speed.** Each stop line adds the stopping distance `v·t_react + v²/(2·a_brake)`, so a faster robot keeps people further away.

**Stops hold for a recovery time.** After a stop, the cause must stay clear for 1 s before driving resumes, so a flickering fault can't make the robot lurch on and off.
