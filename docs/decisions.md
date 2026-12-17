# Design decisions

The choices that shaped roverwatch, and why. Newest last.

## Simulation

**ROS 2 Humble, in Docker.** ROS 2 targets Ubuntu, and the only ROS 2 ports of Flatland and pedsim are for Humble. Docker makes the whole setup one reproducible build on an M1 Mac.

**Flatland + pedsim, not Gazebo.** A 2D physics sim with a simulated LiDAR is enough for a planar safety supervisor, runs on an 8 GB laptop, and pedsim moves people with a published pedestrian model instead of hand-written scripts.

**Patched pedsim with contact forces.** Its steering model (Moussaïd–Helbing 2009) fades out for things beside you and has no contact term, so people walked straight through the robot: 107 to 172 contacts per test run, whatever the force settings. A patch adds the body forces from Helbing, Farkas & Vicsek (2000). Result: zero contacts, normal walking. People walking into a robot isn't a realistic failure, and it would have polluted the safety results.

**One script generates both simulators' walls.** Flatland needs an image, pedsim needs line segments. Generating both from one description means they can't drift apart.

**A 15 × 12 m room with 7 people.** The first room (8 × 6 m, 4 people) was so small that the spec's 2 m slow-down zone covered most of it, so the supervisor's cost was mostly an artefact of the room. The larger room, about a care-home lounge or a warehouse bay, gives the robot space to travel and keeps encounters frequent. Obstacles sit between the room's diagonals so no walking route runs through one; two shelves hide people who then step out.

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

## Experiments

**Faults go into the supervisor's inputs, never the supervisor.** A faults node sits on both input paths: the planner's commands and the LiDAR. The simulator publishes the raw scan and the faults node republishes it, so a LiDAR fault blinds Nav2 and the supervisor alike, as a real sensor failure would.

**"Without supervisor" is the same node with its output switched off.** Commands pass straight through, exactly like a plain relay, but the supervisor still computes and logs what it would have done. Both conditions record the same data.

**The rogue planner breaks the robot spec on purpose.** It drives at the nearest person at 1 m/s, twice the speed limit, because an untrusted planner has no reason to respect limits.

**Seeds outermost, resumable batches.** Each run is one rosbag; re-running skips finished runs, and an interrupted batch still covers every condition.

**Runs that never start are retried; runs that started are never re-rolled.** A lost DDS reply at startup can leave Nav2 half-configured, so the scenario never begins and the bag holds nothing to judge. The runner retries those (up to 3 times). Once the scenario has started, the run stands whatever happens, so a bad outcome can't be retried away.

**Start and goal spots stay clear of pedsim's waypoints.** A robot parked on a waypoint stops people reaching it, so they circle the robot indefinitely. The first test run found this: the supervisor correctly refused to move with people 0.36 m away, for the whole run.

## Analysis

**Judge by ground truth, never by what the supervisor saw.** Metrics use the simulator's true robot pose and people positions. A supervisor that fooled itself (bad scan, bad pose) would still score badly.

**Count only what the robot did.** A "missed stop" is the robot moving toward a person who is inside 0.5 m. People walking into a stopped robot are excluded: no supervisor can prevent that, and pedsim's people sometimes do it.

**Collisions are the wrong yardstick here.** Simulated people step aside, so even the rogue planner never touched anyone. How close the robot chose to drive is what separates safe from unsafe.

**Check the simulator, not just the robot.** Each run is checked for people the LiDAR couldn't see, for wheel commands applied late, and for running too slowly against the wall clock (pedsim's people run on it). A failing run is left out, and the reason is listed. Two real simulator bugs surfaced this way: Flatland's odometry velocity was in world axes (patched), and lost spawn replies left people invisible (bridge now retries).

**Extraction and plotting are separate.** `analyse.py` needs ROS to read bags and runs in the image; `plots.py` needs only matplotlib and reads the CSV, so figures can be restyled without re-reading 1.4 GB of bags.

**Re-run the whole batch after the simulator fixes.** The odometry fix changes what both Nav2 and the supervisor see, so first-batch numbers couldn't be patched; all 80 runs were recorded again. The first batch is kept aside for comparison.

## Web page

**One static page, no server.** `web/` is plain HTML and JS, so it hosts anywhere (Cloudflare Pages, GitHub Pages) and opens straight from disk. The chart data ships as `results.js` rather than JSON because browsers block `fetch()` on `file://`.

**The interactive room runs a JS copy of the rules, not the C++ core.** `engine.js` mirrors `step()` rule for rule with the same parameters, but its world, people and planner are simplified stand-ins. The page says so and links to the real code. Compiling the core to WebAssembly is the obvious upgrade.

**Charts use the real batch only.** Every number on the page comes from `results/summary.csv` through `analysis/export_web.py`, valid runs only. The animations illustrate; they aren't evidence.
