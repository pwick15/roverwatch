#!/bin/bash
# Milestone 0 demo: start sim + Nav2, drive the robot to a few goals among the
# people, and record everything to an MCAP rosbag (opens in Foxglove).
#
# From the repo root:
#   docker run --rm -v "$PWD/bags:/bags" roverwatch record_demo
# Bag lands in ./bags/demo_<time>/.
set -e

ros2 launch roverwatch_sim nav.launch.py > /tmp/launch.log 2>&1 &
sleep 20  # Nav2 takes ~10 s to activate all its lifecycle nodes

ros2 bag record -s mcap -o "/bags/demo_$(date +%Y%m%d_%H%M%S)" \
    /clock /tf /tf_static /map \
    /robot/scan /robot/odom /robot/odometry/ground_truth \
    /cmd_vel /robot/cmd_vel /supervisor/status /plan /local_costmap/costmap \
    /pedsim_simulator/simulated_agents /people_markers > /tmp/bag.log 2>&1 &
bag=$!
sleep 2

# Through the middle where the diagonal walkers cross, past the right shelf,
# round behind the top shelf, then home. Goals avoid pedsim's waypoints:
# people circle a robot parked on one.
for xy in "7.5 5.0" "12.5 6.0" "10.5 10.8" "4.0 10.0" "3.0 3.5"; do
    set -- $xy
    echo "goal ($1, $2)"
    ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
        "{pose: {header: {frame_id: map}, pose: {position: {x: $1, y: $2}, orientation: {w: 1.0}}}}" \
        | grep "Goal finished"
done

kill -INT $bag && wait $bag  # SIGINT lets rosbag close the file cleanly
echo "recorded:"; ls -d /bags/demo_*
