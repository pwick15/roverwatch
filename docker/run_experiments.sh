#!/bin/bash
# Run the experiment matrix: every fault x supervisor on/off x seed, one rosbag each.
#
# From the repo root:
#   docker run --rm -v "$PWD/results:/results" roverwatch run_experiments [seeds] [duration_s]
# Defaults: 10 seeds, 60 s per run. About 90 s per run including startup,
# so 80 runs take about 2 hours. Re-running skips runs that already finished,
# so an interrupted batch can be resumed with the same command.
set -u
SEEDS=${1:-10}
DURATION=${2:-60}
FAULTS="none rogue freeze lidar_dropout"

mkdir -p /results/logs
total=$((SEEDS * 4 * 2))
n=0
# Seeds outermost: a batch stopped early still covers every condition.
for seed in $(seq 1 "$SEEDS"); do
  for fault in $FAULTS; do
    for sup in true false; do
      n=$((n + 1))
      name="${fault}_sup-${sup}_seed-${seed}"
      if [ -f "/results/$name/metadata.yaml" ]; then
        echo "[$n/$total] $name: done already, skipping"
        continue
      fi
      # A DDS service reply lost at startup can leave Nav2 half-configured, so the
      # scenario never starts. Retry those; a run that started is kept whatever happens.
      for attempt in 1 2 3; do
        rm -rf "/results/$name"
        echo "[$n/$total] $name  (started $(date +%H:%M:%S))"
        # Hard timeout in case something hangs; SIGINT first so the bag closes cleanly.
        timeout --signal=INT --kill-after=20 $((DURATION + 120)) \
          ros2 launch roverwatch_sim experiment.launch.py \
            supervisor:=$sup fault:=$fault seed:=$seed duration:=$DURATION out:=/results/$name \
            > "/results/logs/$name.log" 2>&1
        # Make sure nothing from this run lingers into the next one.
        pkill -9 -f "flatland_server|pedsim_simulator|nav2_|ros2 bag|roverwatch_" 2>/dev/null
        sleep 3
        grep -q "\]: running: " "/results/logs/$name.log" && break
        echo "   never started (attempt $attempt)"
      done
      grep -h "goals reached" "/results/logs/$name.log" | tail -1 | sed 's/^.*done:/   /'
    done
  done
done
echo "All runs finished: results in /results"
