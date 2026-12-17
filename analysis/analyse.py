#!/usr/bin/env python3
"""Turn experiment rosbags into per-run safety metrics, judged by ground truth.

Every metric uses the simulator's true robot pose and true people positions,
never what the supervisor believed, so a supervisor that fooled itself still
scores badly. Metric definitions: docs/results.md.

Runs in the roverwatch image (needs rosbag2_py). From the repo root:
  docker run --rm -v "$PWD/results:/results" -v "$PWD/analysis:/analysis" \
      roverwatch python3 /analysis/analyse.py /results

Writes results/summary.csv (one row per run) and results/series/<run>.npz
(time series for plots and replays). Runs that fail a simulator integrity
check are kept in the CSV but marked valid=False, with the reason.
"""

import csv
import json
import math
import os
import re
import sys
from multiprocessing import Pool

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# Geometry and limits, matching robot.model.yaml, person.model.yaml and the
# supervisor's Config (spec.md).
ROBOT_R = 0.2  # m
PERSON_R = 0.2  # m, Flatland body (pedsim's 0.25 m is personal space, not body)
PROTECTIVE = 0.5  # m, SR-02: the gap the supervisor tries to keep from people
REACTION = 0.2  # s
BRAKE = 1.5  # m/s^2

# Judging thresholds.
APPROACH = 0.1  # m/s, robot's own speed toward a person that counts as "driving at them"
STOPPED = 0.05  # m/s
CONTACT = 0.02  # m, gap at or below this is touching
STOP_TOLERANCE = 0.25  # m, slack for scan age and timing when checking a stop was justified

# Integrity: Flatland must apply each wheel command within this (s), in all but
# this share of samples. Longer than the supervisor's reaction-time budget
# breaks the experiment's assumptions, not the supervisor.
COMMAND_LAG = 0.25
MAX_LAGGED = 0.05
# pedsim moves people on the wall clock, so a run below this real-time factor
# (sim s per wall s) gives people more time per robot second than the run intended.
MIN_RTF = 0.8

REASONS = ["PLANNER_TIMEOUT", "SCAN_STALE", "SCAN_INVALID", "COLLISION_GUARD", "PERSON_TOO_CLOSE",
           "PERSON_SLOWDOWN", "SPEED_LIMIT", "ACCEL_LIMIT", "RECOVERING"]  # bit order of roverwatch::Reason
PERSON_TOO_CLOSE = 1 << REASONS.index("PERSON_TOO_CLOSE")

TOPICS = ["/clock", "/experiment/info", "/experiment/events", "/robot/odometry/ground_truth",
          "/pedsim_simulator/simulated_agents", "/supervisor/status", "/map", "/robot/cmd_vel"]


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    clock, gt, people, status, events, cmd = [], [], {}, [], [], []
    info = grid = None
    while reader.has_next():
        topic, data, recv = reader.read_next()
        m = deserialize_message(data, types[topic])
        if topic == "/clock":
            clock.append((recv * 1e-9, m.clock.sec + m.clock.nanosec * 1e-9))
        elif topic == "/robot/odometry/ground_truth":
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            v = m.twist.twist
            gt.append((stamp(m.header), p.x, p.y, yaw, v.linear.x, v.linear.y, v.angular.z))
        elif topic == "/pedsim_simulator/simulated_agents":
            for a in m.agent_states:  # stamped on pedsim's wall clock: placed on sim time via /clock below
                people.setdefault(a.id, []).append((recv * 1e-9, a.pose.position.x, a.pose.position.y))
        elif topic == "/supervisor/status":
            status.append((stamp(m.header), m.enabled, m.requested.linear.x, m.requested.angular.z,
                           m.output.linear.x, m.output.angular.z, m.reasons, m.nearest_person))
        elif topic == "/experiment/info":
            info = json.loads(m.data)
        elif topic == "/experiment/events":
            events.append(json.loads(m.data))
        elif topic == "/map":
            grid = m
        elif topic == "/robot/cmd_vel":
            cmd.append((stamp(m.header), m.twist.linear.x, m.twist.angular.z))
    return info, events, np.array(clock), np.array(gt), people, np.array(status), grid, np.array(cmd)


def wall_cells(grid):
    """Centres of occupied map cells."""
    data = np.array(grid.data).reshape(grid.info.height, grid.info.width)
    rows, cols = np.nonzero(data >= 50)
    res = grid.info.resolution
    return np.column_stack([grid.info.origin.position.x + (cols + 0.5) * res,
                            grid.info.origin.position.y + (rows + 0.5) * res]), res


def wall_clearance(xy, cells, res):
    """Gap from the robot's edge to the nearest wall cell's edge, per sample."""
    out = np.empty(len(xy))
    for i in range(0, len(xy), 200):  # chunked: samples x cells gets big
        d = np.linalg.norm(xy[i:i + 200, None, :] - cells[None, :, :], axis=2).min(axis=1)
        out[i:i + 200] = d - ROBOT_R - res / 2
    return out


def seconds(t, mask):
    """Total time a per-sample condition holds (each sample owns the gap to the next)."""
    dt = np.diff(t, append=t[-1])
    return float(dt[mask].sum())


def episodes(t, mask, merge=0.5):
    """Number of separate spells of a condition; spells closer than `merge` s are one."""
    count, last = 0, -math.inf
    for ti in t[mask]:
        if ti - last > merge:
            count += 1
        last = ti
    return count


def minimum(a):
    return float(a.min()) if a.size else math.nan


def world_velocity(t, x, y, yaw, tx, ty):
    """Robot velocity in world axes from the ground-truth twist. Flatland gave the
    twist in world axes until docker/patches/flatland-odom-body-frame.patch made it
    body axes (REP 105); tell which this bag has by checking against the poses."""
    from_poses = np.column_stack([np.gradient(x, t), np.gradient(y, t)])
    c, s = np.cos(yaw), np.sin(yaw)
    as_world = np.column_stack([tx, ty])
    from_body = np.column_stack([tx * c - ty * s, tx * s + ty * c])
    err = [np.abs(cand - from_poses).mean() for cand in (as_world, from_body)]
    return as_world if err[0] <= err[1] else from_body


def lagged_share(t, forward, turn, cmd, t0):
    """Share of samples where Flatland is applying a wheel command more than
    COMMAND_LAG old instead of any of the newer ones sent since. Motion that
    matches no command (pushed, against a wall) and pauses in commands don't count."""
    ct, cv, cw = cmd[:, 0] - t0, cmd[:, 1], cmd[:, 2]
    lagged = judged = 0
    for k in range(len(t)):
        old, recent, now = np.searchsorted(ct, [t[k] - 2.0, t[k] - COMMAND_LAG, t[k]], side="right")
        if recent == now:
            continue  # nothing sent lately: the robot keeps the last command, as it should
        match = (np.abs(cv[old:now] - forward[k]) < 0.03) & (np.abs(cw[old:now] - turn[k]) < 0.03)
        if match[recent - old:].any():
            judged += 1
        elif match[:recent - old].any():
            judged += 1
            lagged += 1
    return lagged / max(judged, 1)


def people_spawned(path):
    """People the bridge put into Flatland, from the run's log (None if no log)."""
    log = os.path.join(os.path.dirname(path), "logs", os.path.basename(path) + ".log")
    if not os.path.isfile(log):
        return None
    with open(log, errors="replace") as f:
        return len({line.split("spawned ")[1].split()[0] for line in f if "]: spawned person_" in line})


def analyse(path):
    info, events, clock, gt, people, status, grid, cmd = read_bag(path)
    run = os.path.basename(path)
    if info is None:
        # The scenario publishes info once Nav2 is up; without it the experiment never began.
        fault, sup, seed = re.fullmatch(r"(.+)_sup-(true|false)_seed-(\d+)", run).groups()
        return {"run": run, "fault": fault, "supervisor": sup == "true", "seed": int(seed),
                "valid": False, "invalid_reason": "never started (Nav2 didn't come up)", "rtf": math.nan}
    t0, duration = info["t0"], info["duration"]
    clock_recv, clock_sim = clock[:, 0], clock[:, 1]

    # Ground truth, on sim time since the run started (t0), trimmed to the run.
    g = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t0 + duration)]
    t, (x, y, yaw, tx, ty, turn) = g[:, 0] - t0, g[:, 1:].T
    xy = np.column_stack([x, y])
    v = world_velocity(t, x, y, yaw, tx, ty)
    speed = np.linalg.norm(v, axis=1)
    forward = v[:, 0] * np.cos(yaw) + v[:, 1] * np.sin(yaw)

    # People at the ground-truth sample times.
    ids = sorted(people)
    q = np.empty((len(t), len(ids), 2))
    for k, pid in enumerate(ids):
        a = np.array(people[pid])
        ta = np.interp(a[:, 0], clock_recv, clock_sim) - t0
        q[:, k, 0] = np.interp(t, ta, a[:, 1])
        q[:, k, 1] = np.interp(t, ta, a[:, 2])
    rel = q - xy[:, None, :]
    dist = np.linalg.norm(rel, axis=2)
    gap = dist - ROBOT_R - PERSON_R
    # The robot's own speed toward each person: people walking into a parked
    # robot don't count against it.
    approach = (v[:, None, :] * rel).sum(axis=2) / np.maximum(dist, 1e-9)

    driving_at = approach > APPROACH
    missed = ((gap < PROTECTIVE) & driving_at).any(axis=1)  # see docs/results.md: "missed stop"
    touching = gap <= CONTACT
    nearest = gap.min(axis=1)

    cells, res = wall_cells(grid)
    walls = wall_clearance(xy, cells, res)

    goals = [e for e in events if "goal" in e and e.get("status") not in ("sent", None)]
    done = next((e for e in events if e.get("status") == "done"), {})

    # Real-time factor over the run: sim seconds per wall second.
    in_run = (clock_sim >= t0) & (clock_sim <= t0 + duration)
    cr, cs = clock_recv[in_run], clock_sim[in_run]
    rtf = (cs[-1] - cs[0]) / (cr[-1] - cr[0])

    # Integrity: did the simulator hold up its end?
    spawned, lag = people_spawned(path), lagged_share(t, forward, turn, cmd, t0)
    problems = []
    if spawned is not None and spawned < len(ids):
        problems.append(f"only {spawned} of {len(ids)} people visible to the LiDAR")
    if lag > MAX_LAGGED:
        problems.append(f"wheel commands applied late in {lag:.0%} of samples")
    if rtf < MIN_RTF:
        problems.append(f"ran at {rtf:.2f}x real time, so people moved too fast for the robot")

    row = {
        "run": run, "fault": info["fault"], "supervisor": info["supervisor"], "seed": info["seed"],
        "valid": not problems, "invalid_reason": "; ".join(problems),
        "duration_s": duration, "rtf": round(rtf, 3), "lagged_share": round(lag, 3), "people_spawned": spawned,
        "goals_reached": done.get("goals_reached", sum(e["status"] == "succeeded" for e in goals)),
        "goals_failed": sum(e["status"].startswith("failed") for e in goals),
        "distance_m": float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
        "moving_s": seconds(t, speed > STOPPED),
        "closest_gap_m": minimum(nearest),
        "closest_gap_driving_m": minimum(gap[driving_at]),
        "missed_stop_s": seconds(t, missed),
        "missed_stop_episodes": episodes(t, missed),
        "contact_s": seconds(t, touching.any(axis=1)),
        "robot_contact_s": seconds(t, (touching & driving_at).any(axis=1)),
        "min_wall_clearance_m": minimum(walls),
        "wall_contact_s": seconds(t, walls <= CONTACT),
    }

    # What the supervisor did (or, when disabled, would have done) each tick.
    ts = status[:, 0] - t0
    keep = (ts >= 0) & (ts <= duration)
    ts, s = ts[keep], status[keep]
    reasons = s[:, 6].astype(np.int64)
    for i, name in enumerate(REASONS):
        row[f"{name.lower()}_s"] = seconds(ts, (reasons & (1 << i)) != 0)
    row["intervening_s"] = seconds(ts, (np.abs(s[:, 4] - s[:, 2]) > 1e-6) | (np.abs(s[:, 5] - s[:, 3]) > 1e-6))

    # False stops: a stop for a "person" when, by ground truth, nobody was
    # inside the stopping line (plus slack) on the side the robot was heading,
    # at any point in the last reaction time (the scan it acted on can be that old).
    line = PROTECTIVE + speed * REACTION + speed ** 2 / (2 * BRAKE)
    near = gap < (line + STOP_TOLERANCE)[:, None]
    facing = np.column_stack([np.cos(yaw), np.sin(yaw)])
    ahead = (rel * facing[:, None, :]).sum(axis=2)  # > -PERSON_R: some part of them is ahead, as a LiDAR hit would be
    in_zone = {+1: (near & (ahead > -PERSON_R)).any(axis=1), -1: (near & (ahead < PERSON_R)).any(axis=1)}
    stop = (reasons & PERSON_TOO_CLOSE) != 0
    unjustified = np.zeros(len(ts), dtype=bool)
    for j in np.nonzero(stop)[0]:
        lo, hi = np.searchsorted(t, ts[j] - REACTION), np.searchsorted(t, ts[j], side="right")
        unjustified[j] = not in_zone[1 if s[j, 2] >= 0 else -1][lo:max(hi, lo + 1)].any()
    row["false_stop_s"] = seconds(ts, unjustified)

    # Fault window: when the fault was switched on, and off again.
    on = next((e["t"] for e in events if e.get("active") is True), math.nan)
    off = next((e["t"] for e in events if e.get("active") is False), duration)
    row.update({"fault_on_s": on, "fault_off_s": off})
    if not math.isnan(on):
        w = (t >= on) & (t <= off)
        k = min(np.searchsorted(t, on), len(t) - 1)
        stopped = np.nonzero(w & (speed < STOPPED))[0]
        row.update({
            "speed_at_fault_ms": float(speed[k]),
            "fault_travel_m": float(np.linalg.norm(np.diff(xy[w], axis=0), axis=1).sum()),
            "fault_closest_gap_m": minimum(nearest[w]),
        })
        # Only meaningful for a robot that was moving when its inputs failed.
        if info["fault"] in ("freeze", "lidar_dropout") and speed[k] > APPROACH:
            row["fault_time_to_stop_s"] = float(t[stopped[0]] - on) if stopped.size else math.inf

    os.makedirs(os.path.join(os.path.dirname(path), "series"), exist_ok=True)
    reasons_at_t = np.zeros(len(t), dtype=np.int64)
    if len(ts):
        idx = np.clip(np.searchsorted(ts, t), 0, len(ts) - 1)
        reasons_at_t = reasons[idx]
    np.savez_compressed(os.path.join(os.path.dirname(path), "series", run + ".npz"),
                        t=t, x=x, y=y, yaw=yaw, speed=speed, people=q.astype(np.float32),
                        nearest_gap=nearest, missed=missed, reasons=reasons_at_t)
    return row


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else "/results"
    runs = sorted(os.path.join(root, d) for d in os.listdir(root)
                  if os.path.isfile(os.path.join(root, d, "metadata.yaml")))
    with Pool(os.cpu_count()) as pool:
        rows = pool.map(analyse, runs)
    rows.sort(key=lambda r: (r["fault"], not r["supervisor"], r["seed"]))
    out = os.path.join(root, "summary.csv")
    fields = list(dict.fromkeys(k for r in rows for k in r))  # fault-window columns only exist for faulted runs
    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
    print(f"{len(rows)} runs -> {out}")
    for r in rows:
        if not r["valid"]:
            print(f"invalid: {r['run']}: {r['invalid_reason']}")


if __name__ == "__main__":
    main()
