#!/usr/bin/env python3
"""Export the batch summary for the web page's charts.

  python3 analysis/export_web.py results web/results.js

Reads results/summary.csv (made by analyse.py) and writes the few columns the
page plots as a JS file, so the page also works opened straight from disk
(browsers block fetch() on file://). Invalid runs are left out, as in plots.py.
"""

import csv
import json
import os
import sys

FIELDS = ["missed_stop_s", "closest_gap_driving_m", "fault_travel_m", "goals_reached",
          "speed_at_fault_ms", "contact_s", "robot_contact_s"]


def num(text):
    return round(float(text), 3) if text not in ("", "nan") else None


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else "results"
    dst = sys.argv[2] if len(sys.argv) > 2 else "web/results.js"
    with open(os.path.join(src, "summary.csv")) as f:
        rows = [r for r in csv.DictReader(f) if r["valid"] == "True"]
    out = [{"fault": r["fault"], "sup": r["supervisor"] == "True", "seed": int(r["seed"]),
            **{k: num(r[k]) for k in FIELDS}} for r in rows]
    with open(dst, "w") as f:
        f.write("window.RESULTS = " + json.dumps(out, separators=(",", ":")) + ";\n")
    print(f"{len(out)} valid runs -> {dst}")


if __name__ == "__main__":
    main()
