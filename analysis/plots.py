#!/usr/bin/env python3
"""Plots and the results table from results/summary.csv (made by analyse.py).

Needs only numpy and matplotlib, so it runs on the host or in the image:
  python3 analysis/plots.py results docs
  docker run --rm -v "$PWD:/repo" -w /repo roverwatch python3 analysis/plots.py results docs

Writes docs/figures/*.png and refreshes the table between the markers in
docs/results.md. Runs that failed an integrity check (valid=False) are left out.
"""

import csv
import math
import os
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Colours: validated categorical slots 1-2 (dataviz skill reference palette).
# Orange is under 3:1 on white, so groups are also told apart by marker shape
# and a text legend.
ON, OFF = "#257de0", "#f47230"
TEXT, MUTED, GRID, AXIS = "#191919", "#666666", "#ebebeb", "#b3b3b3"
FAULTS = [("none", "No fault"), ("rogue", "Rogue planner"), ("freeze", "Planner freezes"),
          ("lidar_dropout", "LiDAR drops out")]
ARMS = [(False, "No supervisor", OFF, "o"), (True, "Supervisor", ON, "D")]

plt.rcParams.update({
    "font.family": "sans-serif", "font.size": 10, "text.color": TEXT, "axes.labelcolor": MUTED,
    "axes.edgecolor": AXIS, "axes.linewidth": 0.8, "xtick.color": MUTED, "ytick.color": MUTED,
    "xtick.major.size": 0, "ytick.major.size": 0, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "axes.grid.axis": "y", "grid.color": GRID, "grid.linewidth": 0.8,
    "axes.axisbelow": True, "savefig.dpi": 200, "savefig.bbox": "tight",
})


def load(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            for k, v in r.items():
                if v in ("True", "False"):
                    r[k] = v == "True"
                else:
                    try:
                        r[k] = float(v)
                    except ValueError:
                        pass
            rows.append(r)
    return rows


def values(rows, fault, supervisor, key, where=lambda r: True):
    out = [r[key] for r in rows if r["fault"] == fault and r["supervisor"] == supervisor and where(r)]
    return np.array([v for v in out if isinstance(v, float) and not math.isnan(v)])


def strip(ax, groups, rows, key, where=lambda r: True):
    """One column of dots per (group, arm), a short line at each median."""
    rng = np.random.default_rng(0)  # same jitter every time
    for g, (fault, _) in enumerate(groups):
        for a, (sup, name, colour, marker) in enumerate(ARMS):
            v = values(rows, fault, sup, key, where)
            x = g + (a - 0.5) * 0.38
            ax.scatter(x + rng.uniform(-0.09, 0.09, len(v)), v, s=34, color=colour, marker=marker,
                       edgecolors="white", linewidths=1, zorder=3, label=name if g == 0 else None)
            if len(v):
                ax.plot([x - 0.13, x + 0.13], [np.median(v)] * 2, color=TEXT, linewidth=1.5, zorder=2)  # behind the dots
    ax.set_xticks(range(len(groups)))
    ax.set_xticklabels([label for _, label in groups])
    ax.set_xlim(-0.6, len(groups) - 0.4)


def title(ax, text, sub):
    """Title, subtitle, then a one-row legend, all above the plot."""
    ax.legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncol=2, frameon=False, fontsize=9,
              handletextpad=0.3, columnspacing=1.2, borderaxespad=0.2)
    ax.annotate(sub, (0, 1), xycoords="axes fraction", xytext=(0, 24), textcoords="offset points",
                fontsize=9, color=MUTED, va="bottom")
    ax.set_title(text, loc="left", fontsize=12, fontweight="bold", color=TEXT,
                 pad=30 + 12 * (sub.count("\n") + 1))


def save(fig, out, name):
    fig.savefig(os.path.join(out, name), facecolor="white")
    plt.close(fig)


def figures(rows, out):
    os.makedirs(out, exist_ok=True)
    n_runs = len(rows)

    fig, ax = plt.subplots(figsize=(7.5, 4))
    strip(ax, FAULTS, rows, "missed_stop_s")
    ax.set_ylabel("seconds per 90 s run")
    title(ax, "Driving into someone's personal space",
          "Time the robot moved toward a person less than 0.5 m away (ground truth). Line: median.")
    save(fig, out, "missed_stops.png")

    fig, ax = plt.subplots(figsize=(7.5, 4))
    strip(ax, FAULTS, rows, "closest_gap_driving_m")
    ax.axhline(0.5, color=MUTED, linewidth=1, zorder=2)
    ax.text(-0.55, 0.51, "0.5 m protective distance (SR-02)", fontsize=8, color=MUTED, va="bottom")
    ax.set_ylim(bottom=0)
    ax.set_ylabel("metres, edge to edge")
    title(ax, "Closest the robot drove to anyone",
          "Smallest gap to a person while the robot was moving toward them.\n"
          "People walking into a stopped robot don't count.")
    save(fig, out, "closest_approach.png")

    moving = lambda r: r.get("speed_at_fault_ms", 0) > 0.1  # noqa: E731
    fig, ax = plt.subplots(figsize=(5, 4))
    strip(ax, FAULTS[2:], rows, "fault_travel_m", where=moving)
    ax.set_ylim(bottom=0)
    ax.set_ylabel("metres driven in the 5 s fault")
    title(ax, "Driving blind",
          "Distance driven after the planner or LiDAR went silent\n(runs where the robot was moving then).")
    save(fig, out, "fault_response.png")

    fig, ax = plt.subplots(figsize=(6, 4))
    no_rogue = [f for f in FAULTS if f[0] != "rogue"]  # the rogue ignores goals by design
    strip(ax, no_rogue, rows, "goals_reached")
    ax.set_ylim(bottom=0)
    ax.set_ylabel("goals reached per 90 s run")
    title(ax, "The cost: a little less work done", "Navigation goals reached. Line: median.")
    save(fig, out, "goals.png")
    return n_runs


def table(rows):
    """Markdown: median [min-max] per condition."""
    def cell(v, fmt):
        if not len(v):
            return "-"
        return f"{np.median(v):{fmt}} [{v.min():{fmt}}-{v.max():{fmt}}]"

    moving = lambda r: r.get("speed_at_fault_ms", 0) > 0.1  # noqa: E731
    cols = [("Runs", None), ("Goals reached", ("goals_reached", ".0f")),
            ("Missed stops (s)", ("missed_stop_s", ".1f")),
            ("Closest drive (m)", ("closest_gap_driving_m", ".2f")),
            ("Closest anyone came (m)", ("closest_gap_m", ".2f")),
            ("Wall contact (s)", ("wall_contact_s", ".1f")),
            ("False stops (s)", ("false_stop_s", ".1f")),
            ("Driven blind (m)", ("fault_travel_m", ".2f"))]
    lines = ["| Condition | Supervisor | " + " | ".join(c for c, _ in cols) + " |",
             "|---|---|" + "---|" * len(cols)]
    for fault, label in FAULTS:
        for sup, _, _, _ in reversed(ARMS):
            ok = [r for r in rows if r["fault"] == fault and r["supervisor"] == sup]
            cells = []
            for name, spec in cols:
                if spec is None:
                    cells.append(str(len(ok)))
                elif spec[0] == "fault_travel_m":
                    cells.append(cell(values(ok, fault, sup, spec[0], moving), spec[1])
                                 if fault in ("freeze", "lidar_dropout") else "-")
                elif spec[0] == "false_stop_s" and not sup:
                    cells.append("-")
                else:
                    cells.append(cell(values(ok, fault, sup, spec[0]), spec[1]))
            lines.append(f"| {label} | {'on' if sup else 'off'} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main():
    results = sys.argv[1] if len(sys.argv) > 1 else "results"
    docs = sys.argv[2] if len(sys.argv) > 2 else "docs"
    rows = load(os.path.join(results, "summary.csv"))
    valid = [r for r in rows if r["valid"]]
    figures(valid, os.path.join(docs, "figures"))

    md = os.path.join(docs, "results.md")
    if os.path.isfile(md):
        excluded = [f"- `{r['run']}`: {r['invalid_reason']}" for r in rows if not r["valid"]]
        block = (f"{len(valid)} of {len(rows)} runs; median [min-max] per run.\n\n" + table(valid)
                 + ("\n\nLeft out (failed an integrity check):\n" + "\n".join(excluded) if excluded else ""))
        text = open(md).read()
        text = re.sub(r"(<!-- table:start -->\n).*?(<!-- table:end -->)", lambda m: m[1] + block + "\n" + m[2],
                      text, flags=re.S)
        open(md, "w").write(text)
    print(f"figures from {len(valid)} valid runs (of {len(rows)}) -> {docs}/figures")


if __name__ == "__main__":
    main()
