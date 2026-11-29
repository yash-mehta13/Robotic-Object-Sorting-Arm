#!/usr/bin/env python3
"""Plot the joint angles of one simulated sort cycle.

Runs the real firmware core through the host simulator (firmware/sim) and
draws every joint against time, with the pick-and-place phases shaded.

    make -C firmware sim
    python tools/plot_trajectory.py --bin R --out docs/assets/sort-cycle-trajectory.png
"""
from __future__ import annotations

import argparse
import csv
import os
import re
import subprocess
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM = os.path.join(ROOT, "firmware", "build", "arm_sim")

JOINTS = [("base", "Base (MG995)", "#2a78d6"),
          ("shoulder", "Shoulder (MG995)", "#1baf7a"),
          ("elbow", "Elbow (SG90)", "#e8a33d"),
          ("gripper", "Gripper (SG90)", "#c63d6b")]
LOADED = {"GRIP", "LIFT", "TRANSFER", "LOWER"}


def run_sim(bin_letter: str):
    with tempfile.TemporaryDirectory() as tmp:
        trace = os.path.join(tmp, "trace.csv")
        script = f"VERBOSE ON\nSORT {bin_letter}\n"
        out = subprocess.run([SIM, "--trace", trace], input=script, text=True,
                             capture_output=True, check=True).stdout
        with open(trace) as fh:
            rows = list(csv.DictReader(fh))
    steps = [(float(t), name) for t, name in
             re.findall(r"^\s*([\d.]+) s  < EVT STEP \w (\w+)", out, re.M)]
    done = float(re.search(r"^\s*([\d.]+) s  < EVT DONE SORT", out, re.M).group(1))
    return rows, steps, done


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", default="R", choices="RGB")
    ap.add_argument("--out", default=os.path.join(ROOT, "docs", "assets", "sort-cycle-trajectory.png"))
    args = ap.parse_args()

    rows, steps, done = run_sim(args.bin)
    t = [int(r["t_ms"]) / 1000.0 for r in rows if int(r["t_ms"]) / 1000.0 <= done + 0.3]

    fig, ax = plt.subplots(figsize=(11, 4.8), dpi=150)
    fig.patch.set_facecolor("white")
    bounds = [s[0] for s in steps] + [done]
    for (start, name), end in zip(steps, bounds[1:]):
        if name in LOADED:
            ax.axvspan(start, end, color="#f3e4c4", alpha=0.6, lw=0)
        ax.axvline(start, color="#c9ccd1", lw=0.8, zorder=0)
        ax.text((start + end) / 2, 183, name.title(), ha="center", va="bottom",
                fontsize=8, color="#454a52")

    for key, label, colour in JOINTS:
        ax.plot(t, [float(r[key]) for r in rows][: len(t)], color=colour, lw=2, label=label)

    ax.set_xlim(0, done + 0.3)
    ax.set_ylim(0, 195)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("joint angle (°)")
    ax.set_title(f"One sort cycle into bin {args.bin}: firmware output at 50 Hz "
                 "(shaded = object in the gripper; lift, transfer and lower run at 60 % speed)", fontsize=10, loc="left")
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="y", color="#e6e8eb", lw=0.8)
    ax.legend(loc="lower right", ncol=4, frameon=False, fontsize=8.5)
    fig.tight_layout()
    fig.savefig(args.out)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
