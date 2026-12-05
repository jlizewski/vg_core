"""Relocalization results (vg reloc report): reads vg_reloc_eval's tries.csv
and judges each try by its error where the walker stood when it was tried
(the walk's position then, placed by the try and by the truth), which is
what the overlay and guidance need; the error at the walk's world origin,
which vg_reloc_eval reports, grows with distance from where the walk began.

    vg reloc report OUT_DIR TRUTH_CSV WALKS_DIR [--rules]

With --rules (on a run made with vg reloc eval --full, which keeps trying
after a placement is clear), it also replays other clear rules over the
same tries: how many agreeing accepted tries in a row, and how close.
"""

from __future__ import annotations

import bisect
import csv
import math
from collections import defaultdict
from pathlib import Path


def _trajectory(walk_dir: Path) -> tuple[list[float], list[tuple[float, float]]]:
    times, points = [], []
    with open(walk_dir / "trajectory.csv", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            times.append(float(row["t"]))
            points.append((float(row["x"]), float(row["y"])))
    return times, points


def _at(traj, t: float) -> tuple[float, float]:
    times, points = traj
    i = min(max(bisect.bisect_left(times, t), 0), len(times) - 1)
    return points[i]


def _apply(yaw_deg: float, x: float, y: float, p: tuple[float, float]) -> tuple[float, float]:
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return (c * p[0] - s * p[1] + x, s * p[0] + c * p[1] + y)


def judge(out_dir: Path, truth_csv: Path, walks_dir: Path, right=(1.0, 3.0), gross=(3.0, 10.0)):
    truth = {}
    with open(truth_csv, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            truth[r["walk"]] = (float(r["yaw_deg"]), float(r["x"]), float(r["y"]))
    trajs = {}
    tries = []
    with open(out_dir / "tries.csv", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            walk = r["walk"]
            if walk not in trajs:
                trajs[walk] = _trajectory(walks_dir / walk)
            p = _at(trajs[walk], float(r["to_s"]))
            got = _apply(float(r["yaw_deg"]), float(r["x"]), float(r["y"]), p)
            ty, tx, tyy = truth[walk]
            want = _apply(ty, tx, tyy, p)
            err = math.dist(got, want)
            dyaw = abs((float(r["yaw_deg"]) - ty + 180) % 360 - 180)
            kind = ("right" if err <= right[0] and dyaw <= right[1]
                    else "gross" if err > gross[0] or dyaw > gross[1] else "near")
            tries.append(dict(r, error_here=err, dyaw=dyaw, kind=kind))
    return tries


def report(out_dir: Path, truth_csv: Path, walks_dir: Path) -> None:
    tries = judge(out_dir, truth_csv, walks_dir)
    trials = defaultdict(list)
    for t in tries:
        trials[(t["day"], t["walk"], t["start_s"])].append(t)
    counts = defaultdict(int)
    print(f"{'walk':16} {'start':>6}  result")
    for (day, walk, start), ts in trials.items():
        clear = [t for t in ts if t["clear"] == "1"]
        if clear:
            c = clear[0]
            counts[c["kind"]] += 1
            if c["kind"] == "right" and float(c["walked_m"]) <= 30:
                counts["right30"] += 1
            if c["kind"] == "right" and float(c["walked_m"]) <= 60:
                counts["right60"] += 1
            what = (f"{c['kind']:5} at {float(c['walked_m']):4.0f} m: {c['error_here']:.2f} m "
                    f"here, {c['dyaw']:.1f} deg")
        else:
            counts["unplaced"] += 1
            what = "not placed"
        print(f"{walk:16} {float(start):6.0f}  {what}")
    n = len(trials)
    print(f"\n{n} trials: right {counts['right']} (within 30 m {counts['right30']}, "
          f"within 60 m {counts['right60']}), near {counts['near']}, gross {counts['gross']}, "
          f"not placed {counts['unplaced']}")
    acc = [t for t in tries if t["accepted"] == "1"]
    by = defaultdict(int)
    for t in acc:
        by[t["kind"]] += 1
    print(f"single accepted tries: {len(acc)}: right {by['right']}, near {by['near']}, "
          f"gross {by['gross']}")


def _trials(tries):
    trials = defaultdict(list)
    for t in tries:
        trials[(t["day"], t["walk"], t["start_s"])].append(t)
    for ts in trials.values():
        ts.sort(key=lambda t: float(t["walked_m"]))
    return trials


def _agree(a, b, dist, yaw):
    d = math.dist((float(a["x"]), float(a["y"])), (float(b["x"]), float(b["y"])))
    dy = abs((float(a["yaw_deg"]) - float(b["yaw_deg"]) + 180) % 360 - 180)
    return d <= dist and dy <= yaw


def simulate(tries, agree=2, dist=0.5, yaw=3.0, min_inliers=0.0):
    """Each trial's first clear try under a rule: the latest `agree` tries
    all accepted (and with at least min_inliers within 30 cm), each agreeing
    with the latest to within dist m and yaw degrees. Returns counts."""
    counts = defaultdict(int)
    for ts in _trials(tries).values():
        hit = None
        for i in range(len(ts)):
            window = ts[max(0, i - agree + 1): i + 1]
            if len(window) < agree:
                continue
            if all(t["accepted"] == "1" and float(t["inliers_30cm"]) >= min_inliers
                   and _agree(t, ts[i], dist, yaw) for t in window):
                hit = ts[i]
                break
        if hit is None:
            counts["unplaced"] += 1
            continue
        counts[hit["kind"]] += 1
        if hit["kind"] == "right":
            for limit in (30, 45, 60):
                if float(hit["walked_m"]) <= limit:
                    counts[f"right{limit}"] += 1
    counts["trials"] = len(_trials(tries))
    return counts


def rules(out_dir: Path, truth_csv: Path, walks_dir: Path) -> None:
    tries = judge(out_dir, truth_csv, walks_dir)
    print(f"{'rule':34} {'right':>5} {'<=30':>5} {'<=45':>5} {'<=60':>5} {'near':>5} "
          f"{'gross':>5} {'none':>5}")
    for agree in (1, 2, 3, 4):
        for min_inliers in (0.0, 0.8, 0.9):
            c = simulate(tries, agree=agree, min_inliers=min_inliers)
            rule = f"{agree} in a row, inliers >= {min_inliers:.1f}"
            print(f"{rule:34} {c['right']:5} {c['right30']:5} {c['right45']:5} {c['right60']:5} "
                  f"{c['near']:5} {c['gross']:5} {c['unplaced']:5}   of {c['trials']}")
