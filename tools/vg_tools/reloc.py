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


def _read_asc(path: Path):
    header, rows = {}, []
    with open(path, encoding="ascii") as f:
        for line in f:
            parts = line.split()
            if len(parts) == 2 and parts[0].replace('_', '').isalpha():
                header[parts[0].lower()] = float(parts[1])
            elif parts:
                rows.append([float(v) for v in parts])
    nodata = header.get("nodata_value", -9999.0)
    rows.reverse()  # Row 0 at the bottom (y up), as HeightMap.
    return header, rows, nodata


def _sample(grid, x: float, y: float):
    header, rows, nodata = grid
    c = header["cellsize"]
    i = int((x - header["xllcorner"]) // c)
    j = int((y - header["yllcorner"]) // c)
    if 0 <= j < len(rows) and 0 <= i < len(rows[j]) and rows[j][i] != nodata:
        return rows[j][i]
    return None


def predict(out_dir: Path, truth_csv: Path, walks_dir: Path, first_m: float = 30.0,
            agree=2, min_inliers=0.7, min_rival=1.1) -> None:
    """Does the localizability map (each left-out day's site, from vg site
    localizability) predict which trials place? Per trial: the mean score
    along its first `first_m` meters, placed in the site by the truth."""
    tries = judge(out_dir, truth_csv, walks_dir)
    truth = {}
    with open(truth_csv, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            truth[r["walk"]] = (float(r["yaw_deg"]), float(r["x"]), float(r["y"]))
    grids, trajs, rows = {}, {}, []
    for (day, walk, start), ts in _trials(tries).items():
        if day not in grids:
            grids[day] = _read_asc(out_dir / "sites" / day / "layers" / "localizability" /
                                   "localizability.asc")
        if walk not in trajs:
            trajs[walk] = _trajectory(walks_dir / walk)
        times, points = trajs[walk]
        scores, walked, last = [], 0.0, None
        for t, p in zip(times, points):
            if t < float(start):
                continue
            if last is not None:
                walked += math.dist(p, last)
            last = p
            if walked > first_m:
                break
            v = _sample(grids[day], *_apply(*truth[walk], p))
            scores.append(v if v is not None else 0.0)
        mean = sum(scores) / len(scores) if scores else 0.0
        # The relocalizer's rule.
        placed = None
        for i in range(len(ts)):
            w = ts[max(0, i - agree + 1): i + 1]
            if len(w) == agree and all(
                    float(t["inliers_30cm"]) >= min_inliers and float(t["overlap"]) >= 0.5 and
                    (float(t["rival_ratio"]) >= min_rival or float(t["rival_ratio"]) == 0) and
                    _agree(t, ts[i], 0.5, 3.0) for t in w):
                placed = ts[i]
                break
        right60 = placed is not None and placed["kind"] == "right" and float(placed["walked_m"]) <= 60
        ever = any(t["kind"] == "right" and float(t["walked_m"]) <= 60 for t in ts)
        rows.append((mean, right60, ever, walk, float(start)))
    rows.sort(key=lambda r: -r[0])
    print(f"{'walk':16} {'start':>6} {'score':>6}  placed right <=60 m / best fit ever right")
    for mean, right60, ever, walk, start in rows:
        print(f"{walk:16} {start:6.0f} {mean:6.2f}  {'yes' if right60 else '-':3} / "
              f"{'yes' if ever else '-'}")

    def auc(key):
        pos = [r[0] for r in rows if r[key]]
        neg = [r[0] for r in rows if not r[key]]
        if not pos or not neg:
            return float("nan")
        wins = sum((p > n) + 0.5 * (p == n) for p in pos for n in neg)
        return wins / (len(pos) * len(neg))

    third = len(rows) // 3
    for name, part in (("top third", rows[:third]), ("middle", rows[third:-third]),
                       ("bottom third", rows[-third:])):
        print(f"{name:12}: placed right <=60 m {sum(r[1] for r in part)}/{len(part)}, "
              f"best fit ever right {sum(r[2] for r in part)}/{len(part)}")
    print(f"AUC (1 = the score ranks every placed trial above every unplaced one, 0.5 = "
          f"chance): placed {auc(1):.2f}, ever right {auc(2):.2f}")
