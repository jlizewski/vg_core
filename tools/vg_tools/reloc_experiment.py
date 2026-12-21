"""Runs vg reloc eval from a filled cache, a process per left-out day, and
scores the run: under the relocalizer's clear rule, and the best rule of a
few that places nothing wrongly. For trying matcher settings quickly.

    python -m vg_tools.reloc_experiment NAME [vg reloc eval flags...]

Run from the truth set's folder (vg_sites/archive/reloc: truth.csv, walks/, cache/).
"""

from __future__ import annotations

import subprocess
import sys
from collections import defaultdict
from pathlib import Path

from vg_tools import reloc

DAYS = ["20261009", "20261010", "20261016", "20261109", "20261118", "20261204"]
EVAL = Path(__file__).resolve().parents[2] / "build" / "release" / "Release" / "vg_reloc_eval.exe"
RECORDINGS = ["../recordings_11132026", "../recordings_11182026", "../runs_12042026/recordings"]


def run(name: str, flags: list[str]) -> Path:
    out = Path(name)
    procs = []
    for d in DAYS:
        args = [str(EVAL), "truth.csv", "walks", str(out / d), "--day", d, "--gps", "on", "--full",
                "--input", "live", "--cache", "cache"]
        for r in RECORDINGS:
            args += ["--recordings", r]
        procs.append(subprocess.Popen(args + flags, stdout=subprocess.DEVNULL,
                                      stderr=subprocess.DEVNULL))
    for p in procs:
        p.wait()
    lines = []
    for d in DAYS:
        rows = (out / d / "tries.csv").read_text(encoding="utf-8").splitlines()
        lines += rows if not lines else rows[1:]
    (out / "tries.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return out


def score(out: Path) -> None:
    tries = reloc.judge(out, Path("truth.csv"), Path("walks"))
    trials = reloc._trials(tries)

    def sim(agree, min_in, min_rival, max_out=1e9):
        c = defaultdict(int)
        for ts in trials.values():
            hit = None
            for i in range(len(ts)):
                w = ts[max(0, i - agree + 1): i + 1]
                if len(w) == agree and all(
                        float(t["inliers_30cm"]) >= min_in and float(t["overlap"]) >= 0.5 and
                        (float(t["rival_ratio"]) >= min_rival or float(t["rival_ratio"]) == 0) and
                        float(t.get("outside_ratio") or 0) <= max_out and
                        reloc._agree(t, ts[i], 0.5, 3.0) for t in w):
                    hit = ts[i]
                    break
            if hit is None:
                c["none"] += 1
                continue
            c[hit["kind"]] += 1
            if hit["kind"] == "right" and float(hit["walked_m"]) <= 60:
                c["r60"] += 1
        return c

    ever = sum(1 for ts in trials.values()
               if any(t["kind"] == "right" and float(t["walked_m"]) <= 60 for t in ts))
    c = sim(2, 0.7, 1.1)
    best = None
    for agree in (2, 3):
        for min_in in (0.7, 0.8, 0.9):
            for mr in (1.0, 1.1, 1.2, 1.3):
                s = sim(agree, min_in, mr)
                if s["gross"] == 0 and (best is None or s["r60"] > best[0]):
                    best = (s["r60"], agree, min_in, mr, s["near"])
    acc = [t for t in tries if t["accepted"] == "1"]
    gross = sum(t["kind"] == "gross" for t in acc)
    print(f"{out}: {len(trials)} trials; best fit ever right <=60 m: {ever}; "
          f"rule (2, 0.7, 1.1): right <=60 m {c['r60']}, near {c['near']}, gross {c['gross']}, "
          f"none {c['none']}; best zero-gross rule: {best}; accepted tries gross {gross}/{len(acc)}")
    if any(float(t.get("outside_ratio") or 0) > 0 for t in tries):
        # The hint's safeguard: refusing tries fitting better outside the circle.
        line = []
        for mo in (1.3, 1.2, 1.1, 1.0, 0.9, 0.8):
            s = sim(2, 0.7, 1.1, mo)
            line.append(f"<={mo}: {s['r60']} right, {s['gross']} gross")
        print("  outside check: " + "; ".join(line))


if __name__ == "__main__":
    score(run(sys.argv[1], sys.argv[2:]))
