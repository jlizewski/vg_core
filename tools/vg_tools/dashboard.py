"""A local dashboard for the mapping workflow (vg dashboard): recordings ->
walks (map packages) -> sites -> maps, as the app will run it on the phone.

    vg dashboard --recordings DIR --sites DIR [--port 8765]

Serves a page on http://127.0.0.1:PORT (this computer only) that lists the
recordings and sites, runs vg replay / vg site / vg mcap stats as jobs (one
at a time, with their logs), shows any map of a site or walk with the
walks' paths over it, opens a walk in Foxglove over the site's 3D model
(vg foxglove; see vg_tools/foxglove.py), and shows a site's layers (ground
states, boundary, features, ground-fill guidance) with the user's edits,
which can be made and deleted on the map (vg site edit).

A site is a directory under --sites: walks/<name>/ holds its walks (map
packages, made from recordings by vg replay), and vg site keeps site.csv and
current/ beside them (see include/vg_core/site.hpp). Pure standard library.
"""

from __future__ import annotations

import csv
import json
import math
import re
import subprocess
import sys
import threading
import time
import webbrowser
from collections.abc import Callable
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from vg_tools import foxglove, heatmap, semantics

PAGE = Path(__file__).with_name("dashboard.html")
RECORDING_SUFFIX = ".vgcap.mcap"
# Names of sites and walks: one directory level, nothing that climbs out.
NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,80}$")
STAMP = re.compile(r"(\d{8}-\d{6})")
# Path points kept per walk for drawing.
MAX_PATH_POINTS = 600


def valid_name(name: str) -> bool:
    return bool(NAME.match(name)) and ".." not in name


@dataclass
class Workspace:
    recordings: Path
    sites: Path
    root: Path  # The vg_core checkout, where `vg` runs from.

    def recording(self, name: str) -> Path:
        path = self.recordings / name
        if not name.endswith(RECORDING_SUFFIX) or "/" in name or "\\" in name:
            raise ValueError(f"no recording {name}")
        if path.is_file():
            return path
        # Renamed since (tagged: shed-recording-...): the one of the same stamp.
        stamp = _stamp(name)
        found = sorted(self.recordings.glob(f"*recording-{stamp}{RECORDING_SUFFIX}")) if stamp else []
        if len(found) != 1:
            raise ValueError(f"no recording {name}")
        return found[0]

    def site(self, name: str) -> Path:
        if not valid_name(name):
            raise ValueError(f"bad site name {name!r}")
        return self.sites / name


# --- Reading the workspace -------------------------------------------------------------------


def _stamp(name: str) -> str:
    m = STAMP.search(name)
    return m.group(1) if m else ""


def list_recordings(ws: Workspace) -> list[dict]:
    """Recordings, newest first, with the tag of a renamed video beside them
    (e.g. shed-recording-20261109-120459.mp4 -> shed) and which walks use them."""
    if not ws.recordings.is_dir():
        return []
    tags = {}
    for mp4 in ws.recordings.glob("*.mp4"):
        stamp = _stamp(mp4.name)
        prefix = mp4.name.split("recording-")[0].rstrip("-")
        if stamp and prefix:
            tags[stamp] = prefix
    used: dict[str, list[str]] = {}
    for site in list_sites(ws):
        for walk in site["walks"]:
            # By stamp: a recording tagged after its walk was built is renamed.
            used.setdefault(walk["stamp"] or walk["session"], []).append(
                f"{site['name']}/{walk['name']}")
    out = []
    for path in ws.recordings.glob("*" + RECORDING_SUFFIX):
        stamp = _stamp(path.name)
        labels_csv = path.with_name(path.name.replace(RECORDING_SUFFIX, ".labels.csv"))
        out.append({
            "name": path.name,
            "stamp": stamp,
            "tag": tags.get(stamp, ""),
            "size_mb": round(path.stat().st_size / 1e6, 1),
            "labels_csv": labels_csv.is_file(),
            "walks": used.get(stamp or path.name, []),
        })
    out.sort(key=lambda r: r["stamp"], reverse=True)
    return out


def _manifest(package: Path) -> dict:
    try:
        return json.loads((package / "manifest.json").read_text())
    except (OSError, ValueError):
        return {}


def walk_summary(package: Path) -> dict:
    m = _manifest(package)
    stages = m.get("stages", {})
    build = stages.get("build", {})
    geo = m.get("geo_reference") or {}
    return {
        "name": package.name,
        "session": m.get("session", ""),
        "session_type": m.get("session_type", ""),
        "tracking_frame": m.get("tracking_frame", ""),
        "stamp": _stamp(m.get("session", "")),
        "stages": list(stages),
        "frames": m.get("frames_integrated"),
        "label_consistency": build.get("label_consistency"),
        "sky_frames": build.get("sky_frames"),
        "gps_bearing_sigma_deg": geo.get("bearing_sigma_deg"),
        "phone_height_m": stages.get("terrain", {}).get("phone_height_m"),
        "canopy_cells": stages.get("sky", {}).get("canopy_cells"),
        "maps": sorted(p.name for p in package.glob("*.asc")),
    }


def read_visits(site: Path) -> list[dict]:
    path = site / "site.csv"
    if not path.is_file():
        return []
    visits = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            package = Path(row["package"])
            visits.append({
                "walk": package.name,
                "package": row["package"],
                "recorded": row["recorded"],
                "yaw_deg": float(row["yaw_deg"]),
                "x": float(row["x"]),
                "y": float(row["y"]),
                "z": float(row["z"]),
                "used_gps": row.get("used_gps") == "1",
                "inliers_30cm": float(row["inliers_30cm"]) if row.get("inliers_30cm") else None,
                "overlap": float(row["overlap"]) if row.get("overlap") else None,
                "rival_ratio": float(row["rival_ratio"]) if row.get("rival_ratio") else None,
            })
    return visits


def list_sites(ws: Workspace) -> list[dict]:
    if not ws.sites.is_dir():
        return []
    sites = []
    for d in sorted(p for p in ws.sites.iterdir() if p.is_dir() and valid_name(p.name)):
        walks_dir = d / "walks"
        if not (d / "site.csv").is_file() and not walks_dir.is_dir() \
                and not (d / "site.json").is_file():
            continue
        walks = [walk_summary(p) for p in sorted(walks_dir.glob("*")) if p.is_dir()] \
            if walks_dir.is_dir() else []
        sites.append({
            "name": d.name,
            "walks": walks,
            "visits": read_visits(d),
            "maps": sorted(p.name for p in (d / "current").glob("*.asc")),
            "layer_maps": sorted(p.name for p in (d / "layers" / "ground").glob("*.asc")),
            # Where a new walk's first metres can be placed (vg site localizability).
            "localizability": (d / "layers" / "localizability" / "localizability.asc").is_file(),
            # Direct sun by month, the year and the sky view (vg site sun).
            "sun_maps": sorted(p.name for p in (d / "layers" / "sun").glob("*.asc")),
            # Seeded from public data (vg site seed): its anchor and sources.
            "public": read_public(d),
            "public_maps": sorted(p.name for p in (d / "layers" / "public").glob("*.asc")),
        })
    return sites


def read_public(site: Path) -> dict | None:
    """A seeded site's anchor, the datasets it was made from (with their
    attribution), and what the sun layer was made from; None if not seeded."""
    try:
        meta = json.loads((site / "site.json").read_text())
        sources = json.loads((site / "layers" / "public" / "sources.json").read_text())
    except (OSError, ValueError):
        return None
    sun = {}
    try:
        sun = json.loads((site / "layers" / "sun" / "layer.json").read_text())
    except (OSError, ValueError):
        pass
    public = site / "layers" / "public"
    return {
        "anchor": meta.get("anchor"),
        "datasets": [{k: d.get(k, "") for k in ("role", "name", "captured", "licence", "attribution")}
                     for d in sources.get("datasets", [])],
        "buildings": len(_csv_rows(public / "buildings.csv")),
        "trees": len(_csv_rows(public / "trees.csv")),
        "sun_source": sun.get("source", "walks") if sun else None,
    }


def site_paths(ws: Workspace, site_name: str) -> list[dict]:
    """Each visit's walked path in the site frame, thinned for drawing."""
    site = ws.site(site_name)
    out = []
    for v in read_visits(site):
        package = Path(v["package"])
        package = package if package.is_absolute() else site / package
        path = package / "trajectory.csv"
        if not path.is_file():
            continue
        yaw = math.radians(v["yaw_deg"])
        c, s = math.cos(yaw), math.sin(yaw)
        with open(path, newline="") as f:
            rows = [(float(r["x"]), float(r["y"])) for r in csv.DictReader(f)]
        step = max(1, len(rows) // MAX_PATH_POINTS)
        out.append({
            "walk": v["walk"],
            "points": [[round(c * x - s * y + v["x"], 2), round(s * x + c * y + v["y"], 2)]
                       for x, y in rows[::step]],
        })
    return out


def grid_json(ws: Workspace, site_name: str, layer: str, walk: str | None) -> dict:
    """A map of a site (current/), of its ground layer (walk "@ground":
    layers/ground/), of its localizability ("@localizability"), or of one of
    its walks, as plain numbers."""
    base = ws.site(site_name)
    if walk == "@ground":
        base = base / "layers" / "ground"
    elif walk == "@localizability":
        base = base / "layers" / "localizability"
    elif walk == "@sun":
        base = base / "layers" / "sun"
    elif walk == "@public":
        base = base / "layers" / "public"
    elif walk:
        if not valid_name(walk):
            raise ValueError(f"bad walk name {walk!r}")
        base = base / "walks" / walk
    else:
        base = base / "current"
    if not valid_name(layer) or not layer.endswith(".asc"):
        raise ValueError(f"bad map {layer!r}")
    grid = heatmap.read_ascii_grid(base / layer)
    values = grid.values()
    return {
        "ncols": grid.ncols,
        "nrows": grid.nrows,
        "xll": grid.xllcorner,
        "yll": grid.yllcorner,
        "cell": grid.cellsize,
        "min": min(values) if values else 0.0,
        "max": max(values) if values else 0.0,
        # Top row first, as in the file; null where there's no data.
        "values": [None if v is None else round(v, 3) for row in grid.rows for v in row],
    }


def _csv_rows(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def _floats(row: dict, *keys: str) -> list[float | None]:
    out = []
    for k in keys:
        try:
            out.append(round(float(row[k]), 3))
        except (KeyError, TypeError, ValueError):
            out.append(None)
    return out


def _read_edits(path: Path) -> list[dict]:
    """A layer's edits.csv: id, time, kind, points, note (the rest of the line)."""
    if not path.is_file():
        return []
    edits = []
    for line in path.read_text().splitlines()[1:]:
        parts = line.split(",", 4)
        if len(parts) < 4:
            continue
        points = []
        for vertex in parts[3].split(";"):
            xy = vertex.split()
            if len(xy) >= 2:  # x y, or x y height (structure_height).
                points.append([float(xy[0]), float(xy[1])])
        edits.append({"id": parts[0], "time": parts[1], "kind": parts[2], "points": points,
                      "note": parts[4] if len(parts) > 4 else ""})
    return edits


def read_places(site: Path) -> list[dict]:
    """The garden's active places (vg_core/garden.hpp): garden/edits.csv
    replayed (add_place, set_place, end_place), each with its summary from
    garden/summaries.json (vg garden summary) when there is one."""
    log = site / "garden" / "edits.csv"
    places: dict[str, dict] = {}
    if log.is_file():
        with log.open(newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                if None in r.values() or None in r:
                    continue  # A line torn by a kill.
                edit, pid = r.get("edit"), r.get("place", "")
                outline = []
                for vertex in (r.get("outline") or "").split(";"):
                    xy = vertex.split()
                    if len(xy) >= 2:
                        outline.append([float(xy[0]), float(xy[1])])
                if edit == "add_place":
                    places[pid] = {"id": pid, "name": r["name"], "kind": r["kind"],
                                   "group": r["group"], "outline": outline, "note": r["note"],
                                   "height": float(r["height_m"]) if r["height_m"] else None,
                                   "ended": ""}
                elif pid in places and edit == "set_place":
                    p = places[pid]
                    for key in ("name", "kind"):
                        if r[key]:
                            p[key] = r[key]
                    for key in ("group", "note"):
                        if r[key]:
                            p[key] = "" if r[key] == "none" else r[key]
                    if r["height_m"]:
                        p["height"] = None if r["height_m"] == "none" else float(r["height_m"])
                    if outline:
                        p["outline"] = outline
                elif pid in places and edit == "end_place":
                    places[pid]["ended"] = r["time_utc"]
    summaries = {}
    path = site / "garden" / "summaries.json"
    if path.is_file():
        try:
            summaries = {s["id"]: s for s in json.loads(path.read_text()).get("places", [])}
        except (ValueError, KeyError, AttributeError):
            summaries = {}
    return [{**p, "summary": summaries.get(p["id"])} for p in places.values() if not p["ended"]]


def site_overlays(ws: Workspace, site_name: str) -> dict:
    """What a site's map shows over it, in the site frame: the boundary (and
    each boundary walk's loop), feature elements, ground-fill guidance, and
    the user's edits with their reviews."""
    site = ws.site(site_name)
    layers = site / "layers"
    boundary = [{"x": x, "y": y, "edge": r.get("edge", "")}
                for r in _csv_rows(layers / "boundary" / "boundary.csv")
                for x, y in [_floats(r, "x", "y")]]
    boundary_walks = [{
        "walk": r["walk"], "closed": r["closed"] == "1", "site": r["site"] == "1",
        "loop_m": _floats(r, "loop_m")[0], "gap_m": _floats(r, "gap_m")[0],
        "area_m2": _floats(r, "area_m2")[0], "median_apart_m": _floats(r, "median_apart_m")[0],
        "overlap": _floats(r, "overlap")[0],
        "edges": {k: int(r.get(k) or 0) for k in ("structure", "ground_end", "assumed")},
    } for r in _csv_rows(layers / "boundary" / "walks.csv")]
    features = [{
        "id": r["id"], "kind": r["kind"], "class": r["class"], "status": r["status"],
        "seen": int(r["seen"]),
        **dict(zip(("x", "y", "length", "width", "axis_deg", "height"),
                   _floats(r, "center_x", "center_y", "length_m", "width_m", "axis_deg",
                           "height_m"), strict=True)),
    } for r in _csv_rows(layers / "features" / "elements.csv")]
    targets: dict[str, dict] = {}
    for r in _csv_rows(layers / "guidance" / "targets.csv"):
        t = targets.setdefault(r["target"], {
            "rank": int(r["target"]), "order": int(r["order"]),
            "area_m2": _floats(r, "area_m2")[0], "seen": _floats(r, "seen")[0],
            "x": _floats(r, "center_x")[0], "y": _floats(r, "center_y")[0], "spots": []})
        if r.get("spot_x"):
            x, y, heading, distance, sees = _floats(r, "spot_x", "spot_y", "heading_deg",
                                                    "distance_m", "sees")
            t["spots"].append({"x": x, "y": y, "heading_deg": heading, "distance_m": distance,
                               "sees": sees})
    summary = {}
    if (layers / "guidance" / "guidance.json").is_file():
        try:
            summary = json.loads((layers / "guidance" / "guidance.json").read_text())
        except ValueError:
            summary = {}
    reviews = {r["id"]: {"cells": int(r["cells"]), "disagreeing": int(r["disagreeing_cells"]),
                         "walks": [w for w in r["walks"].split(";") if w]}
               for r in _csv_rows(layers / "ground" / "edit_reviews.csv")}
    # Structures (vg site structures): facades, each in stretches with a
    # height and where it came from (traced, depth, unknown).
    stretches: dict[str, list[dict]] = {}
    for r in _csv_rows(layers / "structures" / "stretches.csv"):
        s_from, s_to, height = _floats(r, "s_from_m", "s_to_m", "height_m")
        stretches.setdefault(r["facade"], []).append({
            "from": s_from, "to": s_to, "height": height, "source": r["source"],
            "hits": int(r["hits"] or 0), "walks": int(r["walks"] or 0)})
    structures = []
    for r in _csv_rows(layers / "structures" / "facades.csv"):
        ax, ay, bx, by, length, height = _floats(r, "a_x", "a_y", "b_x", "b_y", "length_m",
                                                 "height_m")
        structures.append({"id": r["id"], "a": [ax, ay], "b": [bx, by], "length": length,
                           "height": height, "stretches": stretches.get(r["id"], [])})
    # Where to stand to trace an unknown or doubtful stretch (3.3).
    stations = []
    for r in _csv_rows(layers / "structures" / "stations.csv"):
        x, y, heading, distance, look_up, s_from, s_to = _floats(
            r, "x", "y", "heading_deg", "distance_m", "look_up_deg", "s_from_m", "s_to_m")
        stations.append({"id": r["station"], "x": x, "y": y, "heading_deg": heading,
                         "distance_m": distance, "look_up_deg": look_up, "facade": r["facade"],
                         "from": s_from, "to": s_to, "reason": r["reason"]})
    edits = []
    for layer in ("ground", "boundary", "structures"):
        for e in _read_edits(layers / layer / "edits.csv"):
            edits.append({**e, "layer": layer, "review": reviews.get(e["id"])})
    public = layers / "public"
    buildings = []
    for r in _csv_rows(public / "buildings.csv"):
        outline = [[float(v) for v in p.split()] for p in r.get("outline", "").split(";") if p.strip()]
        eaves, ridge = _floats(r, "eaves_m", "ridge_m")
        buildings.append({"id": r.get("id", ""), "house": r.get("house") == "1", "outline": outline,
                          "eaves": eaves, "ridge": ridge, "inferred": r.get("roof_source") == "6"})
    trees = []
    for r in _csv_rows(public / "trees.csv"):
        x, y, h, rad = _floats(r, "x", "y", "height_m", "radius_m")
        if x is not None and y is not None:
            trees.append({"x": x, "y": y, "height": h or 0.0, "radius": rad or 0.0,
                          "standalone": r.get("standalone") == "1"})
    return {
        "public": {"buildings": buildings, "trees": trees},
        "boundary": boundary,
        "boundary_walks": boundary_walks,
        "features": features,
        "structures": structures,
        "stations": stations,
        "guidance": {"done": summary.get("done"), "unknown_m2": summary.get("unknown_m2"),
                     "targets": sorted(targets.values(), key=lambda t: t["order"])},
        "edits": edits,
        "places": read_places(site),
    }


EDIT_KINDS = {"ground": 3, "not_ground": 3, "boundary": 2, "structure_height": 2,
              "not_structure": 3}


def start_site_edit(ws: Workspace, jobs: Jobs, site: str, kind: str, points: list,
                    note: str, height: float | None = None) -> Job:
    """vg site edit: adds an area (ground, not_ground, not_structure) or a line
    (boundary; structure_height, with the height in m of what stands along it),
    points [[x, y], ...] in the site frame, then remakes the layers."""
    base = ws.site(site)
    if kind not in EDIT_KINDS:
        raise ValueError(f"bad edit kind {kind!r}")
    pts = [[float(x), float(y)] for x, y in points]
    if len(pts) < EDIT_KINDS[kind]:
        raise ValueError(f"a {kind} edit needs at least {EDIT_KINDS[kind]} points")
    if not all(math.isfinite(v) for p in pts for v in p):
        raise ValueError("bad point")
    note = " ".join(str(note).split())  # One line.
    if kind == "structure_height":
        h = float(height) if height is not None else math.nan
        if not math.isfinite(h) or not 0 < h <= 50:
            raise ValueError("a structure height needs a height over 0 and at most 50 m")
        text = ";".join(f"{x:.3f} {y:.3f} {h:.3f}" for x, y in pts)
    else:
        text = ";".join(f"{x:.3f} {y:.3f}" for x, y in pts)
    args = ["site", "edit", str(base), kind, text]
    if note:
        args.append(note)
    return jobs.submit(f"edit {site}: {kind} ({len(pts)} points)", args)


def delete_site_edit(ws: Workspace, jobs: Jobs, site: str, edit_id: str) -> Job:
    """vg site delete-edit: takes an edit out of its layer, then remakes the layers."""
    base = ws.site(site)
    if not re.match(r"^[A-Za-z0-9._-]{1,40}$", edit_id):
        raise ValueError(f"bad edit id {edit_id!r}")
    for layer in ("ground", "boundary"):
        if any(e["id"] == edit_id for e in _read_edits(base / "layers" / layer / "edits.csv")):
            return jobs.submit(f"delete edit {edit_id} from {site}",
                               ["site", "delete-edit", str(base), edit_id])
    raise ValueError(f"no edit {edit_id!r} in {site}")


# --- Jobs -----------------------------------------------------------------------------------


@dataclass
class Job:
    id: int
    title: str
    args: list[str]
    state: str = "queued"  # queued, running, done, failed
    returncode: int | None = None
    started: float | None = None
    ended: float | None = None
    lines: list[str] = field(default_factory=list)
    # Run after it succeeds; returns a line for the log.
    on_done: Callable[[], str] | None = None

    def summary(self) -> dict:
        return {"id": self.id, "title": self.title, "state": self.state,
                "returncode": self.returncode, "started": self.started, "ended": self.ended,
                "command": "vg " + " ".join(self.args)}


class Jobs:
    """vg commands run one at a time (they build the C++ apps, which mustn't
    race), output kept for the page."""

    def __init__(self, root: Path, command: list[str] | None = None):
        self.root = root
        # How to run `vg`: this Python running the CLI module.
        self.command = command or [sys.executable, "-m", "vg_tools.cli"]
        self.jobs: list[Job] = []
        self.lock = threading.Lock()
        self.wake = threading.Condition(self.lock)
        threading.Thread(target=self._work, daemon=True).start()

    def submit(self, title: str, args: list[str],
               on_done: Callable[[], str] | None = None) -> Job:
        with self.lock:
            job = Job(len(self.jobs) + 1, title, args, on_done=on_done)
            self.jobs.append(job)
            self.wake.notify()
            return job

    def get(self, job_id: int) -> Job | None:
        with self.lock:
            return self.jobs[job_id - 1] if 0 < job_id <= len(self.jobs) else None

    def summaries(self) -> list[dict]:
        with self.lock:
            return [j.summary() for j in reversed(self.jobs)]

    def _work(self) -> None:
        while True:
            with self.lock:
                job = next((j for j in self.jobs if j.state == "queued"), None)
                if job is None:
                    self.wake.wait()
                    continue
                job.state = "running"
                job.started = time.time()
            try:
                proc = subprocess.Popen(
                    [*self.command, *job.args], cwd=self.root, stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT, text=True, errors="replace", bufsize=1)
                assert proc.stdout is not None
                for line in proc.stdout:
                    with self.lock:
                        job.lines.append(line.rstrip("\n"))
                rc = proc.wait()
            except OSError as e:
                with self.lock:
                    job.lines.append(f"dashboard: cannot run: {e}")
                rc = -1
            if rc == 0 and job.on_done is not None:
                try:
                    line = job.on_done()
                except Exception as e:  # Shown in the log, not lost in the thread.
                    line = f"dashboard: {e}"
                with self.lock:
                    job.lines.append(line)
            with self.lock:
                job.returncode = rc
                job.state = "done" if rc == 0 else "failed"
                job.ended = time.time()


# --- Actions --------------------------------------------------------------------------------


def start_replay(ws: Workspace, jobs: Jobs, recording: str, site: str, walk: str) -> Job:
    rec = ws.recording(recording)
    if not valid_name(walk):
        raise ValueError(f"bad walk name {walk!r}")
    out = ws.site(site) / "walks" / walk
    return jobs.submit(f"replay {recording} -> {site}/{walk}", ["replay", str(rec), str(out)])


def start_site_add(ws: Workspace, jobs: Jobs, site: str, walks: list[str], force: bool) -> Job:
    base = ws.site(site)
    for w in walks:
        if not valid_name(w) or not (base / "walks" / w).is_dir():
            raise ValueError(f"no walk {w!r} in {site}")
    if not walks:
        raise ValueError("no walks given")
    args = ["site", "add", str(base), *[str(base / "walks" / w) for w in walks]]
    if force:
        args.append("--force")
    return jobs.submit(f"site add {site}: {', '.join(walks)}", args)


def start_site_maps(ws: Workspace, jobs: Jobs, site: str) -> Job:
    return jobs.submit(f"site maps {site}", ["site", "maps", str(ws.site(site))])


def start_site_localizability(ws: Workspace, jobs: Jobs, site: str) -> Job:
    return jobs.submit(f"site localizability {site}",
                       ["site", "localizability", str(ws.site(site))])


def start_stats(ws: Workspace, jobs: Jobs, recording: str) -> Job:
    return jobs.submit(f"stats {recording}", ["mcap", "stats", str(ws.recording(recording))])


def _walk_dir(ws: Workspace, site: str, walk: str) -> Path:
    path = ws.site(site) / "walks" / walk
    if not valid_name(walk) or not path.is_dir():
        raise ValueError(f"no walk {walk!r} in {site}")
    return path


def _mtime(path: Path) -> float:
    try:
        return path.stat().st_mtime
    except OSError:
        return 0.0


def open_in_foxglove(ws: Workspace, jobs: Jobs, site: str, walk: str) -> dict:
    """Opens the walk in Foxglove, over the site's model when the site has
    visits. The viewer file (foxglove.mcap in the walk) is made by a job
    first, unless it's newer than everything it's made from."""
    walk_dir = _walk_dir(ws, site, walk)
    site_dir = ws.site(site)
    session = _manifest(walk_dir).get("session", "")
    if not session:
        raise ValueError(f"{site}/{walk} has no manifest.json naming its recording")
    recording = ws.recording(Path(session).name)
    out = walk_dir / "foxglove.mcap"
    with_site = bool(read_visits(site_dir))
    sources = [recording, walk_dir / "manifest.json"]
    if with_site:
        sources += [site_dir / "site.csv", site_dir / "current" / "surface.asc"]
    if out.is_file() and _mtime(out) > max(_mtime(p) for p in sources):
        return {"opened": True, "message": foxglove.open_file(out)}
    args = ["foxglove", str(recording), str(out)]
    if with_site:
        args += ["--site", str(site_dir), "--walk", str(walk_dir)]
    job = jobs.submit(f"foxglove {site}/{walk}", args, on_done=lambda: foxglove.open_file(out))
    return job.summary()


def create_site(ws: Workspace, name: str) -> None:
    (ws.site(name) / "walks").mkdir(parents=True, exist_ok=True)


# --- HTTP -----------------------------------------------------------------------------------


def make_handler(ws: Workspace, jobs: Jobs):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args) -> None:  # Quiet.
            pass

        def _send(self, status: int, body: bytes, kind: str) -> None:
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, value, status: int = 200) -> None:
            self._send(status, json.dumps(value).encode(), "application/json")

        def do_GET(self) -> None:
            url = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(url.query).items()}
            try:
                if url.path == "/":
                    self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                elif url.path == "/api/state":
                    self._json({
                        "workspace": {"recordings": str(ws.recordings), "sites": str(ws.sites)},
                        "recordings": list_recordings(ws),
                        "sites": list_sites(ws),
                        "jobs": jobs.summaries(),
                        "classes": [{"name": n, "color": c} for n, c in semantics.CLASSES],
                        "palette": [[t, list(c)] for t, c in heatmap.STOPS],
                    })
                elif url.path == "/foxglove-layout.json":
                    self.send_response(200)
                    body = foxglove.LAYOUT.read_bytes()
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Disposition",
                                     'attachment; filename="vg-foxglove-layout.json"')
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif url.path == "/api/jobs":
                    self._json(jobs.summaries())
                elif url.path == "/api/job":
                    job = jobs.get(int(q.get("id", "0")))
                    if job is None:
                        self._json({"error": "no such job"}, 404)
                        return
                    start = int(q.get("from", "0"))
                    with jobs.lock:
                        self._json({**job.summary(), "lines": job.lines[start:],
                                    "next": len(job.lines)})
                elif url.path == "/api/grid":
                    self._json(grid_json(ws, q["site"], q["map"], q.get("walk")))
                elif url.path == "/api/overlays":
                    self._json(site_overlays(ws, q["site"]))
                elif url.path == "/api/paths":
                    self._json(site_paths(ws, q["site"]))
                else:
                    self._json({"error": "not found"}, 404)
            except (ValueError, KeyError, OSError) as e:
                self._json({"error": str(e)}, 400)

        def do_POST(self) -> None:
            url = urlparse(self.path)
            try:
                length = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(length) or b"{}")
                if url.path == "/api/replay":
                    job = start_replay(ws, jobs, body["recording"], body["site"], body["walk"])
                elif url.path == "/api/site/add":
                    job = start_site_add(ws, jobs, body["site"], list(body["walks"]),
                                         bool(body.get("force")))
                elif url.path == "/api/site/maps":
                    job = start_site_maps(ws, jobs, body["site"])
                elif url.path == "/api/site/localizability":
                    job = start_site_localizability(ws, jobs, body["site"])
                elif url.path == "/api/stats":
                    job = start_stats(ws, jobs, body["recording"])
                elif url.path == "/api/edit":
                    job = start_site_edit(ws, jobs, body["site"], body["kind"],
                                          list(body["points"]), body.get("note", ""),
                                          body.get("height"))
                elif url.path == "/api/edit/delete":
                    job = delete_site_edit(ws, jobs, body["site"], body["id"])
                elif url.path == "/api/foxglove":
                    self._json(open_in_foxglove(ws, jobs, body["site"], body["walk"]))
                    return
                elif url.path == "/api/site/create":
                    create_site(ws, body["site"])
                    self._json({"ok": True})
                    return
                else:
                    self._json({"error": "not found"}, 404)
                    return
                self._json(job.summary())
            except (ValueError, KeyError, OSError, TypeError) as e:
                self._json({"error": str(e)}, 400)

    return Handler


def serve(ws: Workspace, port: int = 8765, open_browser: bool = True) -> None:
    jobs = Jobs(ws.root)
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(ws, jobs))
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"vg dashboard: {url}  (recordings {ws.recordings}, sites {ws.sites}; Ctrl+C stops)",
          flush=True)
    if open_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
