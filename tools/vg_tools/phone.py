"""Pull what the app has made on the phone into vg_sites, only what's new, kept in one place.

The app keeps its files by site and kind (`sites/<site>/runs/<stamp>/...`, `layers/`,
`weather/`, `site.json`; `logs/`; `recordings/`) under its external files folder, which adb
can read. They are mirrored under one folder on this computer (default
`<workspace>/vg_sites/phone`):

    sites/<site>/runs/<stamp>/   recordings: run.json, each step's .mp4 and .vgcap.mcap
    sites/<site>/layers/...      the seed's layers, the sun, the objects taken out
    sites/<site>/weather/, site.json
    logs/                        the app's logcat files
    replaced/<pull>/...          the older copy of any file the phone has since changed
    pulled.json                  what has been pulled: each file's size and phone time
    pulls.jsonl                  one line per pull: when, how many files, how many bytes

A file is pulled when it is new or its size or time on the phone changed since it was
pulled; one written in the last two minutes is left for next time (a recording may still be
going). Each comes down to a `.part` file and is renamed into place once its size checks
out. Nothing on this computer is deleted, and nothing on the phone is changed.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path, PurePosixPath

PACKAGE = "com.victorygarden.vg_flutter"
APP_FILES = f"/sdcard/Android/data/{PACKAGE}/files"
# A file changed this recently may still be being written.
SETTLE_SECONDS = 120

Runner = Callable[[Sequence[str]], subprocess.CompletedProcess]


def run_adb(args: Sequence[str]) -> subprocess.CompletedProcess:
    """Runs adb with [args]; output as text. MSYS_NO_PATHCONV keeps Git Bash from
    rewriting the phone's /sdcard paths."""
    env = dict(os.environ, MSYS_NO_PATHCONV="1")
    return subprocess.run(
        ["adb", *args], capture_output=True, text=True, env=env, check=False
    )


@dataclass(frozen=True)
class PhoneFile:
    """A file under the app's folder: its path from there (posix), size and time (s)."""

    path: str
    size: int
    mtime: int

    @property
    def site(self) -> str | None:
        parts = PurePosixPath(self.path).parts
        return parts[1] if len(parts) > 2 and parts[0] == "sites" else None

    @property
    def kind(self) -> str:
        """What it is: runs, layers, weather, site (site.json and the like), logs, ..."""
        parts = PurePosixPath(self.path).parts
        if parts[0] == "sites":
            return parts[2] if len(parts) > 3 else "site"
        return parts[0]


def parse_listing(text: str, root: str = APP_FILES) -> list[PhoneFile]:
    """`stat -c '%s %Y %n'` lines (size, time, full path) -> files under [root]."""
    out = []
    prefix = root.rstrip("/") + "/"
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        size, mtime, path = line.split(" ", 2)
        if not path.startswith(prefix):
            continue
        out.append(PhoneFile(path[len(prefix):], int(size), int(mtime)))
    return sorted(out, key=lambda f: f.path)


def list_phone(adb: Runner = run_adb) -> tuple[list[PhoneFile], int]:
    """The app's files on the phone, and the phone's clock (s)."""
    r = adb(["shell", f"find '{APP_FILES}' -type f -exec stat -c '%s %Y %n' {{}} +"])
    if r.returncode != 0:
        raise RuntimeError(f"couldn't list the app's files: {r.stderr.strip() or r.stdout.strip()}")
    now = adb(["shell", "date +%s"])
    return parse_listing(r.stdout), int(now.stdout.strip())


def load_pulled(dest: Path) -> dict[str, tuple[int, int]]:
    p = dest / "pulled.json"
    if not p.is_file():
        return {}
    return {k: (v[0], v[1]) for k, v in json.loads(p.read_text(encoding="utf-8")).items()}


def save_pulled(dest: Path, pulled: dict[str, tuple[int, int]]) -> None:
    p = dest / "pulled.json"
    tmp = p.with_suffix(".json.part")
    tmp.write_text(
        json.dumps({k: list(v) for k, v in sorted(pulled.items())}, indent=1), encoding="utf-8"
    )
    os.replace(tmp, p)


@dataclass
class Plan:
    """What a pull would do."""

    new: list[PhoneFile] = field(default_factory=list)
    changed: list[PhoneFile] = field(default_factory=list)
    settling: list[PhoneFile] = field(default_factory=list)
    same: int = 0

    @property
    def to_pull(self) -> list[PhoneFile]:
        return self.new + self.changed

    @property
    def bytes(self) -> int:
        return sum(f.size for f in self.to_pull)


def plan_pull(
    files: Iterable[PhoneFile],
    dest: Path,
    pulled: dict[str, tuple[int, int]],
    phone_now: int,
    sites: Sequence[str] = (),
    settle: int = SETTLE_SECONDS,
) -> Plan:
    """Which of [files] to pull into [dest]: those not pulled yet, or changed on the phone
    since (by size and time), leaving those changed in the last [settle] seconds. A file
    already here at the phone's size, but missing from pulled.json, counts as pulled."""
    plan = Plan()
    for f in files:
        if sites and f.site not in sites:
            continue
        local = dest / f.path
        before = pulled.get(f.path)
        if before == (f.size, f.mtime) and local.is_file():
            plan.same += 1
            continue
        if before is None and local.is_file() and local.stat().st_size == f.size:
            plan.same += 1
            pulled[f.path] = (f.size, f.mtime)
            continue
        if phone_now - f.mtime < settle:
            plan.settling.append(f)
        elif local.is_file():
            plan.changed.append(f)
        else:
            plan.new.append(f)
    return plan


def pull(
    plan: Plan,
    dest: Path,
    pulled: dict[str, tuple[int, int]],
    adb: Runner = run_adb,
    log: Callable[[str], None] = print,
) -> list[str]:
    """Pulls [plan]'s files into [dest]; returns the problems (files that didn't come down
    whole). An older copy of a changed file goes to replaced/<pull>/ first."""
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    problems = []
    for i, f in enumerate(plan.to_pull, 1):
        local = dest / f.path
        local.parent.mkdir(parents=True, exist_ok=True)
        part = local.with_name(local.name + ".part")
        log(f"[{i}/{len(plan.to_pull)}] {f.path} ({f.size / 1e6:.1f} MB)")
        r = adb(["pull", "-a", f"{APP_FILES}/{f.path}", str(part)])
        got = part.stat().st_size if part.is_file() else -1
        if r.returncode != 0 or got != f.size:
            problems.append(f"{f.path}: pulled {got} of {f.size} bytes {r.stderr.strip()}".strip())
            part.unlink(missing_ok=True)
            continue
        if local.is_file():
            old = dest / "replaced" / stamp / f.path
            old.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(local), old)
        os.replace(part, local)
        pulled[f.path] = (f.size, f.mtime)
        save_pulled(dest, pulled)
    with (dest / "pulls.jsonl").open("a", encoding="utf-8") as out:
        out.write(
            json.dumps(
                {
                    "at": datetime.now().isoformat(timespec="seconds"),
                    "new": len(plan.new),
                    "changed": len(plan.changed),
                    "left_settling": [f.path for f in plan.settling],
                    "bytes": plan.bytes,
                    "files": [f.path for f in plan.to_pull],
                    "problems": problems,
                }
            )
            + "\n"
        )
    return problems


def check_runs(dest: Path, sites: Sequence[str] = ()) -> list[str]:
    """Each pulled run against its run.json: every recording's video and session here, at
    the size the app wrote down. Returns what's missing or short."""
    problems = []
    for run_json in sorted((dest / "sites").glob("*/runs/*/run.json")):
        site = run_json.parts[-4]
        if sites and site not in sites:
            continue
        run = json.loads(run_json.read_text(encoding="utf-8"))
        for rec in run.get("recordings", []):
            for name_key, size_key in (("video", "video_bytes"), ("session", "session_bytes")):
                name, size = rec.get(name_key), rec.get(size_key)
                if not name:
                    continue
                p = run_json.parent / name
                where = f"{site}/runs/{run_json.parent.name}/{name}"
                if not p.is_file():
                    problems.append(f"{where}: missing")
                elif size is not None and p.stat().st_size != size:
                    problems.append(f"{where}: {p.stat().st_size} bytes, run.json says {size}")
    return problems


def summary(files: Sequence[PhoneFile]) -> list[tuple[str, str, int, int]]:
    """(site or '-', kind, files, bytes), by site then kind."""
    groups: dict[tuple[str, str], list[int]] = {}
    for f in files:
        g = groups.setdefault((f.site or "-", f.kind), [0, 0])
        g[0] += 1
        g[1] += f.size
    return [(s, k, n, b) for (s, k), (n, b) in sorted(groups.items())]


def describe(plan: Plan) -> str:
    lines = []
    for title, files in (("new", plan.new), ("changed", plan.changed)):
        for site, kind, n, b in summary(files):
            lines.append(f"  {title:8} {site:16} {kind:10} {n:5} files {b / 1e6:10.1f} MB")
    if plan.settling:
        lines.append(f"  left for next time (changed in the last {SETTLE_SECONDS} s):")
        lines += [f"    {f.path}" for f in plan.settling]
    lines.append(
        f"  {len(plan.to_pull)} to pull ({plan.bytes / 1e6:.1f} MB); {plan.same} already here"
    )
    return "\n".join(lines)
