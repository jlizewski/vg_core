import json
import subprocess
from pathlib import Path

from vg_tools import cli, phone

ROOT = phone.APP_FILES


class FakePhone:
    """adb against a dict of files: path -> (bytes, mtime)."""

    def __init__(self, files: dict[str, tuple[bytes, int]], now: int = 10_000):
        self.files = files
        self.now = now
        self.pulls: list[str] = []

    def __call__(self, args):
        def done(out="", code=0, err=""):
            return subprocess.CompletedProcess(args, code, out, err)

        if args[0] == "shell" and args[1].startswith("find"):
            return done("".join(f"{len(b)} {t} {ROOT}/{p}\n" for p, (b, t) in self.files.items()))
        if args[0] == "shell" and args[1].startswith("date"):
            return done(f"{self.now}\n")
        if args[0] == "pull":
            rel = args[2][len(ROOT) + 1:]
            self.pulls.append(rel)
            Path(args[3]).write_bytes(self.files[rel][0])
            return done("1 file pulled")
        raise AssertionError(args)


def run_json(video: int, session: int) -> bytes:
    return json.dumps({"recordings": [{
        "video": "a.mp4", "session": "a.vgcap.mcap",
        "video_bytes": video, "session_bytes": session,
    }]}).encode()


def phone_with_run() -> FakePhone:
    return FakePhone({
        "sites/yard11/runs/r1/run.json": (run_json(3, 5), 100),
        "sites/yard11/runs/r1/a.mp4": (b"vid", 100),
        "sites/yard11/runs/r1/a.vgcap.mcap": (b"mcap!", 100),
        "sites/yard11/layers/public/trees.csv": (b"x,y\n", 50),
        "sites/yard11/site.json": (b"{}", 50),
        "sites/yard10/weather/nws.json": (b"{}", 60),
        "logs/old-logcat.txt": (b"log", 70),
        "logs/now-logcat.txt": (b"lo", 9_990),  # Still being written.
    })


def pull_all(fake: FakePhone, dest: Path, sites=()):
    files, now = phone.list_phone(fake)
    pulled = phone.load_pulled(dest)
    plan = phone.plan_pull(files, dest, pulled, now, sites=sites)
    problems = phone.pull(plan, dest, pulled, adb=fake, log=lambda s: None) if plan.to_pull else []
    return plan, problems


def test_files_know_their_site_and_kind():
    files = phone.parse_listing(
        f"3 100 {ROOT}/sites/yard11/runs/r1/a.mp4\n"
        f"2 50 {ROOT}/sites/my yard/site.json\n"
        f"3 70 {ROOT}/logs/x.txt\n"
        "9 9 /somewhere/else\n"
    )
    by = {f.path: f for f in files}
    assert set(by) == {"sites/yard11/runs/r1/a.mp4", "sites/my yard/site.json", "logs/x.txt"}
    run, site = by["sites/yard11/runs/r1/a.mp4"], by["sites/my yard/site.json"]
    assert (run.site, run.kind) == ("yard11", "runs")
    assert (site.site, site.kind) == ("my yard", "site")
    assert (by["logs/x.txt"].site, by["logs/x.txt"].kind) == (None, "logs")


def test_pulls_by_site_and_kind_leaving_files_still_being_written(tmp_path: Path):
    fake = phone_with_run()
    plan, problems = pull_all(fake, tmp_path)
    assert problems == []
    assert [f.path for f in plan.settling] == ["logs/now-logcat.txt"]
    assert (tmp_path / "sites/yard11/runs/r1/a.vgcap.mcap").read_bytes() == b"mcap!"
    assert (tmp_path / "sites/yard10/weather/nws.json").is_file()
    assert (tmp_path / "logs/old-logcat.txt").is_file()
    assert not (tmp_path / "logs/now-logcat.txt").exists()
    assert not list(tmp_path.rglob("*.part"))
    assert phone.check_runs(tmp_path) == []
    log = [json.loads(line) for line in (tmp_path / "pulls.jsonl").read_text().splitlines()]
    assert log[0]["new"] == 7 and log[0]["left_settling"] == ["logs/now-logcat.txt"]


def test_only_new_and_changed_files_come_down_again(tmp_path: Path):
    fake = phone_with_run()
    pull_all(fake, tmp_path)
    fake.pulls.clear()
    fake.now += 1_000  # The log has settled.
    fake.files["sites/yard11/layers/public/trees.csv"] = (b"x,y\n1,2\n", 9_000)
    fake.files["sites/yard11/layers/objects/removed.json"] = (b"[]", 9_000)
    plan, problems = pull_all(fake, tmp_path)
    assert problems == []
    assert sorted(fake.pulls) == [
        "logs/now-logcat.txt",
        "sites/yard11/layers/objects/removed.json",
        "sites/yard11/layers/public/trees.csv",
    ]
    assert len(plan.changed) == 1
    # The older copy is kept, not overwritten.
    (old,) = (tmp_path / "replaced").rglob("trees.csv")
    assert old.read_bytes() == b"x,y\n"
    assert (tmp_path / "sites/yard11/layers/public/trees.csv").read_bytes() == b"x,y\n1,2\n"
    fake.pulls.clear()
    plan, _ = pull_all(fake, tmp_path)
    assert plan.to_pull == [] and fake.pulls == []


def test_files_already_here_count_as_pulled(tmp_path: Path):
    fake = phone_with_run()
    (tmp_path / "sites/yard11").mkdir(parents=True)
    (tmp_path / "sites/yard11/site.json").write_bytes(b"{}")
    plan, _ = pull_all(fake, tmp_path)
    assert "sites/yard11/site.json" not in fake.pulls
    assert plan.same == 1


def test_one_site_only(tmp_path: Path):
    fake = phone_with_run()
    pull_all(fake, tmp_path, sites=("yard10",))
    assert fake.pulls == ["sites/yard10/weather/nws.json"]


def test_a_short_pull_is_a_problem_and_leaves_nothing_behind(tmp_path: Path):
    fake = phone_with_run()
    real = fake.__call__

    def short(args):
        r = real(args)
        if args[0] == "pull" and args[2].endswith("a.mp4"):
            Path(args[3]).write_bytes(b"v")
        return r

    files, now = phone.list_phone(fake)
    pulled = {}
    plan = phone.plan_pull(files, tmp_path, pulled, now)
    problems = phone.pull(plan, tmp_path, pulled, adb=short, log=lambda s: None)
    assert len(problems) == 1 and "a.mp4" in problems[0]
    assert not (tmp_path / "sites/yard11/runs/r1/a.mp4").exists()
    assert not list(tmp_path.rglob("*.part"))
    assert "sites/yard11/runs/r1/a.mp4" not in phone.load_pulled(tmp_path)
    assert phone.check_runs(tmp_path) == ["yard11/runs/r1/a.mp4: missing"]


def test_run_sizes_are_checked(tmp_path: Path):
    fake = phone_with_run()
    fake.files["sites/yard11/runs/r1/run.json"] = (run_json(3, 6), 100)
    pull_all(fake, tmp_path)
    assert phone.check_runs(tmp_path) == [
        "yard11/runs/r1/a.vgcap.mcap: 5 bytes, run.json says 6"
    ]


def test_cli_has_phone_commands(tmp_path: Path):
    args = cli.build_parser().parse_args(
        ["phone", "pull", "--site", "yard11", "--dest", str(tmp_path)]
    )
    assert args.func is cli.cmd_phone and args.site == ["yard11"]
    assert cli.phone_dest(args, Path("/ws/vg_core")) == tmp_path.resolve()
    args = cli.build_parser().parse_args(["phone", "status"])
    assert cli.phone_dest(args, Path("C:/ws/vg_core")) == Path("C:/ws/vg_sites/phone").resolve()
