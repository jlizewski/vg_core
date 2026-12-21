"""`vg` command: configure, build, test and format vg_core.

Run from anywhere inside the repository, e.g.:

    vg build            # configure (if needed) and build the debug preset
    vg test             # build, then run the C++ unit tests
    vg format --check   # verify clang-format on C++ sources
    vg schemas          # regenerate embedded MCAP schema descriptors
    vg heatmap sun.asc sun.png   # render a sun map (or any .asc grid) as a PNG
    vg preview garden/           # render every .asc in a directory as a PNG
    vg replay rec.mcap garden/   # build a map package (C++ app from apps/, see vg_tools/apps.py)
    vg map garden/ ground sun    # re-run map package stages from its saved 3D map
    vg mcap repair rec.mcap      # index a recording that was never closed
    vg labels perf rec.labels.csv          # the phone's segmentation speed and heat
    vg labels frames rec.mcap frames/      # labels and depth over the camera image
    vg labels compare a.mcap b.mcap        # how two labelings of a recording differ
    vg models export NAME model.tflite     # a segmentation model as ONNX, for vg segment
    vg segment rec.mcap out.mcap           # relabel a recording on this computer
    vg path stats garden/                  # the phone's height over the ground along the walk
    vg reloc eval truth.csv walks/ out/ --recordings DIR   # how relocalization would do
    vg reloc report out/ truth.csv walks/ [--rules]        # its results, judged where you stood
    vg dashboard --recordings DIR --sites DIR   # browser dashboard: replays, sites, maps
    vg phone status                        # what the app has made that isn't pulled yet
    vg phone pull [--site yard11]          # pull only that into vg_sites/phone, by site and kind
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

from vg_tools import apps

CPP_DIRS = ("apps", "include", "src", "tests")
CPP_SUFFIXES = {".h", ".hpp", ".cpp", ".cc"}
# Commands implemented here; a C++ app can't take one of these names.
BUILTINS = (
    "configure", "build", "test", "format", "schemas", "heatmap", "preview", "labels", "models",
    "path", "dashboard", "phone",
)


def repo_root(start: Path | None = None) -> Path:
    """Return the vg_core checkout containing `start` (default: this file)."""
    path = (start or Path(__file__)).resolve()
    for candidate in (path, *path.parents):
        if (candidate / "CMakePresets.json").is_file():
            return candidate
    raise SystemExit("vg: could not find the vg_core root (no CMakePresets.json)")


def find_root() -> Path:
    """The checkout containing the current directory, else the one these tools
    were installed from, so apps can be run on files anywhere."""
    try:
        return repo_root(Path.cwd())
    except SystemExit:
        return repo_root()


def run(cmd: Sequence[str], cwd: Path) -> int:
    print("+", " ".join(cmd), flush=True)
    return subprocess.call(list(cmd), cwd=cwd)


def cpp_sources(root: Path) -> list[Path]:
    return sorted(
        p
        for d in CPP_DIRS
        if (root / d).is_dir()
        for p in (root / d).rglob("*")
        if p.suffix in CPP_SUFFIXES
    )


def cmd_configure(args: argparse.Namespace, root: Path) -> int:
    return run(["cmake", "--preset", args.preset], root)


def cmd_build(args: argparse.Namespace, root: Path) -> int:
    if not (root / "build" / args.preset / "CMakeCache.txt").is_file():
        rc = cmd_configure(args, root)
        if rc:
            return rc
    return run(["cmake", "--build", "--preset", args.preset], root)


def cmd_test(args: argparse.Namespace, root: Path) -> int:
    rc = cmd_build(args, root)
    if rc:
        return rc
    return run(["ctest", "--preset", args.preset], root)


def cmd_format(args: argparse.Namespace, root: Path) -> int:
    clang_format = shutil.which("clang-format")
    if clang_format is None:
        print("vg: clang-format not found on PATH", file=sys.stderr)
        return 1
    files = [str(p.relative_to(root)) for p in cpp_sources(root)]
    if not files:
        return 0
    mode = ["--dry-run", "--Werror"] if args.check else ["-i"]
    return run([clang_format, *mode, *files], root)


def cmd_schemas(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import schemas

    return schemas.generate(root)


def cmd_heatmap(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import heatmap

    try:
        lo, hi = heatmap.write_heatmap(args.grid, args.png, args.scale, args.min, args.max)
    except (OSError, ValueError) as e:
        print(f"vg: {e}", file=sys.stderr)
        return 1
    print(f"{args.png}: {lo:g} (dark) to {hi:g} (bright)")
    return 0


def cmd_preview(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import heatmap

    try:
        written = heatmap.write_previews(args.directory, args.scale)
    except (OSError, ValueError) as e:
        print(f"vg: {e}", file=sys.stderr)
        return 1
    for png in written:
        print(png)
    if not written:
        print(f"vg: no .asc grids in {args.directory}", file=sys.stderr)
        return 1
    return 0


def cmd_reloc_report(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import reloc

    reloc.report(args.out, args.truth, args.walks)
    if args.rules:
        print()
        reloc.rules(args.out, args.truth, args.walks)
    return 0


def cmd_labels_perf(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import labels

    try:
        print(labels.format_perf(labels.summarize_perf(args.csv)))
    except (OSError, ValueError, KeyError) as e:
        print(f"vg: {e}", file=sys.stderr)
        return 1
    return 0


def cmd_labels_compare(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import labels

    try:
        comparison = labels.compare_labels(labels.read_labels(args.a), labels.read_labels(args.b))
    except (OSError, ValueError) as e:
        print(f"vg: {e}", file=sys.stderr)
        return 1
    if comparison.frames == 0:
        print("vg: no depth images labeled in both recordings", file=sys.stderr)
        return 1
    print(labels.format_comparison(comparison, str(args.a), str(args.b)))
    return 0


def cmd_models_export(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import models

    out = args.out or root / "models" / f"{args.name}.onnx"
    try:
        if args.tflite is not None:
            fixed, agreement = models.export_tflite(args.tflite, out)
            source = "the .tflite"
            if fixed:
                print(f"fixed {len(fixed)} fractional resizes: {', '.join(fixed)}")
        elif args.name in models.HUGGING_FACE:
            agreement = models.export_huggingface(args.name, out)
            source = "PyTorch"
        else:
            known = ", ".join(sorted(models.HUGGING_FACE))
            print(f"vg: give {args.name}'s .tflite (Hugging Face models: {known})", file=sys.stderr)
            return 2
    except (OSError, ValueError) as e:
        print(f"vg: {e}", file=sys.stderr)
        return 1
    print(f"{out}: picks {source}'s class on {100 * agreement:.2f}% of output cells")
    if agreement < 0.99:
        print(f"vg: the ONNX model disagrees with {source}; don't use it", file=sys.stderr)
        return 1
    return 0


def cmd_labels_frames(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import labels

    try:
        written = labels.write_frames(args.recording, args.out, args.at, args.count, args.fov)
    except (OSError, ValueError) as e:
        print(f"vg: {e}", file=sys.stderr)
        return 1
    for png in written:
        print(png)
    return 0


def cmd_path_stats(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import path

    try:
        print(path.format_path_stats(path.path_stats(args.package)))
    except (OSError, ValueError, KeyError) as e:
        print(f"vg: {e}", file=sys.stderr)
        return 1
    return 0


def phone_dest(args: argparse.Namespace, root: Path) -> Path:
    """--dest, or vg_sites/phone beside vg_core in the workspace."""
    return (args.dest or root.parent / "vg_sites" / "phone").resolve()


def cmd_phone(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import phone

    dest = phone_dest(args, root)
    try:
        files, now = phone.list_phone()
    except (RuntimeError, OSError, ValueError) as e:
        print(f"vg: {e} (is the phone plugged in, with USB debugging on?)", file=sys.stderr)
        return 1
    pulled = phone.load_pulled(dest)
    plan = phone.plan_pull(files, dest, pulled, now, sites=args.site or ())
    print(f"phone -> {dest}")
    print(phone.describe(plan))
    if args.phone_command == "status" or not plan.to_pull:
        return 0
    dest.mkdir(parents=True, exist_ok=True)
    problems = phone.pull(plan, dest, pulled)
    problems += phone.check_runs(dest, args.site or ())
    for p in problems:
        print(f"vg: {p}", file=sys.stderr)
    print("done" if not problems else f"{len(problems)} problem(s)")
    return 1 if problems else 0


def cmd_dashboard(args: argparse.Namespace, root: Path) -> int:
    from vg_tools import dashboard

    ws = dashboard.Workspace(args.recordings.resolve(), args.sites.resolve(), root)
    if not ws.recordings.is_dir():
        print(f"vg: no recordings folder {ws.recordings}", file=sys.stderr)
        return 1
    ws.sites.mkdir(parents=True, exist_ok=True)
    dashboard.serve(ws, args.port, not args.no_browser)
    return 0


def add_app_parsers(sub: argparse._SubParsersAction, app_list: Sequence[apps.App]) -> None:
    """List the C++ apps in --help. main() runs them before argparse sees their
    arguments, so these parsers are only for help (and `vg mcap` alone)."""
    groups: dict[tuple[str, ...], argparse._SubParsersAction] = {(): sub}
    for app in app_list:
        for i in range(1, len(app.words)):
            prefix = app.words[:i]
            if prefix not in groups:
                parent = groups.get(prefix[:-1])
                if parent is None or prefix[-1] in parent.choices:
                    break
                group = parent.add_parser(prefix[-1], help=f"{' '.join(prefix)} tools")
                groups[prefix] = group.add_subparsers(dest=" ".join(prefix), required=True)
        parent = groups.get(app.words[:-1])
        if parent is None or app.words[-1] in parent.choices:
            continue  # Hidden by a built-in command or another app.
        p = parent.add_parser(
            app.words[-1],
            help=f"{app.help} (runs {app.target})" if app.help else f"run {app.target}",
            add_help=False,
        )
        p.add_argument("args", nargs=argparse.REMAINDER)


def build_parser(root: Path | None = None) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="vg",
        description=__doc__.splitlines()[0],
        epilog="C++ apps take --vg-preset NAME and --vg-no-build; other arguments go to the app.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    for name, func, help_text in (
        ("configure", cmd_configure, "configure a CMake preset"),
        ("build", cmd_build, "build a CMake preset (configures if needed)"),
        ("test", cmd_test, "build and run the C++ unit tests"),
    ):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("--preset", default="debug", help="CMake preset (default: debug)")
        p.set_defaults(func=func)

    p = sub.add_parser("format", help="run clang-format on C++ sources")
    p.add_argument("--check", action="store_true", help="report issues without editing")
    p.set_defaults(func=cmd_format)

    p = sub.add_parser("schemas", help="regenerate embedded MCAP schema descriptors")
    p.set_defaults(func=cmd_schemas)

    p = sub.add_parser("heatmap", help="render an .asc grid such as a sun map as a heatmap PNG")
    p.add_argument("grid", type=Path, help="input ESRI ASCII grid (.asc)")
    p.add_argument("png", type=Path, help="output PNG")
    p.add_argument("--scale", type=int, default=4, help="pixels per cell (default: 4)")
    p.add_argument("--min", type=float, help="value shown darkest (default: grid minimum)")
    p.add_argument("--max", type=float, help="value shown brightest (default: grid maximum)")
    p.set_defaults(func=cmd_heatmap)

    p = sub.add_parser(
        "preview", help="render every .asc grid in a directory (e.g. a map package) as a PNG"
    )
    p.add_argument("directory", type=Path, help="directory holding .asc grids")
    p.add_argument("--scale", type=int, default=4, help="pixels per cell (default: 4)")
    p.set_defaults(func=cmd_preview)

    reloc = sub.add_parser("reloc", help="relocalization results (vg reloc eval makes them)")
    reloc_sub = reloc.add_subparsers(dest="reloc_command", required=True)
    p = reloc_sub.add_parser(
        "report", help="judge a vg reloc eval run where the walker stood; --rules tries others"
    )
    p.add_argument("out", type=Path, help="the vg reloc eval output directory")
    p.add_argument("truth", type=Path, help="the truth set (truth.csv)")
    p.add_argument("walks", type=Path, help="the walks' packages (their trajectory.csv)")
    p.add_argument("--rules", action="store_true", help="replay other clear rules (needs --full)")
    p.set_defaults(func=cmd_reloc_report)
    labels = sub.add_parser("labels", help="check a recording's semantic labels")
    labels_sub = labels.add_subparsers(dest="labels_command", required=True)
    p = labels_sub.add_parser(
        "perf", help="summarize the phone's segmentation speed and heat (recording.labels.csv)"
    )
    p.add_argument("csv", type=Path, help="the labels CSV the app writes beside a recording")
    p.set_defaults(func=cmd_labels_perf)
    p = labels_sub.add_parser(
        "frames",
        help="draw labels and depth over the camera image, to check they line up "
        '(needs pip install -e "tools[analysis]")',
    )
    p.add_argument("recording", type=Path, help="recording with labels (.mcap)")
    p.add_argument("out", type=Path, help="directory for the PNGs")
    p.add_argument("--at", type=float, nargs="+", metavar="S",
                   help="seconds from the first depth frame (default: spread over the walk)")
    p.add_argument("--count", type=int, default=8, help="frames when --at isn't given (default 8)")
    p.add_argument("--fov", choices=("stretch", "crop"), default="stretch",
                   help="how depth covers the image: all of it, as recorded (default), or a "
                   "centered crop of its aspect ratio")
    p.set_defaults(func=cmd_labels_frames)
    p = labels_sub.add_parser(
        "compare",
        help="how two labelings of the same recording differ: agreement, per-class IoU, "
        'confusion (needs pip install -e "tools[analysis]")',
    )
    p.add_argument("a", type=Path, help="recording with labels (.mcap)")
    p.add_argument("b", type=Path, help="the same recording labeled another way")
    p.set_defaults(func=cmd_labels_compare)

    models_parser = sub.add_parser("models", help="segmentation models for the desktop")
    models_sub = models_parser.add_subparsers(dest="models_command", required=True)
    p = models_sub.add_parser(
        "export",
        help='convert a .tflite segmentation model to ONNX for vg segment, and check it '
        '(needs pip install -e "tools[models]")',
    )
    p.add_argument("name", help="model name, e.g. deeplabv3_mnv2_ade20k")
    p.add_argument("tflite", type=Path, nargs="?",
                   help="the .tflite model (omit for a model with a Hugging Face source)")
    p.add_argument("--out", type=Path, help="output (default: models/NAME.onnx in vg_core)")
    p.set_defaults(func=cmd_models_export)

    p = sub.add_parser(
        "dashboard",
        help="a local browser dashboard: replay recordings into sites, line walks up, look at "
        "the maps",
    )
    p.add_argument("--recordings", type=Path, required=True,
                   help="folder of recordings (*.vgcap.mcap)")
    p.add_argument("--sites", type=Path, required=True,
                   help="folder of sites (created if needed); each holds walks/ and its maps")
    p.add_argument("--port", type=int, default=8765, help="port on 127.0.0.1 (default 8765)")
    p.add_argument("--no-browser", action="store_true", help="don't open a browser")
    p.set_defaults(func=cmd_dashboard)

    phone_parser = sub.add_parser(
        "phone", help="the app's data on the phone (adb): recordings, site layers, logs"
    )
    phone_sub = phone_parser.add_subparsers(dest="phone_command", required=True)
    for name, help_text in (
        ("status", "what's on the phone that hasn't been pulled, by site and kind"),
        ("pull", "pull only what's new or changed into vg_sites/phone/sites/<site>/<kind>/"),
    ):
        p = phone_sub.add_parser(name, help=help_text)
        p.add_argument("--site", action="append",
                       help="only this site (repeat for more; default: all, and the logs)")
        p.add_argument("--dest", type=Path,
                       help="where (default: vg_sites/phone in the workspace)")
        p.set_defaults(func=cmd_phone)

    path_parser = sub.add_parser("path", help="the walk in a map package")
    path_sub = path_parser.add_subparsers(dest="path_command", required=True)
    p = path_sub.add_parser(
        "stats",
        help="the phone's height over the ground along the walk: how steady, lower near plants "
        "(foliage taken for ground), stretches without seen ground underfoot",
    )
    p.add_argument("package", type=Path, help="map package directory (after the ground stage)")
    p.set_defaults(func=cmd_path_stats)

    add_app_parsers(sub, apps.discover(root or repo_root()))
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    root = find_root()
    if argv and argv[0] not in BUILTINS:
        app = apps.match(apps.discover(root), argv)
        if app is not None:
            return apps.run(app, argv[len(app.words) :], root)
    args = build_parser(root).parse_args(argv)
    return args.func(args, root)


if __name__ == "__main__":
    sys.exit(main())
