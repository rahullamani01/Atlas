"""Command line shared by studies that record runs and plot the saved JSON."""
import argparse
import gzip
from collections.abc import Callable
import json
from pathlib import Path


def run_or_plot(
    description: str,
    run_study: Callable[[list[int]], dict],
    plot_study: Callable[[dict, Path], None],
) -> None:
    parser = argparse.ArgumentParser(description=description)
    commands = parser.add_subparsers(dest="command", required=True)
    run = commands.add_parser("run")
    run.add_argument("--seeds", nargs="+", type=int, default=[0, 1, 2])
    run.add_argument("--output", type=Path, required=True)
    plot = commands.add_parser("plot")
    plot.add_argument("input", type=Path)
    plot.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "plot":
        raw = args.input.read_bytes()
        if args.input.suffix == ".gz":
            raw = gzip.decompress(raw)
        plot_study(json.loads(raw), args.output)
    else:
        try:
            data = run_study(args.seeds)
        except ValueError as error:
            parser.error(str(error))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        if args.output.suffix == ".gz":
            raw = json.dumps(data, separators=(",", ":"), allow_nan=False).encode()
            args.output.write_bytes(gzip.compress(raw, mtime=0))
        else:
            args.output.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    print(f"wrote {args.output}")
