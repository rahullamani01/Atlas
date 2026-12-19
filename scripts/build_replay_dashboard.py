"""Build a standalone, offline replay viewer from validated Atlas JSON runs."""
import argparse
import json
from pathlib import Path

from atlas.saved_run import load_run

ROOT = Path(__file__).resolve().parents[1]


def build_dashboard(paths, output):
    runs = [load_run(path) for path in paths]
    if not runs:
        raise ValueError("at least one recording is required")
    assets = ROOT / "dashboard"
    html = (assets / "index.html").read_text()
    html = html.replace("/* ATLAS_STYLE */", (assets / "replay.css").read_text())
    html = html.replace("/* ATLAS_SCRIPT */", (assets / "replay.js").read_text())
    payload = json.dumps(runs, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    html = html.replace("/* ATLAS_RECORDINGS */", payload)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="*", type=Path, help="defaults to the three shipped runs")
    parser.add_argument("--output", type=Path, default=ROOT / "experiments/plots/atlas-replay.html")
    args = parser.parse_args()
    paths = args.runs or [ROOT / "experiments/runs" / f"{name}.json"
                          for name in ("return-seed4-native", "return-seed4-west", "integrated-seed0")]
    if args.output.resolve() in {p.resolve() for p in paths}:
        parser.error("output must not overwrite a recording")
    build_dashboard(paths, args.output)
    print(args.output.resolve())
