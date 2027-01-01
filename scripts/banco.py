#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 TerraCorsa Contributors
"""Regression bench: builds a fixed list of stages one at a time, examines them and compares.

    python scripts/banco.py stages.json --bin path/to/terracorsa --out bench/run2 --prev bench/run1

stages.json is a list of {"name": "short_name", "build": [arguments of `terracorsa build`]}; the
output folder of each build is added by the script. A stage that already has its result.json in
the output folder is not run again, so a run that was cut goes on where it was.
"""

import argparse
import json
import re
import shlex
import shutil
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

SHOTS = 12


def run(command, log):
    """Runs a command with its output to `log`; returns (exit code, seconds)."""
    start = time.monotonic()
    with open(log, "w", encoding="utf-8", errors="replace") as out:
        code = subprocess.call(command, stdout=out, stderr=subprocess.STDOUT)
    return code, time.monotonic() - start


def folder_mb(path):
    return sum(f.stat().st_size for f in path.rglob("*") if f.is_file()) / 1e6


def examine(binary, track, folder):
    """The report of `audit --exam --json`, or None when it could not be read."""
    command = [binary, "audit", str(track), "--exam", "--json",
               "--shots", str(folder / "shots"), "--max-shots", str(SHOTS)]
    done = subprocess.run(command, capture_output=True, text=True, encoding="utf-8",
                          errors="replace")
    (folder / "exam.log").write_text(done.stderr, encoding="utf-8")
    start = done.stdout.find("{")
    if start < 0:
        return None
    try:
        report = json.loads(done.stdout[start:])
    except ValueError:
        return None
    (folder / "exam.json").write_text(json.dumps(report, indent=1), encoding="utf-8")
    return report


def wheels(command, track, folder):
    """Places with a bump under the wheels and the highest of them, from the wheel script."""
    done = subprocess.run([part.replace("{track}", str(track)) for part in command],
                          capture_output=True, text=True, encoding="utf-8", errors="replace")
    (folder / "wheels.txt").write_text(done.stdout + done.stderr, encoding="utf-8")
    places = re.search(r"puntos con salto:\s*(\d+)", done.stdout)
    if not places:
        return None
    heights = [float(v) for v in re.findall(r"max ([\d.]+) cm", done.stdout)]
    return {"places": int(places.group(1)), "max_cm": max(heights, default=0.0)}


def bench_stage(args, stage):
    folder = args.out / stage["name"]
    result = folder / "result.json"
    if result.exists():
        print(f"{stage['name']}: ya hecho", flush=True)
        return
    folder.mkdir(parents=True, exist_ok=True)
    track = folder / "track"
    # A build that was cut leaves half a track: start it again.
    if track.exists():
        shutil.rmtree(track)
    print(f"{stage['name']}: generando", flush=True)
    code, seconds = run([args.bin, "build", *stage["build"], "--out", str(track)],
                        folder / "build.log")
    if code != 0:
        print(f"{stage['name']}: la generación falló ({code}), ver {folder / 'build.log'}",
              flush=True)
        return
    print(f"{stage['name']}: examinando", flush=True)
    report = examine(args.bin, track, folder)
    if report is None:
        print(f"{stage['name']}: el examen falló, ver {folder / 'exam.log'}", flush=True)
        return
    data = {
        "score": report["score"],
        "blocking": report["blocking"],
        "serious": report["serious"],
        "warnings": report["warnings"],
        "kinds": dict(sorted(Counter(f["kind"] for f in report["faults"]).items())),
        "wheels": wheels(args.wheels, track, folder) if args.wheels else None,
        "seconds": round(seconds),
        "mb": round(folder_mb(track), 1),
    }
    # Written last and in one step: its presence says the stage is done.
    partial = folder / "result.tmp"
    partial.write_text(json.dumps(data, indent=1), encoding="utf-8")
    partial.replace(result)


def results(folder):
    return {p.parent.name: json.loads(p.read_text(encoding="utf-8"))
            for p in sorted(folder.glob("*/result.json"))}


def cell(now, before):
    """A value and how it moved since the previous run."""
    if now is None:
        return "-"
    if before is None or before == now:
        return f"{now}"
    return f"{now} ({now - before:+g})"


def table(now, before):
    kinds = sorted({k for r in [*now.values(), *before.values()] for k in r["kinds"]})
    columns = ["tramo", "nota", "cortes", "graves", "avisos", *kinds,
               "saltos", "max cm", "s", "MB"]
    lines = ["| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)]
    for name, r in now.items():
        old = before.get(name)
        def pick(get):
            value = get(old) if old else None
            return cell(get(r), value)
        row = [name]
        row += [pick(lambda d, k=k: d[k]) for k in ("score", "blocking", "serious", "warnings")]
        row += [pick(lambda d, k=k: d["kinds"].get(k, 0)) for k in kinds]
        row += [pick(lambda d, k=k: (d["wheels"] or {}).get(k)) for k in ("places", "max_cm")]
        row += [pick(lambda d, k=k: d[k]) for k in ("seconds", "mb")]
        lines.append("| " + " | ".join(row) + " |")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("stages", type=Path)
    parser.add_argument("--bin", required=True, help="the terracorsa executable to try")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--prev", type=Path, help="previous run to compare with")
    parser.add_argument("--wheels", type=shlex.split,
                        help="command (one quoted string) that lists the bumps under the wheels, "
                             "{track} replaced; use forward slashes")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    stages = json.loads(args.stages.read_text(encoding="utf-8"))
    for stage in stages:
        bench_stage(args, stage)
    now = results(args.out)
    text = table(now, results(args.prev) if args.prev else {})
    (args.out / "table.md").write_text(text + "\n", encoding="utf-8")
    print(text)
    sys.exit(0 if len(now) >= len(stages) else 1)


if __name__ == "__main__":
    main()
