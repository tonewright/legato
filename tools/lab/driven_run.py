# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Tie raw timing files to one local build and compatible hardware."""

import hashlib
import json
import os
import platform
import subprocess
import sys
import tomllib
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
REPORTS = {"full": ("cpu", "gpu", "setup", "kernels"), "gpu": ("gpu", "kernels")}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_id():
    files = [ROOT / f for f in ("Cargo.toml", "Cargo.lock", "rust-toolchain.toml",
                                "crates/legato-math/Cargo.toml", "tools/lab/Cargo.toml", "tools/lab/Cargo.lock")]
    for folder in ("src", "crates/legato-math/src", "shaders", "tools/lab/src", "tools/lab/gpu"):
        files.extend(p for p in (ROOT / folder).rglob("*") if p.is_file())
    files.extend((ROOT / "tools/lab").glob("driven_*.py"))
    entries = [(p.relative_to(ROOT).as_posix(), digest(p)) for p in sorted(files)]
    return hashlib.sha256(json.dumps(entries).encode()).hexdigest()


def outputs(directory, scope):
    files = ["matrix.toml", "variants.txt", *(f"{name}.csv" for name in REPORTS[scope])]
    return {f: digest(directory / f) for f in files}


def begin(scope, fxc, msvc):
    # Invalidate the previous run before invoking any build or measurement.
    run = Path("run.json")
    run.write_text("{}", encoding="utf-8")
    info = {
        "started": datetime.now(timezone.utc).isoformat(),
        "scope": scope, "source": source_id(),
        "cpu": os.getenv("PROCESSOR_IDENTIFIER") or platform.processor(),
        "os": platform.platform(),
        "rustc": subprocess.check_output(["rustc", "-V"], text=True).strip(),
        "fxc": fxc, "msvc": msvc,
    }
    run.write_text(json.dumps(info, indent=2), encoding="utf-8")


def finish():
    run = Path("run.json")
    info = json.loads(run.read_text(encoding="utf-8"))
    if info["source"] != source_id():
        raise ValueError("Sources changed during measurement")
    gpu = Path("gpu-device.txt").read_text().strip()
    if not gpu or gpu != Path("kernels-device.txt").read_text().strip():
        raise ValueError("GPU changed during measurement")
    info.update(gpu=gpu, files=outputs(Path.cwd(), info["scope"]))
    run.write_text(json.dumps(info, indent=2), encoding="utf-8")


def verified_matrix(directory, require_gates):
    info = json.loads((directory / "run.json").read_text(encoding="utf-8"))
    scope = info.get("scope")
    if scope not in REPORTS or not info.get("files"):
        raise ValueError("Incomplete benchmark run")
    if require_gates and scope != "full":
        raise ValueError("Release checks require a complete CPU and GPU run")
    if info["source"] != source_id() or info["files"] != outputs(directory, scope):
        raise ValueError("Sources or benchmark files changed since measurement")
    matrix = tomllib.loads((directory / "matrix.toml").read_text(encoding="utf-8"))
    return matrix, REPORTS[scope]


if __name__ == "__main__":
    if sys.argv[1:] == ["finish"]:
        finish()
    elif len(sys.argv) == 5 and sys.argv[1] == "begin" and sys.argv[2] in REPORTS:
        begin(*sys.argv[2:])
    else:
        sys.exit("Expected begin <full|gpu> <fxc> <msvc> or finish")
