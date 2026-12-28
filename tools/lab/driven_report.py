# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Report paired timings. Fail closed on missing cases, runs or samples."""
import argparse
import csv
import math
import statistics
import sys
from collections import defaultdict
from itertools import product
from pathlib import Path

from driven_run import verified_matrix

VARIANTS = 2  # baseline and candidate
MEDIAN_TARGET, P90_TARGET = 1.05, 1.10
REFERENCE_BONES = 384
GPU_PAIR_US = 50  # One instance, current step and previous read together.


def summarize(path, matrix):
    samples = matrix["samples"]
    run_count = matrix["runs"]
    if samples <= 0 or run_count <= 0:
        raise ValueError("Expected a positive sample and run count")
    p90_index = math.ceil(0.90 * samples) - 1
    setup = path.stem == "setup"
    kernels = path.stem == "kernels"
    sizes = matrix["setup_sizes" if setup else "sizes"]
    if kernels:
        sizes = (matrix["reference"],)
    bodies = (1,) if setup or kernels else matrix["instances"]
    paths = ("build_us", "state_us", "pack_us") if setup else ("step", "read", "pair")
    cases = set(product(sizes, bodies, matrix["models"], paths))
    if not cases:
        raise ValueError(f"Empty timing matrix for {path}")
    runs = defaultdict(dict)
    with path.open(encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            variant, run = int(row["variant"]), int(row["run"])
            if variant not in range(VARIANTS) or run not in range(run_count):
                raise ValueError(f"Unknown variant or run in {path}")
            for name in paths:
                key = (int(row["bones"]), int(row.get("bodies", 1)), row["mode"], name)
                batch = runs[key, variant, run]
                i = int(row["sample"])
                value = float(row[name])
                if (key not in cases or i in batch or not 0 <= i < samples or
                        not math.isfinite(value) or value < 0 or (not setup and value == 0)):
                    raise ValueError(f"Bad sample in {path} at {key}")
                batch[i] = value
    if len(runs) != len(cases) * run_count * VARIANTS:
        raise ValueError(f"Incomplete timing matrix in {path}")

    def aggregate(case, variant, p90):
        batches = []
        for run in range(run_count):
            data = sorted(runs[case, variant, run].values())
            if len(data) != samples:
                raise ValueError(f"Incomplete batch at {case}")
            batches.append(data[p90_index] if p90 else statistics.median(data))
        return statistics.median(batches)

    def percent(a, b):
        return round(100 * (b / a - 1), 2) if a else ""

    for case in sorted(cases):
        base, trial = (aggregate(case, v, False) for v in range(VARIANTS))
        high, tail = (aggregate(case, v, True) for v in range(VARIANTS))
        target = "MET" if trial <= MEDIAN_TARGET * base and tail <= P90_TARGET * high else "MISS"
        if setup or kernels:
            target = "SETUP" if setup else "COMPARE"
        gate = ""
        if path.stem == "gpu" and case[:2] == (REFERENCE_BONES, 1) and case[3] == "pair":
            gate = "PASS" if max(trial, tail) <= GPU_PAIR_US else "FAIL"
        yield (path.stem, *case, round(base, 5), round(trial, 5), percent(base, trial),
               round(high, 5), round(tail, 5), percent(high, tail), target, gate)


def report(directory, require_gates):
    matrix, names = verified_matrix(directory, require_gates)
    if require_gates and (matrix["reference"] != REFERENCE_BONES or REFERENCE_BONES not in matrix["sizes"]
                          or 1 not in matrix["instances"] or not matrix["models"]):
        raise ValueError("Missing single-instance GPU reference workload")
    return [row for name in names for row in summarize(directory / f"{name}.csv", matrix)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--require-gates", action="store_true",
                        help="Require a complete run and enforce the absolute GPU pair budget")
    args = parser.parse_args()
    try:
        rows = report(args.directory, args.require_gates)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("backend", "bones", "bodies", "mode", "path", "base_us", "trial_us", "median_pct",
                     "base_p90", "trial_p90", "p90_pct", "target", "gate"))
    writer.writerows(rows)
    if args.require_gates and any(row[-1] == "FAIL" for row in rows):
        sys.exit(f"GPU pair exceeded {GPU_PAIR_US} µs at {REFERENCE_BONES} bones")


if __name__ == "__main__":
    main()
