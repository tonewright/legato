# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Run integrity checks for the offline benchmark reporter."""
import csv
import json
import subprocess
import sys
from pathlib import Path
import tempfile
import unittest

from driven_run import outputs, source_id, verified_matrix
from driven_report import report, summarize


class Reporting(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / "matrix.toml").write_text("runs = 1")
        (self.root / "variants.txt").write_text("driven")
        for stem in ("cpu", "gpu", "kernels", "setup"):
            (self.root / f"{stem}.csv").write_text(stem)

    def publish(self, scope, source=None):
        data = {"source": source or source_id(), "scope": scope, "files": outputs(self.root, scope)}
        (self.root / "run.json").write_text(json.dumps(data))

    def test_gpu_only_never_reuses_cpu_or_satisfies_release(self):
        self.publish("gpu")
        _, reports = verified_matrix(self.root, False)
        self.assertEqual(reports, ("gpu", "kernels"))
        with self.assertRaises(ValueError):
            verified_matrix(self.root, True)

    def test_reject_stale_source_or_replaced_csv(self):
        self.publish("full", "old")
        with self.assertRaises(ValueError):
            verified_matrix(self.root, True)
        self.publish("full")
        verified_matrix(self.root, True)
        (self.root / "cpu.csv").write_text("stale")
        with self.assertRaises(ValueError):
            verified_matrix(self.root, True)

    def test_matrix_checks_every_sample_and_relative_target(self):
        matrix = dict(samples=1, runs=1, sizes=[8], instances=[1], models=["case"], reference=8)
        f = self.root / "cpu.csv"
        header = "bones,bodies,mode,run,sample,variant,step,read,pair\n"
        rows = ["8,1,case,0,0,0,1,1,2\n", "8,1,case,0,0,1,1.06,1,2.06\n"]
        f.write_text(header + "".join(rows))
        self.assertEqual([r[-2:] for r in summarize(f, matrix)], [("MET", ""), ("MET", ""), ("MISS", "")])
        for bad in [rows[:1], rows + rows, [rows[0], rows[1].replace("1.06", "nan")]]:
            f.write_text(header + "".join(bad))
            with self.assertRaises(ValueError):
                list(summarize(f, matrix))

    def fixture(self, baseline, trial):
        # Ten samples let the p90 exceed the cap independently of the median.
        (self.root / "matrix.toml").write_text(
            'runs=1\nsamples=10\nsizes=[384]\ninstances=[1]\nsetup_sizes=[384]\nreference=384\nmodels=["case"]\n')
        for stem in ("cpu", "gpu", "kernels", "setup"):
            paths = "build_us,state_us,pack_us" if stem == "setup" else "step,read,pair"
            data = [f"bones,bodies,mode,run,sample,variant,{paths}\n"]
            for i, cost in enumerate(trial):
                for variant, pair in enumerate((baseline, cost)):
                    data.append(f"384,1,case,0,{i},{variant},1,1,{pair}\n")
            (self.root / f"{stem}.csv").write_text("".join(data))
        self.publish("full")

    def run_report(self, *options):
        result = subprocess.run([sys.executable, "-B", str(Path(__file__).with_name("driven_report.py")),
                                 str(self.root), *options], capture_output=True, text=True)
        return result.returncode, list(csv.DictReader(result.stdout.splitlines()))

    def test_relative_miss_at_absolute_ceiling_is_advisory(self):
        self.fixture(40, [50] * 10)
        status, rows = self.run_report("--require-gates")
        self.assertEqual(status, 0)
        self.assertEqual([(r["backend"], r["path"], r["target"], r["gate"]) for r in rows if r["gate"]],
                         [("gpu", "pair", "MISS", "PASS")])
        self.assertEqual({r["target"] for r in rows}, {"MET", "MISS", "SETUP", "COMPARE"})

    def test_p90_over_budget_blocks_even_with_a_relative_improvement(self):
        self.fixture(60, [40] * 8 + [51] * 2)
        status, rows = self.run_report("--require-gates")
        self.assertEqual(status, 1)
        self.assertEqual([(r["target"], r["gate"]) for r in rows if r["gate"]], [("MET", "FAIL")])
        self.assertEqual(self.run_report()[0], 0)

    def test_missing_reference_cannot_silently_pass(self):
        self.fixture(40, [41] * 10)
        file = self.root / "matrix.toml"
        file.write_text(file.read_text().replace("instances=[1]", "instances=[16]"))
        self.publish("full")
        with self.assertRaisesRegex(ValueError, "reference workload"):
            report(self.root, True)


if __name__ == "__main__":
    unittest.main()
