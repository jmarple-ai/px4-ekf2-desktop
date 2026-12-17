"""Run with Python 3.9+ and a built ekf2-replay executable. Uses only the standard library."""
import csv
import io
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import zipfile

SAMPLE = Path(__file__).resolve().parents[1] / "logs" / "sample.ekf2"


def rows(archive, name):
    with archive.open(name + ".csv") as stream:
        return list(csv.DictReader(io.TextIOWrapper(stream, encoding="ascii")))


class ReplayTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def replay(self, *args, success=True, source=SAMPLE):
        proc = subprocess.run([EXE, source, *args], cwd=self.root, capture_output=True)
        self.assertEqual(proc.returncode == 0, success, proc.stderr[-1000:])
        self.assertFalse(list(self.root.glob(".ekf2-topics-*")))
        return proc.stdout

    def test_simple_and_detailed(self):
        summary = self.replay()
        self.assertFalse(list(self.root.iterdir()))
        self.assertEqual(self.replay("--csv", "simple.csv"), summary)
        self.assertEqual(self.replay("--csv", "both.csv", "--detailed", "topic files/both.zip"), summary)
        self.assertEqual(self.replay("--detailed", "only.zip"), summary)
        self.assertEqual((self.root / "simple.csv").read_bytes(), (self.root / "both.csv").read_bytes())
        self.assertEqual((self.root / "only.zip").read_bytes(), (self.root / "topic files/both.zip").read_bytes())
        with (self.root / "simple.csv").open() as f:
            frames = list(csv.DictReader(f))
        self.assertEqual(len(frames), 3800)
        self.assertEqual(len(frames[0]), 17)
        updated = [r for r in frames if r["ekf_updated"] == "1"]
        with zipfile.ZipFile(self.root / "only.zip") as archive:
            self.assertIsNone(archive.testzip())
            self.assertEqual(len(archive.namelist()), len(set(archive.namelist())))
            attitude = rows(archive, "vehicle_attitude")
            self.assertEqual(len(attitude), len(frames))
            self.assertTrue(any(int(r["timestamp"]) > 0 for r in attitude))
            for att, frame in zip(attitude, frames):
                self.assertIn(att["timestamp"], ("0", frame["timestamp_us"]))
                self.assertEqual(att["timestamp_sample"], att["timestamp"])
                if int(att["timestamp"]):
                    self.assertAlmostEqual(sum(float(att[f"q[{i}]"])**2 for i in range(4)), 1, places=4)
            self.assertIn("cs_tilt_align", rows(archive, "estimator_status_flags")[0])
            self.assertTrue(all(f.endswith(".csv") and "/" not in f for f in archive.namelist()))
            for name in ("vehicle_odometry", "estimator_status", "estimator_innovations",
                         "estimator_innovation_test_ratios", "estimator_innovation_variances"):
                self.assertEqual(len(rows(archive, name)), len(updated), name)
            odom = rows(archive, "vehicle_odometry")
            self.assertEqual([o["timestamp_sample"] for o in odom], [f["timestamp_us"] for f in updated])
            lpos = rows(archive, "vehicle_local_position")
            self.assertEqual(len(lpos), len(updated))
            for pos, frame in zip(lpos, updated):
                self.assertEqual(pos["timestamp_sample"], frame["timestamp_us"])
                for field, simple in zip(("x", "y", "z", "vx", "vy", "vz"),
                                         ("north_m", "east_m", "down_m", "vn_m_s", "ve_m_s", "vd_m_s")):
                    a, b = float(pos[field]), float(frame[simple])
                    self.assertTrue(math.isclose(a, b, rel_tol=1e-6, abs_tol=1e-8) or math.isnan(a) and math.isnan(b))
            states = rows(archive, "estimator_states")
            self.assertEqual([s["timestamp_sample"] for s in states], [r["delayed_us"] for r in updated])
            self.assertEqual(states[-1]["n_states"], "25")
            self.assertIn("covariances[23]", states[-1])
            for name in archive.namelist():
                if name.endswith(".csv"):
                    with archive.open(name) as f:
                        reader = csv.reader(io.TextIOWrapper(f, encoding="ascii"))
                        header = next(reader)
                        self.assertEqual(len(header), len(set(header)), name)
                        self.assertTrue(all(len(record) == len(header) for record in reader), name)

    def test_config_and_detailed_output(self):
        (self.root / "override.ini").write_text("[EKF2]\nEKF2_GPS_CTRL = 0\n")
        args = ["--use-log-params", "--config", "override.ini"]
        self.replay(*args, "--csv", "first.csv", "--detailed", "d.zip")
        self.replay(*args, "--csv", "second.csv")
        self.assertEqual((self.root / "first.csv").read_bytes(), (self.root / "second.csv").read_bytes())

    def test_failure_preserves_files(self):
        bad = self.root / "bad.ekf2"
        data = SAMPLE.read_bytes() + b"\ninvalid_sample,100\n"
        bad.write_bytes(data)
        self.replay("--detailed", bad, success=False, source=bad)
        self.assertEqual(bad.read_bytes(), data)
        self.replay("--csv", "same", "--detailed", "./same", success=False)
        self.assertFalse((self.root / "same").exists())
        self.replay("--detailed", success=False)
        self.replay("--csv", "--detailed", "x.zip", success=False)
        self.replay("--detailed", "x.zip", "--csv", "sub/../x.zip", success=False)
        archive = self.root / "original.zip"
        archive.write_bytes(b"existing")
        self.replay("--detailed", archive, success=False, source=bad)
        self.assertEqual(archive.read_bytes(), b"existing")


if __name__ == "__main__":
    EXE = Path(sys.argv.pop(1)).resolve()
    unittest.main()
