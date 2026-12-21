import json
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from approach_progress import INTERCEPT, ALIGN, DOCK, advance_phase, ProgressWatch
from run_events import RunEvents


class ApproachTests(unittest.TestCase):
    def test_no_direct_dock(self):
        self.assertEqual(advance_phase(INTERCEPT, -15, 21.5, 0, 0, 137), INTERCEPT)

    def test_astern_then_alignment(self):
        self.assertEqual(advance_phase(INTERCEPT, -150, 40, 0, 0, 0), ALIGN)
        self.assertEqual(advance_phase(ALIGN, -150, 40, math.radians(45), 0, 0), ALIGN)
        self.assertEqual(advance_phase(ALIGN, -150, 40, 0, 0, 0), DOCK)
        self.assertEqual(advance_phase(DOCK, -15, 21.5, 0, 0, 137), DOCK)

    def test_recover_if_approaching_from_ahead(self):
        self.assertEqual(advance_phase(ALIGN, 0, 40, 0, 0, 100), INTERCEPT)
        self.assertEqual(advance_phase(DOCK, 50, 40, 0, 0, 200), INTERCEPT)

    def test_phase_specific_progress(self):
        w = ProgressWatch()
        w.reset(10)
        w.observe(INTERCEPT, "s", 20, 11)
        w.observe(INTERCEPT, "s", 19, 15)
        self.assertEqual(w.elapsed(20), 5)
        w.observe(ALIGN, "m", 70, 21)
        self.assertEqual(w.elapsed(22), 1)
        w.observe(ALIGN, "m", 69.0, 23)
        self.assertEqual(w.elapsed(24), 3)
        w.observe(ALIGN, "m", 67.0, 25)
        self.assertEqual(w.elapsed(26), 1)

    def test_blocked_no_metric(self):
        w = ProgressWatch()
        w.reset(0)
        w.observe("WAITING_DATA", "m", None, 1)
        w.observe("WAITING_DATA", "m", None, 21)
        self.assertEqual(w.elapsed(21), 20)


class EventTests(unittest.TestCase):
    def test_shared_append_and_shutdown(self):
        with tempfile.TemporaryDirectory() as path, patch.dict(os.environ, {"ME48B_RUN_ID": ""}):
            a = RunEvents("traffic", start_run=True, directory=path)
            b = RunEvents("planner", directory=path)
            self.assertEqual(a.path, b.path)
            a.emit("cargo_spawn", ship_id="123", metric=math.inf)
            b.emit("mission_assigned", ship_id="123")
            p = a.path
            a.close()
            b.close()
            rows = [json.loads(x) for x in p.read_text().splitlines()]
            self.assertEqual([x["event"] for x in rows],
                             ["node_start", "node_start", "cargo_spawn", "mission_assigned",
                              "node_stop", "node_stop"])
            self.assertIsNone(rows[2]["metric"])
            c = RunEvents("traffic", start_run=True, directory=path)
            self.assertNotEqual(c.path, p)
            c.close()


if __name__ == "__main__":
    unittest.main()
