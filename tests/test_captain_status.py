import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from captain_status import advance_captain_status


class CaptainStatusTests(unittest.TestCase):
    def test_complete_lifecycle(self):
        state = (1, 0)
        for boarded, recovered, expected in (
            (False, False, (1, 0)),
            (True, False, (1, 1)),
            (True, False, (0, 1)),
            (True, True, (0, 0)),
            (True, True, (0, 0)),
        ):
            state = advance_captain_status(*state, boarded=boarded, recovered=recovered)
            self.assertEqual(state, expected)

    def test_no_duplicate_delivery_or_recovery(self):
        self.assertEqual(advance_captain_status(0, 0, boarded=True, recovered=True), (0, 0))
        self.assertEqual(advance_captain_status(0, 1, boarded=True, recovered=False), (0, 1))

    def test_old_or_missing_snapshot_does_not_reset(self):
        self.assertEqual(advance_captain_status(0, 1, boarded=False, recovered=False), (0, 1))
        self.assertEqual(advance_captain_status(0, 0, boarded=False, recovered=False), (0, 0))

    def test_recovered_without_boarding_is_not_a_valid_first_event(self):
        self.assertEqual(advance_captain_status(1, 0, boarded=False, recovered=True), (1, 0))

    def test_events_received_together_preserve_intermediate_states(self):
        state = (1, 0)
        for expected in ((1, 1), (0, 1), (0, 0)):
            state = advance_captain_status(*state, boarded=True, recovered=True)
            self.assertEqual(state, expected)

    def test_invalid_state(self):
        with self.assertRaises(ValueError):
            advance_captain_status(2, 1, boarded=True, recovered=False)


if __name__ == "__main__":
    unittest.main()
