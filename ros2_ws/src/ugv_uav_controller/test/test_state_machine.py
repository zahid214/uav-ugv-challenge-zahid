import math
import unittest

from ugv_uav_controller.mission_state_machine import (
    MissionState, MissionStateMachine
)


class MissionStateMachineTests(unittest.TestCase):
    def test_starts_in_search(self):
        sm = MissionStateMachine()
        out = sm.update(0.0)
        self.assertEqual(out.state, MissionState.SEARCH)

    def test_fresh_pose_enters_track_and_uses_negative_ned_altitude(self):
        sm = MissionStateMachine(hover_altitude_m=5.0)
        self.assertTrue(sm.pose_update(3.0, 4.0, 1.0))
        out = sm.update(1.2)
        self.assertEqual(out.state, MissionState.TRACK)
        self.assertAlmostEqual(out.target_x, 4.0)
        self.assertAlmostEqual(out.target_y, 4.0)
        self.assertAlmostEqual(out.target_z_ned, -5.0)

    def test_stale_pose_holds_then_searches(self):
        sm = MissionStateMachine(stale_after_s=1.0, search_after_s=2.0)
        sm.pose_update(2.0, 3.0, 0.0)
        out = sm.update(0.5, uav_xy=(8.0, 9.0))
        self.assertEqual(out.state, MissionState.TRACK)
        out = sm.update(1.2, uav_xy=(8.0, 9.0))
        self.assertEqual(out.state, MissionState.HOLD)
        self.assertEqual((out.target_x, out.target_y), (8.0, 9.0))
        out = sm.update(3.1, uav_xy=(8.0, 9.0))
        self.assertEqual(out.state, MissionState.SEARCH)

    def test_pose_return_resumes_tracking(self):
        sm = MissionStateMachine()
        sm.pose_update(0.0, 0.0, 0.0)
        sm.update(2.0)
        sm.pose_update(5.0, 6.0, 2.1)
        out = sm.update(2.2)
        self.assertEqual(out.state, MissionState.TRACK)
        self.assertAlmostEqual(out.target_x, 6.0)

    def test_goal_enters_assist(self):
        sm = MissionStateMachine()
        sm.pose_update(1.0, 2.0, 1.0)
        sm.set_goal_reached(True)
        out = sm.update(1.1)
        self.assertEqual(out.state, MissionState.ASSIST)

    def test_rejects_nonmonotonic_and_nonfinite_pose(self):
        sm = MissionStateMachine()
        self.assertTrue(sm.pose_update(1.0, 1.0, 2.0))
        self.assertFalse(sm.pose_update(2.0, 2.0, 1.0))
        self.assertFalse(sm.pose_update(math.nan, 0.0, 3.0))


if __name__ == "__main__":
    unittest.main()
