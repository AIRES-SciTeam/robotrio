"""Знак команды поворота соответствует направлениям корпуса робота."""

import logging
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mission.skills import MotionPose, SearchTags, StepTowardPose, TurnDog


class TurnDirectionTest(unittest.TestCase):
    def setUp(self):
        self.calls = []
        self.dog = SimpleNamespace(
            stop=lambda: self.calls.append(("stop",)),
            translation=lambda axis, value: self.calls.append(("translation", axis, value)),
            attitude=lambda axis, value: self.calls.append(("attitude", axis, value)),
            turn=lambda speed: self.calls.append(("turn", speed)),
            move_x=lambda speed: self.calls.append(("move_x", speed)),
        )
        self.context = SimpleNamespace(
            dog=self.dog, camera=object(), logger=logging.getLogger(__name__),
        )

    def test_turn_dog_maps_left_to_negative_speed(self):
        with patch("mission.skills.time.sleep"):
            self.assertTrue(TurnDog(10, "ccw").execute(self.context).success)
            self.assertTrue(TurnDog(10, "cw").execute(self.context).success)
        self.assertEqual([call for call in self.calls if call[0] == "turn"],
                         [("turn", -10.0), ("turn", 10.0)])

    def test_small_nonzero_turn_runs_for_at_least_one_second(self):
        with patch("mission.skills.time.sleep") as sleep:
            self.assertTrue(TurnDog(1, "ccw").execute(self.context).success)
        self.assertIn(("turn", -10.0), self.calls)
        self.assertIn((1.0,), [call.args for call in sleep.call_args_list])

    def test_step_turns_left_for_target_left_of_camera(self):
        with patch("mission.skills.time.sleep"):
            result = StepTowardPose().execute(
                self.context, MotionPose(0, 0, 0), MotionPose(300, 100, 0),
            )
        self.assertTrue(result.success)
        self.assertIn(("turn", -10.0), self.calls)
        self.assertIn(("move_x", 25.0), self.calls)
        self.assertLess(self.calls.index(("attitude", "p", 0)),
                        self.calls.index(("move_x", 25.0)))

    def test_long_forward_step_is_limited_to_three_seconds(self):
        with patch("mission.skills.time.sleep") as sleep:
            result = StepTowardPose().execute(
                self.context, MotionPose(0, 0, 0), MotionPose(300, 0, 0),
            )
        self.assertTrue(result.success)
        self.assertEqual(sleep.call_args_list[-1].args, (3.0,))
        self.assertLess(self.calls.index(("turn", -10.0)),
                        self.calls.index(("move_x", 25.0)))

    def test_search_uses_same_direction_mapping(self):
        tag = "tag36h11:0"
        for direction, expected_speed in (("ccw", -10.0), ("cw", 10.0)):
            search = SearchTags([tag], direction=direction)
            self.calls.clear()
            with patch.object(search, "_observe", side_effect=[(set(), None), ({tag}, None)]), \
                    patch("mission.skills.time.sleep"):
                result = search.execute(self.context)
            self.assertTrue(result.success)
            self.assertEqual([call for call in self.calls if call[0] == "turn"],
                             [("turn", expected_speed)])


if __name__ == "__main__":
    unittest.main()
