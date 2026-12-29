"""Поиск тегов проверяет две позы и не склеивает ворота из разных кадров."""

import logging
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from mission.planner import MissionPlanner
from mission.skills import SkillResult, StepTowardPose, observe_tag_poses


class TagObservationTest(unittest.TestCase):
    def make_context(self, at_zero, at_twenty):
        calls = []
        state = {"pitch": None}

        def attitude(axis, value):
            calls.append((axis, value))
            state["pitch"] = value

        camera = SimpleNamespace(
            get_frame_snapshot=lambda: (object(), 0.01),
            get_all_poses=lambda sizes, frame: (
                at_zero if state["pitch"] == 0 else at_twenty
            ),
        )
        dog = SimpleNamespace(
            stop=lambda: None,
            translation=lambda axis, value: None,
            attitude=attitude,
        )
        context = SimpleNamespace(dog=dog, camera=camera,
                                  logger=logging.getLogger(__name__))
        return context, calls

    def test_complete_pair_at_zero_skips_second_pose(self):
        pair = {"tag36h11:24": [object()], "tag36h11:25": [object()]}
        context, calls = self.make_context(pair, {})
        with patch("mission.skills.time.sleep"):
            observed = observe_tag_poses(
                context, {tag: 27.0 for tag in pair},
                lambda poses: all(poses.get(tag) for tag in pair), label="ворота",
            )
        self.assertEqual(observed.pitch_deg, 0)
        self.assertEqual(calls, [("p", 0)])

    def test_incomplete_pair_at_zero_checks_twenty_in_one_frame(self):
        first = {"tag36h11:24": [object()]}
        second = {"tag36h11:24": [object()], "tag36h11:25": [object()]}
        context, calls = self.make_context(first, second)
        with patch("mission.skills.time.sleep"):
            observed = observe_tag_poses(
                context, {tag: 27.0 for tag in second},
                lambda poses: all(poses.get(tag) for tag in second), label="ворота",
            )
        self.assertEqual(observed.pitch_deg, 20)
        self.assertEqual(calls, [("p", 0), ("p", 20)])
        self.assertEqual(set(observed.poses), set(second))

    def test_tags_from_different_poses_do_not_form_a_pair(self):
        first = {"tag36h11:24": [object()]}
        second = {"tag36h11:25": [object()]}
        context, _ = self.make_context(first, second)
        with patch("mission.skills.time.sleep"):
            observed = observe_tag_poses(
                context, {"tag36h11:24": 27.0, "tag36h11:25": 27.0},
                lambda poses: bool(poses.get("tag36h11:24") and poses.get("tag36h11:25")),
                label="ворота",
            )
        self.assertEqual(set(observed.poses), {"tag36h11:25"})

    def test_gate_planner_keeps_single_tag_from_zero_pose(self):
        left = {"tag36h11:22": [SimpleNamespace(
            pose_t=np.array([0.0, 0.0, 500.0]), pose_R=np.eye(3),
        )]}
        context, _ = self.make_context(left, {})
        planner = MissionPlanner(SimpleNamespace(context=context))
        with patch("mission.skills.time.sleep"):
            detected = planner._observe(
                (22, 23),
                required=lambda poses: bool(poses.get("tag36h11:22")
                                            and poses.get("tag36h11:23")),
                fallback_single=True,
            )
        self.assertEqual(detected, left)
        self.assertEqual(planner._last_observation_pitch, 0)

    def test_tracking_keeps_found_pitch_and_waits_before_each_frame(self):
        tag = "tag36h11:0"
        side_rotation = np.eye(3)
        top_rotation = np.eye(3)
        side_rotation[1, 2] = 0.3
        top_rotation[1, 2] = 0.97
        side = {tag: [SimpleNamespace(pose_R=side_rotation)]}
        top = {tag: [SimpleNamespace(pose_R=top_rotation)]}
        context, calls = self.make_context(side, top)
        required = lambda poses: any(
            abs(d.pose_R[1, 2]) >= 0.7 for d in poses.get(tag, [])
        )
        with patch("mission.skills.time.sleep") as sleep:
            first = observe_tag_poses(context, {tag: 27}, required,
                                      label="груз", reuse_pitch=True)
            second = observe_tag_poses(context, {tag: 27}, required,
                                       label="груз", reuse_pitch=True)
        self.assertEqual((first.pitch_deg, second.pitch_deg), (20, 20))
        self.assertEqual(calls, [("p", 0), ("p", 20)])
        self.assertEqual(sleep.call_count, 5)
        self.assertTrue(all(call.args == (0.5,) for call in sleep.call_args_list))

    def test_goal_seen_at_twenty_is_converted_before_forward_step(self):
        calls = []
        context = SimpleNamespace(
            target_camera_mm=None, camera=object(), logger=logging.getLogger(__name__),
        )

        def execute_skill(skill_type, *args, **kwargs):
            calls.append((skill_type, args))
            return SkillResult()

        planner = MissionPlanner(SimpleNamespace(context=context, execute_skill=execute_skill))
        planner._last_observation_pitch = 20
        self.assertTrue(planner._move_to_camera_point((10.0, 0.0, 500.0), "цель").success)
        self.assertEqual(calls[0][0], StepTowardPose)
        self.assertAlmostEqual(calls[0][1][1].x_mm, 500 * math.cos(math.radians(20)))
        self.assertEqual(calls[0][1][1].y_mm, -10.0)


if __name__ == "__main__":
    unittest.main()
