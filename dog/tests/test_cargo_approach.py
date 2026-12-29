"""При подходе к грузу камера сохраняет направление на тег."""

import logging
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from mission.core import MissionContext
from mission.planner import MissionPlanner
from mission.skills import MoveAlongBody, SkillResult, TurnDog


def pose_dog():
    return SimpleNamespace(
        stop=lambda: None,
        translation=lambda axis, value: None,
        attitude=lambda axis, value: None,
    )


class Camera:
    def __init__(self, x_mm=44.8, z_mm=122.0):
        self.x_mm = x_mm
        self.z_mm = z_mm
        self.rotation = np.array([
            [0.13960821, -0.98203842, 0.12692555],
            [0.20881533, 0.15449609, 0.96567444],
            [-0.96793889, -0.10831208, 0.22663360],
        ])

    def get_frame_snapshot(self):
        return object(), 0.0

    def get_all_poses(self, sizes, *, frame):
        return {"tag36h11:0": [SimpleNamespace(
            pose_t=np.array([self.x_mm, 29.3, self.z_mm]),
            pose_R=self.rotation,
        )]}

    def set_mission_view(self, label, target):
        pass


class RecordingSupervisor:
    def __init__(self, context):
        self.context = context
        self.calls = []

    def execute_skill(self, skill_type, *args, skill_args=(), skill_kwargs=None, **kwargs):
        self.calls.append((skill_type, skill_args, skill_kwargs))
        return SkillResult()


class CargoApproachTest(unittest.TestCase):
    def test_skip_approach_starts_with_alignment_only_when_cargo_is_near(self):
        camera = Camera(x_mm=0.0, z_mm=85.0)
        camera.rotation = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]])
        context = MissionContext(
            dog=pose_dog(), camera=camera, logger=logging.getLogger(__name__),
            cargo_vars={"tag36h11:0": 27.0}, walls=None,
        )
        supervisor = RecordingSupervisor(context)
        planner = MissionPlanner(supervisor, skip_cargo_approach=True)
        planner.state = "SELECT_CARGO_FACE"

        with patch("mission.skills.time.sleep"):
            self.assertTrue(planner.step().success)
        self.assertEqual(context.cargo_id, 0)
        self.assertEqual(planner.state, "ALIGN_CARGO")
        self.assertEqual(supervisor.calls, [])

        camera.z_mm = 122.0
        planner.state = "SELECT_CARGO_FACE"
        with patch("mission.skills.time.sleep"):
            result = planner.step()
        self.assertFalse(result.success)
        self.assertIn("70–100 мм", result.error.description)
        self.assertEqual(planner.state, "SELECT_CARGO_FACE")
        self.assertEqual(supervisor.calls, [])

        camera.z_mm = 85.0
        camera.rotation = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]])
        with patch("mission.skills.time.sleep"):
            result = planner.step()
        self.assertTrue(result.success)
        self.assertEqual(planner.state, "ALIGN_CARGO")

    def test_center_tag_sideways_then_step_forward_without_turn(self):
        camera = Camera(x_mm=35.0, z_mm=220.0)
        camera.rotation = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]])
        context = MissionContext(
            dog=pose_dog(), camera=camera, logger=logging.getLogger(__name__),
            cargo_vars={"tag36h11:0": 27.0}, walls=None,
        )
        context.cargo_id = 0
        supervisor = RecordingSupervisor(context)
        planner = MissionPlanner(supervisor)
        planner.state = "PLAN_CARGO_CENTER"

        with patch("mission.skills.time.sleep"):
            self.assertTrue(planner.step().success)
            self.assertTrue(planner.step().success)
            self.assertEqual(supervisor.calls[-1][0], MoveAlongBody)
            self.assertEqual(supervisor.calls[-1][1], ("y", -18.0))
            self.assertEqual(planner.state, "APPROACH_CARGO_FAR")

            camera.x_mm = 0.0
            self.assertTrue(planner.step().success)
            self.assertEqual(supervisor.calls[-1][1], ("x", 25.0))
            self.assertEqual(supervisor.calls[-1][2]["seconds"], 1.0)

            camera.z_mm = 122.0
            self.assertTrue(planner.step().success)
            self.assertEqual(planner.state, "APPROACH_CARGO_NEAR")

            camera.x_mm = -27.0
            self.assertTrue(planner.step().success)
            self.assertEqual(supervisor.calls[-1][1], ("y", 18.0))

            camera.x_mm = 0.0
            camera.z_mm = 90.0
            self.assertTrue(planner.step().success)
            self.assertEqual(planner.state, "ALIGN_CARGO")
            self.assertTrue(all(call[0] is not TurnDog for call in supervisor.calls))

    def test_too_close_backs_away(self):
        camera = Camera(x_mm=0.0, z_mm=60.0)
        camera.rotation = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]])
        context = MissionContext(
            dog=pose_dog(), camera=camera, logger=logging.getLogger(__name__),
            cargo_vars={"tag36h11:0": 27.0}, walls=None,
        )
        context.cargo_id = 0
        supervisor = RecordingSupervisor(context)
        planner = MissionPlanner(supervisor)
        planner.state = "APPROACH_CARGO_NEAR"
        with patch("mission.skills.time.sleep"):
            self.assertTrue(planner.step().success)
        self.assertEqual(supervisor.calls[-1][0], MoveAlongBody)
        self.assertEqual(supervisor.calls[-1][1], ("x", -25.0))

    def test_body_step_stops_even_when_motion_fails(self):
        dog = SimpleNamespace()
        calls = []
        dog.stop = lambda: calls.append("stop")
        dog.translation = lambda axis, value: calls.append(("translation", axis, value))

        def move_y(speed):
            calls.append(("move_y", speed))
            raise RuntimeError("motor fault")

        dog.move_y = move_y
        context = SimpleNamespace(dog=dog, logger=logging.getLogger(__name__))
        result = MoveAlongBody("y", -18.0).execute(context)
        self.assertFalse(result.success)
        self.assertEqual(calls, ["stop", ("translation", "z", 60.0),
                                 ("move_y", -18.0), "stop"])

    def test_body_step_returns_success_after_stop(self):
        calls = []
        dog = SimpleNamespace(
            stop=lambda: calls.append("stop"),
            translation=lambda axis, value: calls.append(("translation", axis, value)),
            move_y=lambda speed: calls.append(("move_y", speed)),
        )
        context = SimpleNamespace(dog=dog, logger=logging.getLogger(__name__))
        with patch("mission.skills.time.sleep"):
            result = MoveAlongBody("y", -18.0).execute(context)
        self.assertTrue(result.success)
        self.assertEqual(calls, ["stop", ("translation", "z", 60.0),
                                 ("move_y", -18.0), "stop"])

    def test_forward_body_step_compensates_drift_until_stop(self):
        calls = []
        dog = SimpleNamespace(
            stop=lambda: calls.append("stop"),
            translation=lambda axis, value: calls.append(("translation", axis, value)),
            attitude=lambda axis, value: calls.append(("attitude", axis, value)),
            turn=lambda speed: calls.append(("turn", speed)),
            move_x=lambda speed: calls.append(("move_x", speed)),
        )
        context = SimpleNamespace(dog=dog, logger=logging.getLogger(__name__))
        with patch("mission.skills.time.sleep"):
            result = MoveAlongBody("x", 25.0).execute(context)
        self.assertTrue(result.success)
        self.assertLess(calls.index(("turn", -10.0)), calls.index(("move_x", 25.0)))
        self.assertEqual(calls[-1], "stop")


if __name__ == "__main__":
    unittest.main()
