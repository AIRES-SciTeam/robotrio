"""Планировщик ищет ворота поворотами, если их нет в текущем кадре."""

import logging
from types import SimpleNamespace
import unittest

import numpy as np

from mission.core import MissionContext
from mission.planner import GATE_SEARCH_MAX_STEPS, MissionPlanner
from mission.skills import SetPosture, SkillErrorType, SkillResult, StepTowardPose, TurnDog


class GateSearchTest(unittest.TestCase):
    def make_planner(self):
        calls = []
        context = MissionContext(
            dog=object(), camera=SimpleNamespace(set_mission_view=lambda *args: None),
            logger=logging.getLogger(__name__), cargo_vars={}, walls=None,
        )

        def execute_skill(skill_type, *args, skill_args=(), skill_kwargs=None, **kwargs):
            calls.append((skill_type, skill_args))
            return SkillResult()

        supervisor = SimpleNamespace(context=context, execute_skill=execute_skill)
        planner = MissionPlanner(supervisor)
        planner.state = "SELECT_GATE_1"
        return planner, calls

    def test_turns_until_full_pair_is_in_one_frame(self):
        planner, calls = self.make_planner()
        planner._observe = lambda ids, **kwargs: {"tag36h11:22": [object()]}
        self.assertTrue(planner.step().success)  # высота 60, наклон 0 до поиска
        self.assertEqual(calls, [(SetPosture, (60.0, 0))])
        self.assertTrue(planner.step().success)
        self.assertEqual(planner.state, "SELECT_GATE_1")
        self.assertEqual(calls[-1], (TurnDog, (10, "cw")))

        planner._observe = lambda ids, **kwargs: {
            "tag36h11:22": [object()], "tag36h11:23": [object()],
        }
        self.assertTrue(planner.step().success)
        self.assertEqual(planner.state, "GATE_22_23")
        self.assertEqual(len(calls), 2)

    def test_odd_tag_searches_for_even_tag_to_the_left(self):
        planner, calls = self.make_planner()
        planner._observe = lambda ids, **kwargs: {"tag36h11:23": [object()]}
        self.assertTrue(planner.step().success)  # подготовка корпуса
        self.assertTrue(planner.step().success)
        self.assertEqual(calls[-1], (TurnDog, (10, "ccw")))

    def test_next_complete_pair_wins_over_incomplete_pair(self):
        planner, calls = self.make_planner()
        planner._observe = lambda ids, **kwargs: {
            "tag36h11:22": [object()],
            "tag36h11:24": [object()], "tag36h11:25": [object()],
        }
        self.assertTrue(planner.step().success)  # подготовка корпуса
        self.assertTrue(planner.step().success)
        self.assertEqual(planner.state, "GATE_24_25")
        self.assertEqual(calls, [(SetPosture, (60.0, 0))])

    def test_final_gate_searches_for_missing_odd_tag(self):
        planner, calls = self.make_planner()
        planner.state = "GATE_52_53"
        planner._observe = lambda ids, **kwargs: {"tag36h11:52": [object()]}
        self.assertTrue(planner.step().success)
        self.assertEqual(calls[-1], (TurnDog, (10, "cw")))

    def test_stops_search_after_full_turn(self):
        planner, calls = self.make_planner()
        planner._observe = lambda ids, **kwargs: {}
        self.assertTrue(planner.step().success)  # подготовка корпуса
        for _ in range(GATE_SEARCH_MAX_STEPS):
            self.assertTrue(planner.step().success)
        self.assertEqual(len(calls), GATE_SEARCH_MAX_STEPS + 1)
        self.assertTrue(planner.step().success)
        self.assertEqual(planner.state, "GATE_NOT_FOUND")
        result = planner.step()
        self.assertEqual(result.error.kind, SkillErrorType.NOT_FOUND)

    def test_lost_pair_switches_to_next_visible_pair(self):
        planner, calls = self.make_planner()
        planner.state = "GATE_24_25"
        planner.passed_gate[0] = 0  # 22-23 ранее пропущена
        detection = SimpleNamespace(pose_t=np.array([0.0, 0.0, 500.0]))

        def observe(ids, **kwargs):
            if tuple(ids) == (24, 25):
                return {"tag36h11:25": [detection]}
            return {"tag36h11:26": [detection], "tag36h11:27": [detection]}

        planner._observe = observe
        self.assertTrue(planner.step().success)
        self.assertEqual(planner.state, "SELECT_GATE_1")
        self.assertTrue(planner.step().success)  # корпус 60 мм, p=0
        self.assertEqual(calls[-1], (SetPosture, (60.0, 0)))
        self.assertTrue(planner.step().success)
        self.assertEqual(planner.state, "GATE_26_27")
        self.assertEqual(planner.passed_gate[0], 1)  # 24-25 больше не выбираем

        self.assertTrue(planner.step().success)
        self.assertEqual(calls[-2], (SetPosture, (60.0, 0)))
        self.assertEqual(calls[-1][0], StepTowardPose)


if __name__ == "__main__":
    unittest.main()
