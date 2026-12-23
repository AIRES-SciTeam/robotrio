import math
import unittest
from types import SimpleNamespace

import numpy as np

from mission.world_model import CargoTag, Landmark, Pose2D, WorldModel


class WorldModelTests(unittest.TestCase):
    @staticmethod
    def detection(tag_id, distance_mm):
        # Вертикальный тег впереди камеры, нормаль обращена к камере.
        return SimpleNamespace(
            tag_family=b"tag36h11", tag_id=tag_id,
            pose_R=np.diag([-1.0, 1.0, -1.0]),
            pose_t=np.array([[0.0], [0.0], [distance_mm]]),
        )

    def test_circular_average_around_pi(self):
        average = Pose2D.average([
            Pose2D(0, 0, math.radians(179)),
            Pose2D(2, 0, math.radians(-179)),
        ])
        self.assertAlmostEqual(average.x_mm, 1)
        self.assertAlmostEqual(abs(average.yaw_rad), math.pi)

    def test_averages_landmarks_and_updates_cargo_from_same_frame(self):
        model = WorldModel(
            landmarks=[
                Landmark("tag36h11:10", Pose2D(1000, 0, math.pi), "base", 27),
                Landmark("tag36h11:11", Pose2D(1200, 0, math.pi), "base", 27),
            ],
            cargo_tags=[CargoTag("tag36h11:0", 27)],
            camera_in_robot=Pose2D(50, 0, 0),
        )
        detections = {
            "tag36h11:10": self.detection(10, 100),
            "tag36h11:11": self.detection(11, 280),
            "tag36h11:0": self.detection(0, 200),
        }
        self.assertTrue(model.update(detections, 10))
        self.assertEqual(model.current_zone, "base")
        self.assertAlmostEqual(model.robot_pose.pose.x_mm, 860)
        self.assertEqual(model.cargo_pose.zone, "base")
        self.assertAlmostEqual(model.cargo_pose.pose.x_mm, 1110)

    def test_zone_changes_when_another_landmark_is_observed(self):
        model = WorldModel([
            Landmark("tag36h11:10", Pose2D(100, 0, math.pi), "base", 27),
            Landmark("tag36h11:20", Pose2D(100, 0, math.pi), "tunnel", 27),
        ])
        model.update({"tag36h11:10": self.detection(10, 10)}, 10)
        self.assertTrue(model.update({"tag36h11:20": self.detection(20, 10)}, 11))
        self.assertEqual(model.current_zone, "tunnel")
        self.assertFalse(model.update({"tag36h11:10": self.detection(10, 10)}, 9))
        self.assertEqual(model.current_zone, "tunnel")

    def test_cargo_without_landmark_does_not_update_position(self):
        model = WorldModel(cargo_tags=[CargoTag("tag36h11:0", 27)])
        self.assertFalse(model.update({"tag36h11:0": self.detection(0, 100)}, 10))
        self.assertIsNone(model.cargo_pose)

    def test_equal_zone_votes_need_previous_zone(self):
        model = WorldModel([
            Landmark("tag36h11:10", Pose2D(100, 0, math.pi), "base", 27),
            Landmark("tag36h11:20", Pose2D(100, 0, math.pi), "tunnel", 27),
        ])
        both = {
            "tag36h11:10": self.detection(10, 10),
            "tag36h11:20": self.detection(20, 10),
        }
        self.assertFalse(model.update(both, 10))
        model.update({"tag36h11:10": self.detection(10, 10)}, 11)
        self.assertTrue(model.update(both, 12))
        self.assertEqual(model.current_zone, "base")

    def test_camera_entry_uses_one_frame(self):
        model = WorldModel([
            Landmark("tag36h11:10", Pose2D(100, 0, math.pi), "base", 27)
        ])

        class FakeCamera:
            def __init__(self):
                self.frame = object()

            def get_frame_snapshot(self):
                return self.frame, 0.1

            def get_poses(self, sizes, *, frame):
                assert frame is self.frame
                assert sizes == {"tag36h11:10": 27}
                return {"tag36h11:10": WorldModelTests.detection(10, 10)}

        self.assertTrue(model.update_from_camera(FakeCamera()))
        self.assertEqual(model.current_zone, "base")

    def test_camera_entry_rejects_stale_frame(self):
        class FakeCamera:
            def get_frame_snapshot(self):
                return object(), 2.0

            def get_poses(self, sizes, *, frame):
                raise AssertionError("Stale frame must not be detected")

        model = WorldModel([
            Landmark("tag36h11:10", Pose2D(100, 0, math.pi), "base", 27)
        ])
        self.assertFalse(model.update_from_camera(FakeCamera()))
        self.assertIsNone(model.robot_pose)


if __name__ == "__main__":
    unittest.main()
