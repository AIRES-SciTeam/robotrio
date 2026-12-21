import math
import unittest

from mission.world_model import CargoTag, Landmark, Pose2D, WorldModel


class WorldModelTests(unittest.TestCase):
    def test_pose_composition_and_inverse(self):
        pose = Pose2D(30, 40, math.pi / 2)
        result = pose.compose(Pose2D(100, 0, 0))
        self.assertAlmostEqual(result.x_mm, 30)
        self.assertAlmostEqual(result.y_mm, 140)
        identity = pose.compose(pose.inverse())
        self.assertAlmostEqual(identity.x_mm, 0)
        self.assertAlmostEqual(identity.y_mm, 0)
        self.assertAlmostEqual(identity.yaw_rad, 0)

    def test_localizes_robot_and_cargo_in_landmark_zone(self):
        model = WorldModel(
            landmarks=[Landmark("tag36h11:10", Pose2D(1000, 0, 0), "base", 27)],
            cargo_tags=[CargoTag("tag36h11:0", Pose2D(0, 0, 0), 27)],
            camera_in_robot=Pose2D(50, 0, 0),
        )
        self.assertTrue(model.update_robot_from_tag("tag36h11:10", Pose2D(100, 0, 0), 10))
        self.assertEqual(model.current_zone, "base")
        self.assertAlmostEqual(model.robot_pose.pose.x_mm, 850)
        self.assertTrue(model.update_cargo_from_tag("tag36h11:0", Pose2D(200, 0, 0), 10))
        self.assertEqual(model.cargo_pose.zone, "base")
        self.assertAlmostEqual(model.cargo_pose.pose.x_mm, 1100)

    def test_zone_changes_when_another_landmark_is_observed(self):
        model = WorldModel([
            Landmark("tag36h11:10", Pose2D(100, 0, 0), "base", 27),
            Landmark("tag36h11:20", Pose2D(100, 0, 0), "tunnel", 27),
        ])
        model.update_robot_from_tag("tag36h11:10", Pose2D(10, 0, 0), 10)
        self.assertTrue(model.update_robot_from_tag("tag36h11:20", Pose2D(10, 0, 0), 11))
        self.assertEqual(model.current_zone, "tunnel")
        self.assertFalse(model.update_robot_from_tag("tag36h11:10", Pose2D(10, 0, 0), 9))
        self.assertEqual(model.current_zone, "tunnel")

    def test_cargo_requires_fresh_robot_pose(self):
        model = WorldModel(cargo_tags=[CargoTag("tag36h11:0", Pose2D(0, 0, 0), 27)])
        model.update_robot_pose(Pose2D(0, 0, 0), "base", 10)
        self.assertFalse(model.update_cargo_from_tag("tag36h11:0", Pose2D(100, 0, 0), 11))
        self.assertIsNone(model.cargo_pose)


if __name__ == "__main__":
    unittest.main()
