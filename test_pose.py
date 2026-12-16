import unittest

import numpy as np

from pose import Pose


class TestPose(unittest.TestCase):
    def setUp(self):
        self.pose = Pose()
        self.ticks = 2**32 - 100000
        self.feed(250)

    def feed(self, count, x=0, yaw=0):
        for _ in range(count):
            self.ticks = (self.ticks + 192000) % 2**32
            self.pose.update(dict(ticks=self.ticks, accel=(x, 0, 4096), gyro=(0, 0, yaw)))

    def test_turn(self):
        self.feed(250, yaw=1475)
        np.testing.assert_allclose(self.pose.rotation[:, 0], [0, 1, 0], atol=0.001)
        np.testing.assert_allclose(self.pose.position, 0)

    def test_translation(self):
        self.feed(50, x=1500)
        self.feed(50, x=-1500)
        self.feed(100)
        self.assertAlmostEqual(self.pose.position[0], 1500 / 4096 * 9.81 * 0.2**2, places=4)
        np.testing.assert_allclose(self.pose.velocity, 0)

    def test_body_frame_turn(self):
        self.feed(250, yaw=1475)
        for i in range(250):
            self.ticks += 192000
            angle = (i + 0.5) * np.pi / 500
            accel = 4096 * np.array([0, np.sin(angle), np.cos(angle)])
            self.pose.update(dict(ticks=self.ticks, accel=accel, gyro=(1475, 0, 0)))
        expected = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]
        np.testing.assert_allclose(self.pose.rotation, expected, atol=0.001)
        np.testing.assert_allclose(self.pose.position, 0, atol=0.002)

    def test_rest_bias(self):
        self.feed(1000, x=12, yaw=10)
        self.assertTrue(self.pose.resting)
        np.testing.assert_allclose(self.pose.position, 0)
        self.assertAlmostEqual(self.pose.rotation[1, 0], 0)


    def test_factory_ranges(self):
        self.pose = Pose(dict(acc_range=4, gyro_range=1000, acc_bias=[0.1, 0, 0]))
        for i in range(500):
            self.pose.update(dict(ticks=i*192000, accel=(0.1*8192/9.81, 0, 8192),
                                  gyro=(0, 0, 2950 if i >= 250 else 0)))
        np.testing.assert_allclose(self.pose.rotation[:, 0], [0, 1, 0], atol=0.001)
        np.testing.assert_allclose(self.pose.position, 0, atol=1e-8)

    def test_tilt_after_stop(self):
        for _ in range(100):
            self.ticks += 192000
            self.pose.update(dict(ticks=self.ticks, accel=(0, 0, 4096), gyro=(200, 0, 0)))
        self.feed(200)
        self.assertTrue(self.pose.resting)
        np.testing.assert_allclose(self.pose.rotation, np.eye(3), atol=0.003)

    def move(self, distance, duration=2):
        count = round(duration * 250)
        phase = 2 * np.pi * (np.arange(count) + 0.5) / count
        for accel in distance * 2 * np.pi / duration**2 * np.sin(phase):
            self.feed(1, x=accel * 4096 / 9.81)
        self.feed(125)

    def test_slow_round_trip_without_snap(self):
        self.pose.snap_radius = 0
        self.move(0.30)
        self.assertAlmostEqual(self.pose.position[0], 0.30, delta=0.005)
        self.move(-0.30)
        self.assertLess(np.linalg.norm(self.pose.position), 0.005)
        self.assertFalse(self.pose.snapped)

    def test_snap_only_near_origin(self):
        self.move(0.30, 1)
        self.move(-0.20, 1)
        self.assertAlmostEqual(self.pose.position[0], 0.10, delta=0.005)
        self.assertFalse(self.pose.snapped)
        self.move(-0.08, 0.5)
        self.assertTrue(self.pose.snapped)
        np.testing.assert_array_equal(self.pose.position, np.zeros(3))
