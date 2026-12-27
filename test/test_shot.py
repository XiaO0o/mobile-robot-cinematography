#!/usr/bin/env python3
"""Runs the node in the simulated room and checks what it sends to the base and the arm."""
import math
import unittest

import rospy
import rostest
import tf2_ros
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8

FOLLOW, SHOOT = 2, 3
NODE = "/advanced_cinematography/"


def is_stop(command):
    return not (command.linear.x or command.linear.y or command.angular.z)


class ShotTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rospy.init_node("shot_test")
        cls.seconds = rospy.get_param(NODE + "motion_duration")
        cls.radius = rospy.get_param(NODE + "circle_radius")
        cls.speed = rospy.get_param(NODE + "arc_speed")
        cls.commands, cls.arm, cls.modes = [], [], []
        cls.tf = tf2_ros.Buffer()
        cls.listener = tf2_ros.TransformListener(cls.tf)
        rospy.Subscriber("/cmd_vel", Twist, cls.commands.append)
        rospy.Subscriber("/arm_teleop", JointState, lambda m: cls.arm.append(m.position))
        rospy.Subscriber("/mode", Int8, lambda m: cls.modes.append(m.data))
        cls.mode_pub = rospy.Publisher("/mode", Int8, queue_size=1)
        rospy.sleep(1.0)

    def setUp(self):
        del self.commands[:], self.arm[:], self.modes[:]

    def robot(self):
        """Position of the base. The person stands at (0, 0)."""
        t = self.tf.lookup_transform("map", "base_footprint", rospy.Time(0), rospy.Duration(5)).transform
        return t.translation.x, t.translation.y

    def distance(self):
        return math.hypot(*self.robot())

    def angle(self):
        x, y = self.robot()
        return math.atan2(y, x)

    def wait_until(self, condition, seconds):
        end = rospy.get_time() + seconds
        while not condition() and rospy.get_time() < end:
            rospy.sleep(0.02)
        self.assertTrue(condition())

    def test_1_follows_at_two_metres(self):
        # 2 m from the camera, which sits 6 cm in front of the middle of the base.
        self.wait_until(lambda: abs(self.distance() - 2.06) < 0.12, 15)
        rospy.sleep(2.0)
        self.assertAlmostEqual(self.distance(), 2.06, delta=0.12)
        self.assertTrue(is_stop(self.commands[-1]))

    def test_2_films_the_shot_that_fits_the_room(self):
        self.mode_pub.publish(SHOOT)
        self.wait_until(lambda: len(self.arm) > 1, 5)  # the arm starts to move with the shot
        start = self.angle()
        self.wait_until(lambda: FOLLOW in self.modes, self.seconds + 5)
        rospy.sleep(0.2)
        swept = abs(math.remainder(self.angle() - start, 2 * math.pi))

        sideways = [i for i, command in enumerate(self.commands) if command.linear.y]
        if rospy.get_param("~shot") == "orbit":
            during = self.commands[sideways[0]:sideways[-1] + 1]
            self.assertEqual(sum(map(is_stop, during)), 0)  # nothing else drives the base during the shot
            self.assertAlmostEqual(len(during), 20 * self.seconds, delta=5)
            self.assertAlmostEqual(self.distance(), self.radius, delta=0.1)
            self.assertAlmostEqual(swept, self.speed * self.seconds / self.radius, delta=0.1)
        else:
            self.assertEqual(sideways, [])
            self.assertAlmostEqual(self.distance(), 2.06, delta=0.12)

        # The arm moves smoothly and comes back, and the wrist follows the shoulder and the elbow.
        wrist = [p[1] + p[2] + p[3] for p in self.arm]
        self.assertAlmostEqual(min(wrist), 0.2, places=6)
        self.assertAlmostEqual(max(wrist), 0.2, places=6)
        shoulder = [p[1] for p in self.arm]
        self.assertGreater(max(shoulder), -0.5)
        self.assertAlmostEqual(shoulder[-1], -0.65, places=6)
        self.assertLess(max(abs(b - a) for a, b in zip(shoulder, shoulder[1:])), 0.01)

    def test_3_any_other_mode_ends_the_shot(self):
        self.mode_pub.publish(SHOOT)
        rospy.sleep(4.0)
        self.mode_pub.publish(FOLLOW)
        rospy.sleep(0.5)
        self.setUp()
        rospy.sleep(self.seconds)
        self.assertGreater(len(self.commands), 0)
        self.assertFalse(any(command.linear.y for command in self.commands))
        self.assertAlmostEqual(self.arm[-1][1], -0.65, places=6)
        self.assertNotIn(FOLLOW, self.modes)  # the node leaves the mode alone


if __name__ == "__main__":
    rostest.rosrun("bodyreader", "test_shot", ShotTest)
