#!/usr/bin/env python3
"""Stands in for the robot, the room and the person, so the node can run without hardware.

The base moves exactly as /cmd_vel says and the person stands still. The script publishes what the node
gets on the real robot: the map, the robot's position (tf) and the person seen by the body tracker.
"""
import math
import threading

import rospy
import tf2_ros
from bodyreader.msg import bodyposture
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid

CAMERA_FORWARD, CAMERA_UP = 0.06, 0.49  # camera_link seen from base_footprint, as on the robot
HALF_VIEW = math.radians(30)  # the camera sees about 60 degrees
CELL = 0.05  # metres per map cell


def transform(parent, child, x, y, z=0.0, heading=0.0):
    t = TransformStamped()
    t.header.stamp = rospy.Time.now()
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.z, t.transform.rotation.w = math.sin(heading / 2), math.cos(heading / 2)
    return t


def draw_map(width, length):
    """An empty room around (0, 0): free inside, a 10 cm wall, unknown outside."""
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = CELL
    grid.info.width, grid.info.height = int(width / CELL) + 20, int(length / CELL) + 20
    grid.info.origin.position.x = -grid.info.width * CELL / 2
    grid.info.origin.position.y = -grid.info.height * CELL / 2
    grid.info.origin.orientation.w = 1
    for row in range(grid.info.height):
        for column in range(grid.info.width):
            x = grid.info.origin.position.x + (column + 0.5) * CELL
            y = grid.info.origin.position.y + (row + 0.5) * CELL
            outside = max(abs(x) - width / 2, abs(y) - length / 2)
            grid.data.append(0 if outside < 0 else 100 if outside < 0.1 else -1)
    return grid


class SimulatedRoom:
    def __init__(self):
        width, length = rospy.get_param("~room", [9.0, 9.0])
        self.x, self.y, self.heading = rospy.get_param("~robot", [-3.0, 0.0, 0.0])
        self.person_x, self.person_y = rospy.get_param("~person", [0.0, 0.0])
        self.velocity = Twist()
        self.moved = rospy.Time.now()
        self.lock = threading.Lock()

        self.tf = tf2_ros.TransformBroadcaster()
        self.static_tf = tf2_ros.StaticTransformBroadcaster()
        self.static_tf.sendTransform(transform("base_footprint", "camera_link", CAMERA_FORWARD, 0, CAMERA_UP))
        self.map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=1, latch=True)
        self.map_pub.publish(draw_map(width, length))
        self.person_pub = rospy.Publisher("/body_posture", bodyposture, queue_size=1)
        rospy.Subscriber("/cmd_vel", Twist, self.on_velocity)
        rospy.Timer(rospy.Duration(1 / 30), self.publish)

    def move(self):
        """Moves the base at the last commanded speed up to now."""
        now = rospy.Time.now()
        dt = (now - self.moved).to_sec()
        self.moved = now
        v, c, s = self.velocity, math.cos(self.heading), math.sin(self.heading)
        self.x += dt * (v.linear.x * c - v.linear.y * s)
        self.y += dt * (v.linear.x * s + v.linear.y * c)
        self.heading += dt * v.angular.z

    def on_velocity(self, velocity):
        with self.lock:
            self.move()
            self.velocity = velocity

    def publish(self, _event):
        with self.lock:
            self.move()
            x, y, heading = self.x, self.y, self.heading
        self.tf.sendTransform(transform("map", "base_footprint", x, y, heading=heading))

        # Where the person is, seen from the camera.
        dx, dy = self.person_x - x, self.person_y - y
        forward = dx * math.cos(heading) + dy * math.sin(heading) - CAMERA_FORWARD
        left = -dx * math.sin(heading) + dy * math.cos(heading)

        seen = bodyposture()
        if forward > 0.6 and abs(math.atan2(left, forward)) < HALF_VIEW:
            seen.lock_status = 2
            seen.CenterOfMass_X = 1000 * left  # the tracker counts in mm, and its x axis grows to the robot's left
            seen.CenterOfMass_Z = 1000 * forward
        self.person_pub.publish(seen)


if __name__ == "__main__":
    rospy.init_node("simulated_room")
    SimulatedRoom()
    rospy.spin()
