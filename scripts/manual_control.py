#!/usr/bin/env python3
"""Moves the base and the arm from the keyboard, to check that both respond. Do not run it next to the main node."""
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

HELP = """w/s      forward / back          a/d   left / right          q/e   turn left / right
Enter    stop the base           1 0.5  move joint 1 to 0.5 rad (joints 1 to 6)
home     arm to its start pose   quit   stop the base and leave"""

# Forward and left in m/s, turn in rad/s.
MOVES = {
    "w": (0.2, 0, 0),
    "s": (-0.2, 0, 0),
    "a": (0, 0.2, 0),
    "d": (0, -0.2, 0),
    "q": (0, 0, 0.5),
    "e": (0, 0, -0.5),
    "": (0, 0, 0),
}
HOME = [0.0, 0.0, 0.0, 1.57, 0.0, 0.0]


class ManualControl:
    def __init__(self):
        self.base = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.arm = rospy.Publisher("/arm_teleop", JointState, queue_size=1)
        self.joints = list(HOME)

    def drive(self, forward, left, turn):
        velocity = Twist()
        velocity.linear.x, velocity.linear.y, velocity.angular.z = forward, left, turn
        self.base.publish(velocity)

    def move_arm(self):
        command = JointState()
        command.header.stamp = rospy.Time.now()
        command.name = ["joint%d" % (i + 1) for i in range(6)]
        command.position = self.joints
        command.velocity = command.effort = [0.0] * 6
        self.arm.publish(command)

    def handle(self, line):
        """Carries out one line of input. Returns False if it makes no sense."""
        words = line.split()
        if line in MOVES:
            self.drive(*MOVES[line])
        elif line == "home":
            self.joints = list(HOME)
            self.move_arm()
        elif len(words) == 2 and words[0] in ("1", "2", "3", "4", "5", "6"):
            try:
                self.joints[int(words[0]) - 1] = float(words[1])
            except ValueError:
                return False
            self.move_arm()
        else:
            return False
        return True

    def run(self):
        print(HELP)
        try:
            while not rospy.is_shutdown():
                line = input("> ").strip().lower()
                if line == "quit":
                    break
                if not self.handle(line):
                    print(HELP)
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            self.drive(0, 0, 0)
            rospy.sleep(0.2)  # gives the stop time to leave


if __name__ == "__main__":
    rospy.init_node("manual_control", anonymous=True, disable_signals=True)
    ManualControl().run()
