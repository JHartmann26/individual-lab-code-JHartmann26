#!/usr/bin/env python3

import math
import threading

import rospy
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion


class myTurtle:
    def __init__(self) -> None:
        """Create the Lab 1 TurtleBot controller node."""
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_cb)
        self.goal_sub = rospy.Subscriber(
            "/move_base_simple/goal", PoseStamped, self.nav_to_pose
        )
        self.pose_sub = rospy.Subscriber("/lab1/pose", Pose, self.nav_to_pose)
        self.command_sub = rospy.Subscriber("/lab1/command", String, self.command_cb)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_odom = None

        self.wheel_base = rospy.get_param("~wheel_base", 0.287)
        self.linear_speed = rospy.get_param("~linear_speed", 0.15)
        self.angular_speed = rospy.get_param("~angular_speed", 0.5)
        self.control_rate_hz = rospy.get_param("~control_rate", 20)

        self.command_lock = threading.Lock()
        self.cancel_action = threading.Event()

        rospy.on_shutdown(self.shutdown)
        rospy.loginfo("lab1 my_turtlebot node ready")
        rospy.loginfo("Commands: circle, square, straight, rotate, spin, dance, stop")
        rospy.loginfo("Example: rostopic pub /lab1/command std_msgs/String \"data: 'circle:0.5'\" -1")
        rospy.loginfo("RViz goals: publish PoseStamped to /move_base_simple/goal")
        rospy.loginfo("Pose goals: publish geometry_msgs/Pose to /lab1/pose")

    def odom_cb(self, msg: Odometry) -> None:
        """Update the internal pose estimate from /odom."""
        self.last_odom = msg
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.theta = self.convert_to_euler(msg.pose.pose.orientation)

    def shutdown(self) -> None:
        """Stop any running command when ROS shuts down."""
        self.cancel_action.set()
        self.stop()

    def stop(self) -> None:
        """Halt all robot motion."""
        self.cmd_pub.publish(Twist())

    def wait_for_odom(self) -> None:
        """Block until odometry has been received."""
        while not rospy.is_shutdown() and self.last_odom is None:
            rospy.sleep(0.05)

    def publish_twist(self, linear_x: float = 0.0, angular_z: float = 0.0) -> None:
        twist = Twist()
        twist.linear.x = linear_x
        twist.angular.z = angular_z
        self.cmd_pub.publish(twist)

    def keep_running(self) -> bool:
        return not rospy.is_shutdown() and not self.cancel_action.is_set()

    def drive_straight(self, dist: float, vel: float = None) -> None:
        """Drive in a straight line for a specified distance in meters."""
        self.wait_for_odom()
        vel = self.linear_speed if vel is None else abs(vel)
        direction = 1.0 if dist >= 0.0 else -1.0
        start_x = self.x
        start_y = self.y
        rate = rospy.Rate(self.control_rate_hz)

        while self.keep_running():
            travelled = math.hypot(self.x - start_x, self.y - start_y)
            if travelled >= abs(dist):
                break
            self.publish_twist(direction * vel, 0.0)
            rate.sleep()

        self.stop()

    def spin_wheels(self, u1: float = None, u2: float = None, duration: float = None) -> None:
        """
        Spin the differential-drive wheels for a fixed duration.

        u1 and u2 are left and right wheel linear speeds in m/s. If only a
        duration is provided through the command interface, defaults are used
        that make the TurtleBot rotate in place.
        """
        if duration is None:
            duration = 1.0
        if u1 is None:
            u1 = -self.linear_speed
        if u2 is None:
            u2 = self.linear_speed

        linear = 0.5 * (u1 + u2)
        angular = (u2 - u1) / self.wheel_base
        end_time = rospy.Time.now() + rospy.Duration.from_sec(max(0.0, duration))
        rate = rospy.Rate(self.control_rate_hz)

        while self.keep_running() and rospy.Time.now() < end_time:
            self.publish_twist(linear, angular)
            rate.sleep()

        self.stop()

    def rotate(self, angle: float) -> None:
        """Rotate in place by a target angle in radians."""
        self.wait_for_odom()
        direction = 1.0 if angle >= 0.0 else -1.0
        target = abs(angle)
        turned = 0.0
        previous_theta = self.theta
        rate = rospy.Rate(self.control_rate_hz)

        while self.keep_running():
            delta = self.shortest_angular_distance(previous_theta, self.theta)
            turned += abs(delta)
            previous_theta = self.theta
            remaining = target - turned
            if remaining <= 0.02:
                break

            speed = min(self.angular_speed, max(0.15, remaining))
            self.publish_twist(0.0, direction * speed)
            rate.sleep()

        self.stop()

    def nav_to_pose(self, goal) -> None:
        # type: (PoseStamped) -> None
        """Navigate to a pose using turn-drive-turn motion."""
        self.start_action(self._nav_to_pose_impl, goal)

    def _nav_to_pose_impl(self, goal) -> None:
        self.wait_for_odom()

        if isinstance(goal, PoseStamped):
            target_pose = goal.pose
        elif isinstance(goal, Pose):
            target_pose = goal
        else:
            rospy.logwarn("Unsupported goal type: %s", type(goal))
            return

        dx = target_pose.position.x - self.x
        dy = target_pose.position.y - self.y
        heading = math.atan2(dy, dx)
        distance = math.hypot(dx, dy)

        self.rotate(self.shortest_angular_distance(self.theta, heading))
        if self.keep_running():
            self.drive_straight(distance, self.linear_speed)

        if self.keep_running():
            target_theta = self.convert_to_euler(target_pose.orientation)
            self.rotate(self.shortest_angular_distance(self.theta, target_theta))

    def drive_circle(self, radius: float) -> None:
        """Drive one full circle with the requested radius in meters."""
        radius = abs(radius)
        if radius < 1e-3:
            rospy.logwarn("Radius must be greater than zero")
            return

        linear = self.linear_speed
        angular = linear / radius
        duration = (2.0 * math.pi * radius) / linear
        end_time = rospy.Time.now() + rospy.Duration.from_sec(duration)
        rate = rospy.Rate(self.control_rate_hz)

        while self.keep_running() and rospy.Time.now() < end_time:
            self.publish_twist(linear, angular)
            rate.sleep()

        self.stop()

    def drive_square(self, side_length: float) -> None:
        """Drive a square path using four straight segments and 90 degree turns."""
        for _ in range(4):
            if not self.keep_running():
                break
            self.drive_straight(side_length, self.linear_speed)
            rospy.sleep(0.2)
            if not self.keep_running():
                break
            self.rotate(math.pi / 2.0)
            rospy.sleep(0.2)

        self.stop()

    def random_dance(self, moves: int = 8) -> None:
        """Perform a repeatable but varied motion sequence for recording data."""
        sequence = [
            ("straight", 0.25),
            ("rotate", math.pi / 2.0),
            ("straight", -0.15),
            ("rotate", -math.pi / 3.0),
            ("circle", 0.35),
            ("rotate", math.pi),
            ("straight", 0.20),
            ("rotate", -math.pi / 2.0),
        ]

        for motion, value in sequence[:moves]:
            if not self.keep_running():
                return
            if motion == "straight":
                self.drive_straight(value, self.linear_speed)
            elif motion == "rotate":
                self.rotate(value)
            elif motion == "circle":
                self.drive_circle(value)
            rospy.sleep(0.2)

        self.stop()

    def command_cb(self, msg: String) -> None:
        """Run convenience commands from the terminal."""
        raw = msg.data.strip().lower()
        if not raw:
            return

        parts = [part.strip() for part in raw.split(":", 1)]
        command = parts[0]
        arg = parts[1] if len(parts) > 1 else ""

        try:
            if command == "stop":
                self.cancel_action.set()
                self.stop()
                return

            if command == "circle":
                radius = float(arg) if arg else 0.5
                self.start_action(self.drive_circle, radius)
            elif command == "square":
                side = float(arg) if arg else 0.5
                self.start_action(self.drive_square, side)
            elif command == "straight":
                distance = float(arg) if arg else 0.5
                self.start_action(self.drive_straight, distance, self.linear_speed)
            elif command == "rotate":
                angle = float(arg) if arg else math.pi / 2.0
                self.start_action(self.rotate, angle)
            elif command == "dance":
                self.start_action(self.random_dance)
            elif command == "spin":
                values = [value.strip() for value in arg.split(",")] if arg else []
                if not values:
                    self.start_action(self.spin_wheels, None, None, 1.0)
                elif len(values) == 1:
                    self.start_action(self.spin_wheels, None, None, float(values[0]))
                elif len(values) == 3:
                    self.start_action(
                        self.spin_wheels,
                        float(values[0]),
                        float(values[1]),
                        float(values[2]),
                    )
                else:
                    rospy.logwarn("Use spin, spin:duration, or spin:left_speed,right_speed,duration")
            else:
                rospy.logwarn("Unknown command: %s", raw)
        except ValueError:
            rospy.logwarn("Could not parse command argument: %s", raw)

    def start_action(self, callback, *args) -> None:
        if self.command_lock.locked():
            rospy.logwarn("Robot is busy, publish 'stop' before starting a new action")
            return

        self.cancel_action.clear()
        worker = threading.Thread(target=self._run_action, args=(callback, args))
        worker.daemon = True
        worker.start()

    def _run_action(self, callback, args) -> None:
        with self.command_lock:
            try:
                callback(*args)
            finally:
                self.stop()

    @staticmethod
    def shortest_angular_distance(from_angle: float, to_angle: float) -> float:
        return math.atan2(math.sin(to_angle - from_angle), math.cos(to_angle - from_angle))

    def convert_to_euler(self, quat: Quaternion) -> float:
        """Convert a quaternion to yaw in radians."""
        _, _, yaw = euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])
        return yaw


def main():
    rospy.init_node("my_turtlebot")
    myTurtle()
    rospy.spin()


if __name__ == "__main__":
    main()
