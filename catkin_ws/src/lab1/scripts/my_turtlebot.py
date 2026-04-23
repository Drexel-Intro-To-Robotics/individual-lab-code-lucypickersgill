#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# Author:       Lucy Pickersgill
# Course:       ME571 - Introduction to Robotics Technology
# Date:         April 23, 2026
# Version:      1.0
# Description:  ROS node to control a TurtleBot3. 
#               Supports driving straight, rotating, spinning wheels, stopping, driving in a circle,
#               navigating to a pose, and executing command-based behaviours
#               (circle, square, and random dance) via ROS topics.
# -----------------------------------------------------------------------------

import math
import random
import rospy
from geometry_msgs.msg import Twist, Pose, Quaternion
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from std_msgs.msg import Float32, Bool

class myTurtle():
    
    def __init__(self) -> None:
        """
        Initialises the TurtleBot3 ROS node, publishers, subscribers,
        and internal state variables.

        :param: None
        :return: None
        """
        
        rospy.init_node('my_turtle', anonymous=True)

        # current position
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # turtlebot3 waffle dimensions
        self.wheel_radius = 0.033
        self.wheel_base   = 0.160

        # how close is close enough
        self.dist_tolerance  = 0.02
        self.angle_tolerance = 0.02

        # default drive speed
        self.linear_vel  = 0.2   # m/s
        self.angular_vel = 0.5   # rad/s

        # store latest odom message
        self.latest_odom = None

        # pub to drive, sub to know where we are
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        # subscriber just saves the message
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.store_odom)

        # timer triggers odom processing at 10hz
        rospy.Timer(rospy.Duration(0.1), self.odom_cb)

        self.rate = rospy.Rate(10)

        # subscribers for each task
        rospy.Subscriber('/circle', Float32, self.circle_cb)
        rospy.Subscriber('/square', Float32, self.square_cb)
        rospy.Subscriber('/dance', Bool, self.dance_cb)
        rospy.Subscriber('/goal_pose', Pose, self.navigating_to_pose)

        # wait until we have a position before doing anything
        rospy.loginfo("Waiting for odom...")
        rospy.wait_for_message('/odom', Odometry)
        rospy.loginfo("Waffle is ready!")

    def navigating_to_pose(self, pose_msg: Pose) -> None:
        """
        Navigates the TurtleBot3 to the specified pose message (pose_msg)
        containing position (x, y coordinates) and orientation (theta in radians).

        :param pose_msg: Pose message containing goal position and orientation
        :return: None
        """

        # extract data from goal
        goal_x = pose_msg.position.x
        goal_y = pose_msg.position.y

        quat = pose_msg.orientation
        goal_yaw = self.convert_to_euler(quat)

        dx = goal_x - self.x
        dy = goal_y - self.y

        angle_to_goal = math.atan2(dy, dx)

        # face the goal
        self.rotating(angle_to_goal - self.theta)

        # drive straight
        distance = math.sqrt(dx**2 + dy**2)
        self.driving_straight(distance)

        # spin to match goal orientation
        self.rotating(goal_yaw - self.theta)

        rospy.loginfo("nav_to_pose is complete!")

    def store_odom(self, msg) -> None:
        """
        Subscriber callback that stores the latest odometry message for later processing.

        :param msg: Odometry message from /odom topic
        :return: None
        """

        # just save it for the timer to process
        self.latest_odom = msg

    def odom_cb(self, event) -> None:
        """
        Timer callback function to process the incoming odometry message (odom msg).
        This function is triggered on a timer set using rospy.

        Updates the robot's internal state (x, y, theta) using the latest odometry.

        :param event: rospy Timer event 
        :return: None
        """

        # timer triggered this, process the latest saved odom
        if self.latest_odom is None:
            return

        self.x = self.latest_odom.pose.pose.position.x
        self.y = self.latest_odom.pose.pose.position.y
        self.theta = self.convert_to_euler(self.latest_odom.pose.pose.orientation)

    def stopping(self) -> None:
        """
        Halts all movement of the TurtleBot3.

        :param: None
        :return: None
        """

        # empty twist = all zeros = stop
        self.cmd_pub.publish(Twist())

    def driving_straight(self, distance: float) -> None:
        """
        Moves the TurtleBot3 in a straight line for the given distance (in meters).

        :param distance: Distance to travel in meters
        :return: None
        """

        # check if already there
        if distance < self.dist_tolerance:
            return

        # time to drive at our set speed
        time = distance / self.linear_vel

        rospy.loginfo(f"Driving straight {distance:.2f} m")
        self.spinning_wheels(time)
        self.stopping()

    def spinning_wheels(self, duration: float) -> None:
        """
        Spins the TurtleBot3's wheels for the given duration (in seconds).

        :param duration: Time to spin the wheels in seconds
        :return: None
        """

        # both wheels same speed = straight line
        cmd = Twist()
        cmd.linear.x = self.linear_vel

        # publish for the duration
        start = rospy.Time.now()
        while (rospy.Time.now() - start).to_sec() < duration and not rospy.is_shutdown():
            self.cmd_pub.publish(cmd)
            self.rate.sleep()

    def rotating(self, angle: float) -> None:
        """
        Rotates the TurtleBot3 by the specified angle (in radians).

        :param angle: Angle to rotate in radians
        :return: None
        """

        angle = self._normalise_angle(angle)

        # not worth rotating for tiny angles
        if abs(angle) < self.angle_tolerance:
            return

        rospy.loginfo(f"Rotating {math.degrees(angle):.1f}°")

        target_yaw = self._normalise_angle(self.theta + angle)

        kp = 1.5
        max_omega = 1.0

        # keep correcting until we hit the target
        while not rospy.is_shutdown():
            error = self._normalise_angle(target_yaw - self.theta)

            if abs(error) < self.angle_tolerance:
                break

            # proportional control, clamped so we don't spin too fast
            omega = max(-max_omega, min(max_omega, kp * error))

            cmd = Twist()
            cmd.angular.z = omega
            self.cmd_pub.publish(cmd)

            self.rate.sleep()
        self.stopping()

    def drive_circle(self, radius: float) -> None:
        """
        Moves the TurtleBot3 in a circle with a given radius (in meters).

        :param radius: Radius of the circle in meters
        :return: None
        """

        # inner wheel slower, outer wheel faster
        omega_body = self.linear_vel / radius

        cmd = Twist()
        cmd.linear.x  = self.linear_vel
        cmd.angular.z = omega_body

        # drive one full circle
        circumference = 2 * math.pi * radius
        duration = circumference / self.linear_vel

        start = rospy.Time.now()
        while (rospy.Time.now() - start).to_sec() < duration and not rospy.is_shutdown():
            self.cmd_pub.publish(cmd)
            self.rate.sleep()
        self.stopping()

    def circle_cb(self, msg: Float32) -> None:
        """
        Subscriber callback function that commands the TurtleBot3 to drive in a circle.

        :param msg: Float32 message containing the desired radius (in meters)
        :return: None
        """

        rospy.loginfo(f"Waffle is driving a circle with radius {msg.data:.2f} m!")
        self.drive_circle(msg.data)
        rospy.loginfo("Circle is complete!")


    def square_cb(self, msg: Float32) -> None:
        """
        Subscriber callback function that commands the TurtleBot3 to drive in a square.

        The robot drives straight for the given side length and rotates 90 degrees,
        repeating this process four times.

        :param msg: Float32 message containing the side length (in meters)
        :return: None
        """

        rospy.loginfo(f"Waffle is driving a square with sides {msg.data:.2f} m!")
        for _ in range(4):
            self.driving_straight(msg.data)
            self.rotating(math.pi / 2)
        self.stopping()
        rospy.loginfo("Square is complete!")

    def dance_cb(self, msg: Bool) -> None:
        """
        Subscriber callback function that commands the TurtleBot3 to perform a random motion sequence.

        When triggered, the robot executes a series of random straight motions and rotations.

        :param msg: Bool message indicating whether to start the dance
        :return: None
        """

        if msg.data:
            rospy.loginfo("Waffle has started dancing!")
            for _ in range(8):
                self.driving_straight(random.uniform(0.1, 0.5))
                self.rotating(random.uniform(-math.pi, math.pi))
            self.stopping()
            rospy.loginfo("Dance is complete")

    def convert_to_euler(self, quat) -> float:
        """
        Converts a quaternion orientation into a yaw angle (theta in radians).

        :param quat: Quaternion representing orientation
        :return: Yaw angle in radians
        """

        q = [quat.x, quat.y, quat.z, quat.w]
        _, _, yaw = euler_from_quaternion(q)
        return yaw

    @staticmethod
    def _normalise_angle(angle: float) -> float:
        """
        Normalises an angle to the range [-pi, pi].

        :param angle: Input angle in radians
        :return: Normalised angle in radians
        """

        while angle >  math.pi: angle -= 2 * math.pi
        while angle < -math.pi: angle += 2 * math.pi
        return angle


def main():
    """
    Initialises the TurtleBot3 node and starts listening for incoming commands.

    :param: None
    :return: None
    """

    waffle = myTurtle()
    # wait for commands to come in
    rospy.loginfo("Listening for goals on /goal_pose...")
    rospy.loginfo("Listening for commands on /circle...")
    rospy.loginfo("Listening for commands on /square...")
    rospy.loginfo("Listening for commands on /dance...")
    rospy.spin()


if __name__ == '__main__':
    main()