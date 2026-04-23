#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# Author:       Lucy Pickersgill
# Course:       ME571 - Introduction to Robotics Technology
# Date:         April 23rd, 2026
# Version:      1.0
# Description:  Converts rosbag files to CSV and plots IMU, odometry, 
#               and velocity data for each task.
# -----------------------------------------------------------------------------

import bagpy
from bagpy import bagreader
import pandas as pd
import matplotlib.pyplot as plt


def plot_bag(bag_file, task_name, topics):
    """
    Reads a bag file, converts topics to CSV, and plots the data.

    :param bag_file: path to the bag file
    :param task_name: name of the task for plot titles
    :param topics: list of topics to read
    :return: None
    """
    
    print(f"Processing {bag_file}...")
    b = bagreader(bag_file)

    # read all topics into dataframes
    data = {}
    for topic in topics:
        try:
            csv = b.message_by_topic(topic)
            data[topic] = pd.read_csv(csv)
        except Exception as e:
            print(f"Could not read {topic}: {e}")

    # plot odom path
    if '/odom' in data:
        odom = data['/odom']
        plt.figure()
        plt.plot(odom['pose.pose.position.x'].to_numpy(), odom['pose.pose.position.y'].to_numpy())
        plt.title(f'{task_name} - Robot Path')
        plt.xlabel('x (m)')
        plt.ylabel('y (m)')
        plt.axis('equal')
        plt.savefig(f'{task_name}_path.png')
        plt.show()

    # plot imu angular velocity
    if '/imu' in data:
        imu = data['/imu']
        plt.figure()
        plt.plot(imu['header.stamp.secs'].to_numpy(), imu['angular_velocity.z'].to_numpy())
        plt.title(f'{task_name} - IMU Angular Velocity')
        plt.xlabel('time (s)')
        plt.ylabel('angular velocity (rad/s)')
        plt.savefig(f'{task_name}_imu.png')
        plt.show()

    # plot cmd_vel if available
    if '/cmd_vel' in data:
        vel = data['/cmd_vel']
        plt.figure()
        plt.plot(vel['Time'].to_numpy(), vel['linear.x'].to_numpy(), label='linear')
        plt.plot(vel['Time'].to_numpy(), vel['angular.z'].to_numpy(), label='angular')
        plt.title(f'{task_name} - Velocity')
        plt.xlabel('time (s)')
        plt.ylabel('velocity')
        plt.legend()
        plt.savefig(f'{task_name}_velocity.png')
        plt.show()


# task 5 - circle (imu and odom only)
plot_bag('bags/circle.bag', 'Circle', ['/imu', '/odom'])

# task 6 - square (imu, odom, velocity)
plot_bag('bags/square.bag', 'Square', ['/imu', '/odom', '/cmd_vel'])

# task 7 - nav goal (imu, odom, velocity)
plot_bag('bags/navgoal.bag', 'NavGoal', ['/imu', '/odom', '/cmd_vel'])

# task 8 - dance (imu, odom, velocity)
plot_bag('bags/dance.bag', 'Dance', ['/imu', '/odom', '/cmd_vel'])