#!/usr/bin/env python3
"""Create Lab 1 plots directly from rosbag files.

Usage:
    source /opt/ros/noetic/setup.bash
    python3 tools/plot_lab1_bags.py deliverables/bags/*.bag
"""

import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import rosbag
from tf.transformations import euler_from_quaternion


TOPICS = ["/imu", "/odom", "/cmd_vel"]


def rel_time(stamp, start):
    return stamp.to_sec() - start.to_sec()


def collect_bag(path):
    data = {
        "odom_t": [],
        "odom_x": [],
        "odom_y": [],
        "odom_yaw": [],
        "cmd_t": [],
        "cmd_linear": [],
        "cmd_angular": [],
        "imu_t": [],
        "imu_avx": [],
        "imu_avy": [],
        "imu_avz": [],
        "imu_lax": [],
        "imu_lay": [],
        "imu_laz": [],
    }

    with rosbag.Bag(str(path)) as bag:
        start = bag.get_start_time()
        start_time = None
        for topic, msg, stamp in bag.read_messages(topics=TOPICS):
            if start_time is None:
                start_time = stamp
            t = rel_time(stamp, start_time)

            if topic == "/odom":
                quat = msg.pose.pose.orientation
                _, _, yaw = euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])
                data["odom_t"].append(t)
                data["odom_x"].append(msg.pose.pose.position.x)
                data["odom_y"].append(msg.pose.pose.position.y)
                data["odom_yaw"].append(yaw)
            elif topic == "/cmd_vel":
                data["cmd_t"].append(t)
                data["cmd_linear"].append(msg.linear.x)
                data["cmd_angular"].append(msg.angular.z)
            elif topic == "/imu":
                data["imu_t"].append(t)
                data["imu_avx"].append(msg.angular_velocity.x)
                data["imu_avy"].append(msg.angular_velocity.y)
                data["imu_avz"].append(msg.angular_velocity.z)
                data["imu_lax"].append(msg.linear_acceleration.x)
                data["imu_lay"].append(msg.linear_acceleration.y)
                data["imu_laz"].append(msg.linear_acceleration.z)

    return data


def save_or_close(fig, output_path):
    fig.tight_layout()
    fig.savefig(output_path, dpi=160)
    plt.close(fig)
    print(output_path)


def plot_bag(path, output_dir):
    data = collect_bag(path)
    stem = path.stem
    output_dir.mkdir(parents=True, exist_ok=True)

    if data["odom_t"]:
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.plot(data["odom_x"], data["odom_y"], linewidth=2)
        ax.set_title(f"{stem}: odometry path")
        ax.set_xlabel("x position (m)")
        ax.set_ylabel("y position (m)")
        ax.axis("equal")
        ax.grid(True)
        save_or_close(fig, output_dir / f"{stem}_odom_path.png")

        fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        axes[0].plot(data["odom_t"], data["odom_x"], label="x")
        axes[1].plot(data["odom_t"], data["odom_y"], label="y", color="tab:orange")
        axes[2].plot(data["odom_t"], data["odom_yaw"], label="yaw", color="tab:green")
        axes[0].set_ylabel("x (m)")
        axes[1].set_ylabel("y (m)")
        axes[2].set_ylabel("yaw (rad)")
        axes[2].set_xlabel("time (s)")
        for axis in axes:
            axis.grid(True)
            axis.legend(loc="best")
        fig.suptitle(f"{stem}: odometry vs time")
        save_or_close(fig, output_dir / f"{stem}_odom_time.png")
    else:
        print(f"{path}: no /odom messages found")

    if data["cmd_t"]:
        fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        axes[0].plot(data["cmd_t"], data["cmd_linear"], label="linear.x")
        axes[1].plot(data["cmd_t"], data["cmd_angular"], label="angular.z", color="tab:red")
        axes[0].set_ylabel("linear velocity (m/s)")
        axes[1].set_ylabel("angular velocity (rad/s)")
        axes[1].set_xlabel("time (s)")
        for axis in axes:
            axis.grid(True)
            axis.legend(loc="best")
        fig.suptitle(f"{stem}: commanded velocity")
        save_or_close(fig, output_dir / f"{stem}_cmd_vel.png")
    else:
        print(f"{path}: no /cmd_vel messages found")

    if data["imu_t"]:
        fig, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
        axes[0].plot(data["imu_t"], data["imu_avx"], label="angular x")
        axes[0].plot(data["imu_t"], data["imu_avy"], label="angular y")
        axes[0].plot(data["imu_t"], data["imu_avz"], label="angular z")
        axes[1].plot(data["imu_t"], data["imu_lax"], label="linear x")
        axes[1].plot(data["imu_t"], data["imu_lay"], label="linear y")
        axes[1].plot(data["imu_t"], data["imu_laz"], label="linear z")
        axes[0].set_ylabel("angular velocity (rad/s)")
        axes[1].set_ylabel("linear acceleration (m/s^2)")
        axes[1].set_xlabel("time (s)")
        for axis in axes:
            axis.grid(True)
            axis.legend(loc="best")
        fig.suptitle(f"{stem}: IMU")
        save_or_close(fig, output_dir / f"{stem}_imu.png")
    else:
        print(f"{path}: no /imu messages found")


def main():
    if len(sys.argv) < 2:
        print("Usage: plot_lab1_bags.py BAG [BAG ...]")
        return 2

    output_dir = Path("deliverables/plots")
    for arg in sys.argv[1:]:
        plot_bag(Path(arg), output_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
