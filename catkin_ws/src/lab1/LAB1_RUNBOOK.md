# ME571 Lab 1 Runbook

This package implements the required TurtleBot3 Waffle ROS node in `scripts/my_turtlebot.py`.

## Build

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
chmod +x src/lab1/scripts/my_turtlebot.py
```

## Start Gazebo and the Lab Node

In terminal 1:

```bash
export TURTLEBOT3_MODEL=waffle
roslaunch turtlebot3_gazebo turtlebot3_empty_world.launch
```

In terminal 2:

```bash
cd ~/catkin_ws
source devel/setup.bash
roslaunch lab1 my_turtlebot.launch
```

## Command the Robot

```bash
rostopic pub /lab1/command std_msgs/String "data: 'circle:0.5'" -1
rostopic pub /lab1/command std_msgs/String "data: 'square:0.5'" -1
rostopic pub /lab1/command std_msgs/String "data: 'dance'" -1
rostopic pub /lab1/command std_msgs/String "data: 'spin:2.0'" -1
rostopic pub /lab1/command std_msgs/String "data: 'stop'" -1
```

To publish a pose goal from the command line:

```bash
rostopic pub /lab1/pose geometry_msgs/Pose "{position: {x: 1.0, y: 0.5, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.7071, w: 0.7071}}" -1
```

RViz "2D Nav Goal" also works because the node subscribes to `/move_base_simple/goal`.

## Record Bags

Record the required topics while each motion runs:

```bash
rosbag record -O circle.bag /imu /odom /cmd_vel
rosbag record -O square.bag /imu /odom /cmd_vel
rosbag record -O nav_goal.bag /imu /odom /cmd_vel
rosbag record -O dance.bag /imu /odom /cmd_vel
```

If your simulation publishes IMU under a namespaced topic, check with:

```bash
rostopic list | grep imu
```

## Node and Topic Graph

Run this while Gazebo and the node are active:

```bash
rqt_graph
```

Save a screenshot for the lab report.

## Convert Bags to CSV

Install and use `bagpy` in the course container if it is available:

```bash
pip3 install bagpy
python3 -m bagpy bagreader circle.bag
```

You can also use ROS command-line CSV output:

```bash
rostopic echo -b circle.bag -p /odom > circle_odom.csv
rostopic echo -b circle.bag -p /cmd_vel > circle_cmd_vel.csv
rostopic echo -b circle.bag -p /imu > circle_imu.csv
```

## Discussion Notes

For straight motion, odom position should change mostly along the robot heading, with small orientation changes. For rotations and spin motions, odom yaw and IMU angular velocity should change while x/y position remains nearly constant. For a circle, odom x/y trace a loop and IMU angular velocity stays mostly steady. In simulation these signals are cleaner than a real robot, but small drift and controller overshoot can still appear. Navigation uses odometry to estimate the current pose and command turn-drive-turn corrections, while IMU angular velocity helps describe the robot's rotational motion.
