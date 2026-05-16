# Lab 1 Report Draft

## Correctness and Functionality of Implemented Functions

The TurtleBot3 controller node implements the required motion functions for Lab 1. The `drive_straight(distance)` function commands forward or backward linear velocity until odometry indicates that the requested distance has been traveled. The `rotate(angle)` function commands angular velocity until the robot reaches the requested change in yaw. The `spin_wheels(...)` function converts left and right wheel speeds into linear and angular velocity commands for the differential-drive robot. The `stop()` function publishes a zero `Twist` message to halt the robot.

The node also implements higher-level behaviors. `drive_circle(radius)` commands a constant linear velocity and angular velocity based on `angular = linear / radius`, producing circular motion. `drive_square(side_length)` combines four straight segments with four approximately 90 degree rotations. `nav_to_pose(pose)` uses a turn-drive-turn strategy: first rotate toward the target position, then drive to the target x/y location, then rotate to the final pose orientation. A random dance routine combines straight, rotating, and circular motions.

## ROS Integration and Best Practices

The node follows the standard ROS publisher/subscriber pattern. It publishes velocity commands to `/cmd_vel` using `geometry_msgs/Twist`, subscribes to `/odom` using `nav_msgs/Odometry`, and converts odometry orientation from quaternion form into yaw. It also subscribes to `/move_base_simple/goal` for RViz pose goals and `/lab1/command` for convenient terminal commands.

The implementation uses ROS parameters for settings such as linear speed, angular speed, wheel base, and control rate. It uses `rospy.Rate` to control loop timing and publishes a zero velocity command when each action finishes or when the node shuts down. This prevents the robot from continuing to move after a command completes.

## Syllabus and Lab Guidelines

The lab was completed using the provided ROS Noetic/TurtleBot3 workspace and Gazebo simulation environment. The work follows the assignment requirements by implementing the requested motion functions, using ROS messages and topics, recording data with rosbag, generating plots from recorded data, and preparing evidence of robot behavior through plots and video.

## Ability to Control the TurtleBot3

The TurtleBot3 was successfully controlled in Gazebo using the implemented node. The recorded bag files show that `/cmd_vel`, `/odom`, and `/imu` were active during each trial. The generated odometry path plots confirm that the robot completed the expected circle, square, navigation-to-pose, and random dance motions.

Recorded trials:

- `circle.bag`: circle command with radius 0.5 m
- `square.bag`: square command with side length 0.5 m
- `nav_goal.bag`: pose navigation command
- `dance.bag`: random dance sequence

## Node and Topic Graph

A node/topic graph should be captured using `rqt_graph` while Gazebo and the Lab 1 node are running. The important connections are:

- `/my_turtlebot` publishes `/cmd_vel`
- `/gazebo` subscribes to `/cmd_vel`
- `/gazebo` publishes `/odom`, `/imu`, `/joint_states`, `/scan`, `/tf`, and `/clock`
- `/my_turtlebot` subscribes to `/odom`
- `/my_turtlebot` subscribes to `/lab1/command`, `/lab1/pose`, and `/move_base_simple/goal`
- `rosbag record` subscribes to `/imu`, `/odom`, and `/cmd_vel` during data collection

This graph demonstrates how the controller node, Gazebo simulation, and recording tools communicate through ROS topics.

## Video Evidence

The video should show the TurtleBot3 completing the following tasks in Gazebo:

- Driving in a circle with radius 0.5 m
- Driving in a square with side length 0.5 m
- Navigating to a pose goal
- Performing the random dance sequence

A single continuous video is acceptable if all tasks are clearly visible. The video should be saved in `deliverables/videos/`.

## Graphs of IMU, Velocity, and Odometry

Plots were generated for each trial and saved in `deliverables/plots/`. For every motion, the plots include:

- Odometry path: x position vs. y position
- Odometry over time: x position, y position, and yaw
- Commanded velocity: linear velocity and angular velocity from `/cmd_vel`
- IMU data: angular velocity and linear acceleration from `/imu`

Generated plot files include:

- `circle_odom_path.png`, `circle_odom_time.png`, `circle_cmd_vel.png`, `circle_imu.png`
- `square_odom_path.png`, `square_odom_time.png`, `square_cmd_vel.png`, `square_imu.png`
- `nav_goal_odom_path.png`, `nav_goal_odom_time.png`, `nav_goal_cmd_vel.png`, `nav_goal_imu.png`
- `dance_odom_path.png`, `dance_odom_time.png`, `dance_cmd_vel.png`, `dance_imu.png`

## Discussion of IMU and Odometry Values

During the circle trial, the odometry x and y values changed continuously in a circular pattern. The path plot shows a loop with an approximate radius of 0.5 m, which matches the commanded circle radius. The yaw value changed steadily because the robot was constantly rotating while moving forward. The commanded linear velocity stayed mostly constant, and the commanded angular velocity also stayed mostly constant. The IMU angular velocity around the z-axis was the most important IMU signal for this trial because the robot was continuously turning.

During the square trial, the odometry path changed in four mostly straight segments with rotations at the corners. While the robot drove along each side, odometry x or y changed more strongly depending on the robot's heading. During each turn, x and y stayed almost constant while yaw changed. The velocity plot shows alternating periods of linear motion and angular motion. The IMU z angular velocity increased during the turns and stayed closer to zero during straight driving.

During the navigation-to-pose trial, the robot first rotated toward the target, then drove in a mostly straight line toward the goal, and then adjusted its final orientation. This appears in odometry as a path from the starting position toward the target pose. The velocity plot shows angular velocity during heading correction and linear velocity during forward motion. The IMU again reflects the turning portions most clearly through z-axis angular velocity.

During the random dance trial, the odometry path is more complex because the robot combines straight driving, backward motion, rotations, and circular motion. The velocity graph changes more often than in the circle or square trials. The IMU data also has more variation because the robot repeatedly changes between driving and turning behaviors.

A noticeable feature in the data is that simulation values are cleaner than real robot data, but they are not perfectly ideal. The square corners and navigation endpoint may show small overshoot or drift because the robot is controlled using simple velocity commands and odometry feedback. Odometry estimates the robot's position by integrating motion over time, so errors can accumulate. The IMU measures acceleration and angular velocity, so it is especially useful for detecting changes in motion and rotation. In mobile robotics, odometry and IMU data are often combined for localization, navigation, and feedback control. Odometry provides an estimate of where the robot is, while the IMU helps describe how the robot is moving, especially when rotating or accelerating.
