# ENPM662 Project 2

## Project
Autonomous Drone Recovery Using a Robotic Arm

## Environment
Ubuntu 22.04
ROS 2 Humble
Gazebo Classic
Python 3
NumPy, SciPy and Matplotlib

## Build
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

## Terminal 1: Simulation
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MODEL_PATH=$PWD/src/project2_base/models:$PWD/src/sjtu_drone/sjtu_drone_description/models:$GAZEBO_MODEL_PATH

ros2 launch project2_base simulation_headless.launch.py

## Terminal 2: Controllers
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

ros2 run controller_manager spawner joint_state_broadcaster
ros2 run controller_manager spawner arm_controller
ros2 run controller_manager spawner gripper_controller

## AprilTag detection
ros2 launch project2_base apriltag_camera1.launch.py &

## Gazebo visualization
gzclient &

## Grasping demonstration
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: 'grasp_test_drone'}"

ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: 'grasp_test_stand'}"

python3 -u grasp_demo.py --ros-args -p use_sim_time:=true

## RViz
rviz2 --ros-args -p use_sim_time:=true

Fixed Frame: base_link
Add RobotModel
Description Topic: /robot_description
Add TF

## Remaining teammate tasks
1. Capture RViz screenshot of complete robot.
2. Capture RViz screenshot with TF frames.
3. Save RViz configuration.
4. Verify clean workspace build and dependencies.
5. Update README with instructions and video links.
6. Upload final project to GitHub and submit.

## Validation
All collected results are in the validation directory.

Three successful grasping experiments were completed.
Forward and inverse kinematics were validated.
Workspace analysis used 10000 joint configurations.

The grasping demonstration uses a simplified test target.
Full weight drone capture has not been validated.
