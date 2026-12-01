### Copy these commands to install the necessary dependencies
```
sudo apt install \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-rviz2 \
  ros-humble-tf2-tools \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  python3-colcon-common-extensions
  
sudo apt update

sudo apt install \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control

sudo apt install ros-humble-xacro ros-humble-robot-state-publisher

sudo apt install \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-robot-state-publisher \
  ros-humble-xacro
  
sudo apt install rviz

sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs

sudo apt install ros-humble-rqt-image-view

sudo apt update
sudo apt install ros-humble-apriltag-ros

sudo apt install libapriltag-dev python3-pil

rosdep install -r -y \
  --from-paths src \
  --ignore-src \
  --rosdistro humble
  
sudo apt install ros-humble-ur-description
```

### Clone this repository

### Build the project

```
source /opt/ros/humble/setup.bash

colcon build --symlink-install

source install/setup.bash
```

### Start the simulation
```
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

export GAZEBO_MODEL_PATH=$PWD/src/project2_base/models:$PWD/src/sjtu_drone/sjtu_drone_description/models:$GAZEBO_MODEL_PATH

ros2 launch project2_base simulation.launch.py
```

### Start the controllers
```
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1


ros2 run controller_manager spawner joint_state_broadcaster --controller-manager-timeout 20

ros2 run controller_manager spawner arm_controller --controller-manager-timeout 20

ros2 run controller_manager spawner gripper_controller --controller-manager-timeout 20
```

### Run the demo
```
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MODEL_PATH=$PWD/src/project2_base/models:$PWD/src/sjtu_drone/sjtu_drone_description/models:$GAZEBO_MODEL_PATH

ros2 control list_controllers

ros2 launch project2_base apriltag_camera1.launch.py > apriltag_debug.log 2>&1 &

ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: 'grasp_test_drone'}"

ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: 'grasp_test_stand'}"

python3 -u grasp_demo.py --ros-args -p use_sim_time:=true
```
