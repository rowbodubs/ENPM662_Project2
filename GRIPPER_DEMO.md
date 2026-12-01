# ENPM662 simulated grasp test

Start a fresh Project 2 Gazebo Classic world with the anchored UR5. Use the
existing Humble container, rebuild project2_base, and include
`/root/project2/src/project2_base/models` in the Gazebo server's
`GAZEBO_MODEL_PATH`. Start the Camera 1 detector as usual. Leave the world
free of other ID 0 targets. In a sourced Humble shell inside the container:

```bash
cd /root/project2
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run controller_manager spawner joint_state_broadcaster arm_controller gripper_controller
python3 grasp_demo.py --ros-args -p use_sim_time:=true
```

For finger actuation alone, use `--fingers-only` before `--ros-args`.
The two measured prismatic joints each travel 35 mm. The gripper contact
frame is 72 mm along tool Z from ur5_tool0. Arm targets are expressed in
base_link with the contact frame pointing upward. The full demo uses live
Camera 1 TF for the initial tag position and Gazebo model coordinates as an
independent check of acquisition, retention and release.

The test spawns a 180 g, gravity-enabled target with the original tagged
drone visuals and a simplified 125 × 210 × 25 mm grasp plate resting on two
rails. It uses physical collision geometry and finger support lips. The
target has no flight controller. The original static drone model on disk
is unchanged. Use a fresh world for each run or remove the two test
entities, grasp_test_drone and grasp_test_stand, before repeating.

## Gazebo Classic results

| Successful run | Target rise after lift and hold | Horizontal shift during lift | Target drop after release |
|---|---:|---:|---:|
| 1 | 49.7 mm | 3.9 mm | 49.7 mm |
| 2 | 49.8 mm | 4.1 mm | 49.8 mm |

The command raised the contact frame by 55 mm. Both independent model-pose
checks found the target back at support height after release. Both fingers
measured 0.035 m open and approximately 0 m closed in the free-travel check.
These results cover the supported stationary test target in simulation.
