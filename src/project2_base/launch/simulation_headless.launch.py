
import os

from launch import LaunchDescription
from launch.substitutions import Command
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    package_path = get_package_share_directory('project2_base')

    world_file = os.path.join(
        package_path, 'worlds', 'test_world.world'
    )

    robot_file = os.path.join(
        package_path, 'urdf', 'robot.urdf.xacro'
    )

    # Generate URDF from Xacro
    robot_description = Command([
        'xacro ', robot_file
    ])

    # Start Gazebo Classic
    gazebo = ExecuteProcess(
        cmd=[
            'gzserver',
            '--verbose',
            world_file,
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so'
        ],
        output='screen'
    )

    # Publish robot description and TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description
        }],
        output='screen'
    )

    # Spawn robot after Gazebo has started
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'project2_base',
            '-topic', 'robot_description',
            '-x', '0',
            '-y', '0',
            '-z', '0.05'
        ],
        output='screen'
    )

    delayed_spawn = TimerAction(
        period=5.0,
        actions=[spawn_robot]
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        delayed_spawn
    ])
