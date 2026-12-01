import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    package_share = get_package_share_directory('project2_base')

    config_file = os.path.join(
        package_share,
        'config',
        'apriltag_camera1.yaml'
    )

    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag',
        namespace='camera1_apriltag',
        output='screen',

        parameters=[
            config_file
        ],

        remappings=[
            (
                '/camera1_apriltag/image_rect',
                '/project2_base/camera1/image_raw'
            ),
            (
                '/camera1_apriltag/camera_info',
                '/project2_base/camera1/camera_info'
            )
        ]
    )

    return LaunchDescription([
        apriltag_node
    ])
