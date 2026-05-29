from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    smooth_trajectory_node = Node(
        package='lilac_fundamentals',
        executable='smooth_trajectory_node',
        name='smooth_trajectory_node',
    )

    cell_recorder = Node(
        package='lilac_fundamentals',
        executable='cell_recorder_v2',
        name='cell_recorder',
    )

    localization = Node(
        package='lilac_fundamentals',
        executable='localization_v2',
        name='localization',
    )

    return LaunchDescription([
        smooth_trajectory_node,
        cell_recorder,
        localization,
    ])
