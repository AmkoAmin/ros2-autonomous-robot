from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    plan_executor = Node(
        package='lilac_fundamentals',
        executable='plan_executor',
        name='plan_executor',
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
        plan_executor,
        cell_recorder,
        localization,
    ])
