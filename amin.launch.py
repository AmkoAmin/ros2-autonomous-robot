from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit


def generate_launch_description():
    grid_node = Node(
        package='lilac_fundamentals',
        executable='grid',
        name='grid',
    )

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
        grid_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=grid_node,
                on_exit=[
                    smooth_trajectory_node,
                    cell_recorder,
                    localization,
                ]
            )
        )
    ])
