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

    plan_executor_node = Node(
        package='lilac_fundamentals',
        executable='plan_executor',
        name='plan_executor',
    )

    return LaunchDescription([
        grid_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=grid_node,
                on_exit=[plan_executor_node]
            )
        )
    ])

