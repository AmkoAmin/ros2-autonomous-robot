from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    # Respawn-Wrapper um den Stack (grid -> smooth_trajectory_node + cell_recorder_v2
    # + localization_v2). respawn=True startet 'ros2 launch amin.launch.py' automatisch
    # neu, sobald der Prozess endet. amin.launch.py beendet sich genau dann, wenn
    # localization sich beendet (= Tracking-Fahrt schlug fehl, success=false).
    #
    # laser, driver und publish_map.py werden hier NICHT gestartet -> separat in
    # eigenen Terminals laufen lassen (sie sollen den Stack-Restart ueberleben).
    stack = ExecuteProcess(
        cmd=['ros2', 'launch', 'lilac_fundamentals', 'amin.launch.py'],
        output='screen',
        respawn=True,
        respawn_delay=3.0,
    )

    return LaunchDescription([
        stack,
    ])
