from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction


def generate_launch_description():
    # Persistent: laufen einmal hoch und bleiben, auch wenn der Stack neu startet.
    laser = ExecuteProcess(
        cmd=['ros2', 'launch', 'create_fundamentals', 'laser.launch.py'],
        output='screen',
    )

    driver = ExecuteProcess(
        cmd=['ros2', 'run', 'create_fundamentals', 'driver.py'],
        output='screen',
    )

    # Der eigentliche Stack (grid -> smooth_trajectory_node + cell_recorder_v2 +
    # localization_v2). respawn=True startet 'ros2 launch amin.launch.py' automatisch
    # neu, sobald der Prozess endet. amin.launch.py beendet sich genau dann, wenn
    # localization sich beendet (= Tracking-Fahrt schlug fehl, success=false).
    # laser/driver bleiben dabei unangetastet.
    stack = ExecuteProcess(
        cmd=['ros2', 'launch', 'lilac_fundamentals', 'amin.launch.py'],
        output='screen',
        respawn=True,
        respawn_delay=3.0,
    )

    # Dem Stack einen kleinen Vorsprung fuer laser/driver geben (Treiber-Services +
    # erster Scan), damit smooth_trajectory_node diff_drive direkt findet.
    delayed_stack = TimerAction(period=3.0, actions=[stack])

    return LaunchDescription([
        laser,
        driver,
        delayed_stack,
    ])
