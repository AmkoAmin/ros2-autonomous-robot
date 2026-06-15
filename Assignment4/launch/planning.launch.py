from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess


def generate_launch_description():
    publish_map = Node(
        package='lilac_fundamentals',
        executable='publish_map.py',
        name='publish_map',
    )

    # Gold-Locations + Pickup-Sites publishen (analog publish_map.py): liest
    # gold.txt/pickup.txt aus dem Package-Share und published sie als
    # std_msgs/Int32MultiArray auf den Topics gold + pickup, die dijkstra (Challenge)
    # abonniert. EINZIGE Gold/Pickup-Quelle -> gold.txt/pickup.txt editieren wirkt direkt.
    # NICHT zusaetzlich publish_gold_pickup.py starten (das ruft plan_path direkt auf
    # und faehrt parallel zur Challenge -> doppelte Fahrt).
    publish_gold = Node(
        package='lilac_fundamentals',
        executable='publish_gold.py',
        name='publish_gold',
    )

    map_graph_builder = Node(
        package='lilac_fundamentals',
        executable='map_graph_builder',
        name='map_graph_builder',
    )

    dijkstra = Node(
        package='lilac_fundamentals',
        executable='dijkstra',
        name='dijkstra',
    )

    # Bestehenden Localize+Drive-Stack wiederverwenden (grid -> smooth_trajectory_node
    # + cell_recorder_v2 + localization_v2, inkl. Respawn-on-Lost ueber full.launch.py).
    # Startet keine create_fundamentals-Nodes -> driver.py + laser laufen separat.
    localization_stack = ExecuteProcess(
        cmd=['ros2', 'launch', 'lilac_fundamentals', 'full.launch.py'],
        output='screen',
    )

    return LaunchDescription([
        publish_map,
        publish_gold,
        map_graph_builder,
        dijkstra,
        localization_stack,
    ])
