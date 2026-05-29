#!/usr/bin/env python3
"""Hardware-freier Test-Harness fuer localization_v2.

Dieser Node ersetzt die komplette Hardware-/Algorithmus-Seite, gegen die
``localization_v2`` spricht, damit die Localization-Logik (Kandidaten-Filter,
Heading-Tracking, execute_plan-Sequenz, Lost-Recovery) ohne Roboter, Akku oder
Reset-Aufwand durchgespielt werden kann.

Ersetzt:
  * ``plan_executor``  -> Service-Server ``execute_plan``: returnt success und
    bewegt intern eine "wahre" Position gemaess Plan; blockiert (success=False),
    wenn der Plan in eine Wand fuehrt -> loest in localization on_lost() aus.
  * ``cell_recorder_v2`` -> Subscriber ``/measure_cell_request``: publisht
    ``Cell.msg`` (walls[] im **Roboter-Frame**) passend zur wahren Position +
    wahrem Heading.
  * ``driver.py``-Services -> Stub-Server ``play_song``, ``store_song``,
    ``diff_drive`` (alle no-op, returnen success=True).

``publish_map.py`` kann parallel weiterlaufen (localization braucht /map); der
Harness liest ``map.txt`` selbst fuer die wahre Wand-Abfrage.

Frame-/Konstanten-Konvention (identisch zu localization_v2 + Cell.msg):
    RIGHT=0, TOP/UP=1, LEFT=2, BOTTOM/DOWN=3
    direction_to_index:  RIGHT->(0,+1) UP->(-1,0) LEFT->(0,-1) DOWN->(+1,0)
    Roboter-Frame -> Map-Frame:  map = (h + robot - 1) % 4
    Map-Frame -> Roboter-Frame:  robot = (map - h + 1) % 4
"""

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from std_msgs.msg import Bool

from lilac_fundamentals.msg import Cell
from lilac_fundamentals.srv import ExecutePlan
from create_fundamentals.srv import DiffDrive, PlaySong, StoreSong


# map-frame direction -> (d_row, d_col); identisch zu localization::direction_to_index
DIRECTION_TO_INDEX = {
    Cell.RIGHT:  (0, +1),   # 0
    Cell.TOP:    (-1, 0),   # 1 (UP)
    Cell.LEFT:   (0, -1),   # 2
    Cell.BOTTOM: (+1, 0),   # 3 (DOWN)
}

DIR_NAME = {Cell.RIGHT: "RIGHT", Cell.TOP: "UP", Cell.LEFT: "LEFT", Cell.BOTTOM: "DOWN"}
LBL_NAME = {Cell.RIGHT: "R", Cell.TOP: "T", Cell.LEFT: "L", Cell.BOTTOM: "B"}


class LocalizationTestHarness(Node):
    def __init__(self) -> None:
        super().__init__("localization_test_harness")

        # ---- Parameter (Start-Konfiguration) ----
        self.declare_parameter("true_row", 0)
        self.declare_parameter("true_col", 0)
        self.declare_parameter("true_heading", 1)  # 1 = UP (Map-Frame-Default von localization_v2)
        self.declare_parameter("map_file", "")
        # cell_recorder_v2 misst den Back-Sektor nicht -> publisht nie BOTTOM.
        # Default False, um den echten Recorder faithfully nachzubilden.
        self.declare_parameter("publish_back_wall", False)

        self.true_row = int(self.get_parameter("true_row").value)
        self.true_col = int(self.get_parameter("true_col").value)
        self.true_heading = int(self.get_parameter("true_heading").value)
        self.publish_back_wall = bool(self.get_parameter("publish_back_wall").value)

        # plan_executor arbeitet in seinem EIGENEN Frame: sein Start-current_direction_
        # ist 1, und das entspricht der INITIALEN physischen Heading des Roboters --
        # nicht map-UP. localization_v2 spiegelt das (plan_exec_belief_=1) und loest
        # den unbekannten Offset zwischen plan_executor-Frame und Map-Frame ueber die
        # Kandidaten-Headings. Eine Plan-Richtung d (plan_executor-Frame) entspricht
        # daher der Map-Richtung (d + offset) % 4 mit offset = initial_heading - 1.
        self.offset = (self.true_heading - 1) % 4

        self.map_walls = self._load_map()
        self.rows = len(self.map_walls)
        self.cols = len(self.map_walls[0]) if self.rows else 0

        group = ReentrantCallbackGroup()

        # ---- Cell-Recorder-Ersatz ----
        self.cell_pub = self.create_publisher(Cell, "Cell", 1)
        self.measure_sub = self.create_subscription(
            Bool, "measure_cell_request", self._on_measure_request, 10,
            callback_group=group)

        # ---- Service-Stubs ----
        # Einzelzellen-Fahrt heisst jetzt "drive_segment" (localization ruft das in
        # Task 1 UND im Task-2-Tracking-Loop). Der public "execute_plan"-Service wird
        # von localization selbst angeboten; Task 2 testet man per
        #   ros2 service call /execute_plan lilac_fundamentals/srv/ExecutePlan "{plan: [...]}"
        self.drive_segment_srv = self.create_service(
            ExecutePlan, "drive_segment", self._on_execute_plan, callback_group=group)
        self.diff_drive_srv = self.create_service(
            DiffDrive, "diff_drive", self._on_diff_drive, callback_group=group)
        self.play_song_srv = self.create_service(
            PlaySong, "play_song", self._on_play_song, callback_group=group)
        self.store_song_srv = self.create_service(
            StoreSong, "store_song", self._on_store_song, callback_group=group)

        self.get_logger().info(
            f"Harness ready. Map {self.rows}x{self.cols}. "
            f"True start: row={self.true_row} col={self.true_col} "
            f"heading={self.true_heading} ({DIR_NAME.get(self.true_heading, '?')}). "
            f"publish_back_wall={self.publish_back_wall}")
        self._log_true_cell()

    # ------------------------------------------------------------------ map
    def _load_map(self):
        """Liest map.txt (gleiches Token-Format wie publish_map.py) -> list[list[list[int]]]."""
        path = self.get_parameter("map_file").value
        if not path:
            share = get_package_share_directory("lilac_fundamentals")
            path = os.path.join(share, "map.txt")
        with open(path, "r", encoding="utf-8") as f:
            source = f.read()
        namespace = {"T": Cell.TOP, "B": Cell.BOTTOM, "L": Cell.LEFT, "R": Cell.RIGHT}
        exec(f"map_layout = {source}", {}, namespace)
        return namespace["map_layout"]

    def _walls_at(self, row, col):
        return list(self.map_walls[row][col])

    # -------------------------------------------------------- cell recorder
    def _on_measure_request(self, msg: Bool) -> None:
        """Publisht Cell.msg im Roboter-Frame fuer die aktuelle wahre Pose."""
        cell = Cell()
        cell.walls = self._robot_frame_walls()
        self.cell_pub.publish(cell)
        labels = " ".join(LBL_NAME[w] for w in cell.walls) or "(none)"
        self.get_logger().info(
            f"measure_cell_request -> Cell walls(robot-frame)=[{labels}] "
            f"at true(row={self.true_row}, col={self.true_col}, "
            f"heading={DIR_NAME.get(self.true_heading, '?')})")

    def _robot_frame_walls(self):
        """Map-Frame-Waende der wahren Zelle -> Roboter-Frame-Labels."""
        h = self.true_heading
        walls = []
        for map_lbl in self._walls_at(self.true_row, self.true_col):
            robot_lbl = (map_lbl - h + 1) % 4
            if robot_lbl == Cell.BOTTOM and not self.publish_back_wall:
                continue  # Back-Sektor wird vom echten cell_recorder_v2 nie gemessen
            walls.append(robot_lbl)
        walls.sort()
        return walls

    # ------------------------------------------------------- execute_plan
    def _on_execute_plan(self, request, response):
        """Bewegt die wahre Position gemaess Plan (Richtungen im plan_executor-Frame).

        Pro Schritt (wie plan_executor): erst zur Ziel-Richtung DREHEN, dann pruefen
        ob frei und eine Zelle vor. Die Plan-Richtung d ist im plan_executor-Frame und
        wird per Offset in die Map-Richtung uebersetzt. Steht in der Map-Richtung eine
        Wand (oder fuehrt der Schritt aus der Karte), gilt der Pfad als blockiert ->
        success=False. Der Roboter hat dann trotzdem schon gedreht (plan_executor dreht
        vor dem Clearance-Check), also wird das Heading auch bei Blockade aktualisiert.
        """
        plan = list(request.plan)
        self.get_logger().info(
            f"drive_segment request: plan={plan} (plan_executor-frame), offset={self.offset}")

        for d in plan:
            map_dir = (d + self.offset) % 4
            # Roboter dreht zuerst -> Heading aktualisieren, auch wenn der Schritt blockt.
            self.true_heading = map_dir

            if map_dir in self._walls_at(self.true_row, self.true_col):
                self.get_logger().warn(
                    f"  turned to map-{DIR_NAME[map_dir]} (plan d={d}), BLOCKED by wall "
                    f"at (row={self.true_row}, col={self.true_col}) -> success=False")
                response.success = False
                self._log_true_cell()
                return response

            d_row, d_col = DIRECTION_TO_INDEX[map_dir]
            new_row = self.true_row + d_row
            new_col = self.true_col + d_col
            if not (0 <= new_row < self.rows and 0 <= new_col < self.cols):
                self.get_logger().warn(
                    f"  turned to map-{DIR_NAME[map_dir]} (plan d={d}), BLOCKED: leaves "
                    f"map ({new_row},{new_col}) -> success=False")
                response.success = False
                self._log_true_cell()
                return response

            self.true_row = new_row
            self.true_col = new_col
            self.get_logger().info(
                f"  moved map-{DIR_NAME[map_dir]} (plan d={d}) -> true(row={self.true_row}, "
                f"col={self.true_col}, heading={DIR_NAME[self.true_heading]})")

        response.success = True
        self._log_true_cell()
        return response

    # ------------------------------------------------------- driver stubs
    def _on_diff_drive(self, request, response):
        response.success = True
        return response

    def _on_play_song(self, request, response):
        self.get_logger().info(f"play_song(number={request.number}) [stub]")
        response.success = True
        return response

    def _on_store_song(self, request, response):
        self.get_logger().info(f"store_song(number={request.number}) [stub]")
        response.success = True
        return response

    # ------------------------------------------------------------- helper
    def _log_true_cell(self):
        map_lbls = " ".join(LBL_NAME[w] for w in self._walls_at(self.true_row, self.true_col)) or "(none)"
        self.get_logger().info(
            f"True cell now (row={self.true_row}, col={self.true_col}) "
            f"map-walls=[{map_lbls}], heading={DIR_NAME.get(self.true_heading, '?')}")


def main() -> None:
    rclpy.init()
    node = LocalizationTestHarness()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
