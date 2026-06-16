# Autonomous Maze Robot (ROS 2)

A ROS 2 software stack for an autonomous differential-drive robot (iRobot Create + 2D Lidar)
that **localizes itself in a grid maze, plans the shortest path, and drives there autonomously**.

<p align="center">
  <img src="docs/robot.jpg" width="420" alt="The robot: an iRobot Create base with a 2D Lidar and onboard computer">
  <br>
  <em>The platform: an iRobot Create base with a 2D Lidar and onboard compute, running the full ROS 2 stack.</em>
</p>

Built as a team project for the *Robotics Fundamentals* course at TU Berlin (Team *lilac*).

> **My focus in the team:** integration & orchestration of the full stack — bringing the
> individual ROS 2 nodes (wall detection, localization, motion) together into one launchable,
> self-recovering system, plus the path-planning module (Dijkstra). See
> [My contribution](#my-contribution).

---

## What it does

1. **Senses** its surroundings with a Lidar and detects walls around the current cell.
2. **Localizes** globally — figures out where in the known map it is, cell by cell.
3. **Plans** the shortest route to a goal cell (Dijkstra over a graph built from the map).
4. **Drives** the route smoothly and reports success/failure (with an audible signal).

If tracking fails mid-run, the stack **auto-restarts and re-localizes** instead of getting lost.

## System architecture

The system is a set of cooperating ROS 2 nodes, started together via launch files:

```
   Lidar ──► Wall Detection ──► Localization ──► Motion (smooth driving)
                  (Hough)          (pose, /execute_plan)        │
                                        ▲                       │
   Map ──────────────────────────────────┘                     │
                                                                ▼
                       Path Planner (Dijkstra) ──► action sequence
```

- **Wall Detection** — extracts walls from the laser scan using a 3-sector Hough-transform approach (front / left / right).
- **Localization** — the core logic: holds the map, estimates the pose, publishes `/pose`, and offers the `/execute_plan` tracking service.
- **Motion** — drives the robot one or more cells smoothly on request.
- **Path Planner** — turns the maze into a graph and computes the shortest path with Dijkstra.
- **Orchestration** — launch files that wire everything together and respawn the stack on failure.

## Repository structure

| Folder | Module |
|---|---|
| [`01-odometry-square-driving/`](01-odometry-square-driving) | Wheel-encoder odometry, driving a precise square |
| [`02-motion-planning/`](02-motion-planning) | Motion / plan-to-movement experiments |
| [`03-localization/`](03-localization) | Wall detection + grid-based global localization & tracking |
| [`04-path-planning-dijkstra/`](04-path-planning-dijkstra) | Graph building + Dijkstra shortest-path planning |
| `*.launch.py` | Top-level orchestration (`full` = self-restarting stack, `amin`, `smooth`) |

A detailed write-up of the localization approach is in
[`03-localization/report.md`](03-localization/report.md).

## My contribution

This was a collaborative project. My main work was on the **integration and path-planning** side:

- **Stack orchestration** — the launch files (`amin.launch.py`, `full.launch.py`, `smooth.launch.py`)
  that bring wall detection, localization and motion together and **auto-restart** the stack when a
  tracking run fails.
- **Localization pipeline integration** — wiring the `/execute_plan` tracking service, map-frame
  heading tracking, and the cell-bridge between the nodes.
- **Path planning (Dijkstra)** — graph construction from the map and shortest-path computation,
  translated into a smooth multi-cell driving sequence.

Teammates contributed the wall-detection library and parts of the motion controller. Commit history
reflects who did what.

## Tech stack

- **ROS 2** (Humble)
- **C++** — wall detection, localization, planning nodes
- **Python** — map publishing, test harness, launch files
- Hardware: iRobot Create differential drive + 2D Lidar

## Running it

The stack runs on the robot's onboard computer with the Lidar and driver already running:

```bash
# Localization demo
ros2 launch lilac_fundamentals localization.launch.py

# Path planning: drive to a goal cell
ros2 launch lilac_fundamentals planning.launch.py
ros2 service call /move_to_position lilac_fundamentals/srv/MoveToPosition "{x: 3, y: 1}"
```

> Note: the driver and laser nodes are started separately; the launch files intentionally do not
> start the hardware drivers.

## Status

Course project (Summer 2026). Localization and tracking are validated; path planning is implemented
and integrated. Work is split across feature branches reflecting the team's development history.
