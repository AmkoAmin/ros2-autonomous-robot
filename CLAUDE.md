# Projekt-Kontext: Robotics Fundamentals (Lilac)

TU Berlin Robotics Fundamentals SoSe 2026. Team-Color: **lilac**. Roboter: iRobot Create mit Lidar.

## Pi-Zugang

```bash
ssh lilac@192.168.0.14
```
- Workspace: `/home/lilac/lilac_ws/` (eigenes Git-Repo, **uncommitted** lokal — Stand wird manuell gepflegt)
- ROS-Packages: `~/lilac_ws/src/{create_fundamentals,lilac_fundamentals}/`
- Pi-Stand entspricht weitgehend Branch `wall-detection-finni` (zuletzt am 2026-05-28 als Snapshot committed)

## Branch-Übersicht (Stand 2026-05-28)

| Branch | Inhalt |
|---|---|
| `main` | Minimale Basis: Assignment1/, Msgs, map.txt, publish_map.py |
| `wall-detection-finni` | **Pi-Snapshot** mit vollständigem ROS-Package, wall_detection-Modul, plan_executor, cell_recorder, smooth_trajectory |
| `assignment3-localization-algorithm` | `Assignment3/map_and_messages/localization.cpp` (WIP) |
| `finn_cell` | `Assignment3/map_and_messages/cell_recorder.cpp` (ältere Version) |
| `finn_smooth` | `smooth_trajectory_node.cpp` mit P-Controller-Wandhalten |
| `amin-orchestrate` | Von main, hat localization.cpp + cell_recorder.cpp, **Variante B (Map-Frame Tracking)** in localization.cpp, **Cell.msg-Bridge** in cell_recorder.cpp, `localization.launch.py` — committed `4d380a3` |

`launcher`, `wanderer`, `quick-50cm`, `assignment2-task1-plan-to-movement` sind für Assignment 3 nicht relevant.

## Assignment 3 — Aufgabenstellung (Deadline 2024-06-08, vermutlich aktualisiert)

1. **Global Localization (10P)** — Roboter startet irgendwo, alignt + lokalisiert sich, dann stop + Sound + `/pose` publishen
2. **Tracking (5P)** — `execute_plan`-Service, Pose-Updates während Fahrt, Lost-Detection + Relocalize, niemals in Wand fahren
3. **Odometry-Correction (5P)** — Karte + Laser nutzen für Drift-Korrektur
4. **`localization.launch.py`** für Demo, darf publish_map.py + create_fundamentals nicht starten

## Implementierungs-Stand

### ✅ Funktioniert
- create_fundamentals (Treiber, Services für diff_drive, store_song, play_song)
- Laser auf `/scan_filtered`
- `wall_detection/`-Modul: Hough → Clustering → Feld-Detection → Grid-Extraktion → Cell-Extraction
- `plan_executor` (execute_plan-Service)
- `smooth_trajectory_node` mit Wand-Following (P-Controller auf `finn_smooth`)
- `cell_recorder` läuft, getuned — aber siehe Problem unten
- Sound-Infrastruktur (example_song.py als Referenz)

### 🟡 Halb-fertig
- **`cell_recorder_v2.cpp`** (auf Pi unter `lilac_fundamentals/src/`, in CMakeLists registriert):
  - publisht parallel Cell.msg auf Topic `Cell` und String auf `/cell_record`
  - **KRITISCHER BUG (verifiziert 2026-05-28)**: detektiert konsistent eine `front=Wall` auch wenn physisch keine Front-Wand existiert.
    Verifiziert in (1,1) [nur 1 echte B-Wand]: cell_recorder meldet trotzdem `front=Wall right=Wall back=Unknown left=Wall`.
    Wahrscheinliche Ursachen: Grid-Spacing falsch erkannt; Cell-Center-Estimation greift bei Border-Proximity falsche Zelle;
    laser_offset_x=0.12 wird zwar berücksichtigt, hilft aber nicht bei der Cell-Center-Verwechslung.
  - Nur Front-180°-Scan → `back` immer Unknown (sauber via `cell_matches` in localization toleriert)
  - `current_position_` weiter hardcoded auf (0,0,0)
- **`localization_v2.cpp`** (auf Pi, in CMakeLists): Variante B vollständig:
  - Map-Frame Heading-Tracking (kein rotated_maze mehr)
  - `plan_exec_belief_` spiegelt plan_executor's internen `current_direction_`
  - `relative_turn` in Quartern CCW als Bewegungs-Primitiv
  - `cell_matches()` mit back=Unknown Toleranz
  - execute_plan-Client, play_song/store_song-Clients, diff_drive-Stop
  - Lost-Recovery resettet komplett
  - Map-Spam-Fix (Log nur einmal)
- **`plan_executor.cpp`** (auf Pi): turn_time ist undercalibriert
  - Beobachtet: nach Anforderung von 180°-Turn ändert sich view_direction nur um 90° (Main↔Normal)
  - Open-Loop Timing, keine Encoder-Rückkopplung

### ❌ Fehlt komplett
- `/pose`-Publishing während Plan-Execution (Task 2)
- Map-basierte Odometry-Korrektur (nur Laser-basiert existiert)
- Sound-Bestätigung im Log (Driver muss laufen für store/play_song)

### 🔄 Smoke-Test Status (2026-05-28, 17:45)
- Build OK auf Pi mit `cell_recorder_v2`, `localization_v2`, `plan_executor` als Executables
- Launch über `ros2 launch lilac_fundamentals localization.launch.py` startet alle 3 Nodes
- Erste Messung kommt durch, firstCell findet plausible Kandidaten
- Move wird gesendet (execute_plan async); plan_executor turnt + drived
- Nach Move: 0 Kandidaten überleben → Lost-Loop, weil:
  1. cell_recorder false-positive front wall (siehe oben)
  2. plan_executor turnt nur 90° statt 180°
  3. Roboter driftet zu nahe an Wände → execute_plan blocked → "obstacle at 0.12-0.40m"

## Wand-Detektion Pipeline (in `wall_detection/`)

```
LaserScan
   ↓ in globale Koords (via current_position_ + laser_offset_x=0.12)
Point2D[]
   ↓ buildPointHoughTable (θ-Range, ρ pro Punkt)
PointHoughTable
   ↓ Clustering (rho_threshold=0.004, min_score=70)
Cluster[]
   ↓ detectFieldFromPoints (filtert, paart perpendikulär)
selected_clusters[] + Field
   ↓ extractGrid (main_direction + normal_direction + spacing)
Grid
   ↓ + Roboter-Heading → getGridDirectionFromRobotRotation
GridDirection (MainPositive/MainNegative/NormalPositive/NormalNegative)
   ↓ extractObservedCell (zählt Punkte pro Wand-Streifen)
ObservedCell { front, right, back, left ∈ {Wall, Free, Unknown} }
   ↓ generateCellCases (löst Unknown auf)
GeneratedCellCase[] (Map-Wand-Liste + Rotation)
```

## Topic-Kontrakte

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/scan_filtered` | sensor_msgs/LaserScan | Laser-Treiber | cell_recorder, plan_executor, smooth_trajectory_node |
| `/measure_cell_request` | std_msgs/Bool | (extern) | cell_recorder |
| `/cell_record` | std_msgs/String | cell_recorder | (extern, debug) |
| `/Cell` | lilac_fundamentals/Cell | (geplant) | localization |
| `/map` | lilac_fundamentals/Grid | publish_map.py | localization |
| `/pose` | lilac_fundamentals/Pose | localization | (extern, Bewertung) |

**Lücke**: cell_recorder publisht String auf `/cell_record`, localization erwartet Cell.msg auf `/Cell`. Bridge fehlt.

## Localization-Algorithmus (in `Assignment3/map_and_messages/localization.cpp`)

- `rotate_maze()` baut 4 um je 90° rotierte Map-Kopien (vorberechnet)
- `firstCell()` durchsucht alle 4 Rotationen, sammelt alle Zellen mit identischem Wand-Muster als Kandidaten
- `update_candidates()` bewegt jeden Kandidaten in `last_move_direction_`, filtert auf Wand-Match
- 1 Kandidat → `publish_pose()` (transformiert rotierte Koords zurück via `index_to_original()`)
- 0 → "Lost"
- >1 → `choose_move_direction()` → `send_move()` (Stub)

## Empfohlene nächste Schritte (Priorität)

1. **cell_recorder smoke-test fertig debuggen** — aktuell `"cell extraction failed"` beim Request, Ursache vermutlich Roboter-Position (`current_position_=0,0,0` hardcoded) oder zu strenge Parameter (`cell_min_points_per_wall=20`, `cell_min_wall_coverage=0.25`)
2. **RViz-Marker im cell_recorder** ergänzen — visualization_msgs/MarkerArray auf `/cell_record_markers` mit erkannten Wänden + Grid + Zell-Position. Vorbild: `polar.cpp`, `grid_alignment_node.cpp`
3. **`localization.cpp` in ROS-Package einbauen**:
   - File nach `lilac_fundamentals/src/localization.cpp`
   - CMakeLists.txt: `add_executable(localization src/localization.cpp)` + `ament_target_dependencies`
4. **Topic-Bridge cell_recorder → localization**: cell_recorder soll zusätzlich Cell.msg auf `/Cell` publishen (parallel zum String fürs Debugging)
5. **Orchestrierung in `send_move()`**:
   - localization braucht `execute_plan`-Client und `/measure_cell_request`-Publisher
   - Plan bauen aus Direction → execute_plan aufrufen → nach Completion neue Messung triggern
6. **`localization.launch.py`** schreiben
7. **Sound-Integration** (≤ 10 Zeilen via PlaySong-Client an 2 Stellen)
8. **360°-Scan beim ersten Mal** im cell_recorder — entfernt `back=Unknown`-Ambiguität, halbiert Kandidaten

## Smoke-Test cell_recorder (5 Terminals auf Pi)

```bash
# T0: Build
cd ~/lilac_ws && colcon build --packages-select lilac_fundamentals --symlink-install && source install/setup.bash

# T1: Laser
ros2 launch create_fundamentals laser.launch.py

# T2: Create-Driver
ros2 run create_fundamentals driver.py

# T3: cell_recorder
ros2 run lilac_fundamentals cell_recorder

# T4: Listen
ros2 topic echo /cell_record

# T5: Trigger
ros2 topic pub --once /measure_cell_request std_msgs/msg/Bool "{data: false}"
```

Bei `"cell extraction failed"`: Roboter mittig in Zelle stellen, ggf. Toleranzen lockern:
```bash
ros2 run lilac_fundamentals cell_recorder --ros-args \
  -p initial_x:=0.4 -p initial_y:=0.4 -p initial_rot_deg:=0.0 \
  -p cell_min_points_per_wall:=10 -p cell_min_wall_coverage:=0.15
```

## Wichtige Quirks / Fallstricke

- **Pi-Workspace ist uncommitted** — Stand kann von Branches abweichen; `wall-detection-finni` ist der letzte Snapshot
- **wall-detection-finni Branch hat 2 Commits** auf Remote: `238ea9b` (alter lokaler Stand) und `0cf93d5` (Pi-Snapshot-Tip)
- **`cell_recorder.cpp` Subscriber-Topic ist `/scan_filtered`** (nicht `/scan`)
- **`localization.cpp` Subscriber-Topic ist `Cell`** (Großschreibung, nicht `/cell` oder `/cell_record`)
- **Messages**: `int32 RIGHT=0, TOP=1, LEFT=2, BOTTOM=3` (in Cell.msg) — Reihenfolge nicht standard
- **`publish_map.py` TEAMCOLOR**: schon korrekt auf `lilac` ersetzt
