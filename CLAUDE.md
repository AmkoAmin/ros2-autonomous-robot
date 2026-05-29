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
| `amin-orchestrate` | **AKTUELL** — Variante B (Map-Frame Tracking) in localization.cpp, Cell.msg-Bridge in cell_recorder.cpp, `localization.launch.py`. HEAD = `8f19c47` (lokal), `4d380a3` (remote) |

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
| `/scan_filtered` | sensor_msgs/LaserScan | Laser-Treiber | cell_recorder_v2, plan_executor, smooth_trajectory_node |
| `/measure_cell_request` | std_msgs/Bool | localization_v2 (auto nach Move + Lost) | cell_recorder_v2 |
| `/cell_record` | std_msgs/String | cell_recorder_v2 | (Debug) |
| `Cell` | lilac_fundamentals/Cell | cell_recorder_v2 (Bridge) | localization_v2 |
| `/map` | lilac_fundamentals/Grid | publish_map.py | localization_v2 |
| `/pose` | lilac_fundamentals/Pose | localization_v2 | (extern, Bewertung) |
| `execute_plan` (Service) | ExecutePlan.srv | plan_executor | localization_v2 |
| `play_song`, `store_song`, `diff_drive` (Services) | create_fundamentals/srv/* | driver.py | localization_v2 |

## Localization-Algorithmus (Variante B in `localization_v2.cpp`)

**Kein rotated_maze mehr** — Kandidat hält jetzt seine Heading-Hypothese direkt.

```cpp
struct Candidate { int row; int col; int heading; };  // heading in map-frame
int plan_exec_belief_;       // spiegelt plan_executor.current_direction_, initial 1=UP
int last_relative_turn_;     // Quarter CCW, gespeichert für update_candidates
```

- `firstCell()` durchsucht (row × col × 4 headings), Match via `cell_matches()`
- `cell_matches()`: jede beobachtete Wand muss in der Map sein; zusätzliche Map-Wände nur in BACK-Richtung erlaubt (toleriert back=Unknown)
- `choose_relative_turn()` bevorzugt forward (rt=0) > right (rt=3) > left (rt=1) > back (rt=2). Returnt Quarter, **nicht** absolute Direction.
- `send_move(rt)`: `d_map = (plan_exec_belief_ + rt) % 4`, dann execute_plan async. Nach Completion auto `/measure_cell_request`.
- `update_candidates()`: für jeden Kandidaten `new_heading = (h + rt) % 4`, position += `direction_to_index(new_heading)`. Pre-Move Wall-Check + Post-Move Cell-Match.
- 1 Kandidat → stop_motors + publish_pose + play_song(SONG_LOCALIZED) + Mode = LOCALIZED
- 0 → `on_lost()`: stop_motors + play_song(SONG_LOST) + state reset + auto-retrigger
- **MultiThreadedExecutor in main()** ist Pflicht (sonst Deadlock bei async-Callbacks)

## Bekannte Bugs / blockierende Probleme

### Bug 1: cell_recorder false-positive `front=Wall` (KRITISCH)
- Verifiziert am 2026-05-28 mit Roboter in (1,1) [nur B-Wand]: meldet trotzdem `front=Wall right=Wall left=Wall`
- View_direction immer `MainNegative` initial, identisch bei verschiedenen Positionen → wahrscheinlich Grid-Spacing falsch erkannt oder Cell-Center auf Nachbarzelle gemappt
- **Versuch am 2026-05-28**: 35cm-Cap auf forward distance vom Roboter eingebaut (`max_front_distance_from_robot` in CellExtractionConfig). Hat **nicht** geklappt → wieder rausgenommen am 2026-05-29 morgens.
- Code-Stand: wall_detection/cell_extraction.{hpp,cpp} ist auf dem **Original-Stand** (kein Cap)

### Bug 2: plan_executor turn_time undercalibriert
- 180°-Turn-Request wird physisch nur ca. 90° gefahren
- Beweis: view_direction wechselt MainNegative→NormalNegative (90°-Shift), nicht MainNegative→MainPositive (180°-Shift)
- Open-Loop, kein Encoder-Feedback. Empfehlung: smooth_trajectory_node's P-Controller einbinden (Task 3 sowieso)

### Bug 3: Drift-Loop nach erstem Move
- Roboter kommt nach unkorrektem Turn zu nahe an Wand → `execute_plan` blocked → Lost → neue Messung → cell extraction failed → komplett festgefahren

## Empfohlene nächste Schritte (Priorität)

1. **cell_recorder Bug 1 lösen**: RViz-MarkerArray einbauen (`/cell_record_markers`), die zeigen, wo der Algorithmus die Grid-Linien und cell_center hinlegt. Vorbild: `polar.cpp`. Erst dann gezielt debuggen.
2. **plan_executor durch smooth_trajectory_node ersetzen** für Movement: löst Bug 2 + Bug 3 + bedient Task 3 (Odometry-Korrektur via P-Controller)
3. **/pose-Publishing während Plan-Execution (Task 2)**: localization_v2 muss auch externe execute_plan-Aufrufe mithören. Architekturwechsel — plan_executor sollte vermutlich per-Cell Pose-Hooks publishen.
4. **Sound-Integration verifizieren** — Driver muss laufen für store_song/play_song. Aktuell keine Log-Bestätigung dass Songs ankommen.
5. **360°-Scan** statt nur 180°-Front: würde back-Unknown ganz beseitigen, Kandidaten halbieren.

## Build / Deployment-Workflow

```bash
# Lokal editieren (Branch amin-orchestrate)
# Dann auf Pi deployen:
scp Assignment3/map_and_messages/localization.cpp \
    lilac@192.168.0.14:/home/lilac/lilac_ws/src/lilac_fundamentals/src/localization_v2.cpp
scp Assignment3/map_and_messages/cell_recorder.cpp \
    lilac@192.168.0.14:/home/lilac/lilac_ws/src/lilac_fundamentals/src/cell_recorder_v2.cpp

# Build (auf Pi, ~6 min wegen wall_detection-Lib):
ssh lilac@192.168.0.14 "cd ~/lilac_ws && source /opt/ros/humble/setup.bash && \
  colcon build --packages-select lilac_fundamentals --symlink-install"
```

## Smoke-Test (4 Terminals auf Pi)

```bash
# T1: Laser
ros2 launch create_fundamentals laser.launch.py

# T2: Driver (für Sound + diff_drive Services!)
ros2 run create_fundamentals driver.py

# T3: Map
ros2 run lilac_fundamentals publish_map.py

# T4: unser Stack (plan_executor + cell_recorder_v2 + localization_v2)
ros2 launch lilac_fundamentals localization.launch.py
```

Zum Mithören in extra Terminals:
```bash
ros2 topic echo /pose          # Localization-Result
ros2 topic echo Cell           # Cell.msg-Bridge
ros2 topic echo /cell_record   # Debug-String mit cases-Liste
```

Manuelles Triggern (falls Init-Timer von localization_v2 nicht reicht):
```bash
ros2 topic pub --once /measure_cell_request std_msgs/msg/Bool "{data: false}"
```

Bei `"cell extraction failed"`: Roboter mittig in Zelle stellen, Toleranzen lockern:
```bash
ros2 run lilac_fundamentals cell_recorder_v2 --ros-args \
  -p initial_x:=0.4 -p initial_y:=0.4 -p initial_rot_deg:=0.0 \
  -p cell_min_points_per_wall:=10 -p cell_min_wall_coverage:=0.15
```

## Test-Karte (`map.txt`)

```
+---+---+---+
|0,0|0,1 0,2|
+   +   +---+
|1,0 1,1 1,2|
+---+---+   +
|2,0 2,1 2,2|
+---+---+---+

3-Wand-Zellen: (0,0)[T,L,R], (0,2)[T,R,B], (2,0)[L,T,B]
1-Wand-Zelle:  (1,1)[B] — Mitte, sollte EINDEUTIG Front=Free liefern (tut es momentan NICHT, siehe Bug 1)
```

## Wichtige Quirks / Fallstricke

- **Pi-Workspace ist uncommitted** — Stand kann von Branches abweichen; `wall-detection-finni` ist der letzte Snapshot
- **wall-detection-finni Branch hat 2 Commits** auf Remote: `238ea9b` (alter lokaler Stand) und `0cf93d5` (Pi-Snapshot-Tip)
- **`cell_recorder.cpp` Subscriber-Topic ist `/scan_filtered`** (nicht `/scan`)
- **`localization.cpp` Subscriber-Topic ist `Cell`** (Großschreibung, nicht `/cell` oder `/cell_record`)
- **Messages**: `int32 RIGHT=0, TOP=1, LEFT=2, BOTTOM=3` (in Cell.msg) — Reihenfolge nicht standard
- **`publish_map.py` TEAMCOLOR**: schon korrekt auf `lilac` ersetzt
