# Projekt-Kontext: Robotics Fundamentals (Lilac)

TU Berlin Robotics Fundamentals SoSe 2026. Team-Color: **lilac**. Roboter: iRobot Create mit Lidar.

## Pi-Zugang

```bash
ssh lilac@192.168.0.14
```
- Workspace: `/home/lilac/lilac_ws/` (eigenes Git-Repo, **uncommitted** lokal — Stand wird manuell gepflegt)
- ROS-Packages: `~/lilac_ws/src/{create_fundamentals,lilac_fundamentals}/`
- Pi-Snapshot von 2026-05-28 = Branch `wall-detection-finni`. Seit 2026-05-29 weichen `cell_recorder_v2.cpp` (3-Sektor-Hough) und `localization_v2.cpp` (Map-Race-Fix) auf dem Pi davon ab — gespiegelt in `Assignment3/map_and_messages/` auf Branch `amin-orchestrate`.

## Branch-Übersicht (Stand 2026-05-29)

| Branch | Inhalt |
|---|---|
| `main` | Minimale Basis: Assignment1/, Msgs, map.txt, publish_map.py |
| `wall-detection-finni` | **Pi-Snapshot** mit vollständigem ROS-Package, wall_detection-Modul, plan_executor, cell_recorder, smooth_trajectory |
| `assignment3-localization-algorithm` | `Assignment3/map_and_messages/localization.cpp` (WIP) |
| `finn_cell` | `Assignment3/map_and_messages/cell_recorder.cpp` (ältere Grid-basierte Version) |
| `finn_smooth` | `smooth_trajectory_node.cpp` mit P-Controller-Wandhalten |
| `amin-orchestrate` | **AKTUELL** — cell_recorder 3-Sektor-Hough (Robot-Frame). localization.cpp: Map-Race-Fix + Doppel-Trigger-Race-Fix + **Task 2 (Tracking) implementiert** (bietet public `/execute_plan`-Service). Fahr-Knoten = `smooth_trajectory_node` (Service umbenannt `execute_plan`→`drive_segment`). Test-Harness gebaut + 36/36 validiert. Lokal uncommitted gegenüber HEAD = `5f1c5df` |

`launcher`, `wanderer`, `quick-50cm`, `assignment2-task1-plan-to-movement` sind für Assignment 3 nicht relevant.

## Assignment 4 — Aufgabenstellung (AKTUELL, Deadline 2026-06-22 20:59)

> Quelle: `~/Downloads/Lab_Assignment_4.md`. **Baut auf Assignment 3 auf** (Localization, plan_executor, cell_recorder werden weiterverwendet).

1. **Path Planning (10P)** — Roboter startet, **alignt + lokalisiert sich** (= Assignment-3-Task-1, ✅ vorhanden), dann advertised er Service **`/move_to_position`** mit Service-Type **`MoveToPosition.srv`** (von ISIS holen). Bei Aufruf: Roboter fährt **so schnell + smooth wie möglich** zur Zielposition.
   - Maze als **Graph** behandeln → **kürzester Pfad** (Knotensequenz, z.B. BFS/Dijkstra) berechnen → in **Aktionssequenz** übersetzen → ausführen (wie in vorherigen Assignments via plan_executor / smooth_trajectory_node)
   - Launch-File **`planning.launch.py`** — darf **keine** create_fundamentals-Nodes starten
   - **Sound** bei erfolgreichem ODER fehlgeschlagenem Plan
   - Test laut Aufgabe (Driver + Laser werden von Prüfern separat gestartet):
     ```bash
     ros2 launch lilac_fundamentals planning.launch.py
     ros2 service call /move_to_position lilac_fundamentals/srv/MoveToPosition "{x: 3, y: 1}"
     ```
2. **Challenge Dry-Run (10P)** — Roboter muss die **Challenge solo** abschließen (kein anderer Roboter im Maze). Es werden Dateien mit **Gold-Locations** und **Pickup-Sites** bereitgestellt. Challenge-Regeln gelten (eigener Roboter etc.) — Details in den Challenge-Rules.

### Deliverables (A4)
- Modifiziertes Package `lilac_fundamentals`; muss mit create_fundamentals in einem ROS2-Workspace **kompilieren + laufen**; keine nicht-vorinstallierten Dependencies
- Vor Abgabe Compile verifizieren: `cd ~/lilac_ws && rm -rf build install log && colcon build --symlink-install` (**Amin baut, nicht Claude**)
- Zusatzmaterial (Antworten, Erklärungen, Plots) als **eine PDF**
- Beitrags-Schätzung pro (Sub-)Task in Prozent (alle Mitglieder summieren auf 100%)
- Abgabe als **ein ZIP** auf ISIS vor Deadline

> **Hinweis:** Die Aufgabenstellung nennt fälschlich "June 22, 2025" — korrektes Jahr ist **2026** (SoSe 2026).

## Assignment 3 — Fundament (abgeschlossen, wird von A4 weiterverwendet)

1. **Global Localization (10P)** — Roboter startet irgendwo, alignt + lokalisiert sich, dann stop + Sound + `/pose` publishen ✅
2. **Tracking (5P)** — `execute_plan`-Service, Pose-Updates während Fahrt, Lost-Detection + Relocalize, niemals in Wand fahren — **implementiert (2026-05-29), validiert (Harness 36/36)**
   - Aufruf: `ros2 service call /execute_plan lilac_fundamentals/srv/ExecutePlan "{plan: [0,1,1,3]}"`
   - Bei Lost: Warnsound → Plan abbrechen (failure) → relokalisieren
3. **Odometry-Correction (5P)** — Karte + Laser nutzen für Drift-Korrektur — ❌ offen (für A4-Challenge ggf. relevant)
4. **`localization.launch.py`** für Demo, darf publish_map.py + create_fundamentals nicht starten ✅

## Implementierungs-Stand

### ✅ Funktioniert
- create_fundamentals (Treiber, Services für diff_drive, store_song, play_song)
- Laser auf `/scan_filtered`
- `wall_detection/`-Modul (Hough-Library: `buildPointHoughTable` + `findBestClusters` werden vom neuen cell_recorder weitergenutzt; die Grid-/Feld-/Cell-Extraction-Stufen darüber werden nicht mehr aufgerufen)
- `plan_executor` (execute_plan-Service) — laut Amin **korrekt kalibriert** (Stand 2026-05-29)
- `smooth_trajectory_node` mit Wand-Following (P-Controller auf `finn_smooth`)
- Sound-Infrastruktur (example_song.py als Referenz)
- **`cell_recorder_v2.cpp`** komplett umgebaut (2026-05-29):
  - 3-Sektor-Ansatz im **Roboter-Frame**: Front (±15° um 0°), Left (±15° um +90°), Right (±15° um -90°)
  - Pro Sektor: Scan-Punkte sammeln → `buildPointHoughTable` mit θ ∈ Wand-Normal ±30° → `findBestClusters` → Cluster mit höchster Score
  - Geometrie-Test: Schnittpunkt der Hough-Linie mit Sektor-Mittelachse muss in Distanz-Fenster liegen
  - Default-Fenster: Front **0.16–0.36 m**, Seiten **0.22–0.46 m** (Amin getuned, +6 cm Erweiterung je Seite)
  - Output: `Cell.msg` mit walls[] (Cell::TOP/LEFT/RIGHT-Konstanten) + Debug-String auf `/cell_record` mit `name=Wall|Free(pts=…, rho=…, theta=…, score=…, intersect=…)` pro Sektor
  - Komplett stateless bzgl. Pose: kein `current_position_`, kein `laser_offset_x`, keine Welt-Transformation, kein `view_direction`, kein Grid
  - Back-Sektor wird gar nicht gemessen → `Cell::BOTTOM` wird nie publishet (localization toleriert via `cell_matches`)
- **`localization_v2.cpp`** (auf Pi unter `localization_v2.cpp`): Variante B + Map-Race-Fix (2026-05-29):
  - Map-Frame Heading-Tracking (kein rotated_maze mehr)
  - `plan_exec_belief_` spiegelt plan_executor's internen `current_direction_`
  - `relative_turn` in Quartern CCW als Bewegungs-Primitiv
  - `cell_matches()` mit back=Unknown Toleranz
  - execute_plan-Client, play_song/store_song-Clients, diff_drive-Stop
  - Lost-Recovery resettet komplett
  - Map-Spam-Fix (Log nur einmal)
  - **NEU (2026-05-29)**: `map_callback` re-triggert `request_cell_measurement()`, falls die Map nach der ersten Cell-Message ankommt (Race-Fix gegen Hang in Init-Phase)

### ❌ Fehlt komplett
- `/pose`-Publishing während Plan-Execution (Task 2)
- Map-basierte Odometry-Korrektur (Task 3)
- Sound-Bestätigung im Log (Driver muss laufen für store/play_song)
- **Test-Harness `localization_test_harness.py`** zum Verifizieren von localization_v2 ohne Hardware (siehe eigener Abschnitt unten)

### 🔄 Smoke-Test Status (2026-05-29)
- Build mit altem (vor-Swap-Fix) cell_recorder lief erfolgreich, erste Localization fand `(1,1, heading=0)` mit 1 Kandidat nach 1 Forward-Move — Resultat war aber durch den Links/Rechts-Sektor-Swap-Bug möglicherweise verzerrt
- Swap-Bug am 2026-05-29 spät identifiziert (Amin: physisch Wand rechts → Code meldete Wall **links**) und im Source gefixt: Sektor `left` ist jetzt sector_center=+90°, `right` ist -90° (siehe Sektor-Spec-Tabelle in `measureAndPublish`)
- Map-Race-Fix im selben Schritt deployed
- **Beide Änderungen aktuell deployed aber noch nicht gebaut** — Amin baut manuell

## Wand-Detektion Pipeline (neu, im `cell_recorder_v2.cpp`)

Die alte Pipeline (Field/Grid/ObservedCell/GeneratedCellCase aus `wall_detection/`) wird **nicht mehr aufgerufen**. Stattdessen pro Trigger-Anfrage:

```
LaserScan (im Roboter-Frame, kein Offset, keine Welt-Transformation)
   │
   ├─► Sektor "front"  (angle ∈ [-15°, +15°])
   ├─► Sektor "left"   (angle ∈ [+75°, +105°])
   └─► Sektor "right"  (angle ∈ [-105°, -75°])
       │
       └─► je Sektor:
              Point2D[]   (x=range·cos(angle), y=range·sin(angle))
                 ↓ buildPointHoughTable (θ ∈ Wand-Normal ±30°, θ-step 1°)
              PointHoughTable
                 ↓ findBestClusters (rho_threshold=0.01, min_score=15)
              Cluster[]
                 ↓ Cluster mit höchster Score auswählen
              (ρ, θ)
                 ↓ Schnittpunkt mit Sektor-Mittelachse:
                     Front: x = ρ / cos(θ)         → akzeptiert wenn x ∈ [0.16, 0.36]
                     Seiten: y = ρ / sin(θ); |y| → akzeptiert wenn ∈ [0.22, 0.46]
              WallResult ∈ {Wall, Free}
                 ↓ falls Wall: cell_label (Cell::TOP / LEFT / RIGHT) in walls[]
       
Cell.msg{walls[]} publishen + String auf /cell_record (Debug pro Sektor)
```

Sektor-Convention (ROS REP 103: +x vorne, +y links, −y rechts):
- `front`: sector_center=0°, theta_normal_center=0°, cell_label=Cell::TOP
- `left`:  sector_center=+90°, theta_normal_center=+90°, cell_label=Cell::LEFT
- `right`: sector_center=-90°, theta_normal_center=-90°, cell_label=Cell::RIGHT

Sektor-Halbbreite und θ-Range sind als ROS-Parameter `sector_half_width_deg=15.0` und `theta_half_range_deg=30.0` exposed; alle Distanz-Fenster ebenfalls per Parameter änderbar (`dist_front_min/max`, `dist_side_min/max`).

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

## Behobene Bugs (historisch, 2026-05-28/29)

### ~~Bug 1: cell_recorder false-positive `front=Wall`~~ (gelöst durch Umbau)
- Alte Grid-/Cell-Extraction-Pipeline lieferte konsistent `front=Wall right=Wall left=Wall` in (1,1)
- **Gelöst** durch kompletten Umbau auf 3-Sektor-Hough-Ansatz (2026-05-29). Cell-Center-Estimation fällt komplett weg.

### ~~Map-Race~~ (gelöst 2026-05-29)
- Wenn `Cell.msg` vor `/map` ankam: `localization` verwarf Cell, kein neuer Trigger → Pipeline-Hang
- **Gelöst**: `map_callback` re-triggert `request_cell_measurement()` falls noch nicht `first_move_done_`

### ~~Links/Rechts-Sektor-Swap~~ (gelöst 2026-05-29)
- Erste Version des neuen cell_recorder hatte `sector_center` für left/right vertauscht (-90° vs +90°)
- Physisch rechts Wand → Code meldete LEFT-Wall
- **Gelöst**: Sektor-Specs umgedreht, ROS REP 103 jetzt eingehalten

## Empfohlene nächste Schritte (Priorität für Assignment 4)

1. **`MoveToPosition.srv` von ISIS holen** + im Package definieren (analog ExecutePlan.srv). Felder laut Aufgabe: `x`, `y` (Zielzelle). Genaues Format/Response von ISIS bestätigen.
2. **Path-Planner-Node bauen (Task 1, 10P)**: Maze als Graph (9 Zellen, Kanten = freie Durchgänge laut `map.txt`/`/map`). Service-Server `/move_to_position` → BFS/Dijkstra von aktueller (lokalisierter) Pose zur Zielzelle → Knotensequenz → Aktionssequenz (relative Turns + Forward, kompatibel mit plan_executor/`execute_plan`). Reihenfolge: erst align+localize (A3-Pipeline) → dann auf Service warten.
3. **`planning.launch.py`** schreiben: startet plan_executor + cell_recorder_v2 + localization_v2 + neuen Path-Planner. **Keine** create_fundamentals-Nodes (Driver/Laser starten Prüfer separat). publish_map.py-Frage klären (analog localization.launch.py).
4. **Sound bei Plan-Erfolg/Fehlschlag** (Task 1 Anforderung) — store_song/play_song, Driver muss laufen.
5. **Challenge Dry-Run (Task 2, 10P)**: Gold-Locations + Pickup-Sites einlesen (Dateiformat von ISIS/Challenge-Rules klären), solo-Challenge-Logik. Challenge-Rules besorgen.
6. **Smooth + schnell fahren**: Aufgabe fordert „so schnell + smooth wie möglich" — `smooth_trajectory_node` (P-Controller, `finn_smooth`) als Fahr-Backend evaluieren statt reinem plan_executor.

### A3-Restpunkte, falls für Challenge nötig
- **Map-basierte Odometry-Correction (A3 Task 3)**: Drift mit Laser+Karte korrigieren — wird bei längeren Challenge-Pfaden relevant.
- **360°-Scan** statt nur Front-Sektor: Back-Sektor möglich, Kandidatenmenge halbieren. Nice-to-have.

## Build / Deployment-Workflow

**WICHTIG für Claude:** Niemals selbst builden. Amin baut manuell. Claude deployed (scp) und stoppt da. Build-Befehl nur als Referenz für Amin angeben, nicht ausführen.

```bash
# Lokal editieren (Branch amin-orchestrate)
# Dann auf Pi deployen (Claude darf das machen):
scp Assignment3/map_and_messages/localization.cpp \
    lilac@192.168.0.14:/home/lilac/lilac_ws/src/lilac_fundamentals/src/localization_v2.cpp
scp Assignment3/map_and_messages/cell_recorder.cpp \
    lilac@192.168.0.14:/home/lilac/lilac_ws/src/lilac_fundamentals/src/cell_recorder_v2.cpp

# Build (NUR Amin macht das, auf Pi, ~6 min wegen wall_detection-Lib):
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
ros2 topic echo Cell           # Cell.msg (walls[]-Array, Robot-Frame)
ros2 topic echo /cell_record   # Debug-String: front=…(pts=,rho=,theta=,score=,intersect=) | left=… | right=…
```

Manuelles Triggern (falls Init-Timer von localization_v2 nicht reicht):
```bash
ros2 topic pub --once /measure_cell_request std_msgs/msg/Bool "{data: false}"
```

cell_recorder solo testen (ohne Localization, ohne Movement):
```bash
# T1: Laser  (siehe oben)
# T2: ros2 run lilac_fundamentals cell_recorder_v2
# T3: ros2 topic pub --once /measure_cell_request std_msgs/msg/Bool "{data: false}"
# Output kommt in T2 + auf /cell_record
```

Distanz-Fenster live tunen (ohne Restart):
```bash
ros2 param set /cell_recorder dist_front_max 0.40
ros2 param set /cell_recorder dist_side_max  0.46
ros2 param list /cell_recorder    # zeigt alle Parameter
```

## Test-Harness (Simulation ohne Hardware) — TODO

**Ziel:** localization_v2 verifizieren und schrittweise debuggen, ohne den Roboter fahren zu lassen. Begründung: cell_recorder_v2 funktioniert solo laut Amin korrekt (Stand 2026-05-29), die Unsicherheit liegt jetzt in der Localization-Logik (Kandidatenfilterung, Heading-Tracking, execute_plan-Sequenz, Lost-Recovery). Ein Simulator iteriert in Sekunden statt Minuten und schließt physikalische Drift als Fehlerquelle aus.

**Implementierung:** `Assignment3/map_and_messages/localization_test_harness.py` (Python-Node), ersetzt die komplette Hardware-Seite:

| Ersetzt | Wie |
|---|---|
| `plan_executor` | Service-Server `execute_plan` — returnt sofort `success=True`, updated intern die "wahre" Position gemäß Plan |
| `cell_recorder_v2` | Subscriber auf `/measure_cell_request`, publisht `Cell.msg` auf Topic `Cell` mit walls[] passend zur wahren Position (im Robot-Frame, transformiert per Heading) |
| `driver.py`-Services | Stub-Server für `play_song`, `store_song`, `diff_drive` — alle no-op, returnen success |
| `publish_map.py` | Optional, kann weiterlaufen; Harness liest `map.txt` selbst für die wahre Wand-Abfrage |

**ROS-Parameter** (start-config):
- `true_row` (int, default 0)
- `true_col` (int, default 0)
- `true_heading` (int, default 1=UP — Map-Frame-Konvention von localization_v2)

**Workflow:**
```bash
# T1: Map
ros2 run lilac_fundamentals publish_map.py

# T2: Test-Harness mit gewünschter Start-Pose
ros2 run lilac_fundamentals localization_test_harness.py \
  --ros-args -p true_row:=0 -p true_col:=0 -p true_heading:=1

# T3: Localization (nur dieses Binary, ohne plan_executor + cell_recorder!)
ros2 run lilac_fundamentals localization_v2

# T4: Beobachten
ros2 topic echo /pose
```

**Erwartung:** localization_v2 publishet am Ende `/pose` = `(true_row, true_col, true_heading)`. Wenn nicht → Logik-Bug isoliert.

**Erweiterungs-Optionen** (später, falls nötig):
- Random Start-Pose (Parameter `random_start`) für Stress-Test über alle Konfigurationen
- "Sensor-Noise" durch zufälliges Vertauschen einzelner walls[] — testet Lost-Recovery
- Multi-Run-Skript das alle 9 Zellen × 4 Headings durchspielt und Erfolgsrate ausgibt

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
1-Wand-Zelle:  (1,1)[B] — Mitte, sollte EINDEUTIG Front=Free liefern
```

## Wichtige Quirks / Fallstricke

- **Pi-Workspace ist uncommitted** — Stand kann von Branches abweichen; `wall-detection-finni` ist der letzte Snapshot von 2026-05-28
- **wall-detection-finni Branch hat 2 Commits** auf Remote: `238ea9b` (alter lokaler Stand) und `0cf93d5` (Pi-Snapshot-Tip)
- **`cell_recorder.cpp` Subscriber-Topic ist `/scan_filtered`** (nicht `/scan`)
- **`localization.cpp` Subscriber-Topic ist `Cell`** (Großschreibung, nicht `/cell` oder `/cell_record`)
- **Messages**: `int32 RIGHT=0, TOP=1, LEFT=2, BOTTOM=3` (in Cell.msg) — Reihenfolge nicht standard
- **ROS-Konvention (REP 103)**: Roboter-Frame `+x` = vorne, `+y` = links, `−y` = rechts. cell_recorder-Sektoren entsprechend orientiert.
- **`Cell.msg::walls[]` ist im Roboter-Frame**, nicht Map-Frame — Übersetzung macht localization via `robot_to_map_label(rl, h) = (h + rl - 1 + 4) % 4`
- **`publish_map.py` TEAMCOLOR**: schon korrekt auf `lilac` ersetzt
- **Cell::BOTTOM wird vom neuen cell_recorder nie publishet** (kein Back-Sektor); localization toleriert das in `cell_matches` als back=Unknown
