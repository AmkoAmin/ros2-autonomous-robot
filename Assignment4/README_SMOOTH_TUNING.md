# Smooth Move und Cell Recorder Tuning

Kurze Notiz, welche Parameter fuer schnellere/schoenere Moves und robustere
Messungen wichtig sind. Die Parameter koennen beim Start gesetzt werden oder
zur Laufzeit mit `ros2 param set`.

## Smooth Moves

Gilt fuer `plan_executor_smooth_adaptive` und auch fuer den alten
`smooth_trajectory_node`, weil beide die gleiche `smooth_moves`-Logik nutzen.

Wichtige Parameter:

- `speed`: Grundgeschwindigkeit fuer Gerade und Kurven. Hoeher = schneller.
- `turn_speed`: Geschwindigkeit fuer Drehungen auf der Stelle.
- `short_wheel_ratio`: Kurvenradius. Kleiner = engere Kurve, groesser = weitere Kurve.
- `short_time_speed_ratio`: Dauer der Kurve. Groesser = Kurve laeuft laenger.
- `half_straight_time_speed_ratio`: Dauer einer halben Gerade.
- `straight_time_speed_ratio`: wird als Referenz fuer gerade Fahrten genutzt.
- `speed_initial_ratio`: Startgeschwindigkeit relativ zu `speed`.
- `speedup_factor`: wie stark die Gerade nach einem Segment beschleunigt.
- `move_settle_ms`: Pause/Stop nach einem Move im Smooth-Adaptive-Executor.

Beispiel: langsamere, kontrollierte Fahrt mit engerer Kurve:

```bash
ros2 run lilac_fundamentals plan_executor_smooth_adaptive --ros-args --log-level debug \
  -p speed:=8.0 \
  -p short_wheel_ratio:=0.45 \
  -p short_time_speed_ratio:=28.0 \
  -p move_settle_ms:=50
```

Faustregeln:

- Kurve enger machen: `short_wheel_ratio` kleiner setzen, z.B. `0.45` oder `0.40`.
- Kurve weiter machen: `short_wheel_ratio` groesser setzen, z.B. `0.55`.
- Kurve laenger fahren: `short_time_speed_ratio` groesser setzen.
- Kurve kuerzer fahren: `short_time_speed_ratio` kleiner setzen.
- Mehr Speed: `speed` erhoehen, danach Kurven und Geraden neu pruefen.
- Weniger Stop zwischen Moves: `move_settle_ms` auf `0` oder `50` setzen.

Waehrend der Node laeuft:

```bash
ros2 param set /smooth_adaptive_plan_executor short_wheel_ratio 0.45
ros2 param set /smooth_adaptive_plan_executor short_time_speed_ratio 28.0
ros2 param set /smooth_adaptive_plan_executor speed 8.0
ros2 param set /smooth_adaptive_plan_executor move_settle_ms 0
```

## Geradeaus-Alignment

Bei geraden Segmenten wird mit den Seitenwaenden korrigiert.

Wichtige Parameter:

- `wall_target_distance`: Zielabstand zu einer Seitenwand.
- `wall_min_distance` / `wall_max_distance`: Bereich, in dem Seitenwaende als gueltig gelten.
- `wall_kp_factor`: Staerke der Korrektur. Hoeher = aggressiveres Alignment.
- `wall_max_delta_ratio`: maximale Links/Rechts-Korrektur relativ zur Geschwindigkeit.
- `wall_sample_half_window`: wie viele Laserwerte um links/rechts gemittelt werden.
- `wall_control_period_ms`: wie oft waehrend der Gerade korrigiert wird.

Wenn der Roboter auf Geraden schlingert, `wall_kp_factor` kleiner machen.
Wenn er zu langsam korrigiert, `wall_kp_factor` leicht groesser machen.

## Cell Recorder Adaptive

Node:

```bash
ros2 run lilac_fundamentals cell_recorder_adaptive --ros-args --log-level debug
```

### Center-Messung

Wichtige Parameter:

- `min_score`: Punkte/Score, ab wann eine Wand sicher als Wand gilt.
- `unknown_min_score`: Punkte/Score, ab wann eine Wand als unknown gilt.
- `sector_half_width_deg`: Breite des Suchbereichs vorne/links/rechts.
- `theta_half_range_deg`, `theta_step_deg`, `rho_threshold`: Hough/Line-Fit-Tuning.
- `dist_front_min`, `dist_front_max`: erlaubter Abstand fuer Frontwand.
- `dist_side_min`, `dist_side_max`: erlaubter Abstand fuer Seitenwaende.

Strenger machen:

- `min_score` und `unknown_min_score` erhoehen.

Lockerer machen:

- `min_score` und `unknown_min_score` senken.

### Boundary-Messung

Das ist fuer Smooth-Adaptive am wichtigsten.

Wichtige Parameter:

- `boundary_min_points_per_wall`: Punkte, ab wann eine Boundary-Wand sicher gilt.
- `boundary_unknown_min_points_per_wall`: Punkte, ab wann sie als unknown gilt.
- `boundary_min_wall_coverage`: Mindestabdeckung der Wand.
- `boundary_front_x_tolerance`: Toleranz, wenn der Roboter nicht perfekt an der Boundary steht.
- `boundary_side_y_tolerance`: Toleranz, wenn der Roboter seitlich nicht perfekt steht.
- `boundary_front_side_margin`: seitlicher Spielraum bei der Frontwand.
- `boundary_side_back_margin`: wie weit die Seitenwand hinten beginnen darf.
- `boundary_side_front_margin`: wie weit die Seitenwand vorne reichen darf.
- `boundary_max_used_range`: maximale Laser-Reichweite fuer Boundary-Auswertung.

Robuster gegen falsche X/Y-Position:

```bash
ros2 run lilac_fundamentals cell_recorder_adaptive --ros-args --log-level debug \
  -p boundary_front_x_tolerance:=0.16 \
  -p boundary_side_y_tolerance:=0.16 \
  -p boundary_front_side_margin:=0.12 \
  -p boundary_side_back_margin:=0.00 \
  -p boundary_side_front_margin:=0.14 \
  -p boundary_min_wall_coverage:=0.12
```

Strengere Boundary-Erkennung, wenn falsche Waende erkannt werden:

```bash
ros2 run lilac_fundamentals cell_recorder_adaptive --ros-args --log-level debug \
  -p boundary_min_points_per_wall:=120 \
  -p boundary_unknown_min_points_per_wall:=50 \
  -p boundary_min_wall_coverage:=0.18
```

Wenn echte Waende zu oft fehlen, die Werte wieder senken, z.B.:

```bash
ros2 run lilac_fundamentals cell_recorder_adaptive --ros-args --log-level debug \
  -p boundary_min_points_per_wall:=8 \
  -p boundary_unknown_min_points_per_wall:=4 \
  -p boundary_min_wall_coverage:=0.12
```

## Messung manuell ausloesen

Center:

```bash
ros2 topic pub --once /cell_measurement_request lilac_fundamentals/msg/CellMeasurementRequest "{mode: 0, back_is_free: false}"
```

Boundary:

```bash
ros2 topic pub --once /cell_measurement_request lilac_fundamentals/msg/CellMeasurementRequest "{mode: 1, back_is_free: false}"
```

Debug-Ausgaben:

```bash
ros2 topic echo /AdaptiveCell
ros2 topic echo /cell_record
ros2 topic echo /cell_measurement_request
```
