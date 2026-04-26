# Wanderer – Programmablauf

## Überblick

Der Wanderer ist ein ROS-Node, der einen Roboter autonom durch eine Umgebung navigiert. Er scannt kontinuierlich seine Umgebung mit einem Laser-Sensor, fährt geradeaus, und weicht Hindernissen aus, indem er die Richtung wechselt.

---

## Ablauf (Schritt für Schritt)

### 1. Initialisierung

- Der ROS-Node wird unter dem Namen `wanderer` gestartet
- Es wird ein **Subscriber** auf das Topic `scan_filtered` registriert → empfängt LaserScan-Daten
- Es wird ein **ServiceClient** für `diff_drive` erstellt → steuert die Räder des Roboters (links/rechts)

---

### 2. Hauptschleife (10 Hz)

Die Schleife läuft so lange, bis ROS beendet wird (`ros::ok()`). Pro Durchlauf passiert folgendes:

#### Schritt A – Scan auslesen (`ros::spinOnce`)
- Die neuesten LaserScan-Daten werden aus dem Topic `scan_filtered` gelesen
- Die Funktion `minFrontDistance()` berechnet den **kleinsten Abstand** im vorderen Bereich (ca. 60° Sichtfeld, zentriert auf den mittleren Strahl)

#### Schritt B – Entscheidung: Wand oder freier Weg?

```
Abstand < 0.5 m  →  Hindernis erkannt  →  Drehen
Abstand ≥ 0.5 m  →  Weg frei           →  Vorwärts fahren
```

---

### 3. Fall A: Weg frei → Vorwärts fahren

- Der `diff_drive`-Service wird mit `left = 10, right = 10` aufgerufen
- Der Roboter fährt geradeaus
- Im nächsten Schleifendurchlauf wird erneut gescannt

---

### 4. Fall B: Hindernis erkannt → Drehen

- Der `diff_drive`-Service wird mit entgegengesetzten Werten aufgerufen:
  - z.B. `left = -5, right = +5` → Drehung nach links
  - oder `left = +5, right = -5` → Drehung nach rechts
- Die Drehrichtung **wechselt bei jedem Hindernis** (links → rechts → links → …), um zu verhindern, dass der Roboter sich im Kreis dreht
- Der Roboter dreht sich für **1 Sekunde**, dann wird erneut gescannt

---

### 5. Beenden

Wenn der Node beendet wird (z.B. durch `Ctrl+C`):
- Der Roboter wird mit `left = 0, right = 0` gestoppt

---

## Flussdiagramm

```
Start
  │
  ▼
Initialisierung (ROS Node, Subscriber, ServiceClient)
  │
  ▼
┌─────────────────────────────┐
│        Hauptschleife        │◄──────────────────┐
│                             │                   │
│  1. Scan auslesen           │                   │
│  2. minFrontDistance() = d  │                   │
│                             │                   │
│  d < 0.5 m? ───► JA ──────►│ Drehen (1 Sek.)   │
│      │                      │ Richtung wechseln  │
│     NEIN                    │                   │
│      │                      │                   │
│      ▼                      │                   │
│  Vorwärts fahren            │                   │
└─────────────────────────────┘                   │
  │                                               │
  └───────────────────────────────────────────────┘
  │
  ▼ (bei Beenden)
Roboter stoppen (0 / 0)
```

---

## Wichtige Parameter

| Konstante          | Wert   | Bedeutung                              |
|--------------------|--------|----------------------------------------|
| `OBSTACLE_THRESHOLD` | 0.5 m | Mindestabstand, ab dem gedreht wird   |
| `DRIVE_SPEED`      | 10     | Vorwärtsgeschwindigkeit (links + rechts)|
| `TURN_SPEED`       | 5      | Drehgeschwindigkeit                    |
| `TURN_DURATION`    | 1.0 s  | Dauer einer Drehbewegung              |

---

## Verwendete ROS-Topics und Services

| Typ        | Name            | Beschreibung                        |
|------------|-----------------|-------------------------------------|
| Subscriber | `scan_filtered` | Empfängt LaserScan-Daten            |
| Service    | `diff_drive`    | Steuert linkes und rechtes Rad      |
