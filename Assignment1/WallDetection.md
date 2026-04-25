# Wall Detection – Testanleitung

## 1. Node starten
Nach dem Build des Workspaces: ros2 run wall_detection wall_detection_node

## 2. RViz starten
In einem neuen Terminal: ros2 run rviz2 rviz2


## 3. RViz konfigurieren
- Unten links auf **Add** klicken
- **MarkerArray** zweimal hinzufügen:
  - einmal für **Wall Detection Marker**
  - einmal für **Field Marker**

## 4. Marker Bedeutung

### Wall Detection Marker
- Blau: Eingabepunkte
- Rot: erkannte Wände
- Grün: Roboterposition (Origin)

### Field Marker
- Orange: Mittelpunkt des Feldes
- Grün: rekonstruierte Wände (freie Seiten)
- Gelb: erkannte Wände

## 5. Testdaten senden

### Beispiel 1: Zwei parallele Wände
ros2 service call /detect_walls wall_detection_interfaces/srv/DetectWalls "{points: [
{x: -2.00, y: -1.58}, {x: -1.50, y: -1.54}, {x: -1.00, y: -1.50}, {x: -0.50, y: -1.46}, {x: 0.00, y: -1.42}, {x: 0.50, y: -1.38}, {x: 1.00, y: -1.34}, {x: 1.50, y: -1.30}, {x: 2.00, y: -1.26},
{x: -1.95, y: 1.54}, {x: -1.45, y: 1.49}, {x: -0.95, y: 1.44}, {x: -0.45, y: 1.39}, {x: 0.05, y: 1.34}, {x: 0.55, y: 1.29}, {x: 1.05, y: 1.24}, {x: 1.55, y: 1.19}
]}"

### Beispiel 2: Drei Wände
ros2 service call /detect_walls wall_detection_interfaces/srv/DetectWalls "{points: [
{x: -2.00, y: -1.50}, {x: -1.50, y: -1.50}, {x: -1.00, y: -1.50}, {x: -0.50, y: -1.50}, {x: 0.00, y: -1.50}, {x: 0.50, y: -1.50}, {x: 1.00, y: -1.50}, {x: 1.50, y: -1.50}, {x: 2.00, y: -1.50},

{x: -2.00, y: 1.50}, {x: -1.50, y: 1.50}, {x: -1.00, y: 1.50}, {x: -0.50, y: 1.50}, {x: 0.00, y: 1.50}, {x: 0.50, y: 1.50}, {x: 1.00, y: 1.50}, {x: 1.50, y: 1.50}, {x: 2.00, y: 1.50},

{x: -2.00, y: -1.50}, {x: -2.00, y: -1.00}
]}"

## 6. Ergebnis und Nutzung
- Punkte → Wände → Rechteckfeld
- Rechteckfeld enthält Mittelpunkt ecken und wände 
- Dieser Mittelpunkt kann direkt als Zielpunkt verwendet werden

## 7. Nächster Schritt (Bewegung zum Mittelpunkt)

Für die vollständige Lösung werden drei Funktionen benötigt:

### 1. Messung → Punkte
- Scannen
- Roboter dreht sich einmal um 180°
- nochmal scannen
- Messungen werden in Punkte (x,y) umgerechnet
- Ursprung kann initial (0,0) sein

Wichtig:
- Entweder Orientierung mitführen (Winkel merken)
- oder nach Messung wieder zurückdrehen

### 2. Feldberechnung
- Punkte → Linien (Hough)
- Linien → Wände
- Wände → Rechteckfeld

→ bereits implementiert

### 3. Bewegung zum Zielpunkt
- Funktion: `moveTo(x, y)`
- Input: Mittelpunkt des Feldes
- Roboter fährt vom aktuellen Punkt zum Ziel

Minimalanforderung:
- keine globale Lokalisierung nötig
- Bewegung relativ zum Startpunkt ausreichend

## Gesamtfluss

1. Messung durchführen (inkl. 180° Drehung)
2. Punkte generieren
3. Wall Detection + Feld rekonstruieren
4. Mittelpunkt berechnen
5. Roboter fährt zum Mittelpunkt

→ Aufgabe damit vollständig lösbar
