# Lösungsbeschreibung — Lab Assignment 3 (Team lilac)

## Architektur-Überblick

Unsere Lösung besteht aus drei ROS2-Knoten, die gemeinsam über die Launch-Datei
gestartet werden:

- **Wand-Erkenner** — erkennt aus dem Laserscan, welche Wände um den Roboter herum
  stehen.
- **Lokalisierung** — die zentrale Logik: hält die Karte, schätzt die Position und
  veröffentlicht `/pose`. Bietet außerdem den `execute_plan`-Service an.
- **Fahr-Knoten (Smooth-Moving)** — fährt den Roboter eine Zelle weit, wenn die
  Lokalisierung das anfordert.

Die Lokalisierung arbeitet **zellenweise**: Der Roboter schaut sich seine aktuelle
Zelle an, fährt eine Zelle weiter, schaut wieder, und engt so seine Position
Schritt für Schritt ein.

## Schritt für Schritt — was passiert

1. **Wände erkennen.** Sobald eine Messung angefordert wird, wertet der
   Wand-Erkenner den Laserscan in drei Richtungen aus — vorne, links und rechts —
   und meldet pro Richtung, ob dort eine Wand steht oder frei ist. Das Ergebnis ist
   eine Liste der Wände der aktuellen Zelle.

2. **Erste Schätzung (Lokalisierung).** Aus dieser ersten Wand-Beobachtung erstellt
   der Roboter eine Schätzung, wo in der Karte er sich befinden könnte.
   *(TODO: Beschreibung, wie die Lokalisierung intern aus Beobachtung + Karte die
   Position bestimmt.)*

3. **Fahren und verfeinern.** Solange die Position noch nicht eindeutig ist, sucht
   sich der Roboter eine freie Fahrtrichtung, fährt eine Zelle weiter und misst dort
   erneut die Wände. Mit jeder neuen Messung wird die Schätzung weiter eingegrenzt.
   *(TODO: Beschreibung, wie die Schätzung nach jeder Fahrt aktualisiert/gefiltert
   wird.)*

4. **Lokalisiert.** Sobald die Position eindeutig feststeht, hält der Roboter an,
   spielt einen Bestätigungston ab und veröffentlicht seine Position und
   Orientierung auf `/pose`.

## Task 1 — Global Localization (10 P)

Der Roboter startet an einer unbekannten Stelle, richtet sich an einer Zelle aus
und lokalisiert sich nach dem oben beschriebenen Vorgehen (Wände messen → fahren →
Schätzung eingrenzen). Sobald die Position eindeutig ist, **stoppt** er, **spielt
einen Ton** und **publiziert `/pose`** (Zeile, Spalte, Orientierung im Map-Frame).

*(TODO: Detaillierte Beschreibung der Lokalisierungs-Logik.)*

## Task 2 — Tracking (5 P)

Nach der Lokalisierung bietet die Lokalisierung den **`execute_plan`-Service** an.
Der Plan besteht aus absoluten Map-Richtungen (UP bezieht sich auf die Karte, nicht
auf den Roboter). Beim Abfahren passiert pro Schritt Folgendes:

- **Sicherheit zuerst:** Vor jedem Fahrschritt prüft der Roboter anhand der Karte,
  ob in Fahrtrichtung eine Wand steht. Falls ja, wird der Plan abgelehnt — der
  Roboter fährt nie in eine Wand.
- **Fahren und nachmessen:** Ist der Weg frei, fährt der Roboter eine Zelle weiter
  und misst danach erneut die Wände.
- **Position laufend mitführen:** Nach jeder Zelle wird die Schätzung aktualisiert
  und `/pose` neu veröffentlicht.
- **Verloren-Erkennung:** Passt die Messung nach einer Fahrt nicht mehr zur
  erwarteten Position, gilt der Roboter als „verloren". Dann spielt er einen
  **Warnton**, bricht den Plan mit Fehler ab und **lokalisiert sich neu**, bevor er
  auf den nächsten Plan wartet.

## Task 3 — Odometrie-Korrektur (5 P)

Für die Drift-Korrektur verwenden wir unser **Smooth-Moving aus Hausaufgabe 2**
weiter: Beim Fahren hält ein Regler den Roboter mittig in der Gasse und gleicht so
laufende Abweichungen aus. Diese Komponente haben wir bereits in Assignment 2
gebaut und für Assignment 3 unverändert übernommen.

## Demonstration / Launch

Die Launch-Datei startet ausschließlich unsere drei Knoten (Wand-Erkenner,
Lokalisierung, Fahr-Knoten) — **nicht** den Map-Publisher und **keinen** Knoten der
vorgegebenen Roboter-Treiber; diese werden separat gestartet. Beim Stoppen des
Launch hält der Roboter sofort an.
