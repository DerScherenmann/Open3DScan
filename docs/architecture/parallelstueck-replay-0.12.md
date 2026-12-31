# Parallelstück: Fehlertrennung im Replay von Fusion #5

Experiment, kein Produktstandard. Keine Änderung der gespeicherten Scans. Alle Längen mm. Ausgangslage: 946 Frames, Classic, Support 1, keine Komponentenfilterung, 0,20 Raster, 0,40 TSDF-Band, gleiches Gewicht. In diesem Journal hat kein Frame LaserDetail: keine IDs oder Kamera-Posen zur unabhängigen Rohbild-Rekonstruktion. Die 3D-Punkte liegen bereits registriert vor. Nicht mit IR-Rohdaten gleichsetzen.

## Reproduktion

Aktiven Timeline-Pfad am Cursor des direkten Rezepts in Reihenfolge lesen. Für die Auswahl Pose der Einzelquelle anwenden, aber originale Fusionskoordinaten und Rays integrieren, leere Frames mitzählen. Puffer |X| ≤ 50, |Y| ≤ 2, −21 ≤ Z ≤ 1: 49730 Punkte. Innenfenster |X| < 45, −18 < Z < −2: 34206 Punkte aus 554 Bildern. Winkel zur Y-Achse ohne Vorzeichen P05/50/95 = 49,83/52,08/56,84°. Für |Y| < 0,6 nach Ausgleich Y=aX+bZ+c: Streuung 52,56 µm vor Fusion, davon 30,23 µm Streuung der nach Punktzahl gewichteten Bildmittel und 42,99 µm innerhalb der Bilder. Kein kausaler Nachweis von Trackingdrift.

`integrate_frame_reported`, anschließend `extract_mesh(1.)`. Nur referenzierte Vertices im Innenfenster mit |Y| < 0,6, jeweils neu angepasste Ebene. Bedeckung: XZ-Raster 0,05, Dreiecke an Zellmitten baryzentrisch testen, alle drei Vertices |Y| < 0,6, |X| < 46, −19 < Z < −1. Baseline reproduziert die Bedeckungsmaske von #5 pixelgleich. Keine Lochreparatur. Lokale Richtung über `ReplayNormals`, Kamerastrahl separat als Blickrichtung. Experimenteller Radius ersetzt nur den runden tangentialen Fußabdruck `vs * 1.25` im isolierten scan-slam-Build; Suchreichweite wie im Bestand. Kein neues Voxelraster.

| Eingabe / Richtung | Radius | Streuung Vertices µm | P95 absolut µm | Bedeckung % |
|---|---:|---:|---:|---:|
| Original / Strahl | 0,25 | 37,35 | 71,89 | 97,692 |
| Gitter um 0,1 je Achse versetzt / Strahl | 0,25 | 38,22 | 72,13 | 97,754 |
| Kontrollpunkte auf Y=0,032 gesetzt / Strahl | 0,25 | 26,17 | 52,02 | 97,899 |
| Gleiche Kontrolle / ±Y zum Strahl orientiert | 0,25 | <0,01 | <0,01 | 96,613 |
| Original / lokal | 0,25 | 22,17 | 38,81 | 96,541 |
| Original / lokal, Band 0,60 | 0,25 | 24,36 | 40,77 | 96,541 |
| Original / Strahl | 0,35 | 43,32 | 76,74 | 99,916 |
| Original / lokal | 0,32 | 23,87 | 30,63 | 100 |
| Original / lokal, eine Stimme je Frame/Zelle | 0,32 | 23,86 | 30,62 | 100 |
| Nur isolierte ausschließen / lokal | 0,35 | 15,19 | 28,37 | 100 |
| Beide lokalen Prüfungen / lokal | 0,32 | 15,09 | 29,80 | 100 |
| Beide lokalen Prüfungen / lokal | 0,35 | 14,23 | 27,99 | 100 |

Beim Gitterversatz nach der Extraktion zurücktransformieren. Nur 14,61 % der ursprünglichen Fehlpixel bleiben am gleichen Ort. Die Kontrollen projizieren Punkte orthogonal, nicht auf den Blickstrahlen; reine Sensitivitätsanalyse, keine simulierte Kameramessung. Keine additive Zerlegung der Fehler.

## Lokale Prüfungen ohne Sollgeometrie

Einmalig auf dem gepufferten Eingang, nicht iterativ. (1) Kein Nachbar aus anderem Frame im 3D-Radius 0,38: 29 Kandidaten im Innenfenster. (2) Aus 64 nächsten Punkten inkl. Selbst nur fremde Frames innerhalb 0,75 verwenden. Mindestens 12, zentrierte Kovarianz geteilt durch n, aufsteigende Eigenwerte λ0 < 0,0064 und λ1 > 0,025 mm². Kandidat falls orthogonaler Abstand zur lokalen PCA-Ebene größer als max(0,17; 4√λ0). Vereinigung: 59 Kandidaten. Vor Normalenschätzung aus der experimentellen Integration auslassen. Kein globaler Ebenenzwang. Maximum der absoluten Vertexabweichung 75,71 statt 545,32 µm. Auf dem gleichmäßigen Projektionsraster mit einer gemeinsamen Bezugsfläche aus den Eingangsmessungen und Mittelwert bei Mehrfachtreffern: 13,31 statt 24,96 µm Streuung. Keine Aussage über absolute Maßhaltigkeit oder Wasserdichtheit.

Vor Produktübernahme: separate abschaltbare Vorschau mit markierten Kandidaten und Interpolationskarte; Einzelbild-Details nicht pauschal löschen. Unabhängige Flächen, enge Spalte, Bohrungen, Schrift und dünne Wände prüfen. Auswertung außerhalb des Höhenfensters ergänzen. Vergleich mit unabhängiger Pose bzw. synchronen Rohbildern offen. Parameter am selben Fenster gewählt und bewertet, daher keine allgemeine Freigabe.
