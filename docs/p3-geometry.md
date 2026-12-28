# P3 – synthetischer Geometrievergleich, Protokoll v2

[CSV mit 31 × 3 Läufen](p3-geometry.csv) · [Rust-Beispiel](../crates/scan-cli/examples/p3_geometry.rs)

```sh
export LIBRARY_PATH="$TMPDIR/p3lib"
cargo test --release --locked --offline -p scan-cli --example p3_geometry
cargo run --release --locked --offline -p scan-cli --example p3_geometry > docs/p3-geometry.csv
```

A und B: `TsdfVolume` mit 0,2 und 0,5 mm. C: `LiveAdaptiveTsdf` innerhalb des gewünschten Bereichs 0,2–0,5 mm, **tatsächlich nur 0,25 und 0,5 mm**. Die API halbiert genau einmal; 0,2 als feinstes Raster bei 0,5 als gröbstem ist nicht einstellbar. Keine Ersatzfusion. Wie im Live-Replay: Strahl zum Sensor, keine gemessenen Normalen oder σ, fixe Trunkierung zwei Voxel, `surface_filter()` (Gewicht 2, zwei Frames, zwölf Dreiecke pro Komponente); nur fix bei leerem Ergebnis Rückfall auf `extract_mesh(1)`. C mit Standardbudgets 699 050 Wurzeln, 6 291 456 Samples (Schätzung für 2048 MiB), 180 000 Cachepunkten und 24 000 Frame-Bins.

## Ergebnis dieses Laufs

Mediane über alle Fälle, nicht über gleich große Eingaben. `eligible_vs_A` verlangt zusätzlich zum eigenen Bestehen ein bestandenes A.

| Modus | lokal bestanden | mit A | Updates ohne Replay | Fusion ms/Frame | Prozess-HWM bis Fusion KiB |
|---|---:|---:|---:|---:|---:|
| A | 29 | 29 | 340320 | 1,269 | 3840 |
| B | 19 | 18 | 340160 | 1,205 | 3412 |
| C | 23 | 23 | 19077 | 2,185 | 5132 |

**Keine Einsparung an Zeit oder RAM für C**, trotz weniger direkter Updates. Die exakt rasterbündige Ebene und die 90°-Kante bestehen nach Korrektur der Vorzeichenkonvention an Zellgrenzen. C scheitert an starker Streuung, Ecke, 0,1-mm-Stufe, Nut, Ausreißergruppe, Laserlinienversatz, gemischter Qualität und spätem Detail. Beim Posesprung werden sechs Frames wegen kohärentem Versatz bewusst nicht fusioniert (`shift_rejections`), nicht geometrisch korrigiert. Bei Ausreißergruppe und Laserlinienversatz scheitert bereits A. Eine bestandene synthetische Stichprobe belegt keine allgemeine Auflösungsgrenze.

## Eingaben (mm)

Zwölf Frames pro Fall, orthogonale virtuelle Einzelstrahlen entlang der analytischen Flächennormale, auch von entgegengesetzten Seiten im selben Frame. Kein Kameramodell, keine Sichtbarkeitsprüfung, keine Registrierung. Gleichmäßige Teilung jeder Fläche mit höchstens 0,16 Abstand, je Frame verschobener Rasterphase (LCG, Start `0x5eed + Frameindex`, ab null). Weltverschiebung +0,073 in z außer `plane_grid` bei z=0; analytische Auswertung nach Rücktranslation. Jeder Prozess erzeugt seine Daten neu; das Hauptprogramm kontrolliert den Hash von Framegrößen, Koordinaten und Strahlen je A/B/C-Gruppe. Kein toolchainübergreifend garantierter Hash.

- Ebene 6 × 6, ideal sowie mit gleichverteiltem z-Fehler ±0,03 bzw. ±0,18, `mixed_quality` links/rechts beide Bereiche. `sparse`/`dense`: Raster höchstens 0,48/0,08. Qualität bezeichnet hier Eingangsstreuung, keine kalibrierte Unsicherheit.
- 90°-Kante aus zwei 3 × 6 Flächen und dreiflächige Ecke mit Seitenlänge 3; Stufen mit Stirnfläche und Höhen 0,1/0,2/0,5. Innen- und Außenzylinder ohne Deckel, Länge 4, Radien 0,25/0,5/1/2/3.
- Nut 1 breit und 0,6 tief, bei `late` Boden und Seiten erst ab Frame 7 (vorher unbeobachtet, **kein** Beleg für Wiederverfeinerung einer zuvor geschlossenen Ebene). Bohrung Ø 1,5, Tiefe 2 ohne Boden. Wand 0,6 und Spalt 0,4 als parallele Flächen mit entgegengesetztem Materialvorzeichen.
- Ein Punkt +1 in Frame 4 bzw. Kreisbereich Radius 0,7 mit +1 in Frames 4–6. Posesprung +0,25 ab Frame 7, Laserlinienfehler +0,2 auf jedem zweiten 1-mm-Streifen, jeweils z.

## Messung und Grenzen v1

**Mesh → Soll:** pro Dreieck drei Eckpunkte und Schwerpunkt gleich gewichtet, jeweils kleinster euklidischer Abstand zu den begrenzten analytischen Flächen inklusive Stirnseiten und Bohrungsausschnitt. Mittel, Maximum, RMS, P95/P99 (aufgerundeter Rang). Keine Flächengewichtung oder kontinuierliche Hausdorff-Schranke. **Soll → Mesh:** separates zentriertes Raster mit höchstens 0,2 Abstand, nächster Schnitt der Normalengeraden mit einem Dreieck innerhalb ±0,15 zählt. Gesamtanteil und schlechtester Teilflächenanteil; Fehltreffer bleiben im Nenner. Leeres Mesh: Coverage null, Fehler `NA` statt null.

**Merkmale:** Ebenheit als z-Spannweite aller Dreiecksecken in Sollorientierung, kein Best-Fit. Kantenverrundung als absoluter Rücksprung entlang der Winkelhalbierenden (auch Überstand zählt, kein gefitteter Radius); Ecke analog mit einer Raumdiagonale. Sonst oberer Median über 64 Schnitte, mindestens 52 gültig, sonst `NA`. Kante, Stufe und Nut entlang der mittleren 4 mm; Stufe zwischen x=±1,5, Nut zwischen x=−1,5 und 0. Wand/Spalt bei z=0 zwischen zwei verschiedenen Treffern, Durchmesser entsprechend bei z=−1, Radien bei z=0 über den Umfang, Achse vorgegeben. Nächster Schnitt zur jeweiligen Sollposition; keine Garantie gegen Mehrfachflächen, Brücken oder falsche Zuordnungen. Stufenhöhe misst Plateaus, nicht Kantenschärfe.

**`local_pass`:** Mesh vorhanden, keine Kapazitätsbegrenzung, P95 ≤ 0,15 mm, Maximum ≤ 0,40 mm, Coverage ≥ 95 % und pro Teilfläche ≥ 80 %. Absoluter Merkmalfehler ≤ 0,10 mm und bei positivem Sollmaß zusätzlich ≤ 25 % des Sollmaßes. Das begrenzt typische Abweichungen auf weniger als einen A-Voxel, Spitzen auf zwei, Maßfehler auf einen halben; kleine Merkmale dürfen nicht vollständig verschwinden. Entwicklungsgrenzen, keine Herstellerspezifikation. Entscheidung vor Rundung, fehlende Maße bestehen nie.

**Betrieb:** eigener Prozess je Zeile, Linux `/proc/self/status` (KiB vor Volumenanlage, nach Fusion, Prozessspitzen bis Fusion und bis Mesh inklusive Laufzeitumgebung). `points` sind alle Eingaben, `retained`/`redundant` für C laut Report. A/B zählen belegte Voxel, C Blätter je Stufe und separat gespeicherte Samples. `updates` bei C direkte Sample-Updates, `replay_updates` zusätzlich; A/B geben keinen Zähler zurück, deshalb geometrische Nachzählung der gleichgewichteten Beiträge außerhalb der Zeitmessung nach Band- und Tangentialtest des Produktionscodes (1,25 Voxel). Keine Instrumentierung; bei Kerneländerungen abgleichen.

`frame_ms` in Reihenfolge, nur Integration, ohne Erzeugung, Hash, Nachzählung, Meshing oder Auswertung. Bei zwölf Frames entsprechen P95 und P99 beide dem Maximum. Ein Durchlauf ohne Warm-up; Systemlast und Allokator beeinflussen Ergebnisse. Synchroner Aufruf aller Frames ohne echte Warteschlange, daher `actual_drops=0` konstruktionsbedingt. `sim60_*` ist nur eine Nachsimulation der gemessenen Integrationszeiten bei 60 Hz mit einem Arbeiter und zwei Warteplätzen: neueste Ankunft bei Überlauf verwerfen, eine Ziffer je Ankunft für die Wartenden danach. Keine Aussage über Live-Backpressure, Hardware, Raw-Replay oder physikalische Genauigkeit.
