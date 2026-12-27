# P3 – Rauten vor der Fusion

**Befund:** In beiden Raw-Ableitungen ähneln sich Höhen am selben Ort besonders bei ähnlicher Sensororientierung **und** gleicher rekonstruierter Laserebene. Bei gekreuzten Ansichten bricht die Übereinstimmung ein. Zwei räumliche Wellen übertragen sich schlecht auf eine andere Pose. Das spricht gegen ein rein ortsfestes Relief als alleinige Erklärung in diesen Ausschnitten. Weder ist die Ursache des sichtbaren Meshmusters bewiesen noch die physikalische Genauigkeit gemessen.

## Reproduktion und Replay

Im Repository, getestet mit Python 3.14 und NumPy 2.5.5, sonst nur Standardbibliothek:

```sh
export OPENBLAS_NUM_THREADS=1
python3 -B -m unittest discover -s tools -p p3_pattern.py -v
D=../daten/precision-research-20261222
python3 -B tools/p3_pattern.py "$D"  # JSON je Aufnahme auf stdout
R=target/release/examples/p3_live_fusion_replay
"$R" "$D/raw-stage-cache/capture-20931299862/raw-stage-cache.rptcache" adaptive 0.5 -50 20 384 -30 40 399
"$R" "$D/raw-stage-cache/capture-21008802033/raw-stage-cache.rptcache" adaptive 0.5 35 75 347 55 95 362
```

Beide Befehle wurden im P4-Test ausgeführt. Im isolierten Ausschnitt A (818 Frames) und B (658 Frames) lagen die maximalen Feinzellzahlen über **alle** integrierten Frames bei null, ohne Budgettreffer. Es wurde kein Punkt aufgrund bestätigter Ebenheit übersprungen. Die ausgeschnittenen Daten lösen also keine Verfeinerung aus, sind aber nicht als sicheres ebenes Gebiet erkannt. Die Vollaufnahmen enthalten hingegen bis zu 1472 bzw. 368 feine Blätter. Der Ausschnitt verändert die Nachbarschaft am Rand. Das ist keine Klassifikation des gesamten Scans oder eine Korrektur des Musters. [Messwerte](p4-raw.csv). Für Fixed dieselben Grenzen verwenden. Wie im Replay: Welt-XYZ in mm, Untergrenze inklusive, Obergrenze exklusiv, spaltenweise Pose. Keine Gleichsetzung mit den älteren ROIs aus `P3_FIXED_ADAPTIVE_RAW_REPLAY_20261222.md` oder mit tatsächlichen Blattgrößen aus `P3_ADAPTIVE_CAPACITY_AND_GEOMETRY_20261222.md`.

| Aufnahme | Punkte / belegte Frames | Minimum je 5×5-mm-XY-Feld | lokale Normale | RMS / P95 absolut / Maximum absolut (mm) |
|---|---:|---:|---|---:|
| A 20931299862 | 14531 / 818 | 530 | −0.43155, 0.06040, −0.90006 | 0.289 / 0.569 / 1.747 |
| B 21008802033 | 12075 / 658 | 406 | −0.43251, 0.06036, −0.89961 | 0.280 / 0.551 / 1.064 |

Auswahl je Aufnahme: 20×20-mm-XY-Fenster auf 5-mm-Raster, alle Punkte innerhalb ±2 mm zur v4-Plattenebene und außerhalb 9 mm um beobachtete Marker. Höchste Mindestbelegung der 16 Felder, bei Gleichstand kleinstes X, dann Y. Z-Grenzen mit Reserve. Unterschiedliche Plattenbereiche, keine Registrierung beider Aufnahmen gegeneinander. Alle Boxpunkte gehen unbeschnitten in **eine** orthogonale Ausgleichsebene pro ROI ein. Vorzeichen zur negativen Welt-Z-Seite. Keine Glättung, Interpolation, Fusion, Ausreißerentfernung oder Korrektur der Punkte.

Quelle: akzeptierte triangulierte Punkte aus `raw-stage-cache`, keine erneute Subpixel-Extraktion. SHA-256 von Raw und Cache gegen `laser-residual-analysis-v4/metrics_v4.json`, Cache-CRC, eindeutige Markerzuordnung über Segment, IR1-Sequenz und Zeitstempel. Wie `analyze_v4.py`: letzte zeitlich passende ACTCAL01-Tabelle, sonst erste; nächstes Konstruktionsblatt <0.005 mm, zweites >0.5 mm. Keine verifizierte historische Emitter-ID. Test reproduziert die v4-Zahlen vor Zellfilter (1222345 / 670584); der v4-Profilfit wird nicht verwendet. Beide Boxen ohne Marker-Nähe und ohne ungültige Zuordnungen.

## Höhenpaare statt geglätteter Karten

Alle ungeordneten Paare bis 0.25 mm projiziertem Ebenenabstand, mindestens 50 akzeptierte Frames auseinander. Winkel zwischen projizierten Sensor-Y-Achsen modulo 180° als Poseindikator, nicht gemessener Strahlwinkel. Parallel ≤15°, gekreuzt ≥60°. Je Feld: Paarzahl / Pearson-r mit beiden Paarreihenfolgen / RMS der Höhendifferenz in mm.

| Orientierung und Blatt | A | B |
|---|---:|---:|
| parallel, gleich | 13560 / 0.793 / 0.218 | 22985 / 0.847 / 0.181 |
| parallel, anders | 2832 / 0.025 / 0.417 | 2219 / 0.081 / 0.358 |
| gekreuzt, gleich | 1212 / 0.179 / 0.406 | 1554 / −0.297 / 0.477 |
| gekreuzt, anders | 11599 / −0.008 / 0.404 | 6753 / 0.045 / 0.352 |
| alle Winkel und Blätter | 48314 / 0.309 / 0.361 | 45248 / 0.511 / 0.298 |

Kontrolle nur 0.05–0.15 mm Abstand: parallel/gleich r=0.836 / 0.850, gekreuzt über alle Blätter 0.013 / −0.085. Viele Paare teilen Punkte; weder unabhängige Stichproben noch Signifikanztest. Pose, Abtastdichte, Zeit, Blatt und Ort sind gekoppelt.

## Periodizität und Übertragbarkeit

Direkte Fourier-Summen der signierten Höhen h an Originalorten q (u = projiziertes +X, v = u × Normale). Raster 0.05/mm, Betrag 0.2–2/mm. Stärkster Peak und stärkster um mindestens 30° getrennter Peak; **zwei Richtungen sind erzwungen**, kein Rautennachweis. Je Peak: Frequenzvektor in 1/mm, Periode, `2|Σ h exp(−2πi k·q)|/N` in mm, Abtastfenster `|Σ exp(−2πi k·q)|/N`.

| ROI | k | Periode mm | Betrag mm | Fenster |
|---|---|---:|---:|---:|
| A | 0.65, 0.40 | 1.310 | 0.060 | 0.117 |
| A | 0.05, 1.85 | 0.540 | 0.058 | 0.111 |
| B | 1.30, 1.40 | 0.523 | 0.069 | 0.129 |
| B | −0.35, 0.70 | 1.278 | 0.066 | 0.070 |

Ähnliche Perioden, aber ungleichmäßige Abtastung. Deshalb beide Frequenzen und Sinus-/Kosinuskoeffizienten nur auf einer Hälfte bestimmen, auf der anderen unverändert prüfen, dann umkehren. Gemeinsame ROI-Ebene bleibt fest. Gewinn = 1 − Test-MSE / mittlere quadratische Testhöhe, negativ heißt schlechter als die Ebene.

| Teilung | A hin / zurück | B hin / zurück |
|---|---:|---:|
| gerade gegen ungerade 50er-Frameblöcke | 0.022 / 0.048 | 0.024 / 0.046 |
| Kamera-X unter punktgewichtetem Median gegen Rest | −0.084 / −0.043 | −0.123 / −0.083 |

Zusatzkontrolle: jeweils einen 50er-Block auslassen, Gruppenmittel nur aus übrigen Blöcken vorhersagen (unbekannt → 0). Gewinn A/B: Blatt allein −0.010/−0.070, gerichtetes Sensor-Y-Azimut in 15°-Klassen 0.039/0.120, kombiniert 0.036/0.112; Ortszellen 0.5, 1, 2 mm jeweils −0.010/0.053, 0.052/0.093, 0.026/−0.003. Keine Anwendung dieser Vorhersagen auf die Geometrie. Ein konstanter Offset je Blatt reicht nicht. Ohne unabhängige Formreferenz und kontrollierte Posen lassen sich Kalibrierung, Tracking, Abtastung und reales Relief nicht eindeutig trennen.
