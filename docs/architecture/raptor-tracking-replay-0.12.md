# Raptor 0.12 – Trackinglücke nach 18,22 s

**Befund:** Der lokale Fit verliert den dritten bekannten Marker. Danach verhindern die Vertrauensregeln der globalen Suche eine frühere Wiederaufnahme: Nur 3 von 29 Kartenmarkern gelten noch als reguläre Referenzen. Mit zusätzlichen Referenzen findet der Solver bereits ab 19,24 s plausible Fits, aber zunächst nur vier oder fünf Treffer. Erst sieben Treffer bestehen die stärkere Prüfung und die Bestätigung im Folgeframe. Ein oberes Limit für die Zahl sichtbarer Marker erklärt diese Lücke nicht.

## Offline reproduzieren

Aus dem Repository mit der privaten Aufnahme und der gleichnamigen `.raptor-derv` daneben:

```sh
raw="${SCAN_TRACKING_RAW:?Pfad zur privaten RAW-Aufnahme angeben}"
cargo run --offline -p scan-cli --example tracking_gap -- "$raw" > "$TMPDIR/tracking_gap.csv"
# Nur für genau diese Datei: ACTCAL01 ab Byteoffset 16460
dd if="$raw" bs=1 skip=16460 count=949 status=none | sha256sum
```

Das Beispiel liest den aktiven Kalibrierungsdatensatz aus RAW, nicht eine aktuelle Gerätedatei. SHA-256 der 949 Bytes: `827588ed5ddf1f0bfb526332f791957c70b251131aec8bd7ca2d713e4d11751e`, identisch mit der von `DerivedReader::next_observed` gelesenen Kalibrierungskennung aller Frames. Der Reader prüft die Datensatz-CRC. Der zugehörige Integritätsbericht bestätigt die RAW-Referenz und das saubere Ende; der Gesamtstatus ist wegen fehlendem RGB im Lasermodus **nicht** vollständig. Beide IR-Streams: keine Sequenzverluste und keine ungültigen Nutzdaten laut Bericht.

Zeitnull ist das erste `Resume` bei **132752588121 µs**, nicht das Einschalten des Lasers oder der Archivbeginn. IR1-RLE und zustandsbehafteter IR2-Direktdecoder laufen ab Dateianfang. Paarung über gleiche UVC-PTS aus `CaptureTiming`, nicht über Sequenzgleichheit. Zeit je Paar wie in `raptor_bulk/stereo/receive.rs`: spätere der beiden Empfangszeiten, keine behauptete Belichtungszeit. Beispiel und Derived vergleichen beide Sequenzen und die gemeinsame Paarzeit.

Ab Aktivierung: CPU-Referenz, sieben vertikale Linien, Retro-Schwelle 28/14/175 DN (Minimum/Offset/Maximum), Hybrid aus, `BlobTrackSet` je Auge, Paarhistorie, `GlobalMarkerMap` und `RelocTracker` fortlaufend ohne Neustart vor der Lücke. Derived liefert Vergleichswerte, **keine Pose für den Solver**. Kein vollständiger Backend-Replay: ohne IMU-Schwerkraftprior, IR2-Guard, erneute Laserauswertung oder Fusion. In der Lücke durchgehend null Restblöcke im IR2-Decoder. Die binäre Posenverfügbarkeit stimmt bei **1075 von 1075** Paaren (IR1 341–1415) mit der archivierten Markerregistrierung überein. Das prüft weder absolute Posenfehler noch die metrische Qualität der Punkte.

## Zeitlicher Nachweis

`IR1/IR2` sind 2D-Detektionen, `Stereo` die daraus triangulierten Marker. Treffer sind bekannte Kartenpunkte, nicht alle Detektionen. Zeiten relativ zu `Resume`.

| IR1-Seq. | s | IR1/IR2 | Stereo | Ergebnis |
|---:|---:|---:|---:|---|
| 1249 | 18,180866 | 14/12 | 3 | Letzter frischer Fit: 3 Treffer, RMS 0,0549 mm |
| 1250 | 18,200845 | 14/8 | 3 | Nur zwei nahe Kartenpunkte, Pose gehalten |
| 1251 | 18,220848 | 12/11 | 2 | Letzte gehaltene Pose, Alter 39 982 µs |
| 1252 | 18,240845 | 17/13 | 2 | Erste fehlende Pose, Alter 59 979 µs |
| 1266 | 18,520924 | 13/15 | 2 | 15. Fehlschlag, lokaler Prior entfällt |
| 1288 | 18,961046 | 12/13 | 4 | Vier Beobachtungen, nur drei reguläre Referenzen |
| 1302 | 19,241109 | 13/21 | 4 | Erweiterte Suche: 4 Treffer, RMS 0,1490 mm, abgelehnt |
| 1316 | 19,521201 | 14/12 | 6 | 5 Treffer, RMS 0,2210 mm, abgelehnt |
| 1379 | 20,781569 | 19/20 | 6 | 5 Treffer, RMS 0,1551 mm, abgelehnt |
| 1386 | 20,921583 | 19/21 | 7 | Kandidat: 7 Treffer, RMS 0,2434 mm, noch keine Pose |
| 1387 | 20,941581 | 18/21 | 7 | Bestätigt: 7 Treffer, RMS 0,2397 mm |
| 1388 | 20,961589 | 17/20 | 7 | Wieder lokal: 7 Treffer, RMS 0,2362 mm |

Damit umfasst das angefragte Fenster auch die Randframes. **135 aufeinanderfolgende Frames ohne Pose** (1252–1386), 2,720733 s zwischen letzter und nächster archivierter Pose. Alle 135 enthalten Laserpunkte (428–697, zusammen 73 773). Das sind Kamerapunkte vor der Fusion, keine nachgewiesenen Timeline-Beiträge. Die 271 als verloren gezählten Frames des gesamten Archivs enthalten auch Vorlauf und andere Intervalle.

## Wo die Zuordnung scheitert

1. **Stereo statt Blobzahl.** In der Lücke 9–29 Detektionen links und 9–30 rechts. Histogramm `Stereo → Frames`: `1→2, 2→28, 3→16, 4→39, 5→39, 6→9, 7→2`. Die Stereoauswahl (`scan-cal/src/board.rs`, `triangulate_nir_markers_sized_tracked`) prüft u. a. Tiefe 100–550 mm, Rückprojektion ≤1,5 px je Auge, Größenklasse, Form und eindeutige Paarung. Eine 2D-Detektion belegt keinen beidseitig brauchbaren Aufkleber.
2. **Lokaler Abbruch.** In 1249 sind die nächsten Kartenindizes unter der vorherigen Pose 20, 24 und 23 (jeweils <0,8 mm). In 1250 bleiben 23 und 24 bei 0,629 bzw. 0,609 mm. Der dritte Stereopunkt liegt schon ohne Durchmesserfilter **85,026 mm** vom nächsten Kartenpunkt entfernt, außerhalb des 35-mm-Suchradius. Damit fehlen die mindestens drei Zuordnungen. 1251–1281 liefern jeweils nur ein oder zwei Stereopunkte. Die 40-ms-Haltezeit erklärt den späteren Beginn der archivierten Lücke. Ob der dritte bekannte Marker verdeckt war, das Sichtfeld verließ oder die Detektion scheiterte, ist damit nicht entschieden.
3. **Globale Wiederaufnahme.** `scan-slam/src/tracker.rs` unterscheidet lokale Nutzung und Referenzvertrauen (Schwelle 0,35). Bei plausibler Sichtbarkeit sinkt das Vertrauen ungematchter Marker durch wiederholte lokale Updates. Während der Lücke bleiben 3 reguläre Referenzen; die globale Suche braucht hier mindestens 4. `scan-backend/src/live.rs` startet ab 1267 alle 140 ms einen Versuch. `recovery_view` erweitert nach erfolglosen geeigneten Versuchen um bis zu 8/24/64 qualifizierte Marker; gemessen wächst der Suchbestand von 3 über 11 auf 27. Diese Erweiterung ändert nicht das ursprüngliche Vertrauen.
4. **Entscheidende Schranke.** `eligible` verlangt bei Beteiligung zusätzlicher Referenzen mindestens **6 bekannte Treffer bei RMS ≤0,65 mm**, auch für die Bestätigung. In 124 der 135 Frames sind nicht einmal sechs Stereopunkte vorhanden. Bei zehn globalen Versuchen ergeben sich vier oder fünf Treffer vor diesem Filter, darunter 1316 und 1379 trotz sechs Beobachtungen. Sie reichen auch bei kleinem RMS nicht. 1381 hat sieben Beobachtungen, liegt aber zwischen Suchterminen. Erst 1386/1387 bestehen beide Schritte (`RelocTracker`: zwei konsistente Treffer, höchstens 25 mm/12° Sprung). Keine Aussage, dass die verworfenen Fits sicher gewesen wären.

Die 192 Grobboxen im Detektor sind keine Grenze für Kartenmarker. Die globale Dreieckssuche (`scan-slam/src/multiscan.rs`) nutzt bis zu zwölf Quellmarker als Startpunkte und bewertet anschließend alle Beobachtungen. In der Lücke gibt es maximal sieben; davor wurden im Replay bis zu 19 Stereomarker gemessen. Die entscheidende Unterscheidung ist hier **sichtbar, geometrisch zugeordnet, als Referenz zugelassen**.

CSV: `archiv` und `pose` enthalten auch gehaltene Posen, `treffer` nur akzeptierte frische Fits. `suche` umfasst globale Suche und Bestätigung; `pool` ist die temporäre Referenzzahl. `global_treffer/global_rms` protokollieren nur die globale Hypothese vor `eligible`, nicht die nachfolgende Verifikation. `0/NaN` bedeutet dort kein zurückgegebener globaler Fit oder kein globaler Aufruf. Das Beispiel ändert weder Schwellen noch Produktivcode.

## A/B: geometrische Sichtbarkeit und zeitliche Bestätigung (offline)

`cargo run --release --offline --locked -p scan-cli --example tracking_gap -- "$raw"`
wahlweise um `--stereo-view`, `--temporal` oder beide Optionen ergänzen. Das Fenster
endet beim ersten Paar ab 21,5 s. Nur Paare mit Derived-Gegenstück vergleichen.
Die Tests verwenden dieselbe gespeicherte Kalibrierung pro Aufnahme und keine Hardware.

- Sichtbarkeit: Ein nicht beobachteter Marker kann nur Vertrauen verlieren, wenn sein
  Zentrum bei der geschätzten Pose in **beide** kalibrierten Bilder projiziert wird.
  Das ist keine Prüfung auf echte Verdeckung. Bei 1252 bleiben 12 statt 3 Referenzen;
  allein damit ändert sich die Lücke nicht.
- Zeitlicher Versuch: unabhängig global berechnete Fits aus derselben temporären Karte
  benötigen mindestens fünf gemeinsame eindeutige IDs in drei aufeinanderfolgenden
  Fits, jeweils RMS ≤0,30 mm, Abstand der Empfangszeiten 1–30000 µs und relative
  Bewegung ≤8 mm (Kamera oder 275-mm-Drehpunkt) und ≤3°. Keine rückwirkenden Posen.
  Die bisherigen starken Treffer haben Vorrang. Diese Grenzwerte sind Versuchsparameter,
  keine kalibrierten Messunsicherheiten. Wiederholte Fehlzuordnungen sind möglich.
- Aufnahme 132750071593: Basis 1075/1075 Posenstatus wie archiviert. Mit zeitlicher
  Bestätigung, mit und ohne Sichtbarkeitsänderung, bleiben 59 statt 135 Ausfälle in
  der Lücke. Erster Fit 1311 statt 1387 (1,520384 s früher). Vier Startausfälle bleiben.
  Bei 1387–1414 stimmen die transformierten Testpositionen beider Verfahren an allen
  112 Vergleichspunkten überein (`CHECK` auf stderr). Keine absolute Referenz für
  die 76 zusätzlichen Posen. Aufnahme 132570871685: Basis und Kombination je 1076
  verglichene Paare mit 9 Startausfällen, keine Änderung der Posenverfügbarkeit.
- Vor Live-Freigabe: symmetrische und wiederholte Markermuster, bewegte Sticker,
  Gravitationsprüfung, Zeitbudget und Vergleich der zusätzlichen Oberflächen mit
  unabhängigen Messungen. Nicht als gewonnenen Integrationsschritt zählen.

### Verwechslungsschutz für die zeitliche Wiederaufnahme (nur Offline-Replay)

`cargo run --release --offline --locked -p scan-cli --example tracking_gap -- DATEI.raptor-raw --temporal --stereo-view --unique`

Drei stabile Fits allein schließen eine wiederholt falsche Zuordnung nicht aus.
`SparseRecovery::observe_unique` prüft nach der dritten Bestätigung, ob sich das
zuletzt erkannte Muster noch anders auf die Karte abbilden lässt. Für dieselben n
Beobachtungen mit je Fit höchstens r = 0,30 mm RMS weicht jede Kantenlänge von der
beobachteten um höchstens √(2n) r ab (Dreiecksungleichung und Summe der quadrierten
Residuen). Daher müssen zwei plausible Belegungen paarweise innerhalb 2√(2n) r
liegen. Auch Permutationen derselben IDs werden geprüft. Eine Alternative, ungültige
Eingabe oder ein erschöpftes Suchbudget (250000 Kandidatenprüfungen) verhindert die
zusätzliche Freigabe. Konservativ: auch Spiegelungen können ein Veto auslösen.
Keine Prüfung alternativer Beobachtungsteilmengen, bewegter Sticker oder absoluter
Posenrichtigkeit. Der reguläre starke Lock bleibt unverändert.

- Synthetisch: eindeutiges Muster akzeptiert, gedrehte Kopie mit 0,1 mm Störung,
  symmetrisches Quadrat mit Zentrum, ungültige ID und Budgetabbruch abgelehnt.
- 132750071593: 936 archivierte Posenstatus positiv erhalten; 76 weitere ab 1311
  (19,421197 s), 59 Ausfälle in der Lücke und vier am Anfang. Der Zusatzschutz
  erhält damit den bisherigen Zeitgewinn. 132570871685: 1067 positiv und neun
  negativ, alle 1076 Status wie archiviert. Status umfasst 40 ms Nachlauf;
  nicht gleichbedeutend mit unabhängig bestätigten Posen oder integrierten Punkten.
- Keine Live-Freigabe. Laufzeit bei großen Karten und unabhängige Geometrieprüfung offen.

### Laserüberlappung als separate Kontrolle der Markerposen

Für `capture-2212369-132750071593.raptor-raw` den obigen Aufruf um `--surface-check`
ergänzen, Vergleich ohne `--temporal --unique`. Auswertung auf stderr (`SURFACE`).
Vor 1252 werden 651509 archivierte Kamerapunkte aus Frames mit Markerregistrierung
und frischem Replay-Fit im Replay-Koordinatensystem eingefroren. Keine Vermischung
mit der CAD-Achstransformation der Derived-Posen. Kein ICP, keine nachträgliche
Korrektur, kein Selbstvergleich. Nur aktuelle Fits, kein 40-ms-Nachlauf.

| Fenster | Frames | Punkte | <0,1 mm | <0,25 mm | <0,5 mm | <1 mm |
|---|---:|---:|---:|---:|---:|---:|
| zusätzliche Fits 1311–1386 | 76 | 45782 | 6357 | 31758 | 37240 | 37854 |
| reguläre Fits 1387–1414 | 28 | 21594 | 3123 | 14937 | 16736 | 17030 |

Einseitige euklidische Nächster-Nachbar-Distanz, alle Punkte im Nenner.
Bei 0,25 mm: 69,37 % gegenüber 69,17 %; bei künstlicher Verschiebung der
zusätzlichen Messungen um −1/+1 mm auf der Replay-Z-Achse nur 13,84/16,40 %.
Die regulären Vergleichszähler sind mit und ohne Wiederaufnahme identisch.
CSV mit Zusatzdiagnose bytegleich zum vorherigen Versuch mit Eindeutigkeitsprüfung.
7928 zusätzliche Punkte ohne Nachbar unter 1 mm sind weder als neue Fläche noch
als Fehler klassifiziert. Dichte, Bildausschnitt, Verdeckung und die gemeinsame
Kalibrierung beeinflussen die Werte. Kein externer Maßnachweis, keine Aussage
über einzelne Fehlposen oder integrierte Punkte. Keine Live- oder Filteränderung.

### Offline-Bündelausgleich über alle frischen Fits im Vergleichsfenster

Wie oben mit `--surface-check --temporal --unique --stereo-view --bundle`.
Der bisherige `record_bundle_keyframe` begrenzt die Live-Optimierung auf 128
Schlüsselbilder, nicht 128 Marker. Das Beispiel lässt den Live-Code unverändert.
Es speichert je Fit die eindeutigen Beobachtungen zu gemeldeten Karten-IDs
(beidseitig eindeutig innerhalb 2,5 mm). Im Replay sind aufgenommene Kartenorte
unveränderlich; exakte Koordinatenbits überstehen Indexwechsel durch Pruning.
Nicht für sich bewegende, zusammenfallende oder neu kalibrierte Kartenpunkte geeignet.

25 Iterationen abwechselnd starre Kameraanpassung und ungewichtete Mittelung
der Markerorte. Erste geeignete Pose fixiert; bei fehlender Dreiecksgeometrie
bleibt die Ausgangspose. Keine Laserwerte in der Optimierung. Auf 132750071593
bis einschließlich 1414: 1009/1009 Fits, 29 Kartenorte, keine nicht zugeordnete
gemeldete ID. Verschiebung des Kamera-Prüfpunkts (0,0,275) mm im Kartenraum:
Median 0,150 mm, P95 0,705 mm, maximal 0,924 mm. Keine gemessenen Absolutfehler.

| Fenster | unter 0,10 mm vorher → nachher | unter 0,25 mm vorher → nachher |
|---|---:|---:|
| 76 zusätzliche Fits, 45782 Punkte | 13,89 → 25,71 % | 69,37 → 77,26 % |
| 28 reguläre Fits, 21594 Punkte | 14,46 → 22,90 % | 69,17 → 72,96 % |

Die Referenz enthält dieselben 651509 Laserpunkte, jeweils mit den Posen der
betreffenden Variante. Die Markeroptimierung sieht beide Zeitfenster; nur die
Lasergeometrie ist vom Fit getrennt. Ergebnis: verbesserte interne Überlappung,
keine Aussage über externe Maße, lokale Verformung oder fertige Meshes.
CSV unverändert. Synthetischer Test mit 150 Frames prüft späte Korrektur,
Anker, Rückfall und unveränderte Eingaben. Vor Übernahme: stabile Marker-IDs,
Zusammenhang der Teilkarten, robuste Gewichtung und unabhängige Referenz prüfen.

### Vierfachvergleich bis zum Dreiecksnetz

`cargo run --release --offline --locked -p scan-cli --example tracking_gap -- /pfad/capture-2212369-132750071593.raptor-raw --surface-check --stereo-view --temporal --unique --bundle --mesh-check`

Nur Offline-Diagnose. Die Fusion erhält pro Variante dieselben 651509 lokalen
Derived-Laserpunkte vor Sequenz 1252 mit frischem Fit und archivierter Registrierung.
Richtungen vom Kamerazentrum zum Punkt. Raster 0,30 mm, Band 3 Voxel,
Uniform ohne Sigma oder Frame-Balancierung, Surface Nets `extract_mesh(1.)`.
Basis: `integrate_points_world` mit Strahlnormalen. V2: `ReplayNormals` nur aus
Aufbauframes, `integrate_frame_v2` mit 0,45 mm Radius. V2 bündelt also zwei
Änderungen. Kein GUI-Preset, keine Glättung nach Extraktion, kein Dateiexport.

Prüfung: minimaler euklidischer Abstand jedes zurückgehaltenen Laserpunktes zu
Dreiecksinnerem, Kanten oder Ecken. Suchbox um 0,50 mm erweitert, alle Punkte im
Nenner, auch ohne Treffer. Angaben in Prozent für <0,10 / <0,25 / <0,50 mm.

| Posen | Fusion | Dreiecke | Lücke (45782) | Kontrolle (21594) |
|---|---|---:|---|---|
| Replay | Basis | 1144210 | 36,69 / 64,84 / 79,03 | 38,11 / 71,93 / 77,16 |
| Bündel | Basis | 1168492 | 67,65 / 79,16 / 81,47 | 60,49 / 75,91 / 77,31 |
| Replay | V2 | 1353384 | 36,82 / 66,37 / 79,45 | 38,83 / 73,19 / 77,69 |
| Bündel | V2 | 1403848 | 67,68 / 79,38 / 81,85 | 61,59 / 76,27 / 77,79 |

Hauptgewinn hier durch Posen, nicht durch V2. Die Laserprüfpunkte fehlen im Netzaufbau,
aber die Marker beider Prüfintervalle gehen in den Bündelausgleich ein. Auch die
Prüfpunkte werden mit der jeweiligen Pose transformiert. Interne Konsistenz, keine
unabhängige Maßreferenz. Einseitiger Abstand belohnt unter Umständen zusätzliche
falsche Flächen. Mehr Dreiecke beweisen keinen Detailgewinn. Vor Freigabe umgekehrte
Flächenprüfung und bekannte Öffnungen/Kanten prüfen. CSV zum Lauf ohne Netzvergleich
bytegleich. Test: `cargo test --release --offline --locked -p scan-cli --example tracking_gap`.

### Rückprüfung Netz → Aufbaupunkte und Radiusversuch

Obigen Netzvergleich um `--radius-sweep` ergänzen. Ausgabe `AREA` in mm².
Distanz zu den 651509 zum Aufbau verwendeten Punkten der jeweiligen Variante,
nicht zu den beiden kurzen Kontrollfenstern. Jedes Dreieck in vier gleich große
Teilflächen zerlegen, weiter vierteln bis jeder Eckpunkt höchstens 0,25 mm vom
Teilflächenschwerpunkt entfernt ist. Flächengewichtete Stichprobe dort; `near`
bei <0,10 / 0,25 / 0,50 mm. `fern` schätzt den Rest ab 0,50 mm. `Minimum` zählt
nur ganze Teilflächen mit d(Schwerpunkt) − maximalem Eckradius ≥ 0,50 mm
(Suchweite 0,75 mm genügt). Nullflächen separat gezählt. Überlappende Flächen
zählen mehrfach. Synthetischer Brückentest: alle drei Messpunkte auf einem
Dreieck, trotzdem messbare ungestützte Innenfläche. Keine Produktfilter.

| Variante, Radius mm | Fläche mm² | nah <0,25 % | fern mm² | Minimum mm² | Nullflächen | Lücke <0,1 % | Kontrolle <0,1 % |
|---|---:|---:|---:|---:|---:|---:|---:|
| Basis | 33398.62 | 85.92 | 119.28 | 26.2 | 2 | 36.69 | 38.11 |
| Basis + Bündel | 34180.95 | 86.07 | 131.42 | 26.18 | 0 | 67.65 | 60.49 |
| V2 0.45 | 39653.74 | 78.43 | 722.69 | 195.79 | 0 | 36.82 | 38.83 |
| V2 0.45 + Bündel | 41134.81 | 77.63 | 808.14 | 187.39 | 0 | 67.68 | 61.59 |
| V2 0.375 + Bündel | 33293.74 | 87.3 | 132.66 | 27.13 | 4 | 67.24 | 60.53 |
| V2 0.30 + Bündel | 25439.83 | 95.42 | 11.75 | 3.77 | 2 | 65.13 | 57.48 |

Letzte zwei Spalten wie beim Vorwärtsvergleich. Basisradius nominal 1,25 ×
0,30 mm. Bei gleichem nominalen Radius 0,375 mm ist der Vorwärtsgewinn von V2
gegenüber der bündelkorrigierten Basis nicht konsistent. 0,45 mm erhöht die
messpunktferne Fläche stark, 0,30 mm verringert auch die Kontrollabdeckung.
Fehlende Nähe kann legitime Interpolation sein; dieser Test beweist weder
verschlossene Löcher noch bessere Maßhaltigkeit. Keine Standardänderung.
Nächste Unterscheidung: definierte Bohrungen und scharfe Stufen mit bekannter
Sollgeometrie statt Maximierung nur einer der beiden Abdeckungsrichtungen.

### Analytische Prüffläche: Öffnung oder Messlücke?

`cargo test --release --offline --locked -p scan-cli --example tracking_gap coupon -- --nocapture`

Synthetisch, kein Raptor-Maßnachweis. Gemeinsamer Rekonstruktionspfad mit dem
RAW-Vergleich. Regelraster 0,20 mm, eine Zeile pro Frame, parallele Strahlen +Z,
keine Störung. Zwei freie Kreisöffnungen Ø3 und Ø1,2 mm, keine Innenwände oder
Rückseite. Ebene Z=250 mm, ab X=2 mm Stufe auf 250,9 mm ohne gemessene Seitenwand.
Anders als die Öffnungen gehört der Streifen |X|<0,36 mm zur Sollfläche, wurde
aber nicht abgetastet (letzte Stützstellen ±0,4 mm). Vier gemeinsame Verschiebungen
k × (0,075; 0,05; 0,075) mm für k=0…3 relativ zum 0,30-mm-Voxelraster.

Orthografischer erster Dreieckstreffer, 280 × 160 Strahlen im Abstand 0,05 mm je
Phase, bekannte Verschiebung zurückgerechnet, keine Anpassung ans Soll. In den
Öffnungen zählt jeder Treffer als Fehler; sonst nur vorhandene Treffer mit
|ΔZ|<0,10 mm als korrekt. Stufenbereich |X−2|<0,45 mm. Prozent über alle Phasen:

| Verfahren | Ø3 verdeckt ↓ | Ø1,2 verdeckt ↓ | Ebene korrekt ↑ | Lücke korrekt ↑ | Stufenzone korrekt ↑ | zweite Ebene korrekt ↑ |
|---|---:|---:|---:|---:|---:|---:|
| Basis | 1.26 | 15.62 | 97.37 | 75.0 | 36.11 | 100.0 |
| V2 0.30 | 0.16 | 4.02 | 93.65 | 25.0 | 44.44 | 100.0 |
| V2 0.375 | 1.26 | 15.62 | 97.37 | 75.0 | 36.11 | 100.0 |
| V2 0.45 | 5.26 | 26.56 | 99.13 | 100.0 | 29.17 | 100.0 |

Basis: in Phase 2 kein einziger korrekter Lückentreffer statt 2240/2240 in den
übrigen Phasen. Größerer Radius hilft im Streifen, schadet aber den Öffnungen und
der Stufe. Kein universeller Radius. Projektion bewertet nicht die innere Topologie.
Keine Standardänderung. Nach gemeinsamer Extraktion der Rekonstruktionsfunktion
stimmen Tracking-CSV und MESH-Zeilen aller sechs RAW-Läufe mit dem Vorversuch überein.

### Lokale Tangentenradien: erster Versuch, nicht freigegeben

Zum Radiusversuch `--local-radius` ergänzen. Nur im Beispiel: `local::Field`
prüft vier Richtungen in der geschätzten Tangentialebene bei 0,40 mm Abstand.
Nächster Messpunkt innerhalb 0,18 mm und Normalversatz <0,10 mm gilt als Stütze.
Bei vollständiger Stützung Radius 0,375 mm, andernfalls 0,30 mm. Ausnahme:
Bei fehlender Mitte und Gegenstütze bei 0,80 mm sowie demselben Muster in
beiden parallelen Nachbarreihen bei ±0,40 mm auf 0,45 mm erweitern.
Keine Entscheidung anhand von Sollgeometrie oder Kontrollpunkten. Die neue
`TsdfVolume::integrate_frame_local` prüft Länge und Werte vor der Mutation,
führt alle Beiträge als einen Frame und erzeugt keine zusätzlichen Messpunkte.
Kein Live-Preset. Reale schmale Schlitze können wie eine Messlücke aussehen.

Prüffläche über vier Rasterlagen: Ø3/1,2 mm verdeckt 0,16/4,02 %, Ebene 96,22 %,
Streifen 100 % (jede Lage), Stufenzone 44,90 %, zweite Ebene 100 % korrekt.
Gegen Basis bessere Öffnungen, Stufe und Streifen, aber schlechtere erste Ebene.

RAW mit Bündel: 370216 / 274609 / 6684 Radien klein/mittel/groß, alle 651509
Punkte berücksichtigt. 883124 Dreiecke, 25922,99 mm², geschätzt 11,37 mm² ab
0,50 mm Abstand. Vorwärts <0,10 mm: 29911/45782 (65,33 %) und 12509/21594
(57,93 %), **unter** der bündelkorrigierten Basis (67,65 / 60,49 %). Alle sechs
Vergleichsläufe unveränderte MESH-Zeilen und Tracking-CSV. Interpretation:
fehlende Stütze allein ist kein Beleg für eine Kante. 56,82 % kleine Radien;
als Nächstes gerichtete Randnachweise von dünner Abtastung unterscheiden.
Keine Aussage über reale Maßhaltigkeit oder Erhaltung aller Originalflächen.

### Gerichteter Randnachweis statt Verkleinerung bei dünner Abtastung

`tracking_gap` mit `--surface-check --stereo-view --temporal --unique --bundle
--mesh-check --radius-sweep --local-radius --directed-radius` ergänzt einen
achten Vergleich. Bei unklarer Stützung bleiben 0,375 mm. Für 0,30 mm müssen
vorne bei 0,40 und 0,60 mm Stützen fehlen, hinten drei Stationen gestützt sein
und mindestens eine seitliche Reihe den Übergang bestätigen. Die bisherige
Regel für 0,45 mm bei beidseitig gestützter Lücke hat Vorrang. Kein Punktfilter.

Synthetische Prüfung, vier Rasterlagen: Ø3/1,2 mm zu 0,30/4,02 % verdeckt
(34/11312 bzw. 72/1792). Die erste Variante mit zwei fehlenden Flanken ohne
tiefere Probe verdeckte 280/1792 der kleinen Öffnung. Final erste Ebene 96,51 %,
Streifen 8960/8960, Stufenzone 44,90 %, zweite Ebene 100 % korrekt.

RAW `capture-2212369-132750071593`: 15799 / 629026 / 6684 Radien klein/mittel/groß
für 651509 Punkte. 701108 Vertices, 1132718 Dreiecke, vier degeneriert.
33272,98 mm² Dreiecksfläche; geschätzt 132,66 mm² ab 0,50 mm Quellabstand
(Untergrenze 27,07 mm²), gegenüber 11,37 mm² beim ersten adaptiven Verfahren.
Mehr Fläche ist daher nicht automatisch bessere Abdeckung. Abstand <0,10 mm:
30761/45782 (67,19 %) in 76 wiedergewonnenen Frames, 13061/21594 (60,48 %)
in 28 Kontrollframes. Alle sieben vorherigen MESH-Zeilen und Tracking-CSV
unverändert. Zehn Tests bestanden. Keine Überlegenheit gegenüber der Basis
mit korrigierten Posen; nur Offline-Versuch. Für schmale Schlitze separat
Sichtstrahlen zu tieferen Messungen prüfen: räumlich fehlende Abtastung allein
unterscheidet eine Öffnung nicht von einer ausgelassenen Laserbahn.

### Sichtstrahlen als Gegenprobe (`--sight-radius`)

Vergleich mit `--surface-check --stereo-view --temporal --unique --bundle
--mesh-check --directed-radius --sight-radius`. Nur Trainingspunkte, Strahl
vom rekonstruierten Kameraursprung zum Messpunkt, keine einzelnen IR-Strahlen.
Bei einer geplanten Erweiterung auf 0,45 mm prüft `local.rs::through` den
Schnitt mit der Tangentialebene um die Lückenmitte (Abstand ≤0,15 mm,
|n·r| ≥0,5). Gemessene Endpunkte müssen 0,6–2,3 mm hinter dem Schnitt liegen.
Zwei verschiedene Frames mit gleichseitigen Blickrichtungen (r₁·r₂ > 0)
und Abstand der Einheitsvektoren >0,02 verhindern die Erweiterung und wählen
0,30 mm. Experimentelle Grenzen, keine kalibrierten Unsicherheiten. Der Test
prüft auch falsche Tiefe, seitlichen Versatz und mehrere Treffer desselben Frames.

Negativbefund für `capture-2212369-132750071593`: 0 von 6684 Erweiterungen
geändert. Identische Radienverteilung, Flächen- und Abstandswerte sowie
bytegleiche Tracking-CSV. 11 Tests bestanden. Keine Aussage über tiefere
Hintergründe oder fehlende Rückläufe; kein Grund zur Standardaktivierung.

### Tiefere Hintergründe (`--sight-radius --deep-radius`)

Gleicher Replay wie oben, `--directed-radius` durch `--deep-radius` ersetzen.
Der neue Index zerlegt jeden Trainingsstrahl rückwärts vom Messpunkt in
4-mm-Abschnitte bis maximal 40 mm, begrenzt durch die Kameraposition. Bei
2,5 mm Zellweite decken die 27 Nachbarzellen den Abschnittsmittelpunkt ab
(2 mm halbe Länge plus 0,15 mm seitlich). Der exakte Ebenenschnitt zählt
nur im zugehörigen Abschnitt. Winkel- und Framebedingungen unverändert.

Bei 6684 geplanten Erweiterungen steigt die Anzahl der Stellen mit mindestens
einem Schnitt, aber ohne bestätigendes Paar, von 19 auf 25. Bestätigte Paare
an 0 bzw. 1 Stelle: tiefe Variante 15800/629026/6683 Radien. 1132718 Dreiecke
in beiden Fällen, Fläche 33272,9824 bzw. 33272,9836 mm², unveränderte Treffer
aller drei Abstandsschwellen in beiden Kontrollgruppen, Tracking-CSV bytegleich.
12 Tests bestanden, einschließlich schräger Hintergrundstrahlen über Zellgrenzen
und Ausschluss eines Schnittes hinter der Kamera. Keine nachgewiesene reale
Bohrung und kein messbarer Gewinn in den Kontrollgruppen. Der Tiefenbereich
allein erklärt die geringe Wirkung nicht. Kein Wechsel des Standardverfahrens.

### Optische Rückprojektion während des Poseausfalls

`tracking_gap <RAW> --surface-check --stereo-view --temporal --unique --optical-check`
auf `capture-2212369-132750071593`. Direkte PTS-Paare, IR1 mit den zugehörigen
Low-Bits nachgeschärft, IR2 mit fortlaufendem JPEG-Decoder. CPU-Referenzpeaks
vor Maskierung. Lokale Derived-Punkte ohne Weltpose mit aktiver Kalibrierung,
Verzeichnung, Extrinsik, Kameratausch und Spiegelung in beide Bilder projiziert.
Treffer: mindestens ein Peak innerhalb ±2 px je Achse. Diagnoseradius, kein
Filter. Peakspalten zählen pro Bild jeden Peak maximal einmal, auch wenn mehrere
Punkte in Reichweite liegen. Punktspalten zählen jeden Punkt genau einmal.

| IR1-Sequenz | Paare | IR1 Peaks nah/gesamt | IR2 Peaks nah/gesamt | nur IR1 | nur IR2 | beide | keine |
|---|---:|---:|---:|---:|---:|---:|---:|
| 341–1251 | 911 | 655523/2450319 | 656715/3032022 | 118 | 1079 | 655054 | 0 |
| 1252–1386 | 135 | 73735/343764 | 73807/397999 | 2 | 80 | 73691 | 0 |
| 1387–1414 | 28 | 21573/75464 | 21608/89802 | 1 | 25 | 21568 | 0 |

Im Ausfall weniger archivierte Punkte pro Paar (546,5 statt 720,4 davor und
771,2 danach), aber bei 99,889 % beidseitige Nähe. Kein optischer Totalausfall.
Selektionsgrenze: Die archivierten Punkte stammen bereits aus Stereo-Matching.
Nähe beweist weder Linienidentität noch absolute Genauigkeit. Nicht zugeordnete
Peaks können auch Marker, Reflexe, Mehrdeutigkeiten oder Rauschen sein. Nicht
als zusätzliche Messpunkte fusionieren. Tracking-CSV bytegleich zur Variante
ohne optische Prüfung, 13 Tests grün. Keine Änderung des Live-Pfads.

### Eindeutigkeit der zusätzlichen Stereo-Hypothesen

Gleicher Aufruf mit `--optical-check`. Für jeden primären Peak (hier Roh-IR2)
den entzerrten Strahl mit jeder kalibrierten Laserfläche schneiden, Z von 135
bis 520 mm. In die zweite Kamera projizieren, nächste belegte Zeile innerhalb
±2 px auswählen, alle Partner innerhalb ±1 px horizontal zählen. Eine Kante
je Ebene und Peakpaar. Auch archivnahe Peaks konkurrieren um die Partner.
Nur primäre Peaks außerhalb der oben beschriebenen Archivnähe auswerten.
Kontrollen: projizierte Spalte nach Bildgrenzenprüfung um ±12 px versetzen.

| Fenster | beidseitig eindeutig und archivfern −12 px | kalibriert | +12 px |
|---|---:|---:|---:|
| davor | 58840 | 131226 | 50730 |
| Ausfall | 5602 | 15166 | 6050 |
| danach | 1610 | 3868 | 1245 |
| gesamt | 66052 | 150260 | 58025 |

Kalibriert: Von 2767693 archivfernen primären Peaks haben 2519473 keine
Kante, 24353 mehrere, 73055 einen geteilten Partner, 552 einen eindeutigen
archivnahen Partner und 150260 einen eindeutigen archivfernen Partner.
5,43 % gegenüber 2,39/2,10 % in den Kontrollen. Keine geschätzte Fehlerrate:
Archivnähe wird bei Nullversatz bestimmt, die Kontrollfenster sind daher nicht
austauschbar. Weder Peakidentität noch zusätzlich gemessene Oberfläche belegt.
Vor einer Integration unabhängige Evidenz aus anderen Posen prüfen. Keine
Änderung an der Fusion. Tracking-CSV bytegleich, 14 Tests grün.

### Zeitlich getrennte Prüfung der zusätzlichen Stereo-Kandidaten

`tracking_gap <RAW> --surface-check --stereo-view --temporal --unique --optical-check --bundle`
speichert für jede eindeutige Paarung den Schnittpunkt des primären Strahls mit
der Laserfläche. Nur im Speicher; kein Joint-Refit. Die 651509 Referenzpunkte
stammen ausschließlich aus archiviert getrackten Frames vor Sequenz 1252.
Die gemeinsame Posenoptimierung nutzt Marker beider Zeitfenster, keine
Laserkandidaten. Daher zeitlich getrennte Laserbeobachtungen, keine unabhängige
Kalibrierung. Abstand zum nächsten Referenzpunkt, nicht zum Mesh, strikt < in mm.

| Fenster | Versatz px | <0,10 | <0,25 | <0,50 | <1,00 | alle |
|---|---:|---:|---:|---:|---:|---:|
| 76 wiedergewonnene Frames | −12 | 1 | 26 | 89 | 212 | 3460 |
| | 0 | 737 | 4657 | 5461 | 5826 | 9148 |
| | +12 | 15 | 107 | 292 | 444 | 3542 |
| 28 Folgeframes | −12 | 2 | 32 | 64 | 86 | 1610 |
| | 0 | 166 | 1843 | 2319 | 2476 | 3868 |
| | +12 | 1 | 8 | 42 | 76 | 1245 |

6018 der 15166 Kandidaten im Ausfall bleiben ohne Pose und damit ungeprüft.
Bei 0,25 mm liegen die kalibrierten Trefferquoten (50,91/47,65 %) klar über
den Verschiebungskontrollen, aber unter den archivierten Punkten derselben
Frames (77,26/72,96 %). Fehlende Überdeckung ist kein Fehlernachweis, Nähe
keine neue Fläche. Keine Übernahme oder Filterung. Tracking-CSV und vorherige
Kandidatenzahlen unverändert; 14 Tests bestanden, inkl. Koordinatenzuordnung.

## Dreizeiliger Schwerpunkt am Bauteil – Offline-Gegenprobe

`tracking_gap capture-2212369-132750071593.raptor-raw --surface-check --stereo-view --temporal --unique --trace-check --bundle` statt `--optical-check`. Gemeinsamer Testcode `tools/cbr1_trace.rs` mit dem Plattentest. Je Stereo-Paar 1252–1414 erneut Joint mit denselben Markermasken, 135–520 mm, archivierter Kalibrierung, 10-Bit-RLE und zustandsbehaftetem JPEG. Vergleich unverändert / begrenzter Schwerpunkt / dreizeiliger Schwerpunkt **vor** Matching. Nicht die inverse quadratische Plattenkorrektur. Ausgabemengen können sich unterscheiden; keine Punktidentität behauptet. Posen aus derselben Bundle-Lösung, Tracking-CSV bytegleich zur optischen Kontrolle. Referenz: archivierte Punkte vor 1252. Strikter nächster Abstand, keine unabhängige Maßreferenz.

| Fenster | Variante | Punkte | <0,10 mm | <0,25 mm |
|---|---|---:|---:|---:|
| 28 Kontrollframes | Joint | 21163 | 23,130 % | 73,647 % |
| | capped | 20848 | 23,551 % | 73,518 % |
| | trace | 21205 | 23,957 % | 73,770 % |
| 76 wiederlokalisierte Frames | Joint | 44481 | 26,168 % | 78,460 % |
| | capped | 44137 | 25,910 % | 78,252 % |
| | trace | 44539 | 26,170 % | 78,132 % |

Ohne Pose kein Vergleich. Die bessere Plattenebenheit übersetzt sich nicht eindeutig in höhere Überdeckung. Veränderte Paarung gegen verschobene Punkte separat prüfen. Keine Freigabe. 17 Beispieltests grün; Platten-Zonen-CSV nach Auslagerung unverändert.

## Quellenidentischer Vergleich Joint gegen trace

`--trace-check` ergänzt `same_joint` und `same_trace`. Im selben Frame müssen der ursprüngliche Primärpeak, die Laserebene und beide Sekundärpeaks der Interpolation übereinstimmen. Bei nur einer Zeile ihren Index zweimal verwenden. Indizes vor Sortierung, Rohkoordinaten vor Spiegelung, Kamerawechsel nach Kalibrierung. Uneindeutige Indizes nur in der Gesamtbilanz. Identische Eingänge bedeuten nicht identische Interpolationsgewichte oder erfolgreichen Joint-Fit; Rückfälle auf den Primärpunkt bleiben dabei. Unveränderte Tracking-CSV und alle bisherigen Überdeckungszähler im Wiederholungslauf.

| Fenster | gemeinsame Quellen | <0,10 mm Joint→trace | <0,25 mm Joint→trace | übrige Punkte Joint→trace | übrige Treffer <0,25 mm |
|---|---:|---:|---:|---:|---:|
| Kontrolle | 20540 | 4749→4907 | 15152→15190 | 623→665 | 434→453 |
| Wiederlokalisiert | 42753 | 11200→11250 | 33640→33586 | 1728→1786 | 1260→1213 |

Von netto 101 weniger Treffern bei 0,25 mm nach Wiederlokalisierung entfallen 54 auf dieselben Eingangspeaks und 47 auf die Restmenge. Keine reine Matching-Ursache; Restmenge beinhaltet auch geänderte Zulassung und uneindeutige Fälle. Bei 0,10 mm dagegen netto 50 zusätzliche Treffer für dieselben Quellen. Keine externe Maßreferenz, keine Freigabe.

## Fünf-Zeilen-Gegenprobe

`--trace-check --trace-guard` ersetzt nur die dritte Variante durch `guard` (siehe cbr1-length-validation-0.12.md). Tracking-CSV bytegleich. Vergleich je Fenster mit exakt denselben Quellen innerhalb dieses A/B-Laufs, nicht identische Teilmenge zum Dreizeilenlauf:

| Fenster | n gemeinsam | <0,10 mm Joint→guard | <0,25 mm Joint→guard | Gesamtzahl Joint→guard |
|---|---:|---:|---:|---:|
| Kontrolle | 20503 | 4754→4892 | 15135→15182 | 21163→21222 |
| Wiederlokalisiert | 42631 | 11184→11260 | 33571→33523 | 44481→44597 |

Über alle Punkte bei 0,25 mm Kontrolle 73,647→73,824 %, wiederlokalisiert 78,460→78,261 %. Die zwei zusätzlichen Treffer im zweiten Fenster (34900→34902) bedeuten keine höhere Quote. Keine unabhängige Referenz und kein Nachweis erhaltener Bauteilkanten.

## Stufenmodell (`--trace-check --trace-step` statt `--trace-guard`)

Gleicher RAW-Ausschnitt, unveränderte Tracking-CSV. Nur innerhalb dieses Durchlaufs identische Stereoquellen vergleichen. Abstände zur früheren Punktwolke, nicht zu Sollgeometrie:

| Fenster | gemeinsame Quellen | <0,10 mm Joint → step | <0,25 mm Joint → step | alle Punkte Joint → step |
|---|---:|---:|---:|---:|
| Kontrolle | 20515 | 4747→4922 | 15135→15177 | 21163→21150 |
| Wiederlokalisiert | 42676 | 11190→11228 | 33631→33580 | 44481→44508 |

Bei 0,25 mm über alle Punkte Kontrolle 73,647→73,749 %, wiederlokalisiert 78,460→78,301 %. Kein konsistenter Gewinn. Siehe cbr1-length-validation-0.12.md für die Verschlechterung auf der Platte.

## Direkte RAW-Gegenprobe: harte vs. symmetrische Zeilengewichtung

`tracking_gap` mit `--surface-check --stereo-view --temporal --unique --trace-check --trace-symmetric --bundle` auf 132750071593. Nur dieser Modus verwendet die Reihenfolge guard / unverändertes Joint / symmetric. Beide Verfahren werden vor der Zuordnung angewendet. Der Paarvergleich verlangt denselben eindeutigen Primärpeak, beide sekundären Peakindizes und dieselbe Laserlinie im selben Frame. Die Tracking-CSV blieb bytegleich zum step-Lauf. Referenz: 651.509 frühere Punkte, keine externe Sollgeometrie.

| Fenster | Frames | gepaart | <0,10 mm guard → symmetric | <0,25 mm gepaart | alle Punkte | nicht eindeutig gepaart je Variante |
|---|---:|---:|---:|---:|---:|---:|
| Kontrolle | 28 | 21181 | 5052→5050 | 15641→15634 | 21222→21222 | 41 / 41 |
| Wiederlokalisiert | 76 | 44519 | 11726→11735 | 34848→34858 | 44597→44639 | 78 / 120 |

Über beide Fenster bei 0,25 mm 50.489→50.492 Treffer aus 65.700 Paaren. Über alle Punkte Kontrolle 73,824→73,773 %, wiederlokalisiert 78,261→78,266 %. Nicht gepaart umfasst auch mehrdeutige Schlüssel und ist kein Nachweis einzelner verlorener Punkte. Die 42 zusätzlichen Punkte im zweiten Fenster belegen keine größere Flächenabdeckung. Der interne Plattenvorteil überträgt sich nicht eindeutig auf die Überlappung. Keine Freigabe. Dieser Test prüft die symmetrische Basis, nicht die Stereo-Stufenentscheidung nach der Zuordnung.

## Stereo-Stufentest am RAW-Bauteil und Zeilenabstand

Wie zuvor, `--trace-stereo-step` statt `--trace-symmetric`. Erst symmetrische Zuordnung, dann Prüfung der nächstgelegenen beteiligten RLE-Zeile anhand der aktiven Laserfläche und Stereoabbildung. Nur eindeutige, nicht von anderen Treffern genutzte sekundäre Messungen dürfen im Versuch paarweise verändert werden. Anschließend erneute Triangulation in einer Kopie. Ein doppelt eingetragener Einzelendpunkt zählt einmal. Kein Eingriff in Aufnahme oder Tracking.

163 Frames (1252–1414), 93.960 Zuordnungen. 93.139 mit vier Zeilen Abstand der zwei RLE-Stützstellen, 821 mit Einzelstütze. `EDGE_SKIP` (mehrdeutig primär, Projektion fehlgeschlagen, nächste Stützzeile >0,75 px entfernt, mehrdeutig sekundär) = [0, 0, 55873, 0]. Das ist ein Ausschluss von der Zusatzprüfung, kein Verlust von 3D-Punkten. Von 38.087 prüfbaren Paaren hatten 30.842 eine mehrfach verwendete nächste Stützstelle.

`EDGE_EVIDENCE` (JPEG Zeilen, RLE Spalten):

| | unvollständiges Profil | keine Stufe | Stufe |
|---|---:|---:|---:|
| unvollständiges Profil | 754 | 680 | 11 |
| keine Stufe | 903 | 34729 | 450 |
| Stufe | 10 | 543 | 7 |

Von sieben beidseitigen Kandidaten bestand einer die Projektionsprüfung (Frame 1414), aber dessen Stützstelle war geteilt. Keine angewandte Änderung. Daher identische Überlappung auf allen 65.861 gepaarten Punkten der 104 auswertbaren Frames. Tracking-CSV bytegleich zur symmetrischen Kontrolle. Kein Genauigkeitsnachweis. Nächster Vergleich: echte Bildzeilen am Projektionsort auswerten, statt den Abstand zur vorhandenen Vierzeilenabtastung durch eine größere Toleranz zu kaschieren.

## IR1-Zwischenzeilen am Projektionsort (Offline-Kontrolle)

`--trace-stereo-step` protokolliert zusätzlich `DENSE_ROWS` für dieselben 163 Frames (1252–1414). Die aktive Kalibrierung projiziert das JPEG-Zentrum über das Laserblatt. Auf der nächstgelegenen ganzzahligen IR1-Zeile innerhalb der Stützstellen dient die interpolierte Spalte nur als Startwert. Ein realer 10-Bit-Lauf (`capped`, maximal 2 px Abweichung vom Startwert) ist erforderlich. Danach folgen `symmetric_center` wie im CBR1-Versuch und die Neun-Zeilen-Prüfung. Keine Erweiterung der bisherigen 0,75-px-Toleranz.

| Abstand zur alten Stützstelle | Zuordnungen | Zentrum | beide Profile prüfbar | beide Stufe | Projektion bestätigt | Zentrum einmal genutzt | bestätigt und einmal genutzt |
|---|---:|---:|---:|---:|---:|---:|---:|
| ≤ 0,75 px | 38087 | 37647 | 35704 | 7 | 2 | 37647 | 2 |
| > 0,75 px | 55873 | 55216 | 52739 | 3 | 2 | 55214 | 2 |

Einmalige Nutzung zählt pro Bild die exakt gleiche Zeile und bitgleiche `capped`-Spalte; sie beweist weder unabhängige Fenster noch eine eindeutige physische Zuordnung. Für 94,39 % der zuvor wegen Abstand übersprungenen Gruppe sind nun beide Profile prüfbar. Die vier bestätigten Kandidaten sind keine unabhängig vermessenen Bauteilkanten. Keine Änderung der Punktkoordinaten durch die Diagnose; Tracking-CSV bytegleich zur symmetrischen Kontrolle. Vor Übernahme: Tiefenvergleich mit echten Nachbarzeilen statt gerundeter Zeile, identischen Quellen und separater Referenzgeometrie.

## Bauteil-Multiview: alternative Laserblätter mit archivierten Posen

`cargo run --release --offline --locked -p scan-cli --example tracking_gap -- "$raw" --multiview` (allein verwenden, gleichnamige DERV v3 daneben). Nur Offline-Diagnose, keine Fusion oder Projektänderung. CSV auf stdout erst bei erfolgreichem Ende verwenden. Vier Dateien separat; RAW-Größe und CRC32 gegen DERV separat geprüft, im Beispiel Name, Größe, ACTCAL01-SHA, Einzelrecord-CRC, PTS-Paarung, Sequenzen und Zeiten. Keine aktuelle Gerätekalibrierung. Referenz: alle registrierten archivierten optischen Punkte vor Beschnitt, in CAD-Koordinaten einschließlich möglicher Umgebung und Marker. Keine Zusammenführung verschiedener Scans.

Abweichend von T164: nur Fremdzentren ab 20 mm auch für die Vorauswahl. Fehlt im Radius 10 mm eine Fremdstütze für den archivierten Punkt, primären JPEG-Peak aus RAW wiederfinden (eindeutig, archivierte Zeile, Rückprojektion je Achse ≤0,25 px). Alternatives Blatt 135–520 mm, Stütze aus verfeinertem IR1-RLE mit Low-Bits wie T162, |gap| ≤1,5 px und Fremdnachbar ≤10 mm. Erst bei eindeutiger Alternative Joint-Fit, dann T164 mit zwei getrennten Fremdansichten. Keine neue Markermaske oder Prüfung auf geteilte Sekundärpeaks, keine automatische Anwendung. CSV `view_a/b` beziehen sich auf 10 mm; `also_1mm` sucht erneut bei 1 mm, ggf. andere Zeugen. `minus2/plus2`: gleicher 1-mm-Test nach Verschiebung entlang der Sichtlinie um −2/+2 mm. `delta_mm` ist der Abstand zum Original, kein Messfehler.

| Aufnahme | registrierte Punkte | 10 mm | davon 1 mm | 1 mm und weder −2 noch +2 gestützt |
|---|---:|---:|---:|---:|
| 2212369-132750071593 | 1983919 | 334 | 295 | 280 |
| 2212369-132570871685 | 2162729 | 301 | 277 | 266 |
| 2141426-128847859360 | 3329854 | 201 | 198 | 180 |
| 2141426-128730320251 | 472263 | 26 | 6 | 6 |

10304 DERV-Frames, davon 940 ohne Pose (822179 Punkte). 7852953/7948765 registrierte Punkte haben einen Fremdnachbarn bis 10 mm. Die 95812 übrigen: 45568 Primärpeak nicht wiedergefunden, 49259 ohne Alternative, 2 mehrdeutig, 90 ohne Joint-Fit, 31 ohne doppelten Nachweis, 862 Vorschläge. Davon 632 um mehr als eine ID versetzt, mediane XYZ-Änderung 122,378 mm. 776 Treffer bei 1 mm gegenüber 36/31 bei −2/+2; 732 ohne beide Verschiebungstreffer in 295 Frames. Gegenrechnung über DERV und Python `cbr1_multiview.witnesses` stimmte für alle drei Positionen jedes Vorschlags überein. Vorselektiert, keine unabhängige Referenz, kein Genauigkeitsnachweis. Ein anderer Teil der Szene kann den neuen Punkt ebenfalls stützen.

Erste Datei: ein ungepaarter PTS am Ende. Dritte: historisch CAPTURE FAILED (Abschaltung nicht bestätigt), IR2 #2267 PTS 1948505464 `invalid JPEG run or amplitude` ohne DERV-Eintrag, 82 Paare nach Resume ohne DERV. Vierte: ein Paar ohne DERV. Keine Ersatzbilder. Bei IR2-Dekodierfehler mit registrierter Beobachtung Abbruch. Alle vier Integritätsberichte mit fehlendem RGB. Ergebnisse nur für registrierte Laserdaten.
