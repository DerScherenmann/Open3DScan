# Raptor 1 · Kamerarollen, Aufnahmefehler und Abnahme (0.12)

Stand 29.12.2026 · Linux · Raptor FW 1.5.9 · sieben Linien 1920×1200 / 50 Hz. Befunde anderer Geräte oder Firmware nicht ungeprüft übertragen. [Messprotokoll und Replay](../protocol/orbbec-rle-frame.md#19-ir2-entropy-crossing-jpeg-boundaries-fw-159-offline-experiment).

## Fehlerregister vor dem Herstellervergleich

| Problem | Nachweis | Status und Konsequenz |
|---|---|---|
| IR2-Blockgrenzen laufen über JPEG-Enden | 13.109 IR2-Bilder, vier mit einem zusätzlichen vollständigen Block. Im Fehlerlauf Wechsel nach IR2 #1321, #1464, #2538. Folgebilder jeweils um weitere acht Pixel versetzt, DC-Bezug falsch. | Im experimentellen direkten Empfänger vor der Paarung korrigiert, nicht pauschal in jedem JPEG-Leser. Die Entstehung im Gerät/Transport ist ungeklärt. Keine Belege für DRM, Einbrennschutz oder eine Obergrenze von 24 px. |
| Abbruch vor Markertracking | Nur 22 Kartenmarker, trotzdem keine Integration nach beiden Fortsetzungen. Die Stereoüberwachung verwarf unsichere Paare vor der Registrierung. | Gleiche RAW-Daten offline mit einem Karten- und Zeitleistenverlauf: 531/542, 315/315, 125/127 statt ursprünglich 137/0/0 Integrationen. Keine nachträgliche Pixelverschiebung. Kein Live-Dauernachweis. |
| IR1-RLE defekt | Sechs Längenfehler in diesem Lauf; bei einigen Wiederholungen im Abstand von 24.552 Bytes. | Offen. IR2 auch bei IR1-Fehler fortlaufend dekodieren. Beschädigtes IR1 nicht als gültige Messung rekonstruieren. |
| Verwechselbare Kameraidentitäten | Bei zwei untersuchten ACTCAL01-Profilen `swap_cameras=true`, `flip_x=true`. | Rohkanal, physische Einbaulage, Kalibrierkamera und Aufgabe getrennt benennen. Eine Zuordnung ist kein Beweis, dass Kabel oder Kalibrierung falsch sind. |
| IR1-Präzision im bisherigen Pfad ungenutzt | RLE trägt 10 Bit; Standardpfad nutzt 8. 960 weitere Bytes pro Zeile durchgehend null in 2.584 gültigen Bildern. JPEG transportiert nur 8-Bit-Graustufen. | 10-Bit-Versuch auf 240 stationären Paaren reduziert die mediane zeitliche Streuung der Linienmitte von 0,031838 auf 0,031252 px. Kein Nachweis höherer absoluter 3D-Genauigkeit. |
| Rückstau und Archivstatus | Älterer Lauf mit 40 ausgelassenen Fusionen und fehlender RAW-Endmarke nach USB-Fehler. | Getrennt von Stereo bewerten. Vollständigkeit des Archivs, Ablehnungen, Tracking, tatsächlich integrierte Schritte und vollständiges Projektspeichern separat prüfen. |

## Verbindliche Prüfkette für eine Änderung der Kamerarollen

1. Gerät: VID/PID, Firmware, Betriebsart, aktive Streams, Startreihenfolge, Belichtung, Gain, Linienmaske, Laser- und Markerlichtzustand protokollieren. SDK-Ausgabeformat ≠ USB-Format.
2. Transport: `0x81`/Roh-IR1 RLE und `0x82`/Roh-IR2 JPEG in diesem direkten Modus. Unveränderte Originale und UVC-PTS erhalten; keine Paarung anhand gleicher Sequenznummern. Beide Kameras dürfen unabhängig Pakete verlieren.
3. Dekodierung: Entropieüberhang nur innerhalb eines zusammenhängenden IR2-Stroms; keine Übernahme aus vorherigen Sitzungen. Echte Lücken, Formatwechsel, PTS-Rücksprung und Neustart separat testen. Löschen des Zustands garantiert keine erneute Synchronität. Live, RAW-Replay und CLI an identischen Bildfolgen vergleichen, auch bei Einstieg mitten im Strom.
4. Geometrie: pro Kalibrierung genau einmal von Roh- auf Kalibrierkoordinaten abbilden. Markerzentren, Blob-IDs, Masken, Strahlen, Verzeichnungen, Extrinsik, Laserflächen, RGB-Projektion und Vorschaubild auf dieselbe physische Kamera beziehen. Kein globales Umdrehen eines Flags zur Auswahl der höher auflösenden Kamera.
5. Vergleich: heutiger Strahl/Ebene-Schnitt gegen zweiten Strahl mit transformierter Ebene und gemeinsamen gewichteten Fit beider Projektionen messen. Erst identische Korrespondenzen, dann mögliche Änderungen der Zuordnung auswerten. Nachweis an unabhängigen Referenzflächen und Stufen mit Richtungsfehler, Streuung, Abdeckung, Randlage und Laufzeit. Kein Löschen von Messungen zur Schönung von Kennzahlen.
6. Persistenz: Original-RAW, abgeleitete Punkte, Pose, Laser-ID, Zeitleiste, Live-Volumen, Neufusion, Mesh, Messung und Export vergleichen. Alte Projekte nicht still neu interpretieren. Die Neufusion bereits triangulierter Punkte wiederholt keine Kameradekodierung.

## CrealityScan: Welche Kamera macht was?

Statische Offline-Prüfung mit REA 7.2.0 (`inspect-pe-imports`, `inspect-native-exports`, `inspect-file-strings --offset … --length … --encodings utf-8`); dezimale Dateifenster Start/Länge. SHA-256-Präfixe: `lib_orbbec_scan.dll` 02175ce3dbc4dec1, `OrbbecSDK-stock.dll` 698733663208ee6f. Die Linux-Brücke ist nicht das Original-SDK. Keine Binärdaten oder proprietärer Code im Projekt.

| Ebene | Beleg | Was daraus folgt |
|---|---|---|
| SDK | Stock 7250600/2800, 7082850/700, 7031100/1000 | Raptor-Profil links und rechts Y8, 1920×1200, 50 Hz. Getrennte Entpackoptionen und JPEG-Fehlerprüfung. Y8 beschreibt die Ausgabe, nicht die Sensorspezifikation oder die Leitung. |
| Bildpaare | Scan 67082000/4000, 67060400/800, 67132000/1000 | Eigene Profile und Zeitstempel beider IR-Bilder, Laserbilder links **und** rechts. Die Bibliothek kennt auch Weiß-/Blaulichtpaare und Speckle. Nicht jede Variante ist ein Modus des Raptor 1. |
| Linien | Scan 76469850/1450 | Beidseitige Laser-Eingangspuffer, Linienmasken und Subpixelpuffer. Starkes Indiz für Linienmessung auf beiden Seiten, kein Beweis für identische Gewichtung, beide 10 Bit oder eine bestimmte primäre Kamera im Raptor-Lauf. |
| Marker, Kalibrierung, Farbe | Scan 67346150/1800, Export `DetectMarkerAndLaser`, separate Farbbelichtung | Diagnose für Marker- und Linienhelligkeit, Plattenerkennung, Zeitstempel links/rechts mit optionaler Farbe. Kein Beleg für eine reine Markerkamera. RGB ist ein separater Farbkanal; kontinuierliches RGB in unserem Lasermodus auf FW 1.5.9 störte die IR-Aufnahme. Fehlende Farbe bei Integritätsprüfung ausweisen. |

**Initialisierung:** Scan 67107000/3000 und 67093000/5800 zeigen beim Raptor-Gerätepfad eine Aktualisierung der IR-RLE-Schwelle, Lichtsteuerung, Gain und Laserparameter; die Bibliothek kennt auch `Fast Laser Lines Scan`. Exporte unterscheiden IR-Belichtung, Laserstrom und kombinierte Regelung. SDK-Imports für Arbeitsmoduswechsel, FrameSync und Pioneer-Lichttyp passen zur [früheren Ablaufanalyse](../protocol/raptor-emitter-policy.md) §6. Kein Aufrufnachweis für den schnellen Modus auf diesem Gerät. Eine RLE-Schwelle könnte die Darstellung schwacher Linien verändern. Weder der Schwellenwert noch ein Umschalten beider Augen auf RLE noch ein Einfluss auf den JPEG-Überhang ist belegt.

**Gegenprobe an realen Steueranfragen:** acht lokale Linux/Wine-Protokolle vom 19.–22.12.2026. Nur GM-Anfragen aus `controls.log`, Little-Endian, Opcode bei Byte 4, Eigenschaft bei 8, Integerwert bei 12 (Opcode 2); 0x1c = erweiterte Struktur. Sieben Sitzungen mit 1043-Modusanfrage und je einmal 2026=2403. Am 22.12. gefilterte Reihenfolge: 1043 → 85/81 → 5=0x47435000 → 160/161 → 157=0 → 158=1 → 2026=2403 → 2020=1 → 3=0 → 151=1, später 3=1. Keine vollständige Startanleitung: Wiederholungen und andere Eigenschaften ausgelassen, keine Bestätigung der Geräteantwort. 2020 ist auch der Beschleunigungssensor-Schalter, kein Nachweis eines JPEG-Schalters. 2026 ist nicht als reine Belichtungszeit in µs interpretierbar.

`orbbec_family.rs` unterscheidet FW 1.5.7 (ggf. Moduswechsel über Zwischenmodus und Drive vor Zielmodus) von 1.5.9 (Zielmodus, Synchronisation, Beleuchtung und Drive). Bei 1.5.7 sind starke Helligkeitsverluste durch die Reihenfolge belegt. Für 1.5.9 ist ein kontrollierter Vergleich erforderlich: gleiche Tafel und Pose, gleicher Gain und Drive, Referenzstart gegen Wiederanlauf und Pause/Fortsetzen. Je Auge PTS, Format, Nutzlastgröße, Helligkeitsquantile, Sättigung, Linienbreite, Subpixelstreuung, Markerzahl, RLE-Fehler und JPEG-Blockzahl erfassen. Nur eine unterstützte Einstellung je Vergleich verändern; keine unbekannten Schwellen oder fremden Geräteprofile schreiben.

**Weitere Gegenprobe:** Stock 7080400/580 bestätigt eine eigene Struktur für die RLE-Kompression des IR-Sensors. Im Trace vom 22.12. betraf der einzige erweiterte Strukturschreibzugriff (0x1c) die Betriebsart 1043; kein einfacher Strukturschreibzugriff (0x04). Damit ist ein gesondertes Schreiben der RLE-Schwelle in diesem Mitschnitt nicht nachgewiesen. Scan 76471400/1350 nennt außerdem beidseitige Kandidatenpunkte, Linienebenen und Linientiefen sowie einen separaten Mono-Parametersatz. Die Existenz mehrerer Rechenwege sagt nicht, welcher auf dem Raptor 1 aktiv war.

## ElegooScan und direkter Vergleich mit CrealityScan

ElegooScan 1.0.2, Scan-DLL 3.5.4.1102. REA 7.2.0: `inspect-il2cpp-metadata --binary` und `inspect-file-strings`, statisch ohne Programmstart. SHA-256-Präfixe: GameAssembly 934e3fe22785af48, Metadaten a0fff28f29b0b337, Scan-DLL 4fb331539b7877e1, OrbbecSDK f87a21a84b85ab7a. Folgende Offsets sind Dateipositionen in den jeweiligen Scan-DLLs, keine Aufrufadressen.

| Funktion | CrealityScan (dezimal) | ElegooScan (hexadezimal) |
|---|---:|---:|
| `triangulateAllPointsKernel` | 76469632 | 0x2ba4718 |
| `triangulateAllMonoLeftKernel` | 76479480 | 0x2ba6d98 |
| `triangulateAllMonoRightKernel` | 76479512 | 0x2ba6db8 |
| `MkStereoCameraModel` | 105145048 | 0x42744b8 |

Beide Bibliotheken enthalten somit getrennte Mono-Rechenwege für jede Seite sowie ein Stereo-Markermodell. Elegoo nennt zudem getrennte Linieneingänge (0x2ba49c0/0x2ba49d8) und Subpixelpuffer (0x2ba4ac0/0x2ba4ad0). Die Namen beweisen weder die aktive Variante je Modell noch einen automatischen Mono-Ersatz bei Verdeckung oder eine Mittelung beider Tiefen. Das SDK kennt Y8/Y10/Y11/Y12/Y16, RLE und getrenntes Entpacken (0x67cb78–0x67cc40, 0x6c4b10/0x6c4b38). Das M1-USB-Format ist unbekannt.

**Modellabhängige Initialisierung:** Für M1 Ultra, Raptor/Pika und Raptor X/Pro gibt es verschiedene Einstiege für Laservorgaben (GameAssembly-RVA 0x43f640, 0x43fa80, 0x43fdb0). Das belegt keine konkreten Werte oder Gerätefreigaben. Die Scan-DLL unterscheidet Raptor- und Sermoon-Start (0x22ca520/0x22cc1a8), Wiederaufnahme der Vorschau (0x22be4d0–0x22be578), Strom für Kreuz- und Parallellinien (0x22c28f8/0x22c2920) sowie eine RLE-Schwelle (0x22ca390–0x22ca440). Phasenbezeichnungen bei 0x22c6ae0–0x22c6b70 ordnen Modus, Streamer, Eigenschaften, Start, erweiterte Eigenschaften, Geräte- und Algorithmusparameter sowie Nachverarbeitung. Keine gesicherte USB-Reihenfolge. Parallel-, Kreuz- und Einzellaser sind unterschiedliche Muster, keine aufeinanderfolgenden Startschritte. Keine fremden Modi auf Raptor 1 übertragen.

## Auswirkungen auf Open3DScan

- `raptor_bulk/negotiation.rs`: im direkten Profil Interface 1/0x81/Format 4 und Interface 3/0x82/Format 3. Unterschiedliche Kodierung beweist keine unterschiedlichen Sensorchips. Die Ursache der Aufteilung ist unbekannt; Bandbreitenersparnis ist eine Hypothese.
- `live.rs`, `scan-cal/src/triangulate.rs` (Legacy): beide Augen liefern Linien und Marker. Bei `swap_cameras=true` liefert **Roh-IR2 (JPEG)** den Strahl für den Schnitt mit der Laserfläche. **Roh-IR1 (RLE)** prüft die andere Projektion und beeinflusst die Auswahl. `flip_x` betrifft die Bildkoordinate. Bleiben Zuordnung und Ebene gleich, verschiebt eine feinere IR1-Linienmitte den Schnittpunkt nicht. Das erklärt den Nullunterschied bei 112.860 zugeordneten Punkten im stationären Versuch. Nicht auf andere Kalibrierungen verallgemeinern.
- Die laufende Direktaufnahme und der Regressionstest `live/ir2_replay.rs` verwenden den zustandsbehafteten Decoder. `scan-cli/src/recording.rs` nutzt für direkte Aufnahmen denselben IR2-Decoder, auch während Pausen und bei fehlerhaftem IR1. Die Paarung erfolgt erst danach über identische UVC-PTS aus validiertem `CaptureTiming`. V4L2 bleibt unverändert. `calibration_worker/restore.rs` liest isolierte Posen; ohne Vorgängerbits ist keine nachträgliche Rekonstruktion aus einem einzelnen JPEG garantiert. Alte Archive nicht mit erfundenem Präfix ergänzen.
- Bei einer Neuberechnung ab RAW erst Kanalfolge und PTS, dann Kalibrierzuordnung, Markerpose und Triangulation wiederholen. Bereits abgeleitete 3D-Punkte behalten ihre Geometrie auch bei neuer Fusion. Eine Korrektur im Mesh oder Export kann fehlende Bildinformation nicht ersetzen.

## Kontrollvergleich der vorhandenen Starts und Wiederaufnahmen

Drei direkte RAW-Aufnahmen in Reihenfolge (A, B, C), pro Aktivierung die ersten 500 ms ab `SessionEvent::Resume` nach Host-Zeit. `SettingsChanged` sind gemeldete Sollwerte, keine Rücklesung. IR2 ab Streambeginn mit Blockübertrag, IR1 obere acht Bit. Je Zelle: Median der Anzahl Pixel mit Wert 255 pro Bild, kein Maß für die Liniengüte; auch Marker können sättigen. 25 Bilder je Auge und Fenster, außer C3 IR1 mit 24.

| Aufnahme | Drive-Feld / Gain / Automatik | IR1 | IR2 |
|---|---|---:|---:|
| A Start | 2403 → 3000 vor Start / 1000 / an | 611 | 694 |
| B Start | 1400 / 2000 / aus | 644 | 609 |
| C Start | 1400 / 2000 / aus | 3988 | 3195 |
| C zweite Aktivierung | unverändert | 1618 | 1718 |
| C dritte Aktivierung | unverändert | 2856,5 | 2591 |

B und C zeigen dieselben aufgezeichneten Einstellungen, aber null bzw. drei JPEG-Überhänge im Gesamtstrom. In C gab es keine aufgezeichnete Drive- oder Gain-Änderung an den Sprüngen. Die Sprünge sind also nicht auf eine dort protokollierte Umschaltung zurückzuführen. Haltung, Objekt und Markerabdeckung sind nicht konstant; kein kausaler Nachweis für eine bestimmte Startfolge. Der Datensatz erlaubt **keine** Wahl besserer Geräteparameter.

## CrealityScan: Aufrufpfad der Punktberechnung

Statische Analyse von `lib_orbbec_scan.dll` (SHA-256
`02175ce3dbc4dec1c1fa1b266862c2bd61dc6ff5803df207806e967320df7832`).
REA-Stringfund 76469632, RIP-relative Referenzen, PE-Unwind-Bereiche und
Aufrufstellen mit objdump geprüft. Nachstehend RVAs, nicht Dateioffsets.
Der Hostpfad ab 0x259fa20 ist mehr als eine Liste möglicher Kernel:
0x258b2e0 führt über 0x2608f90 zum OpenCL-Dispatch (Tabelleneintrag +0x20,
`clEnqueueNDRangeKernel`, Auflösung 0x260a042). 0x2609880 nutzt +0x28
(`clSetKernelArg`, Auflösung 0x260a0e9).

1. Verzweigung 0x25a0f58: Entzerrung und Vorwärts-/Inversberechnung der
   Laserflächen entweder mit `*_poly` oder ohne. Keine doppelte Korrektur.
2. Gemeinsamer Pfad ab 0x25a10e3: Kandidaten in beiden Richtungen,
   Bereinigung dünn besetzter Kandidaten, dann `triangulateAllPointsKernel`.
   Unmittelbar davor erhält dieser Kernel Argument 21 (400 Bytes).
   Der gleiche Datenbereich geht auch an beide Richtungen der Flächenberechnung.
   Inhalt und tatsächliche Verwendung im Kernel sind damit nicht bestimmt.
3. Die Dispatches 0x25a11b7 und 0x25a1207 verwenden trotz identischer
   Protokollnamen verschiedene Handles derselben Tabelle (RVA 0x64f8e30):
   +0x50 und +0xc0. Die Initialisierung 0x25b1134 und 0x25b15a2 ordnet ihnen
   `triangulateOnlyOneCandidate` und `triangulateOnlyOneCandidateAgain` zu.
   Dazwischen liegt eine Zählprüfung. Danach folgen u.a. Linientiefenupdate,
   getrennte Fehlerprüfungen links/rechts und Aktualisierung der 3D-Punkte.

Keine Laufzeitbestätigung für Raptor Gen 1, keine Aussage über die
Gewichtung beider Strahlen. Mehrere Zuordnungsdurchgänge sind nicht
gleichbedeutend mit einer gemeinsamen metrischen Optimierung. Für den
Vergleich Zuordnungsänderungen und XYZ-Änderungen bei identischen
Zuordnungen getrennt messen; keine Herstellerfilter aus Namen ableiten.

### Welche Messdaten sehen die Filter?

Im Initialisierungsbereich ab RVA 0x25a53d0 wurden die REA-Puffernamen
über ihre Handle-Adressen den Argumentlisten zugeordnet. Kontrollpunkte:
0x25a8079/0x25a8116 (Subpixel links/rechts), 0x25af28e (Beginn der
Triangulationsargumente), 0x25b10f4 (Registrierung). Die Einträge haben
24 Byte Abstand (Index, Größe, Adresse). Indexfolge und Größen geprüft.
Das zeigt die Bindungen, nicht die Lese-/Schreibrichtung im GPU-Programm.

| Stufe | Argumente gesamt | Gebundene Daten (Auswahl) |
|---|---:|---|
| `line_plane` / invers | 14 | Subpixel, Linienindizes und Kontrast beider Augen; je Richtung eigene Fläche und Kandidaten |
| `deleteSpraseCandidate` | 4 | Nur linke Linienkarte, linke Kandidaten und zwei 4-Byte-Werte |
| `triangulateAllPointsKernel` | 22 | Beide Subpixelpuffer, Linienkarten, Indizes, Flächen, Kandidaten und Geradheitsmerkmale; temporäre 3D-Daten samt Reihenfolge und Metadaten |
| `triangulateOnlyOneCandidate` / `Again` | je 16 | Beide Subpixel-, Kandidaten- und Linientiefenpuffer; erster Lauf mit temporärer Geradheit, zweiter mit `d_is_recal_onecandidate` aus der Bindung der Zählprüfung |
| `deleteErrorPointsFromMap` | 10 | 3D-Karte, Punktinformationen, beide Linientiefen und Linienindizes |
| `deleteErrorPointsFromLeftLines` / `RightLines` | je 10 | Identische Argumentliste (Frame-Offset +0xad20): Linienkarten, Kandidaten und Linientiefen beider Augen, keine direkte 3D-Karte |
| `refreshPoints3d` | 8 | 3D-Karte, Punktinformationen und beide Linientiefen |
| `addHorizontalPoints` / `addVerticalPoints` | je 18 | Temporäre 3D-Daten, Linienkarten, Indizes, Flächen, Kandidaten und Tiefen beider Seiten sowie 3D-Karte und Punktinformationen |

Die Poly-Varianten beider Flächenrichtungen binden zusätzlich den Puffer
`poly_params_global_laser_p` (0x25a7ff5), getrennt vom 400-Byte-Block.
Dieser enthält am Anfang zwei 4-Byte-Felder (0x25a5609 ff.), die auch als
Einzelargumente übergeben werden. Nicht als reine Koeffizientenliste lesen.

Arbeitshypothese: Linienkonsistenz erlaubt, mehrdeutige Zuordnungen anhand
benachbarter Messungen erneut zu bewerten. Weder Mittelung von XYZ noch
reine Interpolation oder eine bestimmte Löschschwelle ist damit belegt.
Bei der Prüfung falsch zugeordnete, verlorene und wiedergewonnene Punkte
getrennt zählen, besonders an Stufen und bei einseitiger Verdeckung.

## Gemeinsame Lasertriangulation: joint-v1

Experimentell, nicht Standard. Live: Linux, Feature `scan-driver/experimental-ir1-bulk`, `ODS_RAPTOR_IR_TEST=BULK` und `ODS_RAPTOR_PRECISION=JOINT` im direkten Raptor-Profil. Der Aufnahmehinweis `laser_geometry=joint-v1` ermöglicht das Wiedererkennen beim CLI-Replay. Bei älteren direkten 7-Linien-Aufnahmen kann `ODS_RAPTOR_PRECISION=JOINT` die Neuberechnung aktivieren. Originaldaten bleiben unverändert.

IR1 liefert in einem RLE-Durchlauf die bisherigen acht Bit und die gepackten unteren zwei Bit. Nur die Subpixelzentren vorhandener IR1-Linien werden vor der Kamerazuordnung verfeinert. Die Markererkennung bleibt bei acht Bit. `DepthPipeline::reconstruct_joint` verwendet für bestätigte Zuordnungen beide Strahlen und optimiert die Projektionen auf der kalibrierten Laserfläche. Bei unsicherer Verfeinerung bleibt der bisherige Punkt erhalten. Keine neue Ausschlussschwelle, keine aus dem Projektionsfehler erfundene Messunsicherheit. Die neuen XYZ gehen in den bestehenden Derived-, Timeline- und Fusionspfad.

### Offline-Kontrollen

- `SCAN_IR2_RAW` (Aufnahme C): 2.590 IR2-Bilder, drei Blocküberträge, sechs defekte IR1-Bilder. Mit durchgehender JPEG-Korrektur in beiden Geometrievarianten im Backend 531/542, 315/315 und 126/127 aktive Paare integriert; kein gemeldeter Fusions-Skip. Das ist ein Decodereffekt, kein Beleg für besseres Tracking durch 10 Bit.
- `scan-cli process` auf C: jeweils 984 Paare, 980 registriert, identische Posenprotokolle. PLY mit 103.905 bzw. 103.495 Punkten, endliche Koordinaten und Normalen. CLI-Registrierung ist nicht gleich Backend-Integration; Masken und Fusionsbedingungen separat prüfen.
- `SCAN_STATIONARY_RAW` (stationärer Durchlauf): 240 Paare, CPU ohne Masken, 135–520 mm. Je Zeile und Laserfläche genau ein Treffer je Variante im gleichen Bild, 112.993 gemeinsame Beobachtungen. Für die Statistik mindestens 210 Beobachtungen je Gruppe, kein Filter im Produkt. Median der zeitlichen Standardabweichung von Kamera-Z: Legacy 8 Bit 0,038241 mm, gemeinsam 8 Bit 0,021886 mm, gemeinsam mit IR1 10 Bit 0,021699 mm. 427 von 431 Gruppen streuen mit joint-v1 weniger als mit Legacy.

Die Streuung sinkt um 43,26 %, davon der größte Anteil durch die Geometrie. Das 95. Perzentil der absoluten Z-Differenz zur bisherigen Berechnung beträgt 0,347 mm. Das ist **kein** Fehler gegen ein bekanntes Maß. Vor einer Standardfreigabe sind ein unabhängiger Prüfkörper, ein Live-Dauertest bei 50 Hz und die Prüfung des gespeicherten Mesh-Exports erforderlich. Die Tests verändern keine Laserinitialisierung.

### Zeitlich getrennter A/B-Vergleich (stationäre RAW 1941641-121180466798)

`SCAN_STATIONARY_RAW=/pfad/zur/aufnahme.raptor-raw cargo test --release --locked --offline -p scan-cli --bin scan-cli stationary_precision_comparison -- --ignored --nocapture`

Paare 100–2490 in Zehnerschritten, erste 120 Stichproben als Bezug, letzte 120 zur Prüfung. Die Zeitgrenze bleibt bei fehlenden Treffern fest. Pro Verfahren und Gruppe ist der Bezug der eigene frühe Z-Mittelwert. Kein externes Sollmaß. Dieselbe Aufnahme wurde bereits für die obige Auswertung verwendet, keine unabhängige Replikation.

113385 / 113385 / 113440 Punkte vor Vergleich. Pro Bild, Laserfläche und Zeile: 11 mehrdeutige und 796 sonst unvollständige Kombinationen, 112993 eindeutige gemeinsame Beobachtungen. 431 von 571 Gruppen mit mindestens 105 Treffern **je Hälfte**, zusammen 103014 Beobachtungen. Nur Auswertung, keine Änderung von Messdaten oder Produktionsfiltern.

| Kamera-Z, mm (Median / P95 über Gruppen) | Legacy 8 | Joint 8 | Joint IR1 10 |
|---|---:|---:|---:|
| Standardabweichung spät (n−1) | 0,037237 / 0,093175 | 0,022054 / 0,053086 | 0,021905 / 0,052246 |
| Betrag der Mittelwertänderung | 0,004513 / 0,018125 | 0,003115 / 0,011548 | 0,003109 / 0,011451 |
| RMSE spät zum frühen Mittel | 0,038588 / 0,092931 | 0,022472 / 0,052992 | 0,022195 / 0,052085 |

P95 nach nächsthöherem Rang. Joint 10 hat in 428 Gruppen weniger RMSE als Legacy, in 320 weniger als Joint 8. Median-RMSE nach Laserindex (Joint 8 → Joint 10, mm): 2 (61 Gruppen) 0,009178 → 0,009239; 3 (104) 0,015405 → 0,015435; 4 (108) 0,017858 → 0,017809; 5 (93) 0,036243 → 0,035638; 6 (65) 0,031828 → 0,031542. Keine belastbare Aussage zu 0/1. Der geringe Zusatzgewinn durch die beiden unteren Bits ist nicht universell. Keine laserabhängige Umschaltung anhand dieses Einzelversuchs. Zeitliche und räumliche Korrelation, systematische Kalibrierabweichungen und unterschiedliche Objektoberflächen verhindern die Interpretation als absolutes Sigma oder Mesh-Genauigkeit.

### Zeitliche Linienmittenstreuung vor der Tiefenumrechnung

Selber Aufruf `stationary_precision_comparison` wie oben, Ausgabe `PIXEL`. `joint_sources` liefert die Quellen einschließlich Primärrückfällen; pro Stichprobe Gleichheit der kompletten Punktliste mit dem aktuellen Joint-10-Pfad geprüft. `swap_cameras` erforderlich. Gruppierung nach physischem Stream, Laserindex und tatsächlicher Bildzeile; keine Interpolation der beiden RLE-Stützstellen. Identische Spaltenbits innerhalb einer Gruppe pro Bild einmal zählen, unterschiedliche Spalten als mehrdeutig ausweisen. 97033 wiederholte Verweise nach Zusammenfassung identischer Endpunkte eines Paares, 150 mehrdeutige Bildgruppen. Gleiches Zeitkriterium 105/120 je Hälfte: 927 von 1209 Spuren, 221775 Beobachtungen. Median der zeitlichen Stichprobenstandardabweichungen der zweiten Hälfte, Pixel:

| Laserindex | IR1 RLE 10 Bit (n) | IR2 JPEG (n) |
|---|---:|---:|
| 2 | 0.015868 (72) | 0.024967 (61) |
| 3 | 0.023298 (116) | 0.036295 (104) |
| 4 | 0.027563 (118) | 0.037919 (108) |
| 5 | 0.054163 (114) | 0.068774 (93) |
| 6 | 0.048009 (76) | 0.064336 (65) |

Zwei Läufe mit identischen PIXEL-Werten. Aktueller Joint-10-Z-RMSE-Median 0,022248 mm (319 Gruppen besser als Joint 8); die frühere Tabelle bleibt historischer Stand. Die erhöhte Streuung bei 5/6 liegt bereits im Bild vor. Kein Nachweis einer Ursache in Kompression oder Laserhardware: unterschiedliche Zeilen, Sichtbereiche, Oberflächen, Bewegung und Auswahl durch die Zuordnung; keine unabhängigen Rauschmessungen. Laserindex 5 ist nicht CBR1-Plattenpose 5. Keine Übernahme als kalibriertes Sigma.

## Frühe Profile gegen spätere Streuung (stationäre Aufnahme)

`SCAN_STATIONARY_PROFILES=1` beim obigen CLI-Test mit `--nocapture`: TRACK, Auge, Laserindex, Zeile, frühe mittlere Spalte, frühe Treffer, Profile, gültige Breiten, mittlerer Peak, Hintergrund, Halbwertsbreite, Vollcodeanteil, spätere Spalten-SD. Nur eindeutige Treffer aus Frames 0–119 liefern Profile; 120–239 liefern die Zielgröße. 927 qualifizierte Reihen, 110926 frühe Profile, alle Breiten bestimmbar. PIXEL-Ausgabe unverändert. Gemeinsame CBR1-Messung `tools/cbr1_profile.rs`: ±8 px, Hintergrund aus je zwei Randpixeln, Maximum in ±2 px. Kontrast C = Peak minus Hintergrund, in jeweiligen nativen DN. Vollcode ist kein Beweis für Sensorsättigung.

Laserindex 2 → 5: Median C bei IR1 822,39 → 111,36 DN, IR2 215,90 → 32,29 DN. Unterschiedliche Spaltenbereiche erlauben keine Trennung von Optik, Material und Laserleistung. Innerhalb Auge × Laserindex × floor(Zeile/128), mindestens zehn Reihen, Spearman gegen spätere SD: Kontrast negativ in 21/21 IR1- und 19/19 IR2-Gruppen (Median −0,794 / −0,508). Breite +0,341 / +0,064, Abstand der mittleren Spalte zum nächsten ganzzahligen Pixel +0,014 / +0,114. Keine unabhängigen Stichproben.

Explorative Vorhersage je Auge: reihum einen Laserindex 2–6 zurückhalten, auf den anderen vier `a = sum(SD*f)/sum(f²)` fitten. Über alle zurückgehaltenen Reihen gepoolter RMSE der SD-Prognose in px:

| Modell f | IR1 | IR2 |
|---|---:|---:|
| 1 | 0,024055 | 0,033432 |
| 1/√C | 0,010290 | 0,018480 |
| √(Breite/C) | 0,010186 | 0,019869 |

Beide Kontrastmodelle schlagen den konstanten Mittelwert je Auge in allen fünf Durchläufen. Breite verschlechtert die Prognose für IR2. Nur eine Szene, Auswahl nach Sichtbarkeit in beiden Hälften. Nicht auf absolute Tiefenfehler übertragen; andere Aufnahmen und unabhängige Referenzgeometrie nötig. Keine Filter oder Änderung aktiver Kalibrierwerte.
