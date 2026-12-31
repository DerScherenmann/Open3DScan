# Aufnahme unter Last · Clean-Room-Vergleich 0.12

## IR2: abrupter Verlust der Stereozuordnung · 29.12.2026

**Nachtrag:** Die nachstehende Blockverlust-Hypothese ist für die untersuchten Direktaufnahmen überholt. Die Entropieanalyse ergab vollständige **zusätzliche** Blöcke vor EOI, keine zu kurze Blockfolge. Siehe [Protokoll §19–20](../protocol/orbbec-rle-frame.md#19-ir2-entropy-crossing-jpeg-boundaries-fw-159-offline-experiment) und [Kamerarollen und Fehlerregister](raptor-camera-roles-0.12.md). Der Ursprung des Überhangs ist offen.

REA 7.2.0, dieselben lokalen Versionen und Hashes wie unten. `inspect-pe-imports` zeigt OpenCV-Bilddekodierung, Schwellenwert, Normalisierung und Histogrammausgleich in der Scanbibliothek. `inspect-native-exports` zeigt getrennte IR-Belichtungs- und kombinierte Belichtungs-/Laserstromsteuerung. `inspect-file-strings` zeigt Hinweise auf Helligkeitsprüfung von Markern und Linien, Linienkontrast sowie IR-Automatik, Gain und Laserströme. Im Original-SDK existieren IR-Belichtung und Gain als Eigenschaften. Das beweist weder einen Aufruf im Raptor-Laserpfad noch eine spezielle IR2-Korrektur. Keine dynamische Herstellerreferenz. Y8 an der SDK-Grenze beweist kein unkomprimiertes USB-Format.

Zwei aufeinanderfolgende 1920×1200-MJPG-Aufnahmen, jeweils erster Einbruch bei IR1/IR2-Sequenz 150/151 bzw. 1098/1020. Die Sequenzzähler sind unabhängig. Gerätezeit nicht aus Kernelzeit ableiten. IR1 bleibt stabil. Beide IR2-JPEG-Serien haben über alle 796 bzw. 1600 Bilder denselben 328-Byte-Header einschließlich SOS (SHA-256-Präfix 987c8428). Erster Graublock aus DC-Huffmanwert und Quantisierung direkt vor/nach Umschlag: 20→128 bzw. 16,25→128 DN. Zwei unabhängige Decoder bestätigen den Helligkeitssprung. Phasenkorrelation um den Wechsel zeigt zusätzlich eine horizontale Verschiebung nach links, überlagert von Bewegung. Verlust eines ersten 8×8-Blocks samt DC-Bezug wäre damit vereinbar, ist aber nicht bewiesen. Ursache im Gerät, Transport oder Framing offen.

### Reproduzierbarer Offline-Vergleich

IR-Paare relativ zum jeweiligen Umschlag: Schritte −10 bis +9, anschließend jede zehnte Sequenz, nur beidseitig dekodierbar und höchstens 5 ms Kernelzeitdifferenz. `DepthPipeline::cpu_reference`, Standardprofil, ACTCAL01 der jeweiligen Aufnahme, 135–520 mm, leere Markermasken. Unverändertes IR1, IR2 je Zeile um 0/7/8/9 Pixel nach rechts, freie Spalten null, kein Umlauf. Separate Kontrolle: positiven Medianunterschied (jedes 113. Pixel) nur von IR2 sättigend abziehen. Keine Änderung der Archive. Ergebnis: Median der triangulierten Punkte pro Paar, keine Aussage zur Genauigkeit.

| Versuch/Abschnitt | Paare | Original | +7 | +8 | +9 |
|---|---:|---:|---:|---:|---:|
| A vorher | 10 | 1095 | 34,5 | 32 | 28 |
| A ab Umschlag | 74 | 32,5 | 328,5 | 1095 | 720 |
| B vorher | 10 | 1077 | 63,5 | 45,5 | 40,5 |
| B ab Umschlag | 68 | 32 | 363 | 811,5 | 572 |

Helligkeitsausgleich allein änderte in keinem der 142 betroffenen Paare die Punktanzahl. +8 verbesserte sie in allen 142, schadete aber allen 20 Kontrollen. Keine feste Kalibrieränderung. Vor automatischer Verwendung unabhängige Marker-Reprojektion, zeitliche Konsistenz und Ebenen-/Maßvergleich prüfen, Randbereiche als unbekannt behandeln. Bei unklarer Zuordnung sichtbar warnen, Originale behalten. Gegenprobe: gleicher Aufbau mit nativem GREY bei gleicher Rate; separate Transportfehler weiter zählen.

### Live-Prüfung in develop/0.12 und fortlaufender RAW-Test

`scan-backend/src/live/ir2_guard.rs`: Raptor, sieben Linien, 1920×1200. Nach zeitlicher Paarung und Blob-Erkennung, vor Markertracking und Fusion. Auslöser: Mittel des ersten IR2-Blocks 126–130 DN oder IR2 um mehr als 50 DN heller bei über der Hälfte der Stichprobe (Schritt 2027). Ab Verdacht beide Hypothesen pro Paar prüfen, auch bei erneut dunklem Bild. Grün heißt kein Verdacht bzw. Original eindeutig besser, nicht Maßhaltigkeit.

Mindestens 100 triangulierte Punkte auf mindestens drei hinreichend gestützten Laserebenen (je ≥5), mehr als dreifache Ausbeute der Alternative. Für +8 zusätzlich mindestens drei Markertreffer mit Reprojektions-RMS <1 px und zwei aufeinanderfolgende positive Prüfungen im Abstand 10–50 ms. Ohne Marker keine Freigabe für +8. Rot: Paar nicht für Tracking/Fusion verwenden, bei der nächsten Messung erneut prüfen. Gelb: nur IR2-Markerzentren und Streifenpositionen um +8 verschieben, am Bildrand verwerfen, kein Umlauf. Produktionsmasken und Tiefenbereich anschließend wie bisher anwenden. Keine Änderung an RAW, Kameravorschau, Belichtungsvorgaben oder Kalibrierung. Transport- und Dekodierfehler bleiben davon getrennt.

`SCAN_IR2_RAW=<Datei> SCAN_IR2_LEFT=150 SCAN_IR2_RIGHT=151 cargo test --release --locked --offline -p scan-backend --lib ir2_guard::tests::replay_transition -- --ignored --nocapture` (B: 1098/1020). Anders als oben jede verfügbare Sequenz ab −10, CRC-Prüfung, dekodierbare Paare bis 5 ms, CPU-Referenz. Keine Neuvermessung am Gerät.

| Aufnahme | Kontrollen unverändert | ab Wechsel gesperrt | korrigiert | Median Punkte korrigiert, vor Masken | Median Prüfung inkl. Streifenextraktion |
|---|---:|---:|---:|---:|---:|
| A | 10 | 1 | 643 | 1074 | 7,892 ms |
| B | 10 | 13 | 579 | 800 | 8,115 ms |

Die Extraktion wird wiederverwendet. Zeiten ohne JPEG-Dekodierung, Blob-Erkennung, finale Triangulation und Fusion, kein Beleg für 50 Hz. Die Daten dienten auch zur Entwicklung; unabhängige Prüfung von Ebenheit, Maßabweichung und Fehlalarmen sowie Live-Gegenprobe stehen aus.

## Befund vom 29.12.2026

CrealityScan 4.3.3; REA 7.2.0, statisch, ohne Scanner. `inspect-pe-imports` der Scanbibliothek, `inspect-native-exports` der Scan- und SDK-Bibliotheken, `inspect-file-strings` für eng begrenzte Diagnose- und Konfigurationsfenster. Nur Schnittstellen und beobachtbare Eigenschaften, keine Herstellerimplementierung. Lokale SHA-256-Präfixe: lib_orbbec_scan 02175ce3dbc4dec1, OrbbecSDK-stock 698733663208ee6f, gleichnamige aktive SDK-Brücke e3c9741db1d131c2. Stock und Brücke nicht verwechseln.

| Ebene | Ergebnis | Aussagegrenze |
|---|---|---|
| Acht lokale USB-Logordner, 19.–22.12. | 28 erfolgreiche Y8-Profilsetzungen je Endpunkt (1920×1200, 50/1) in bridge.log; ebenso viele passende Anfragen in frames.log. Player.log spiegelt die Brücke. | Keine 28 unabhängigen Scans. Linux-Dienst handelte sowohl GREY als auch MJPG mit Konvertierung aus. Kein Nachweis des Windows-Drahtformats oder der effektiven Bildrate. |
| Scanbibliothek → SDK | Importiert Profilwahl, Start mit Konfiguration, `Pipeline.enableFrameSync`, `Pipeline.waitForFrames`, `FrameSet.getFrame`, `Frame.timeStamp` und separaten Sensorstart. | Starkes Indiz für Abholen von Bildgruppen. Keine Aussage zu konkreter Toleranz, Zeitbasis, Einheit oder aktiver Synchronisation je Modus. Hardware-Sync aus älterem USB-Mitschnitt ist eine andere Ebene. |
| Original-SDK, eingebettete Konfiguration | Speicherpool aktiv, Speichergrenze für alle Frames 2048 MB, Pipeline- und Verarbeitungswarteschlange jeweils 10, Software-FrameSync aus. | Defaults, keine gemessenen Laufzeitwerte. Keine 2 GB RAW-Queue. Anwendung kann Sync und Einstellungen überschreiben. |
| SDK-Diagnosen | Ältestes Element bei voller Pipeline bzw. Recorder-Warteschlange verwerfen; IR-RLE-Dekompression kann fehlschlagen. | Keine belegte Ausführung in diesen Sitzungen. Keine direkte Recorder-Bindung in den untersuchten SDK-Importen der Scanbibliothek. |
| Scanbibliothek | Getrennte Überlaufdiagnosen für IR, RGB, Tiefe und Frames, Aufgabenpool, gepufferte Schreibgeschwindigkeit, Datei-Cache, serialisierbare Laser-Livefusion. | Kein Nachweis einer vollständigen dauerhaften Kamera-RAW-Aufzeichnung, keiner konkreten Kompressions- oder Auslassungsregel im Lasermodus. |

## Übertragung auf Open3DScan (Entwurf, kein Herstellerverhalten)

- 50 Hz beibehalten. Rohpuffer nach DQBUF mit Kernelzeit, Hostzeit, Flags und Sequenz erfassen. Kamera-Fehler, Decoderfehler, fehlende Paare und Schreibstau getrennt messen. Kein erfundener Belichtungszeitpunkt. [GREY-Befund](../protocol/orbbec-rle-frame.md).
- Gebundener Speicherpool nach Bytes **und** Einträgen. Getrennte Budgets für USB-Eingang, Verarbeitung, Anzeige und Beweisarchiv. Messjournal nicht vom Erfolg des Videowriters abhängig machen. Nur die Anzeige darf veraltete Vorschauen unbemerkt ersetzen.
- RAW-Original und Timing als eine Queue-Einheit, im Dateiformat weiter zwei Records. Reihenfolge von Resume, Pause, Stop und zugehörigen Daten prüfen. Keine blockierenden SSD-Zugriffe auf Kamerathreads. Bei Überschreitung explizit unvollständig, niemals falsches Erfolgssiegel.
- Ist-Zustand: 32 einzelne RAW-Records; bei 100 Kamerabildern + 100 Zeitdatensätzen + rund 100 IMU-Records/s idealisiert nur 107 ms Stillstand ab leerer Queue. Keine Aussage über die tatsächliche Stall-Dauer. GREY30: 29,996 Hz, je 16 ungültige IR-Puffer im archivierten Teil, Queue voll, kein sauberer Abschluss. Das gesonderte Journal hat 1775 Schritte. 50-Hz-Archiv: 198 V4L2-Ablehnungen, **keine** Decoder-Ablehnungen. Die beiden Fehlerklassen separat behandeln.

## Umsetzung Capture V2 · Offline-Befund

HighEnd: Standard verzichtet auf das automatische Kameraarchiv, nicht auf die Messzeitleiste. Vollständig (Vorgabe) ergänzt RAW; Diagnose protokolliert zusätzlich die verarbeiteten Paare/s, verworfene Einzelbilder, ausgelassene Fusion und den Writer alle 0,5 s. Das sind keine Belichtungszeiten. Laser+ und Klassisch starten weiterhin kein automatisches RAW. Für die spätere Neufusion sind archivierte Messungen nötig, nicht bloß die sichtbare Live-Wolke. Linien-IDs und Posen setzen den unterstützten 7-Linien-Pfad voraus.

Die RAW-Obergrenze in MiB ist das Minimum aus Auswahl (automatisch 2048) und einem Achtel des verfügbaren Speichers, ersatzweise 256 MiB bei unbekanntem Speicher. Unter 16 MiB wird der RAW-Start abgelehnt. Kein Vorreservieren des gesamten Budgets. Füllstand inklusive laufendem Schreibpaket; Rate = Sitzungsmittel am Writer, keine Garantie für SSD-Dauerlast. Ein Writerfehler kennzeichnet das Archiv als unvollständig, ohne die laufende Aufnahme zu stoppen.

Offline-Burst aus dem vorhandenen GREY50-Archiv: bis je 150 IR-Bilder und 300 Timing-Einträge vorladen, alle 930 Records (690827986 Nutzbytes) in Originalreihenfolge mit 1024 MiB Budget an den Release-Writer geben, abschließen und beide Datenströme mit CRC-Prüfung erneut lesen. 930/930 inklusive Zeitstempel und Payload identisch, danach genau ein RecordingEnd. 1,288 s inklusive Abschluss, ca. 536 MB/s in diesem kurzen Lauf mit Dateisystemcache. Kein Test der USB-Strecke, des Trackings oder der Dauerlast.

## Abnahme vor Freigabe

1. Deterministischer Writer-Test: 1920×1200 GREY, 50 Paare/s, 100 IMU-Records/s, Schreibpausen 100/500/2000 ms. 2 s benötigen allein für Bildbytes rund 439,45 MiB. Bei ausreichendem Budget alle Records in Reihenfolge und CRC korrekt, UI und Aufnahme laufen; bei erschöpftem Budget eindeutiger Fehler ohne Speicherwachstum. Auch Pause/Stop unter Last testen.
2. Replay: einseitig kurze, beidseitig kurze, verspätete und doppelte Puffer. Kein Kreuzpaar mit dem Nachbarbild, kein Füllen fehlender Bytes. Gültige Folgepaare sofort weiterverarbeiten. Vollständiges Projekt mit defektem RAW, aber intaktem Journal speichern, öffnen, V2-Vorschau prüfen.
3. Hardware erst nach Freigabe: gleicher 50-Hz-Aufbau, Archiv an/aus/an, identische Geometrie, Bewegung und Beleuchtung. Je Lauf Zeitreihen von V4L2-Fehlern, dekodierten Paaren, Queue-Füllstand in Bytes und ms, Schreibzeit p99/max, Tracking, tatsächlich integrierten Schritten. Kein Performancegewinn durch stilles Verwerfen von Messungen. Windows-Referenzlauf separat nötig.
