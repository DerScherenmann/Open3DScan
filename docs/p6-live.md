# P6 – Arbeitsspeicher und Rauschfilter (Linux, experimentell)

`./start-live.sh` starten. **Scan → Live Fusion** vor dem Scharfschalten: Auto/Manuell für RAM und Rauschfilter wählen. Auflösungsmodus unabhängig davon: Fix (Standard), Manuell (z. B. 0,40/0,20 mm) oder Adaptiv (WIP). Tasten siehe P5. Für Vergleiche dieselbe Raw-Quelle verwenden. Kein Nachweis einer physikalischen Messgenauigkeit.

## Speicher v1

- Alle 500 ms MemAvailable, RSS und verbleibende cgroup-v2-Limits einschließlich Eltern berücksichtigen. Keine Vorreservierung. Auto: verfügbarer Speicher plus positive RSS-Differenz zum Start, abzüglich 10–40 % (Standard 20 %, mindestens 4096 MiB). Die Hälfte des Restes ist Volumenziel, die andere Hälfte Spielraum für die Extraktion. Manuell ist eine zusätzliche Obergrenze ab 256 MiB ohne altes 8192-MiB-Limit. Bei fehlenden Linux-Messwerten keine weitere Integration bis zur nächsten gültigen Messung. Ohne unterstützte Messquelle auf anderen Systemen Fallback bis 2048 MiB. Keine harte RSS-Garantie: Prozesswachstum enthält auch andere Puffer; laufende Jobs, Mesh und Änderungen anderer Prozesse können die Schätzung überholen.
- Fix: zusätzlich belegte Chunk-Bytes und Voxelanzahl prüfen. Adaptive Struktur: dynamische Zulassungsgrenzen für Wurzeln, Samples und Beobachtungen, kein globaler 180000-Punkte-Deckel mehr. Lokale Grenzen und altersbasierter Cache bleiben bestehen. Keine Vergröberung oder verschärfte Löschung bei Speicherdruck. Bei Blockade werden Fusionsupdates ausgelassen, nicht automatisch nachgeholt; Raw bleibt unabhängig. Keine automatische SSD-Auslagerung oder automatische Wiederintegration.

## Filter v1

- Aus: mindestens eine Beobachtung. Klassisch (Standard): Gewicht und Framezahl mindestens zwei bei Fix, zwei Frames bei variabler Auflösung. 12 Flächen pro Komponente, sofern größere vorhanden. Nur bei Fix periodisches Löschen unbestätigter isolierter Voxel (120/180); keine erzwungene 60er-Bereinigung. Klassischer Fix-Fallback bei leerer Oberfläche bleibt erhalten.
- Streng: drei Beobachtungsframes (Fix auch Gewicht drei), 12 Flächen wie klassisch, kein Fallback. Zählt unterschiedliche Frames, keine garantierte statistische Unabhängigkeit.
- Adaptiv: keine Löschung aus dem Volumen. Direkte Bestätigung wie klassisch. Einzelbeobachtungen werden zusätzlich akzeptiert, wenn lokal SDF-kompatible Unterstützung vorliegt: ein zweifach beobachteter Nachbar oder Beiträge anderer Frames auf zwei Achsen. Abtastung auf Achsen bis zwei Rasterabstände und höchstens 0,35 mm; SDF-Differenz höchstens Abstand plus 0,01 mm. Das sind Heuristiken, keine kalibrierten Unsicherheiten. Keine Positionsglättung. Beim Abschluss Grenzwert 0,02 mm² zusammenhängende Fläche statt fester Dreieckszahl; Vorschau ohne globalen Komponentenfilter. Kein Schutz vor allen Doppeloberflächen. Ein manuell verfeinerter Bereich bleibt fein, aber die Anzeige verlangt weiterhin Evidenz.

## Vergleich

`p3_live_fusion_replay CACHE fixed 0.1 --noise adaptive` bzw. `... CACHE manual 0.4 --detail 800 849 --noise adaptive`. `--noise` jeweils zuletzt: off, classic, adaptive, strict. Ohne Option historisches Replay ohne periodische Löschung. Die klassische periodische Bereinigung wird bei expliziter Option nach akzeptierten Frames simuliert. `p6-prune.csv`: sechs Rasterkonfigurationen × vier Filter, 1592 selektierte Frames, 361494 Punkte, 45187 Prüfpositionen, Fingerprint ccd4b358161312d2. Abdeckung bezieht sich auf Abstand ≤0,25 mm zum Mesh, nicht auf Maßhaltigkeit. Messzeiten inklusive möglicher Hintergrundlast. Manuell: simuliertes Detailfenster 800–849, Messwerte für den Gesamtscan. Kein Hardware-Tastenversuch.

Synthetische Gegenprobe auf 31 Fällen je Modus mit klassischer und adaptiver Filterung: gleiches Bestehensmuster (Fix 0,2: 29, Fix 0,5: 19, räumlich adaptiv: 23). Keine allgemeine Verbesserung nachgewiesen. Fix 0,05 bleibt in der realen Aufnahme unzureichend gestützt.

Eine weitere Aufnahme (Raw CRC32 1876de7b) ist als Vergleich ungeeignet: Nur acht akzeptierte Posen bei erneuter Offline-Registrierung, 754 ausgewählte Punkte. Nicht mit der höheren Zahl live getrackter Frames gleichsetzen.

Hardware-Kurztest vor den letzten zwei Speicher-Grenzfallkorrekturen: `check_disarm --confirmed-safe-scanner --p6` nur nach expliziter Sicherheitsfreigabe. 103 IR1/103 IR2, 99 abgeleitete Frames, 7831 Punkte, kein Frame mit gültiger Pose. Ein IR1-Decodierfehler, keine deklarierten Drops. Archiv sauber geschlossen, CRC und Zuordnung geprüft; Gesamttest FAIL / INCOMPLETE (fehlendes RGB, IR-Layout). Videodeskriptoren nach 10 ms geschlossen, Ready nach 114 ms, Treiber bestätigt Emitter-Aus. Keine optische Messung. Live-Filterwirkung mit Tracking, längerer Lasttest und geometrische Referenz offen.
