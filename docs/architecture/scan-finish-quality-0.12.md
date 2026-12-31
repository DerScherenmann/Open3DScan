# Aufnahmeabschluss – Live-Vorschau und einmalige Qualitätsfusion

Die Live-TSDF ist eine Arbeitshilfe. Beim Stop wird ihre letzte Oberfläche ausgelesen; das ist keine Neu-Integration. Erst das Abschlussereignis mit Projekt, Quelle, Revision und Zeitleistenposition darf den Qualitätslauf auslösen. Eingabe ist der aktive registrierte Messzweig, nicht die Live-Oberfläche und nicht eine erneute Dekodierung der IR-Bilder. Nicht registrierte Bilder haben keine verwendbare Lage. Die Archivierung der Kameradaten ist von der Fusion getrennt.

`FusionPreview` berechnet die Qualitätswolke: Normalen und lokale Ebenenstützung aus den Frames vorbereiten, dann eine TSDF-Integration pro Frame. `FusionApply` prüft die Bindung und verschiebt das vorbereitete Volumen in einen neuen Zweig; die Punktwolke wird als derselbe Arc übernommen, die Quelle bleibt erhalten. Der Vorgang erzeugt keinen Mesh-Knoten. Änderungen an Quelle oder Rezept erfordern eine neue Berechnung. Ein zweites Apply ohne Vorschau ist ungültig.

`FusionV2.supported` mischt gleichmäßige und radiale Beiträge: Faktor `s + (1-s)/(1+(d/h)^4)` mit Ebenenstützung s, Abstand d vom Messpunkt und Zellweite h. Der Faktor bleibt positiv. Bei schwacher Stützung wirken nahe Messungen stärker, ohne einen zusätzlichen XYZ-Punkt zu erfinden. Positive Bruchteile zählen auch bei der Oberflächenextraktion. Die Mindestanzahl verschiedener Frames bleibt separat wirksam. Kein geerbter adaptiver Live-Rauschfilter in diesem Pfad. RGB, explizite robuste Gewichtung und Statistik bleiben erhalten. Ohne gespeichertes Flag bleiben ältere V2- und Ultra-Rezepte beim bisherigen Verfahren.

## Offline-Nachweis

`SCAN_FINISH_DERV=<Datei.raptor-derv> cargo test --release --offline --locked -p scan-backend --features scan-driver/experimental-ir1-bulk --lib private_finish_reuses -- --ignored --nocapture`

Testparameter (kein Anspruch auf Gleichheit mit jeder UI-Vorlage): 0,25 mm Raster, 0,50 mm Band, 0,35 mm Radius, eine Beobachtung, lokale Normalen, Stützgewichtung, keine Ausdünnung oder Ausreißerentfernung. Live-Basis im Test aus dem Archiv rekonstruiert. Zeiten ohne Archivlesen und Aufbau der Live-Basis.

| Aufnahme | registrierte Frames | ohne Lage | Messpunkte | finale Punkte | Fusion | Übernahme |
|---|---:|---:|---:|---:|---:|---:|
| 267353-13183172936 | 589 | 7 | 253242 | 2379 | 1,814 s | 44,4 µs |
| 328277-15849066524 | 2988 | 7 | 1415428 | 785001 | 14,302 s | 1,279 ms |

Beide Läufe prüfen identische Speicherreferenz der übernommenen Wolke, unveränderte Quellwolke und verbrauchte Vorschau. Die Punktanzahl ist kein Maßhaltigkeitsnachweis. Separater Test `scan_finish_only_after_stop_and_final_surface` prüft einmalige Ereigniszustellung und Ablehnung doppelter Übernahme. `ultra_replays_original_branch_and_rebuilds_saved_model` prüft Speichern, Öffnen und Rezeptänderung.
