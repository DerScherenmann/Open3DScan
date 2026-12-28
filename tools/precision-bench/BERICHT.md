# Open3DScan · unabhängiger Präzisionsbenchmark · Übergabe an GLM 5.3

**Keine Filterfreigabe.** Alle Messungen an Produktfunktionen hier sind synthetisch. Geprüft sind die echte Voxelmittelung und Rust-Fitfunktionen, nicht die komplette Anwendung. Keine Raptor-Genauigkeitsangabe. Keine Produktionsparameter verändert.

## Zählung und Herkunft

|Prüfung|Ausgeführt|Bestanden|Fehlgeschlagen|Übersprungen|Blockiert|
|---|---:|---:|---:|---:|---:|
|Eigene CLI-Tests mit `product`|23|23|0|0|0|
|Mitkompilierte GLM-Modultests Stand 05|17|17|0|0|0|
|Unabhängige Fit-Fall/Modus-Paare Stand 05|18|14|4|0|0|
|Bestehende Voxelmittelung, Größenreihe 01|3|0|3|0|0|
|Offene Produktstufen (Detektion der ganzen Szene, Glättung, neue Reduktion, Gesamtkette)|0|0|0|0|4|
|B7 STEP-Import, rein deskriptiv|1|1|0|0|0|
|Weitere öffentliche Kandidaten|0|0|0|0|2|
|Raptor + unabhängiges KMG|0|0|0|0|1|

Der isolierte Standardtest (21) und der Voxeltest (22) sind Teilmengen der 23, nicht zusätzlich. 12 absichtlich falsche Varianten in `results-01` jeweils Exit 1 wie erwartet; quick und transform 0. raw 1 ist eine Ausgangsmessung. Fehlende Pflichtfälle blockieren release mit Exit 2. Die Tests bestätigen also auch das **Ablehnen** falscher Ergebnisse. Kandidatenzählung ist keine Statistik unabhängiger Teile. 29 Generatorfälle × 3 Seeds = 87 Eingänge, 858 Abschnittszeilen; keine Produktläufe. Drei tiny-Eingänge mangels Innenstützung nicht entscheidbar. Keine externe Absolutprüfung.

Branch research/precision-adaptive-tsdf, HEAD 4ffa0b0f22412ce2c7965c203652d20fa715c6b6 mit uncommittierten Änderungen. Host-Debugbuild. Grenzdatei SHA-256 `84de8c01e59d17f1c0fd11c200600d42cd82e8744bb0f50164a6907a522ee084`. Produktidentität in run.json: SHA-256 des Binaries, der Einzelquellen und des kombinierten Stands (sortierte Pfade + Dateidigest von gauss_fit, scan-slam/scan-cal-Quellen und Manifesten, Root-Manifest und Paket-Lock). Vor/nach Lauf gegen Buildwert geprüft. Ohne dieselben Quellen sind Wiederholungen neue Stände. Das Paket archiviert keine fremden Quelltexte. Die Eingaben bleiben erhalten.

- `results-01/`: Build `289f705f3cb6cec829abba7f38b608de593928f7fbd3500c1d0cf3912a099cc6`, gauss `39f914c35f419f66605bdf90bd2bd97635fb67d09b5bf7422915bd1f20688643`, editing `1a6cc677ccb0be093650be697333e1aae102596b8f79c5973c89ab3fc2e2f61d`. Szene `011ef98cf41306bc21cd46fed6f76e7d64bd92acbb68bd7c2a40def850698f3f`. 2 582 Punkte. Erste isolierte Übergabe handoff-01/handoff-cad-01 ist älter und nicht zu mischen.
- `fits-05/`: Build `2e8d0421e4a59572ef71f4f525aa48fe2024757c676669d7fc7dee93c7ee01a0`, gauss `686a20af71ea47ca947b54a6270526f51a65f62aec2b4fca0166ce57a2a9db94`, kombinierter Stand `dcea5ee7ecf9812a7f17de0da7e912818b9d648b3dbd8bb56084d0376bc3353a`. `verification.txt` enthält Befehlsstatus und echte Testausgaben. Format, Check, Clippy erfolgreich. Zwei unused_mut-Warnungen der externen Moduldatei Zeilen 405–406 unverändert. Kein Root-Build.
- Verlauf: Stand 01 noch 4/19 Modultests rot und nur 2/16 unabhängige Fits grün. Stand 02 mit zusätzlichen gemischten Fenstern 2/18, Stand 03 14/18. **fits-04 INVALID, verworfen**, ebenso vorläufige Builds mit wechselndem Quellhash oder fehlender Funktion. Unter anderem beim Zwischenstand 7f014a5a… schlug `held_radius_keeps_diameter` fehl. Die GLM-eigenen Tests änderten sich ebenfalls; daher keine Fortschrittsaussage allein aus deren Anzahl. Für 02→05 gleiche Datei-IDs der Fit-Eingaben. In 05 melden alle 16 Zylinderläufe Konvergenz. Die unten aufgeführten vier Grenzverletzungen bleiben.

## Negative Kontrollen

- +0,020 mm trotz perfekter Glätte erkannt, Lagegrenze 0,005. CAD Ø10,000 statt Ist Ø10,025 bedeutet −0,025 mm, nicht −0,0125. `results-01/offset` und `cad`.
- `erase`: globaler RMS fällt 0,011269773 → 0,008349455 mm, die Fase aber von 0,400 auf 0,000 mm. FAIL. `trim`: nur Ebenenpunkte mit |z|≤0,012 behalten; RMS fällt 0,011447110 → 0,006760034 mm unter das 30-%-Ziel 0,008012977, Abdeckung nur 60,9375 %. FAIL. `drop` entfernt regelmäßig 10 %.
- `mix`: 0,080-mm-Wand kollabiert, `unlock` verschiebt gesperrte Punkte um 0,001 mm. `detail` zieht die scharfe Kante zurück, `slide` bewegt Punkte tangential, `inverse` verwechselt die Transformationsrichtung. `confused` und `false-through` verhindern einen Erfolg durch ausschließlich unknown bzw. pauschalen Durchgang. IDs vertauscht: korrekt zugeordnet. Leere/NaN-/Einheiten-/Duplikatfehler und fremder Seed abgewiesen.

## Reproduzierbare Fälle für die Filterentwicklung

Aus diesem Paket mit Scratch-Umgebung aus README: `cargo run --locked --offline --features product -- fits NEU_FITS`. Gesamtexit 1. Einzelne Dateien unter `fits-05/`, vollständige Zahlen `metrics.csv`, wirksame Stützung, Ausnahmen und Laufzeiten `run.json`. Die Auswahl wird in `src/product.rs` aus Seed 42 aufgebaut. Nur Messpunkte und mittels Nachbardifferenzen errechnete Normalen an den Fit; manuelle Indexauswahl aller exportierten Wandpunkte, außer beim separaten Seedtest (Index 6). Keine CAD-Vorgabe außer held. min_support 30, sigma_factor 0 außer sigma=3, Fenster in mm. Eingänge nicht vorher glätten.

1. **Kurzes Fenster:** `step.xyz` und `sink.xyz` enthalten nach manueller Auswahl dieselbe untere Wand (identischer Hash, keine unabhängigen Wiederholungen). `measure_cylinder_on_indices`, Inset [0,5; 0,5], 288 verwendet, Achsfehler **0,135869° > 0,1°**. Beide Varianten FAIL. Nicht als zwei verschiedene Fehlerursachen zählen. Ohne Inset am selben Wandsegment innerhalb der Grenzen. In `step-mixed.xyz` und `sink-mixed.xyz` sind tatsächlich Stufe bzw. Senkung enthalten: symmetrischer Inset [1; 1], je 336 verwendete Punkte, keine fremde Stütze, Ø 9,999000 bzw. 9,999001 mm, beide bestanden. Keine physische Tiefe aus `support_mm` ableiten.
2. **Ausreißer:** `outlier.xyz`, 624 Punkte, freier Fit Ø 10,017960 statt 10,000 mm, Fehler +0,017960 > 0,005 mm. Sigma 3 verwendet 606 und liefert Ø 10,000668, Achsfehler 0,026000°, bestanden. Kein Beleg, dass Sigma 3 echte Ovalität oder Welligkeit immer erhält. Keine Defaultempfehlung.
3. **Gebundenes Nennmaß:** `diameter.xyz`, held_radius_mm=5 → −0,025 mm, erwartete Fehlentscheidung gegen Ist, **kein Solverdefekt**. Frei Ø 10,025655, 2D-Kreis an erster Station 10,026479 mm. Gebundenen Fit niemals als freien Messwert anzeigen.
4. **Voxel:** `cargo run --locked --offline --features voxel -- voxel NEU_V010 0.10`. Gleiche Eingabe wie `results-01/quick/input.xyz`. `scan_slam::editing::voxel_downsample`, keine Sperr-API. Minimalfall: zwei Punkte (40,0,0) und (40,0,0,08) in mm (x=40, y=0, z=0 bzw. 0,08), dieselbe Z-Zelle. Im vollständigen Versuch beide Seiten jeweils nur 50 % zugeordnet. Die scheinbare Restbreite 0,009457 mm auf getrennter Reststützung ist **kein gültiges Dickenmaß**. Unterteilung nach Seite vor Mittelung prüfen. 0,20 mm gleichfalls 50 %, zusätzlich 16 nicht zugeordnete Punkte. 0,05 mm kein Punktverlust, aber keine Verbesserung, verbleibende Rohfehler. Reduktion allein schuldet keine Glättung; hier beurteilt FAIL die kombinierte Präzisionsanforderung, keinen API-Vertragsbruch.

|Voxel mm|Ausgang→Ergebnis|RMS Ebene mm|Wandabdeckung pro Seite|Zeit Funktion µs|Status|
|---:|---:|---:|---:|---:|---|
|0,05|2582→2582|0,011447110|100 %|1014|FAIL|
|0,10|2582→2534|0,011447110|50 %|1038|FAIL|
|0,20|2582→2518|0,011447110|50 %|1003|FAIL|

Zeiten sind Einzelmessungen im Debugbuild. peak_kib ist der Prozesshöchststand inkl. Prüfstand und Buildhash, kein isolierter Filterverbrauch. Rücknahmen bei nicht vorhandener API null im Sinne von JSON `null` = unbekannt. Das ist keine Abnahme der globalen Glättung, Klassifikation, manuellen Sperrlogik, UI oder realen Scanqualität. Keine GUI, kein Scanner und keine Produktionsdefaults angefasst.
