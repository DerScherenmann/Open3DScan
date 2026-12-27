# precision-bench · Rust 2024 · synthetische Maßprüfung

**Einstieg:** [Ergebnis & Fehlerübergabe](BERICHT.md) · [Datenprüfung und Raptor-Protokoll](DATEN.md) · [Ausführungsnachweise](verification.txt). Kein Produktionsfilter, keine Hardware. Eigenes Workspace und Cargo.lock. Das optionale Feature `voxel` verwendet den lokalen scan-slam-Pfad, `product` zusätzlich das unabhängige Rust-Modul gauss_fit.rs aus dem parallelen Arbeitsbaum. Das Buildskript kopiert nur dieses Modul bytegleich nach OUT_DIR; es wird kein Fremdcode formatiert oder repariert. Keine C++-Bridge. Auch ohne Features benötigt Cargo den lokalen Pfad für die Manifestauflösung. Offline setzt die im Lockfile fixierten Abhängigkeiten im Cargo-Cache voraus.

## Reproduktion

**Optionaler IST-Vergleich:** `cargo run --locked --offline --features product -- fits-precision NEU_IST` zusätzlich zu `fits NEU_ROH` ausführen. Identische Eingaben und Grenzwerte, unterschiedliche Auswertung. `metrics.csv` benennt Änderungen als `angefordert->ausgewertet`, `run.json` enthält Originalachse, Originaldurchmesser, Stützung und effektive Methode. `held->free` prüft das freie IST statt der Konstruktionsvorgabe, `free->robust` einen separaten 3σ-Vorschlag bei wenigen isolierten Extremwerten, `window->wall_axis` die Richtung einer kompatiblen längeren Wand bei unverändertem Durchmesserfenster. Kein Ersatz für den ursprünglichen Fit, keine automatische Freigabe und kein Nachweis an realen Teilen.

Tatsächlich auf dem Host mit rustc 1.99.1 / cargo 1.99.1 ausgeführt (in Hermes über `distrobox-host-exec env TMPDIR="$TMPDIR" CARGO_TARGET_DIR="$TMPDIR/pbench-target" CARGO_NET_OFFLINE=true sh -c '…'`; Container-rustup hatte keine Default-Toolchain). Im Host-Terminal im Paketverzeichnis arbeiten. Für jeden Lauf **neuen** Zielnamen verwenden; das Programm erzeugt keine Eltern und überschreibt keine Laufverzeichnisse.

```sh
cd /home/jensh/Open3DScan/tools/precision-bench
export TMPDIR=/home/jensh/Distrobox/Hermes/.hermes/profiles/gpt/cache/scratch
export CARGO_TARGET_DIR="$TMPDIR/pbench-target" CARGO_NET_OFFLINE=true
cargo fmt --check
cargo check --locked
cargo test --locked
cargo clippy --locked --no-deps --all-targets -- -D warnings
cargo run --locked -- quick NEU
cargo run --locked -- offset FEHLER   # Exit 1, siehe tests/cli.rs
cargo run --locked -- series REIHE
cargo test --locked --features voxel --test cli
cargo test --locked --features product -q -- --test-threads=2
cargo clippy --locked --features product --all-targets --no-deps
cargo build --locked --features product
b="$CARGO_TARGET_DIR/debug/precision-bench"
"$b" fits FITS
"$b" voxel V005 0.05
"$b" voxel V010 0.10
"$b" voxel V020 0.20
"$b" release FREIGABE
```

Die Archivläufe verwenden statt Platzhaltern die Verzeichnisse in BERICHT.md. `cargo test` ist der Schnelltest mit erwarteten Fehlerrückgaben, `quick` allein die ideale Positivkontrolle. `series` ist eine längere Eingangscharakterisierung, kein Filter. `raw` bewertet die unbearbeitete Wolke gegen die gleichen Grenzen. Fehlerpräparate: `offset cad erase mix drop trim unlock detail slide inverse confused false-through`; `transform` ist die positive Transformationsprobe. Exit 0 = Aufgabe erfüllt, 1 = mindestens eine Verletzung, 2 = fehlend/ungültig/blockiert. Bei `step` und `series` bedeutet 0 nur erfolgreiche Analyse. `release` ist eine explizite Sperre mit Liste offener Pflichtnachweise, kein automatisches Zertifikat. Weder ein nacktes XYZ noch ein synthetischer Test können diese Sperre aufheben.

## Austausch

- **Nur** `results-01/quick/input.xyz` an Verfahren geben; der Auswerter kennt die verdeckte Ist-Geometrie. ASCII/UTF-8, exakter Header `# mm ABC x y z id` oder `# mm ABC x y z`, danach je Zeile drei endliche Dezimalzahlen, optional ursprüngliche nullbasierte ID, Leerraum getrennt. Beispiel mit ID: `0 0 -0.0003991331300696199 0`. ABC ist rechtshändig; kein Skalieren, kein Nachfit. IDs eindeutig, Reihenfolge egal. Für Sperrtests die IDs der gesperrten Punkte (`Sample.locked`, Rückseite) als Bedienauswahl vorgeben; voxel_downsample kennt keine Sperrmaske. Die Sperrprüfung erfasst exakt unveränderte Position und Anwesenheit; ohne IDs ist Identität nur räumlich prüfbar.
- `score OUT DATEI.xyz` prüft Geometrie, **keine Herkunft**. `receipt OUT PFAD/receipt.json` prüft zusätzlich die Bindung an `PFAD/output.xyz`. JSON-Pflichtfelder: `case` = `scene-v2`, `seed` = 42, `unit` = `mm`, `frame` = `ABC`, `stage` = `smooth`, `reduce` oder `chain`, `method`, `revision` (eindeutige Build-ID), `input_sha256`, `output_sha256` (Dateibytes), `requested`, `effective` (Objekte), `rollbacks`, `runtime_us` (nichtnegative Ganzzahlen). Zusätzliche Angaben z.B. abgelehnte IDs bleiben im Beleg. Die Prüfsumme bindet die Eingabe, beweist nicht den tatsächlichen Algorithmus. Reale Laufdaten niemals durch Platzhalter ersetzen. Zusammenspiel im Test `receipt`. Für Produktvergleiche Byteidentität der Eingabe, Code-Hashes vor/nach und gleiche Maske verlangen.
- `detect OUT LABELS` liest `id klasse` (ein Leerzeichen), regionenspezifische Klassen wie in metrics.csv; fehlende IDs = unknown. Präzision, Recall, Unsicherheitsquote und confusion.csv. `bores OUT KLASSEN` liest `fall klasse` für die sechs Evidenzfälle aus `series`, Seed 42: through, blind, hidden, missing_back, pin, round_gap; zulässige Antworten through/blind/unknown/pin/gap. Nur sichtbarer Austritt erlaubt through. Bei hidden und missing_back ist unknown korrekt. Das ist keine automatische Segmentierung. `fits` testet die vorhandenen Funktionen direkt. `voxel` benötigt nur `--features voxel`. CLI im Bestand exportiert PLY, aber kein geprüfter Headless-Weg für die ganze Filterkette; XYZ genügt für die direkt angebundenen Rust-Funktionen. Keine PLY-Konvertierung implementiert.

## Messdefinitionen und Grenzen

- `limits-v1.json` vor dem Vergleich angelegt, unverändert. Strenge Entwicklungsgrenzen, keine Herstellerangaben. Fälle verwenden dieselben Grenzen je Messgröße. Ebenen-RMS ≤ 0,70 × Roh-RMS, Lage 0,005 mm, Winkel 0,1°, volle Referenzabdeckung, Sperre exakt; Grenzwerte nicht aus Ergebnissen gelernt. 1e−9 numerische Selbsttesttoleranz. Jedes FAIL zählt einzeln. Bei gleicher Genauigkeit weniger Verschiebung/Entfernung bevorzugen. Keine Parameterwahl am Abschlussmaterial: synthetische Familie = Entwicklung, öffentliches B7 = nur Formatprüfung, getrennte KMG-Teilefamilien für Auswahl und Abschluss vor Aufnahme reservieren. Keine unabhängige Abschlussfamilie vorhanden.
- Generator 2: f64, deterministischer LCG (siehe fixture.rs, series.rs), Störung gleichverteilt ca. ±0,020 mm entlang der Messrichtung; kein Raptor-Modell. Nominal, Ist, Raw getrennt. ABC ist konstruktiv fest (A: z=0, B: x=0, C: y=0), keine Schätzung am Prüfmerkmal. Testabbildung ABC→Sensor (−y+8,x+4,z); inverse Richtung separat geprüft. 40×40-Ebene, Raster 0,25 mm. Ist-Bohrung Ø10,025 statt 10,000, neun Stationen auf 4 mm mit bekannten Endquerschnitten. depth_mm ist hier deren Abstand, **keine** aus einem Fitfenster geschätzte Sacklochtiefe. Dünne Wand 0,080 mm, Nut 0,600 mm, Innen-/Außenbogen Radius 1 mm, Dreiflächen-Ecke und scharfe Vergleichskante. 45°-Fase: Schenkellänge aus x−30−z auf Innenstützung, nicht schräge Länge. Tiny ist eine nicht auflösbare Kantenlücke zwischen zwei Schenkeln (keine direkte Fasenstütze). Aus diesem Negativfall folgt keine Fasenbreite.
- Messraster bleibt pro Fall fest. Signierte Projektion (Ausgabe−Ist)·n an jeder Station, nicht global nächster CAD-Punkt; RMS, nächsthöherer Rang für P95 absolut, Maximum, Anzahl, Fehlstellen, Abdeckung. Zusätzlich 3D-Versatz als Schutz gegen tangentiales Entweichen. ID-frei: nächste Ist-Station innerhalb 0,095 mm, keine Mehrfachbelegung oder Überbrückung; unklare Punkte nicht als Treffer. Voxel speichert Original `voxel.xyz` und separat die verwertbare Zuordnung `output.xyz`. Fehlende Stützung sperrt jede positive Entscheidung; `inf`/`NaN` in CSV sind ungültige Messwerte, nicht 0. Die 100-%-Regel ist bewusst konservativ: der Prüfstand zertifiziert keine durch Interpolation behauptete Flächendeckung.
- Ebenenhöhe = Mittel z, Neigung aus orthogonalen Rasterrichtungen, Streuung nach Abzug der Steigung. Kanten-/Eckwinkel aus Profilsteigungen, Rundungsindikator = maximaler 3D-Rückzug an Ridge-Proben, **kein** geschätzter Rundungsradius. Abschnittskreis: zentrierte algebraische Mittelpunktbestimmung, mittlerer geometrischer Radius, Geradenregression der Mittelpunkte. Unabhängig vom getesteten Gauß-Dienst. CSV-Spalten: manufacture = Ist−CAD, raw_error = Roh−Ist, residual = Ausgabe−Ist, effect = Ausgabe−Roh. Bei Aggregaten wie RMS sind das Differenzen von Kennwerten, nicht signierte Längenfehler. Globale Kennwerte nie als Ersatz für lokale Grenzen verwenden.
- `series` variiert Achslage +0,025 mm, Ø +0,025 mm, radiale Ovalität 0,020, Konizität 0,010 mm/mm, sechste Welle 0,008 mm, Dichte 16 statt 48 Winkel, schrägen Einfall, Lücke, +0,3-mm-Ausreißer, +0,04-mm-Streifen, 0,35 rad Schräglage, Teilbogen, Bohrformen und zwei Kombinationen. `sections.csv` nutzt feste lokale Stationen und berichtet die beobachtete Winkelfraktion, nicht unabhängige Wiederholungen. `series.csv` beschreibt die vorhandenen Messproben, nicht verdeckte Bereiche. Seeds 42/73/109. Die Mehrfachmessungen am realen Teil bleiben offen.
