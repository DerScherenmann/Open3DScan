# Benchmark 0.12 · Reproduktion und Abgrenzung

Port der [Suite aus 0.11, PR 10](https://github.com/DerScherenmann/Open3DScan/pull/10),
Merge `2f498a61d998a6dd03bb65245b3557c9a4d554a8`. Die Referenzkörper
unter [benchmarks/targets](../../benchmarks/targets/README.md) sind bytegleich.
Lokale Integrationskorrekturen aus `integration/0.11-studio-benchmark`: Freigabe
der Starttaste, Sperren für Projektwechsel, Wiederlokalisierung und Mock-Test.
Keine Änderung des Wayland-Launchers. Die Fusion übernimmt die aktuelle
`truncation_voxels`-Konfiguration. Eine abgewiesene Übergabe bricht den Test ab.

## Bedienung

- Modusmenü links oben → Hardware-Benchmark → Ziel wählen → Pfad simulieren.
  Drei Marker-Varianten, sieben Wegpunkte. Die Simulation startet keinen Scanner.
  Der alte separate Mono-Livestart ist in der UI nicht freigeschaltet. Er umgeht
  den 0.12-Aufnahmeweg. Die echte Aufnahme bleibt im Scan-Arbeitsbereich.
- `scan-cli bench compute --backend all --warmup 1 --iters 5 --out compute.json`:
  synthetische Eingaben, reale CPU/Vulkan-Laufzeiten. Kein Live-Durchsatz.
- `scan-cli bench raw INPUT.raptor-raw NEU.json`: vorhandene direkte 7-Linien-Aufnahme
  mit IR1-Lowbits und PTS. CPU-Referenz, keine Fusion. Benutzt die aufgezeichnete
  Kalibrierung, gleiche Masken und Tiefengrenzen. Reihenfolge rotiert pro Paar.
  Export nur in eine neue Datei. Zeitmessung ausschließlich um die Rekonstruktion.
- `scan-cli bench compare A.json B.json` vergleicht die P50-Zeiten. Für RAW
  müssen Tier und Workload übereinstimmen. Der Fingerabdruck beruht auf Rust
  DefaultHasher über die Replay-Records; kein Integritätsnachweis und nicht
  über beliebige Toolchain-Wechsel garantiert. Geometriedaten im JSON auswerten.

## Gemessene RAW-Differenzen

834 Paare, 2 ungepaarte Bilder, 0 abgewiesen. Vergleich je Bild nach eindeutigem
(Laserindex, Primärzeile); keine Garantie gleicher Peaks oder Objektstellen.
Die 77 mehrfach besetzten Positionen werden separat gezählt. Keine Änderung der
Messdaten durch die Auswertung. P95 bezeichnet den Betrag der Kamera-Z-Differenz
Profil V3 minus Lines V2, **nicht** den Fehler gegen ein Sollmaß.

| Laser | Gemeinsam | Hinzu | Entfallen | P95 mm |
|---|---:|---:|---:|---:|
| 0 | 33754 | 248 | 290 | 0.02051 |
| 1 | 49190 | 234 | 214 | 0.01006 |
| 2 | 78826 | 473 | 511 | 0.00949 |
| 3 | 89178 | 490 | 400 | 0.03479 |
| 4 | 93044 | 585 | 557 | 0.04200 |
| 5 | 71807 | 913 | 894 | 0.03038 |
| 6 | 41106 | 500 | 458 | 0.02949 |

## Gegenprobe an neun archivierten CBR1-Ansichten

`SCAN_CBR1_ARCHIVE=<Verzeichnis> SCAN_CBR1_STRIPE_TEST=1 SCAN_CBR1_FIXED_REPLAY=1 cargo test --release --offline --locked -p scan-backend --lib private_cbr1_lengths -- --ignored --nocapture`

`PROFILE_BOARD`: je zurückgehaltener Ansicht dieselbe Kalibrierung und feste
Stereo-Zuordnungen. Nur bei beiden Varianten auswertbare Plattenpositionen.
Vergleich der Subpixelberechnung, nicht des gesamten freien Matchings. Kein
Ausreißerbeschnitt. Die starken RMS-Ausreißer erfordern eine Prüfung der
Zuordnung und der tatsächlichen Sichtbarkeit der Platte. Kein Nachweis der
absoluten Bauteilgenauigkeit. Keine Änderung der aktiven Kalibrierung.

| Laser | n | bisher RMS mm | Profil RMS mm | bisher P95 mm | Profil P95 mm |
|---|---:|---:|---:|---:|---:|
| 0 | 908 | 10.858575 | 10.859006 | 0.290965 | 0.291723 |
| 1 | 1010 | 8.249736 | 8.249764 | 0.376417 | 0.376946 |
| 2 | 986 | 14.955401 | 14.955387 | 0.291043 | 0.291493 |
| 3 | 942 | 0.150475 | 0.150465 | 0.247127 | 0.247983 |
| 4 | 782 | 0.148092 | 0.147975 | 0.262764 | 0.263072 |
| 5 | 984 | 5.866137 | 5.866063 | 0.277145 | 0.278224 |
| 6 | 821 | 0.139387 | 0.139379 | 0.227355 | 0.225985 |
