# Open3DScan 0.12 · Integrationsstand und offene Arbeiten

**Entwurf, kein Release.** Ziel ist `DerScherenmann/Open3DScan:develop`, angelegt von `release/0.11` bei `2f498a61d998a6dd03bb65245b3557c9a4d554a8`. Der lokale Entwicklungsstand auf `72d2db3` wurde mit dem neueren Release zusammengeführt. Frühere Versuchsberichte nennen deshalb andere lokale Branches und Revisionen. Sie dokumentieren Messungen am jeweiligen Stand, keine Abnahme dieses Commits.

> **Sperre für den experimentellen USB-Direktbetrieb:** Bei einem früheren Versuch mit Raptor FW 1.5.9 blieb der Laser nach Stop an. Der geänderte Abschaltablauf ist nicht unabhängig am Gerät abgenommen. Den Direktbetrieb nicht für reguläre Scans einsetzen. Für den Review ausschließlich offline oder mit `--mock` arbeiten. Registerwerte und erfolgreiche Prozessbeendigung sind kein optischer Abschaltnachweis. [Vorfall, Änderungen und ausstehende Prüfungen, §§22–25](../protocol/orbbec-rle-frame.md).

## Abgrenzung zu 0.11

Schon in der Basis: Studio, fortsetzbare Messhistorie, SSD-Auslagerung und Wiederherstellung, getrennte lokale und wiederverwendbare Marker, Lüftersteuerung vor der Aufnahme sowie Benchmark-Zielkörper. Diese werden nicht als neue 0.12-Funktionen gezählt. Der Integrationsstand behält Release-Workflows, Wayland-Integration und die Freigabe der Leerlaufsteuerung nach dem Schließen von Kalibrierung und Benchmark bei. Der eigenständige Live-Benchmark ist in der Oberfläche auf Simulation begrenzt; echte Stereoaufnahmen gehören in Scan.

## Was sich für Anwender und Reviewer ändert

| Bereich | Implementiert | Prüfen und Grenzen |
|---|---|---|
| Aufnahme | Profilgalerie, Expertenoptionen und getrennte Aufzeichnungsarten: Standard ohne automatisches Kamera-RAW, Vollständig mit Kameradaten und Zeitstempeln, Diagnose zusätzlich mit Leistungsprotokoll. Getrennte Live-Vorschau und Qualitätsberechnung nach Abschluss. | Puffergrenzen, Abbruch, Speicherlast und Weiterarbeiten nach Stop prüfen. Ein abgeschlossener Mitschnitt ist noch kein Beleg für lückenloses Tracking. [Abschluss](scan-finish-quality-0.12.md) · [RAW](../protocol/raptor-raw-recording.md) |
| Koordinaten und Drehteller | Rechtshändiges CAD-System: X rechts, Y nach hinten, Z oben. Scanner, Punkte, Normalen, Laser, Marker und archivierte Posen verwenden denselben Weltbezug. Geladene Vorlagen lassen sich für neue Referenz- und Hybridscans auf Z = 0 ausrichten. | Die Ebene wird aus allen Vorlagenmarkern geschätzt. Keine Projektion der Messpunkte auf die Ebene. Ebenen-RMS sichtbar; bei mehr als 1 mm Spitzenabweichung keine Aktivierung. Schwerpunkt ist nicht die Drehachse. Fortsetzen verwendet den gespeicherten Bezug. [Bedienung](ui-workspaces.md) |
| Kalibrierung | QR- und Plattenführung, IR-Vorschau rechts, Wasserwaage und Abstand unten, neun geführte Positionen mit je 16 Stereopaaren. Paarweise Plattenlage statt Bildmittelung. Atomare Auswahl vollständiger Serien, Wiederholung einzelner Positionen, Wiedergabe älterer Einzelbilder mit ursprünglicher Schrittweite. | Bei neun vollen Serien fließen 144 Paare in den Gesamtfit ein. Die separate Prüfung hält die Positionen 4 und 9 vollständig zurück (112 Training, 32 Prüfung). Wiederholungen derselben Position gelten nicht als unabhängige räumliche Abdeckung. Optionale Zusatzansichten bleiben Einzelaufnahmen mit eigenem Vergleich. [Längenprüfung](cbr1-length-validation-0.12.md) |
| Studio | Editierbare Fusion, Netzparameter, Filter und Ausschnitte im Projektbaum; lokale Auswahl und gemalte Regionen, Registrierung, Überlappung und Variantenvergleich. Änderungen können in der Vorschau geprüft werden. | Keine erfundene Historie für alte Netze ohne Rezept. Lokale Neufusion, adaptive Kopien und Mehrfachfusion sind gesondert zu beurteilen. [Funktionen und Einschränkungen](parametric-project-tree-0.12.md) |
| Messqualität | Werkzeuge für Tiefenstützung, Strahl- und Linienvergleich, Unsicherheit, Flächentreue, Abdeckung, Trackinglücken und Wiederholbarkeit. CLI-Beispiele und Auswertungsskripte arbeiten offline. | Versuchscode ist nicht automatisch der Standardpfad. Mehr Punkte oder glattere Netze belegen keine höhere Genauigkeit. [Validierung](fusion-validation-0.12.md) · [Testmatrix](workflow-matrix-0.12.md) · [Benchmark](benchmark-0.12.md) |
| Treiber | Ergänzte Temperatur-, IMU-, Empfangs- und Fehlerdiagnostik, RAW-Integritätsprüfungen, experimenteller direkter Stereoempfänger mit PTS-Paarung und IR2-JPEG-Blockübertrag. | V4L2 bleibt Standard. IR2-Blockübertrag repariert keine beschädigten IR1-RLE-Daten. 10-Bit- und Linienexperimente nicht mit regulärem Betrieb gleichsetzen. Temperaturaufzeichnung ist keine thermische Korrektur. [Übertragung](../protocol/orbbec-rle-frame.md) · [IMU](../protocol/raptor-imu-timing.md) · [Temperatur](../protocol/raptor-thermal-precision.md) |

## Bildversatz und Messkette

[IR2-Bildversatz: Fehlerbild, Gegenprobe, RAW-Replay und Grenzen der Korrektur](raptor-bildversatz-0.12.md) erklärt auch, wie sich beschädigte IR1-Daten von regulären 10-Bit-Werten unterscheiden und warum eine neue Fusion keine falsche Bildzuordnung repariert.

## Offene Arbeiten vor der Freigabe

1. **Hardware-Sicherheit:** Abschaltung, Fehler beim Start, Abbruch, Timeout, Verlust der Steuerverbindung, Rückgabe der USB-Schnittstellen und erneuter Start müssen unabhängig verifiziert werden. Bis dahin keine Standardaktivierung des Direktpfads. Keine Firmware- oder EEPROM-Aktualisierung ist Teil dieses PRs.
2. **Übertragung:** IR1-Wiederholungen und fehlende Nutzdaten zeitlich mit USB-Anforderungen vergleichen. Im dokumentierten Vergleich wurde GREY bei 30 Hz getestet, nicht RLE/JPEG bei 30 Hz. Unterstützte Intervalle, angeforderte und gemessene Frequenz sowie tatsächlichen Paardurchsatz auseinanderhalten. Keine stillschweigende Reparatur oder pauschale Frequenzsenkung.
3. **Kalibrierung:** Bewegung während der Serie und Unterschiede zwischen Nah-, Mittel- und Fernbereich prüfen. Äußere Laserlinien und die fehlende Tiefenüberlappung an den Rändern separat bewerten. Zusatzansichten auf Serien erweitern und leichter auffindbar machen. Keine Freigabe allein anhand des Anpassungs-RMS; unabhängige Prüfkörper und mehrere Geräte verwenden.
4. **Drehteller:** „Drehteller als Z = 0“ ist eine explizite Option, kein automatischer Profilstandard. Die Profilvorwahl und eine unabhängige Drehachsenbestimmung sind offen. Reale Wiederholtests mit verdeckten Vorlagenmarkern, zusätzlichen Bauteilmarkern und umgedrehtem Bauteil durchführen.
5. **Studio und Freigabe:** Große Projekte unter Speicherlast, Abbruch/Wiederherstellung, Bestandsprojekte, Undo/Redo, Exporte und die Grenzen lokaler Neuberechnung prüfen. Messqualität gegen unabhängige Geometrie und Vollständigkeit bewerten; Hardware-, Paket- und Plattformabnahme getrennt protokollieren.

## Review ohne Scanner

```sh
cargo check --workspace --locked
cargo test --workspace --locked
cargo clippy --workspace --all-targets --locked
cargo run --locked -p scan-app --bin scan-app -- --mock --smoke-frames 5
```

Für einen gezielten Durchlauf: `cargo test --locked -p scan-backend -p scan-app -p scan-cal --lib --bins cali` sowie `cargo test --locked -p scan-backend -p scan-app --lib --bins turntable`. Für die reine Offline-Prüfung des optionalen Empfängers: `cargo test --locked -p scan-driver --features experimental-ir1-bulk --lib raptor_bulk`. Das aktiviert keine Live-Sitzung.

Private Scanprojekte, RAW-Archive, USB-Mitschnitte und Herstellerdateien sind nicht Bestandteil des Diffs. Entsprechend markierte lokale Versuche sind ohne die jeweils genannten Eingaben nicht reproduzierbar. Ausgelassene Tests zählen nicht als bestanden. Die konkreten Ergebnisse für den Integrationsstand stehen im PR.
