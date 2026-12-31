# Open3DScan Capture RC1 – Linux-Hardwaretest

## Ziel und Status

Dieser Kandidat priorisiert die originalen Aufnahmebelege vor Vorschau und Rekonstruktion. T14 bleibt pausiert. Das unfertige Experiment ist im annotierten Tag `checkpoint/t14-paused-20261221` erhalten; der Kandidat verwendet die vorhandene gleichgewichtete CPU-Fusion. `experimental-t14` ist standardmäßig aus. Der bekannte experimentelle Testfehler bleibt dokumentiert und wird nicht als bestandener Test gezählt.

Die Paketdateien `VERSION.txt` und `build-manifest.json` identifizieren den tatsächlich gebauten Quellcommit. `KNOWN-STATUS.md` nennt die bekannten Grenzen. Offline- und synthetische Tests ersetzen keine Hardwareabnahme. Erst nach deinen Ergebnissen wird über weitere TSDF-/T14-Arbeit entschieden.

## Start ohne Installation

1. Das `open3dscan-capture-rc1-linux-x86_64.tar.gz` in einen eigenen Ordner entpacken. Eine bereits laufende Aufnahme vorher selbst geordnet beenden und deren Bericht sichern; nicht zwei Instanzen gleichzeitig auf denselben Scanner zugreifen lassen.
2. Im entpackten Ordner `sha256sum -c SHA256SUMS` ausführen.
3. `./start-capture-rc.sh` starten. Das Skript wählt ausdrücklich `--live`. Kein Scanner darf durch unmarkierte Demodaten ersetzt werden. `--mock` ist nur ein ausdrücklich gewählter synthetischer Testmodus, keine Hardwareaufnahme.
4. Benötigt werden die in `RUNTIME-DEPS.txt` aufgeführten Linux-Laufzeitbibliotheken, ein Vulkan-Treiber und der übliche Zugriff auf die Scanner-USB-/V4L2-/HID-Geräte. Das ist ein natives Linux-x86_64-Paket, kein versprochenes universelles AppImage für beliebige Distributionen.

Das Startskript verwendet standardmäßig `~/Open3DScan-Captures` als Arbeitsordner. `OPEN3DSCAN_DATA_DIR=/anderer/ordner ./start-capture-rc.sh` ändert diesen. Automatisch erzeugte Aufnahmen liegen unter `${XDG_DATA_HOME:-$HOME/.local/share}/open3dscan/captures`; ein explizit in der UI eingetragener Aufnahmeort ist davon unabhängig. Die tatsächlichen Aufnahme-/Berichtspfade in der Konsole prüfen, nicht aus diesem Beispiel erraten.

Optional: `python3 install-desktop.py` im entpackten Paket registriert Open3DScan mit Symbol im Linux-Anwendungsmenü für den aktuellen Benutzer. Der Eintrag startet das Live-Startskript. Nach dem Verschieben des Pakets den Befehl erneut ausführen.

## Kurze erste Aufnahme

- Genügend freien Speicher auf einem schnellen lokalen Datenträger bereitstellen. Unveränderte Kameradaten können sehr groß werden. Alle vorhandenen Kamera- und HID-Daten werden gespeichert, nicht nur zur Fusion angenommene Stereo-Paare.
- Scanner verbinden und in der App dessen erkannten Namen sowie Modus prüfen. Kein Scan mit synthetischen Beispieldaten als Hardwaretest werten.
- Für den Archivtest vor dem Aktivieren **Einstellungen → Leistung → High-End** wählen. Nur dieses Profil zeichnet automatisch ab der Bereitschaft auf. Im Scan-Bereich den gewünschten Modus wählen, **Scanner aktivieren**, auf ein frisches IR1/IR2-Paar warten und **Scan starten**. Für eine manuelle Aufnahme ist **Scan → Diagnose → RAW-Aufzeichnung** vorgesehen. Vorhandene Rohdaten nicht überschreiben.
- Zunächst etwa 10–20 Sekunden aufnehmen. Langsame Bewegung, anschließend kurze Pause und Wiederaufnahme testen. Belichtungszeit und Gain einmal gezielt ändern und die ungefähr verwendeten Werte notieren.
- Die Aufnahme über **Stop** geordnet abschließen. Für einen Abbruchtest später eine eigene neue Aufnahme verwenden. Warten, bis Abschluss, abgeleitete Seitendatei und Integritätsprüfung fertig sind; ein langsamer Prüflauf ist noch kein erfolgreicher Abschluss.

## Was nach Stop vorhanden sein muss

- Die originale `.raptor-raw`-Datei mit IR1-, IR2-, RGB- und HID-Records, Kontext-/Kalibrierungsdaten und Abschlussstatus.
- Eine `.raptor-derv`-Seitendatei mit tatsächlich abgeleiteten Messpunkten, verfügbaren Normalen/Trackingposen und einer überprüfbaren Referenz zur Raw-Datei.
- Ein lesbarer `.integrity.txt`-Bericht neben der Aufnahme und derselbe Bericht in der UI unter **Capture Integrity Report**. Zusätzlich vorhandene maschinenlesbare Berichte mit aufbewahren.

Im Bericht insbesondere prüfen:

| Prüfpunkt | Erwartung / Rückmeldung |
|---|---|
| IR1 / IR2 / RGB | Jeweils explizit vorhanden oder **MISSING**, Anzahl und Zeitabdeckung |
| HID / IMU | HID-Reports und alle decodierten IMU-Samples getrennt; Gerätezeit und Host-Ankunftszeit nicht vermischen |
| Frequenzen | Gemessene Frequenz, Dauer, Lücken und nichtmonotone Zeiten; fehlende Berechenbarkeit ausdrücklich sichtbar |
| Kalibrierung | Vorhandene Factory-Blobs und die tatsächlich aktive Kalibrierung getrennt bewertet |
| Einstellungen | Initiale Belichtung, Gain, Konfiguration und nachfolgende Änderungen mit Zeitbezug |
| Verluste | Erkannte Sequenzlücken, verworfene Verarbeitungsframes und Schreib-/Queuefehler getrennt; keine stillen Verluste |
| Derived | Tatsächliche Punkte/Normalen, Tracking vorhanden/verloren; fehlende Unsicherheiten ausdrücklich **unknown/unavailable**, nicht als Nullmessung |
| Integrität | Sauberer Abschluss, CRC-Prüfung, gültige Raw-/Derived-Verknüpfung und das konkrete Replay-Ergebnis |

**FAIL / INCOMPLETE nicht ignorieren.** Ein lesbarer und sauber abgeschlossener Container bedeutet noch keine vollständige Aufnahme. Fehlende Streams oder fehlende Messattribute dürfen deshalb auch bei intakter Datei Warnungen bzw. einen nicht grünen Gesamtstatus erzeugen. Insbesondere unbekannte Messunsicherheiten sind kein Beleg für Präzision null.

Der automatische Replay-Bericht benennt seine Reichweite: tatsächliches Wiederlesen/Validieren der gespeicherten Raw-Records sowie Writer-/Reader-Roundtrip der Derived-Records. Das ist nicht automatisch ein erneuter Kamera-Decode, eine vollständige SLAM-Rekonstruktion oder eine geometrische Genauigkeitsabnahme. Entsprechende nicht ausgeführte Prüfungen müssen als solche sichtbar bleiben.

Ein zusätzlicher expliziter Rekonstruktions-Replay ist mit `./scan-cli process aufnahme.raptor-raw neuer-replay.ply` möglich. Der Kandidat liest dafür auch die gespeicherte aktive ACTCAL01-Kalibrierung und den erweiterten CaptureConfig-Kontext. Dieser Weg wurde mit synthetischen originalen Stereo-Bilddaten bis zu einer nichtleeren rekonstruierten Oberfläche getestet, ist aber keine Garantie für identische Live-SLAM-Ergebnisse. Moduswechsel innerhalb derselben Datei werden bei diesem Rekonstruktionsweg ausdrücklich abgewiesen, statt nicht zugeordnete Segmente still in einem Koordinatensystem zu vermischen; Raw-/Derived-Record-Replay bleibt davon unabhängig. Für den ersten Hardware-Rekonstruktionstest daher pro Aufnahme einen Modus verwenden.

## Bei Abbruch der RAW-Aufnahme (Entwicklung)

Für Hardwaretests den Release-Build bevorzugen. Bei `raw recorder queue: sending on a full channel` hat der Schreiber nicht Schritt gehalten. Der Fehler kann schon in der Vorschau auftreten. Die Datei bleibt unvollständig; eine leere Derived-Datei vor dem Scanstart belegt für sich keinen Trackingfehler.

Zwei getrennte Offline-Prüfungen aus dem Repository mit `SCAN_BLUE_RAW` als absolutem Pfad zur vorhandenen Aufnahme:

- `cargo test --locked -p scan-io --test recorder_rate -- --ignored --nocapture` wiederholt je ein echtes IR1- und IR2-Bild bei 50 Hz, zuerst ohne Datenträger, dann mit temporärer Datei und vollständigem Rücklesen. Das prüft den Schreiber, nicht die Kameras. Ein abgebrochener Mitschnitt mit beiden Bildern reicht.
- `SCAN_DECODE_P95_US=20000 SCAN_PAIR_P95_US=20000 cargo test --locked -p scan-backend --lib blue_selection_replay -- --ignored --nocapture` benötigt eine Siebenlinien-Aufnahme mit Markern, aktiver Kalibrierung und 150 verwertbaren Paaren. Bei langer Vorschau `SCAN_BLUE_START_US` auf den Zeitstempel des Resume-Ereignisses setzen. Die Grenzen gelten je Verarbeitungsstufe auf einem unbelasteten Rechner, nicht für die Gesamtlatenz. Zum Vergleich mit `--release` wiederholen.

## Portablen Export über die UI testen

1. Nach beendetem Recording das Projekt über **Save Project** unter einem neuen Namen speichern.
2. Im Export-Bereich **Export Portable…** wählen und eine neue `.raptor-archive`-Datei erstellen. Auch die ursprünglichen Raw-/Derived-Dateien bis zur erfolgreichen Prüfung behalten.
3. Das Archiv in einen anderen Ordner oder auf einen anderen Datenträger kopieren. Möglichst zusätzlich auf einem zweiten Arbeitsordner bzw. Rechner testen, auf dem die ursprünglichen absoluten Aufnahmeorte nicht verfügbar sind.
4. Über **Import Portable…** oder den Projekt-Öffnen-Dialog importieren. Raw-/Derived-Referenzen, Integritätsbericht, Kalibrierungskontext und vorhandene Iterationshistorie müssen erhalten bleiben. Der Import darf nichts an den Originaldateien verändern.
5. Den importierten Raw-Pfad und die zugehörige Derived-Datei in der Konsole bzw. den Projektmetadaten ermitteln und mit dem mitgelieferten CLI erneut prüfen:

   `./scan-cli verify-capture /pfad/zur/aufnahme.raptor-raw --derived /pfad/zur/aufnahme.raptor-derv`

   Ein nicht grüner Bericht soll auch einen Fehlerstatus liefern. Dateiintegrität und Messvollständigkeit getrennt beurteilen.

## Zweite Runde und Rückmeldung

Nach dem kurzen Test eine separate längere Aufnahme durchführen, damit anhaltende Datenrate, Speicherverbrauch, Zeitstempellücken und Drain/Abschluss geprüft werden. Einen gezielten Abbruch nur mit einer neuen, entbehrlichen Aufnahme testen; die funktionierende erste Aufnahme nicht beschädigen.

Bitte zurückmelden:

- `VERSION.txt`, Modus und ungefährer Ablauf / Aufnahmedauer;
- den vollständigen Integritätsbericht und relevante Konsolenfehler;
- Anzahl und Dateigrößen der Aufnahmen, freier Speicher vor/nach der Aufnahme;
- ob alle drei Kameras sowie HID/IMU vorhanden sind;
- ob die Einstellungsänderungen und Pause/Wiederaufnahme protokolliert sind;
- ob der portable Export nach Ortswechsel ohne Zugriff auf die Originalpfade funktioniert;
- bei einem Problem möglichst die vollständige portable Testaufnahme, nicht nur ein exportiertes Mesh.

Bis zu dieser Hardware-Rückmeldung bleibt die TSDF-/T14-Entwicklung pausiert.
