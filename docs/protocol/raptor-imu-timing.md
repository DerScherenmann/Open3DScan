# Raptor: Zeitstempel der IMU im RAW-Archiv

**Befund:** Zwei verschiedene Messungen in einem HID-Bericht tragen bereits im Original dieselbe Gerätezeit. Das ist kein Rücksprung und kein Fehler der Byte-Reihenfolge. Der früheste belegte Ort ist der archivierte HID-Bericht vor `ImuSample::decode_batch`. Ob Firmware, Sensor oder Transport dafür verantwortlich ist, lässt sich daraus nicht entscheiden.

## Offline-Prüfung

Beide Dateien in `~/.local/share/open3dscan/captures/` wurden nur gelesen. Für [RAPTRAW1 v2](raptor-raw-recording.md) ab Byte 16 jeweils 28 Byte Header lesen, Länge an Offset 24 (`u32 LE`) berücksichtigen und den CRC-Trailer nicht als Nutzdaten zählen. Für alle Records vom Typ 4 wurde CRC-32 über Header und Payload geprüft. Zusätzlich wurden Dateikopf, sämtliche Typ-4-Records und der Endmarker bytegleich separat mit `scan_io::capture_integrity::inspect_capture` ausgewertet. Das ist keine Integritätsaussage über Kameras oder Rekonstruktion.

| Datei | HID gesamt | IMU-Berichte | Messungen | Gerätezeitspanne (µs) | Hostspanne der IMU-Berichte (µs) |
|---|---:|---:|---:|---:|---:|
| `capture-2212369-132750071593.raptor-raw` | 5776 | 5774 | 11548 | 58002028 | 57998340 |
| `capture-2212369-132570871685.raptor-raw` | 5206 | 5204 | 10408 | 52262568 | 52258639 |

Alle HID-CRCs stimmten. Die HID-Sequenz steigt jeweils lückenlos um eins, einschließlich der beiden Berichte mit ID `02` pro Datei. Diese sind keine IMU-Messungen. Alle IMU-Berichte sind 248 Byte lang und beginnen mit `01 07 18 02 00 00 00 00`. Maßgeblich sind zwei deklarierte Slots mit je 24 Byte, nicht die Kapazität des Puffers. Die Slot-Indizes sind jeweils 0 und 1, keine fortlaufenden Messzähler. Gerätezeit: `u64 LE` bei `8 + Slot × 24 + 16`, also Berichtsoffset 24 bzw. 48. Der RAW-Header enthält dagegen die Empfangszeit des ganzen Berichts, keine Belichtungs- oder Einzelmesszeit.

## Abweichungen in Archiv- und Slotreihenfolge

Der häufigste Abstand beträgt in beiden Dateien 5020 µs. Alle Abstände außerhalb 5018–5022 µs stehen hier; angegeben ist jeweils die **zweite** Messung des Vergleichs. Slot 0 bedeutet einen Übergang zwischen Berichten.

| Dateisuffix | HID-Sequenz : Slot → Differenz in µs |
|---|---|
| `132750071593` | `3:0 → 15059`, `254:0 → 25100`, `254:1 → 0`, `264:1 → 10040`, `2098:1 → 10040` |
| `132570871685` | `4:0 → 15063`, `503:0 → 10041`, `523:0 → 10040` |

Sequenz 254 der ersten Datei: Host `132752629190 µs`, beide Zeitfelder `7d 27 72 7a 00 00 00 00` (= `2054301565 µs`). Die Beschleunigungsbytes unterscheiden sich: `a7 ee 83 06 72 e6` und `a5 ee 76 06 72 e6`. Die vorherige Gerätezeit war `2054276465 µs`. Keine der Dateien enthält einen Rücksprung. Aus der langen Pause vor dem Gleichstand folgt keine eindeutige Ersatzzeit.

## Diagnose statt Reparatur

Text und JSON (`imu_timestamp_anomalies`) unterscheiden `equal` und `backwards` und nennen bei der ersten nicht streng steigenden Zeit Sequenz, nullbasierten Slot und beide Zeiten. `imu_device_timing.nonmonotonic` bleibt die Summe beider Fälle und weiterhin ein Fehler; die Frequenz bleibt dann unbekannt (`null`). Die zweite Datei ergibt rund 199,13 Hz.

Zusätzlich zu `long_gaps` (> 15000 µs) warnt `intervals_7500_to_15000_us` bei 7500 < Δt ≤ 15000 µs. Die Untergrenze entspricht dem Anderthalbfachen der nominellen 5 ms im untersuchten Raptor-Profil und ist eine Diagnoseheuristik, keine garantierte Geräteperiode. Beide Dateien enthalten jeweils zwei solche Intervalle. Die Zähler beschreiben beobachtete Abstände, **nicht** die Anzahl verlorener Messungen. Auch lückenlose HID-Sequenzen beweisen keine vollständige Abtastung. Kein Sortieren, Entfernen, Interpolieren oder Ersetzen durch Hostzeiten.

Regressionstests ohne Hardware: `cargo test --offline -p scan-io --test capture_integrity imu_zeit`.