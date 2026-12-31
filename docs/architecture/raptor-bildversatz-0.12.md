# Raptor 0.12: Bildversatz, 10 Bit und Fusion

**Ein dekodierbares JPEG ist nicht unbedingt geometrisch richtig.** Im rechten Bild (IR2) kann der Anfang des nächsten Bildes noch im vorherigen JPEG stecken. Das fällt beim Betrachten einer dunklen Vorschau kaum auf. Bei der Triangulation trifft dieselbe Bildkoordinate dann aber eine andere Laserlinie oder einen anderen Punkt. Eine feinere Fusion kann diesen Zuordnungsfehler nicht rückgängig machen.

Geltungsbereich: aufgezeichneter Raptor-Direktstrom, FW 1.5.9, 1920 × 1200, 50 Hz. **Keine Freigabe für Live-Direktbetrieb**: Beim Stop blieb der Laser in einem früheren Versuch an. V4L2 bleibt Standard. Tests unten arbeiten ausschließlich offline. [Protokoll, insbesondere §§19–25](../protocol/orbbec-rle-frame.md).

## Drei unterschiedliche Befunde

| Befund | Erkennung | Konsequenz |
|---|---|---|
| IR2, MJPEG: Bildgrenze liegt innerhalb der übertragenen Daten | Statt 36 000 kodierter 8×8-Blöcke enthalten die Container 1321, 1464 und 2538 jeweils 36 001. Einzeldekodierung der Folgebilder erfordert nacheinander +8, +16 und +24 px Ausgleich. | Vollständige kodierte Blöcke in Sendereihenfolge übertragen, **nicht** Pixel rollen oder pauschal Bytes löschen. |
| IR1, RLE: beschädigte Nutzdaten | Expansion weicht von 4 032 000 Byte ab. Identische 256-Byte-Fenster im Abstand von 12 276 oder 24 552 Byte sind ein Diagnosehinweis, kein Reparaturbeweis. | Frühere Löschprobe: 0/12 wiederhergestellt. Ungültiges Bild zählen, nicht auffüllen. IR2 trotzdem weiter dekodieren. Ursache für IR1 offen. |
| IR1, 10 Bit: reguläres Datenformat | Nach der Expansion pro Zeile 1 920 obere Bytes, 960 reservierte Bytes, 480 Bytes mit je vier Zweibitwerten, höchstwertiges Paar zuerst. | `low2 = (row[2880 + x/4] >> (6 - 2*(x%4))) & 3`, ganzzahlig; `value = 4*row[x] + low2` mit ausreichend breitem Typ. Kein Versatz, kein 10-Bit-IR2. |

### Warum die Korrektur auf Bitebene erfolgt

Der [IR2-Decoder](../../crates/scan-driver/src/transport/raptor_bulk/ir2.rs) liest über den erwarteten Bildschluss hinaus. Er entfernt JPEG-Byte-Stuffing, trennt Nutzbits von Füllbits und zählt vollständige Huffman-Blöcke. Bei `k` mitgebrachten Blöcken folgen die ersten `36000-k` des neuen Containers. Der Rest bleibt für das nächste Bild. Der DC-Prädiktor beginnt am rekonstruierten Bildanfang neu. Erst danach werden die Daten wieder aufgefüllt und `FF` maskiert. Im ursprünglichen Versuch lagen 1 155 von 1 270 Übergängen **nicht** auf einer Bytegrenze.

Nur für das beobachtete Format und eine anfangs ausgerichtete Folge. Kein Übertrag einer ganzen Blockzeile. Bei Lücken, ungültiger Entropie, Neustart oder Formatwechsel alten Zustand verwerfen. Ein Reset beweist keine neue Ausrichtung. Letzten Überhang nicht als Bild ausgeben. Originaldaten unverändert archivieren. PTS für die Stereopaarung verwenden, nicht gleiche Bildnummern voraussetzen.

## Reproduzierbare Prüfung

Ohne Scanner und ohne private Dateien:

```sh
cargo test --locked --offline -p scan-driver --features experimental-ir1-bulk --lib raptor_bulk
```

[Pixeltest](../../crates/scan-driver/src/transport/raptor_bulk/ir2/tests.rs) `non_byte_aligned_carry_restores_exact_pixels`: Ein 19-Bit-Block mit DC-Differenz +64 liegt im vorigen Container, der nächste beginnt mit −64. Ohne Übertrag ergibt sich am Ursprung 104 statt 152. Mit Übertrag muss ausschließlich der erste 8×8-Block den Grauwert 152 haben, jeder andere Pixel 128. Der Test vergleicht alle Pixel gegen diese Vorgabe, nicht gegen einen zweiten Aufruf desselben Rekonstruktionsalgorithmus. Weitere Tests prüfen Bitlagen, FF-Stuffing, Zeitstempelüberlauf, Lücken und beschädigte Daten.

Mit der privaten Originalaufnahme aus §19 (nicht im Repository; `SCAN_IR2_RAW` auf deren absoluten Dateipfad setzen):

```sh
cargo test --locked --offline -p scan-driver -p scan-backend \
  --features scan-driver/experimental-ir1-bulk --lib three_slips \
  -- --ignored --nocapture --test-threads=1
```

### Ergebnis auf dem Integrationsstand `bea9e43`

Alle drei explizit gestarteten RAW-Tests bestanden. Der zusätzliche synthetische Pixeltest ist im Folgecommit enthalten.

- **Treiber:** 2 590 IR2-Bilder, erwarteter Übertrag an allen drei Stellen, 1 270 Folgebilder mit geprüftem Helligkeitsmedian (16–20), Original-Payload beim Archivieren unverändert. Kein unabhängiger pixelweiser Referenzvergleich der realen Bilder in diesem Lauf (`SCAN_IR2_REFERENCE_DIR` nicht gesetzt).
- **Backend:** Gray8 und Joint mit IR1-Zusatzbits, jeweils drei aktive Abschnitte mit Pausen, CPU-Referenz, aufgezeichnete Kalibrierung, 0,30 mm, Classic. In beiden Läufen `ir2_corrected=0`, `stereo_blocked=0`, `skipped_fusion=0`. Der geometrische Schutz musste also nach der Bitkorrektur nicht zusätzlich verschieben. Jeweils dieselben sechs IR1-Fehler im gesamten Mitschnitt; das ist kein fehlerfreier Stereoempfang.
- **Offen:** unabhängiger Längenvergleich am Referenzkörper, weitere Aufnahmen mit Lücken und Neustarts, IR1-Fehlerursache und sichere Abschaltung. Ein bestandener Replay-Test ersetzt keine Hardwareabnahme.

**Grenzen der Aussage:** Der [Backend-Test](../../crates/scan-backend/src/live/ir2_replay.rs) zählt aktive Paare und liest an Pausen den Fortschritt der Timeline. `flush_final()` übergibt Arbeit nicht blockierend und wartet nicht auf deren Abschluss. Im Gray8-Lauf standen im zweiten Fenster 315 aktiven Paaren 316 Cursor-Schritte gegenüber. Deshalb sind die Fensterwerte keine exakten Integrationsquoten. Für eine solche Abnahme vor dem Auslesen den Abschluss bestätigen oder über Frame-IDs zuordnen. Die älteren Zahlen in §20 sind ein eigener Lauf.

## Was bis zur Fusion gelangt

1. Der experimentelle IR1-Pfad kann die unteren zwei Bits zusätzlich zum Gray8-Bild für die Schwerpunktbestimmung nutzen. Die Vorschau bleibt Gray8. Bei der stationären Kontrolle in §20 sank die mediane zeitliche Streuung von 0,031838 auf 0,031252 px. Das ist keine Verbesserung der Maßhaltigkeit in Millimetern. Unter den dort getesteten Kalibrierungen liefert IR2 den Laserstrahl für die Geometrie, IR1 bestätigt die Zuordnung.
2. Erst nach Zeitpaarung, Linienzuordnung, Triangulation und Registrierung entstehen räumlich zugeordnete Messungen. Fehlende Nutzdaten lassen sich nicht durch höhere Bittiefe ersetzen. Der Joint-Vergleich ändert auch die Auswertung und ist daher kein isolierter 8-/10-Bit-Versuch.
3. Die Offline-Fusion arbeitet mit gespeicherten registrierten Messungen, nicht automatisch mit den ursprünglichen Kamerabytes. Um frühere Zuordnungen zu korrigieren, braucht man die Originalbilder samt Zeitbezug und Kalibrierung und muss die Messungen neu erzeugen. Ein bestehendes Netz neu zu vermaschen reicht nicht.

Weiterlesen: [Linienauswertung](entwicklungsauftrag-raptor-lines-v2.md) · [Fusionsvertrag](fusion-contract-0.12.md) · [Fusionsprüfung](fusion-validation-0.12.md) · [Qualitätsprüfung](scan-finish-quality-0.12.md).
