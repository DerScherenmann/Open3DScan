# 0.12 – Experimentelle Lokalisierungsvarianz einer Laserlinie

`scan_compute::compute::stripes::precision::centroid_variance_px2(profile, noise, background) -> Option<f64>` schätzt die Varianz des Intensitätsschwerpunkts quer zur Linie in **px²**, nicht die Standardabweichung in px oder eine Tiefenunsicherheit in mm². Das Experiment läuft getrennt vom Extraktor. Es verändert weder Peaks noch Filterung, Zuordnung oder Fusion. Der bisherige adaptive Extraktor verwendet andere Gewichte; die Zahl ist keine kalibrierte Unsicherheit seiner Ausgabe.

## Eingaben

- `Profile::Gray8(&[u8])` oder `Profile::Raw10(&[u16])`: zusammenhängendes, festes Fenster mit einer vollständigen Linie, Abstand 1 px, lineare Digitalwerte (DN). Für IR1 vorab je Pixel die synchronen Bits als `(u16::from(gray) << 2) | u16::from(low_pair)` zusammensetzen. Im gepackten Byte stehen die vier Paare vom höchstwertigen zum niedrigstwertigen Paar. Fehlende Bits nicht ergänzen. Ein Peakwert allein genügt nicht.
- `Some(SensorNoise { black_dn, floor_variance_dn2, shot_dn_per_electron, saturation_dn })`: Schwarzpegel K in DN, signalunabhängige Varianz R einschließlich Auslese- und Quantisierungsrauschen in DN², Konversionsfaktor g in DN pro Elektron und erster gesättigter Code. Alle Größen müssen zum Auge, Betriebsmodus, Gain und Codebereich passen. Keine Vorgabewerte. Ein nichtlinear aufbereitetes Profil ohne passendes Modell ist ungeeignet.
- `Some(Background { mean_dn, variance_of_mean_dn2 })`: unabhängiger, räumlich konstanter Hintergrund B inklusive Schwarzpegel und Varianz U seines geschätzten Mittelwerts in DN², nicht die Streuung einzelner Hintergrundpixel. U = 0 setzt einen exakt bekannten Hintergrund voraus.

## Modell und Grenzen

Für Pixelpositionen xᵢ und Messwerte Dᵢ gilt bei unabhängigem Pixelrauschen und Poisson-Statistik der Photoelektronen näherungsweise:

```text
Vᵢ = R + g max(Dᵢ − K, 0)
S  = Σ (Dᵢ − B)
c  = Σ xᵢ (Dᵢ − B) / S
dᵢ = xᵢ − c
Var(c) ≈ [Σ dᵢ² Vᵢ + U (Σ dᵢ)²] / S²
```

Die Ableitungen nach Dᵢ und B sind dᵢ/S und −Σdᵢ/S. Deshalb wird der gemeinsame Hintergrundfehler erst nach dem Summieren quadriert. Hintergrundphotonen tragen weiterhin zum Schrotrauschen bei. Die beobachteten DN ersetzen unbekannte Erwartungswerte. Negative Differenzen zum Hintergrund bleiben im Schwerpunkt erhalten. Kein Glätten, keine Profilanpassung.

`None` bedeutet **unbekannt**: fehlendes Modell oder fehlender Hintergrund, ungültige Parameter, weniger als drei Pixel, Maximum am Rand, S ≤ 0, Schwerpunkt außerhalb, mindestens ein gesättigter oder unzulässiger Code oder keine endliche positive Varianz. Die Sättigungsgrenze darf 255 bzw. 1023 nicht überschreiten. Das betrifft nur die Schätzung, nicht die Messpunktannahme.

Die Linearisierung setzt kleine Störungen relativ zum Gesamtsignal voraus. Sie erfasst weder eine wechselnde Fensterauswahl noch korrelierte Pixel, Speckle, Mehrfachlinien, systematische Lagefehler oder Kalibrierunsicherheit. Vor produktiver Nutzung sind unabhängige Rauschmessungen und Wiederholungsaufnahmen je Modus erforderlich.

## Synthetische Offline-Tests

`cargo test --offline --locked -p scan-compute --lib compute::stripes::precision`

Das symmetrische Profil `[20, 30, 20]` mit K = 2, B = 10, R = 4, g = 0,5 ergibt 0,01625 px². Ein asymmetrisches Profil prüft den gemeinsamen Hintergrundterm. Die 10-Bit-Probe prüft gleiche Varianz bei konsistenter Einheitenskalierung und die Wirkung eines einzelnen unteren Bits. Weitere Fälle prüfen Sättigung, ungültige Codes, fehlendes Signal und fehlende oder unplausible Parameter. Alle Zahlen sind Testdaten, keine Raptor-Kalibrierung. Keine Hardware- oder Replay-Validierung.

## Empirische Wiederholbarkeit der Linienzentren, nicht des Rauschmodells

`SCAN_STATIONARY_RAW=<capture-1941641-121180466798.raptor-raw> SCAN_STATIONARY_CONSECUTIVE=1 cargo test --release --offline --locked -p scan-cli --bin scan-cli stationary_precision_comparison -- --ignored --nocapture` (ohne CBR1_AB_DIR). Ohne SCAN_STATIONARY_CONSECUTIVE jedes zehnte Paar. Beide Auswertungen beginnen bei Paar 100 und verwenden 240 Paare; die Zeitfenster überlappen und sind nicht unabhängige Wiederholungen. PTS-Schritte min/median/max 20004/20005/20007 bzw. 200049/200050/200053, kein Beleg für die absolute Belichtungszeit.

Je physischer Kamera, Laser-ID und Bildzeile eindeutige Joint10-Stützen, Mehrfachnutzung derselben Stütze nur einmal. Nur für diese Diagnose mindestens 105 eindeutige Treffer in jeder Hälfte (120 Stichproben). Im zweiten Abschnitt pro Spur `sqrt(mean((u[t+k]−u[t])²)/2)` bei exakt k Abtastschritten, keine Überbrückung durch Umnummerierung. Median über Spuren in px:

| Schrittweite / Kamera | Spuren | k=1 | 2 | 5 | 10 | 20 | 60 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1 IR1 | 503 | 0,03550 | 0,03461 | 0,03521 | 0,03509 | 0,03508 | 0,03495 |
| 1 IR2 | 436 | 0,04656 | 0,04702 | 0,04700 | 0,04659 | 0,04633 | 0,04764 |
| 10 IR1 | 496 | 0,03527 | 0,03538 | 0,03521 | 0,03572 | 0,03542 | 0,03548 |
| 10 IR2 | 431 | 0,04768 | 0,04782 | 0,04859 | 0,04669 | 0,04772 | 0,04835 |

Direkte Folge: 939/1188 Spuren, 148 mehrdeutige Schlüssel pro Bild aufsummiert, 96952 Mehrfachnutzungen. Keine starke Zunahme im Median; kein Nachweis unabhängiger Einzelmessungen. Verschiedene Stützen je Auge, Speckle, Bewegung, stabile systematische Fehler und Auswahl durch Matching begrenzen die Aussage. Keine kalibrierten Sensor-Sigmas oder Fusionsgewichte daraus ableiten.

Separate Z-Prüfung mit identischen gültigen Zeilen je Laser und Verfahren, 433/562 Gruppen, 103466 Beobachtungen über beide Hälften. Median der Stichprobenstandardabweichungen der zweiten Hälfte in mm: Legacy 0,037595, Joint8 0,021798, Joint10 0,021437. Joint10 besser als Legacy in 429, besser als Joint8 in 334 Gruppen. Median der absoluten Mittelwertänderung Joint8 0,001882 vs. Joint10 0,001955 mm. Gesamtpunkte vor Vergleich 113415/113415/113352; 10 mehrdeutige und 838 unvollständige Zeilenvergleiche. Kein Beleg für bessere Vollständigkeit oder absolute Maßhaltigkeit; keine Standardumschaltung.

### 8→10 Bit: Primärpeaks statt bloßer Punktsalden

Gleicher Aufruf wie oben. `BITS_STAGE` benennt die Stufe auf der ablehnenden Seite und die Linie auf der annehmenden Seite. `BITS_ROW` zählt nach Laser-ID und IR2-Bildzeile, nicht nach Weltkoordinate. Identische Eingabereihenfolge der unveränderten IR2-Peaks vor/nach der IR1-Verfeinerung, derselbe Joint-Pfad und dieselbe aufgezeichnete Kalibrierung. Bilanz je Lauf automatisch gegen die Punktzahlen geprüft.

| Stufe | direkt entfällt | direkt neu | jedes zehnte entfällt | jedes zehnte neu |
|---|---:|---:|---:|---:|
| Stereo-Residuum | 268 | 251 | 247 | 283 |
| Mehrdeutigkeit | 15 | 9 | 9 | 12 |
| Mehrfachbelegung | 3 | 1 | 1 | 3 |
| Kontinuität | 168 | 130 | 115 | 129 |
| Gesamt | 454 | 391 | 372 | 427 |

Direkte Folge: 112961 beidseits akzeptierte Primärpeaks, 845 Annahmewechsel, netto −63. Kein Linienwechsel unter beidseits akzeptierten Peaks in beiden Läufen; identische sekundäre Stützen sind damit nicht bewiesen. Von 139 betroffenen Kombinationen aus Linie und Zeile zeigen 89 beide Richtungen, 28 nur Verluste (maximal sieben), 22 nur Gewinne. Beispiele: Linie 2 Zeile 232 mit 17/18, Linie 5 Zeile 184 mit 20/9 (entfallen/neu). Linien 5 und 6 zusammen 204/178 bzw. 73/50. Im längeren Zeitfenster netto +55, auf Linie 5 allein 161/203. Keine Aussage über dauerhafte Löcher im Bauteil.

Die Kontinuitätsprüfung erklärt als letzte Ablehnungsstufe netto 38 der 63 Punkte. Sie liegt vor dem gemeinsamen geometrischen Fit, aber hinter der Stereo-Zuordnung: Eine geänderte Korrespondenz kann Nachbarpunkte aus einer zusammenhängenden Gruppe lösen. Deshalb nicht als unabhängige Fehlerursache zählen. Keine Lockerung von Kriterien. Nächste Gegenprobe: ursprüngliche Korrespondenzen und 8-Bit-Annahme festhalten, nur die tatsächlich verwendeten IR1-Stützen für den gemeinsamen Fit verfeinern und gegen freie Neuzuordnung prüfen.

## Gegenprobe: feste 8-Bit-Zuordnung und 10-Bit-Fit

`joint_fixed_secondary` verwendet die nachgeschärften IR1-Spalten nur für die gemeinsame Geometrie, nicht für die Wahl der Stützen, Zuordnung oder Kontinuität. Bei zwei Stützen bleiben die Interpolationsgewichte gleich. Ohne belastbaren Fit bleibt der Legacy-Punkt. Die Offline-Probe `stationary_precision_comparison` prüft Anzahl, Reihenfolge nach Linie/Zeile und endliche Koordinaten. Kein neuer Live-Standard.

Dieselbe stationäre RAW, je 240 Paare, je mindestens 105 eindeutige Beobachtungen pro Hälfte und Linie/Zeile. Median der Z-Standardabweichungen der zweiten Hälfte in mm:

| Abstand in Frames | Punkte 8 Bit / fest | XYZ verändert ggü. Joint 8 | Gruppen | Legacy | Joint 8 | Joint 10 fest | besser als Joint 8 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 113415 / 113415 | 113046 | 435 | 0,037595 | 0,021867 | 0,021546 | 336 |
| 10 | 113385 / 113385 | 112965 | 431 | 0,037237 | 0,022054 | 0,021905 | 323 |

Median der absoluten Mittelwertverschiebung zwischen Hälften bei Joint 8 → fest: direkt 0,001893 → 0,001960 mm (schlechter), Abstand 10 dagegen 0,003115 → 0,003092 mm. Median des RMS gegen den frühen Mittelwert 0,021973 → 0,021784 bzw. 0,022473 → 0,022248 mm. Die freie Zuordnung kann andere Gruppen enthalten; keine Rangfolge aus ungepaarten Medianen. Die beiden Fenster überlappen und sind keine unabhängigen Wiederholungen. Weder absolute Maßhaltigkeit noch Kalibrierfreigabe ableiten. Vor einer Übernahme gleiche unabhängige Referenzgeometrie über mehrere Entfernungen und Linien prüfen.

## Direkter Vergleich der Stützpunkte, fest gegen frei

`stationary_precision_comparison`, Ausgabe `SUPPORT`: Schlüssel pro Frame ist der IR2-Primärpeak (Rohzeile, exaktes Spaltenbitmuster), nicht nur Linie/Zeile. Beide IR1-Stützen werden über den ursprünglichen Peakindex auf die verfeinerte Spalte abgebildet und in Reihenfolge samt Zeile verglichen. Getrennte Bilanz aller Punkte; keine Entfernung aus der Rekonstruktion.

| Frameabstand | gemeinsam | nur fest | nur frei | identische Stützen und XYZ | andere Stützen und anderes XYZ |
|---|---:|---:|---:|---:|---:|
| 1 | 112961 | 454 | 391 | 112961 | 0 |
| 10 | 113013 | 372 | 427 | 113012 | 1 |

Keine Ebenenwechsel, keine XYZ-Unterschiede bei identischen Stützen. Im direkten Fenster erklärt die Auswahl der Beobachtungen den Unterschied der Gesamtstatistiken vollständig. Keine Evidenz für einen besseren Fit durch erneutes Matching auf denselben Stützen. Die exklusive Menge beider Varianten benötigt eine separate Referenzprüfung; weder Vereinigung noch pauschales Verwerfen ist damit gerechtfertigt. Aussage beschränkt auf diese statische Aufnahme und Kalibrierung.
