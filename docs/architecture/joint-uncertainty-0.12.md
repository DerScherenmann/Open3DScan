# Joint-Punktunsicherheit 0.12 – Offline-Experiment

`scan_cal::triangulate::uncertainty::propagate(&cal, &plane, row, [u1, u2, v2], variances) -> Option<JointUncertainty>` untersucht eine feste Zuordnung. Eingabe sind die effektiven Bildkoordinaten nach Kameratausch und horizontaler Abbildung, vor Entzerrung, nicht die Reprojektionen des Fits. `row` ist die feste IR1-Scanzeile. Benötigt werden die ursprüngliche Zuordnung, das gewählte Laserblatt und eine gültige Kalibrierung. Aus einem exportierten XYZ-Punkt oder `match_error_px` lässt sich das Budget nicht rekonstruieren.

## Eingaben und Modell

`IndependentVariances` verlangt eine **explizite Annahme**: Die drei Pixelgrößen sind untereinander unkorreliert, ebenso die Quellen Pixel, Pose und Kalibrierung. Keine Defaults.

- `pixels_px2: [f64; 3]`: gemessene Varianzen von `[u1, u2, v2]` in px². Fehlen sie, nicht aufrufen. Im Matcher ist `v2` eine Projektion des primären Treffers, `u2` ggf. an dieser Zeile interpoliert. Dadurch können Korrelationen entstehen. Ohne begründete Diagonalnäherung ist das Modell dafür **nicht** geeignet. Keine automatische Ableitung aus Rohpeaks oder Fitfehlern.
- `pose_mm2`, `calibration_mm2`: je `Option<[f64; 3]>`, bereits für diesen Punkt auf IR1-XYZ fortgepflanzte Varianzen in mm². Keine Winkel, Parameterkovarianzen oder Standardabweichungen. `None` heißt unbekannt; explizite Nullen erfordern eine Begründung.

`fit` verwendet wie der Matcher den IR1-Entzerrungs-LUT, den Schnitt mit dem ggf. gekrümmten Laserblatt und `joint::refine`. Sechs weitere Fits liefern zentrale Differenzen J in mm/px (Schritt 0,0001 px, kein Rauschwert). Für Achse k gilt:

- `pixel_variance_mm2[k] = Σᵢ J[k,i]² pixels_px2[i]`.
- `total_sigma_mm[k] = sqrt(pixel_variance_mm2[k] + pose_mm2[k] + calibration_mm2[k])`. Fehlt mindestens ein Zusatzbeitrag, bleibt `total_sigma_mm` insgesamt `None`, der Pixelanteil bleibt verfügbar.

Negative oder nicht endliche Varianzen, Überlauf, Koordinaten außerhalb des Bildes sowie fehlgeschlagene Fits einschließlich Differenzschritten liefern außen `None`. Kein Rückfall auf Legacy. Keine erneute Zuordnung, Masken-, Tiefenbereichs- oder Streifenprüfung. Nur lokale Linearisierung: Wechsel der Lösung, robuste Gewichte, Grenzwerte und große Fehler können die Näherung entwerten. Keine XYZ-Kreuzkovarianzen, kein radialer Fehler, keine Aussage über systematische Abweichung oder absolute Messgenauigkeit. Keine Änderung des Live- oder Fusionspfads.

## Synthetische Validierung

`cargo test --offline -p scan-cal triangulate::uncertainty`

- Symmetrische Kameras mit f = 100 px, Basis 20 mm, Hauptspalten 64/72, Blatt X = 10 mm und Beobachtungen 69,1/67,1 auf der Hauptzeile: Z = 2000/(u1 − u2 + 8) = 200 mm. Die Ableitungen sind −20/+20 mm/px; bei 0,01/0,04 px² folgt 20 mm² Tiefenvarianz. Die zweite Zeile hat hier lokal keinen Tiefeneinfluss. Mit Pose [9,0,1] und Kalibrierung [0,16,4] mm² folgt σ = [3,4,5] mm. Alle Werte sind ausschließlich Testdaten.
- Bei verzerrtem IR1 und gekrümmtem Blatt stimmt der nominelle Fit exakt mit dem bestehenden Joint-Matcher überein.
- Tests prüfen fehlende Beiträge separat und gemeinsam, ungültige Zahlen, Überlauf, Bildgrenzen, fehlende Parallaxe und einen ausfallenden Differenzschritt. Keine Hardwarevalidierung.

## Gekoppelte Bildkoordinaten

`JointModel::new(&cal)` hält die Entzerrungstabelle für die gesamte Serie.
`from_sources` erhält pro unabhängiger Fehlerquelle einen Vektor s mit den
vorzeichenbehafteten Änderungen von (u1,u2,v2) in px pro Standardabweichung.
Damit gilt C = Σ s sᵀ und je Achse k die Varianz Σ (J[k] · s)². Dieselbe
Ursache darf nicht zusätzlich als unabhängige Zeilenvarianz gezählt werden.
Eine leere Liste liefert kein Ergebnis. Das Verfahren bestimmt die Kopplung
nicht selbst. Insbesondere fehlen im Livepfad die kalibrierten Quellen für
den tatsächlichen Extraktor, die Projektion und Interpolation.

Synthetische Kontrolle im symmetrischen Fall oben: Gemeinsame Verschiebung
(+0,1; +0,1; 0) hebt sich in der Tiefe auf. Gegenläufige Verschiebung
(+0,1; −0,1; 0) ergibt 16 mm². Die bisherige Diagonalrechnung bleibt als
Spezialfall erhalten. Keine Aussage über die reale Genauigkeit des Geräts.
