# Entwicklungsauftrag: Raptor Gen 1 – Lines V2

## Befund und Grenzen

Siehe [REA-Befunde und Kamerarollen](raptor-camera-roles-0.12.md) und [Transport](../protocol/orbbec-rle-frame.md). Ergänzende statische Prüfung der Argumentbindungen mit REA und lokalen Querverweisen: `checkVerticalPoints` (18 Argumente) verbindet Linienkarten und Indizes, Ebenen, Kandidaten, Geradheit beider Ansichten, XYZ und Punktinformation sowie beide Linientiefen und vier Skalare. `DepthToMask` bindet zwei Masken und zwei Linientiefen sowie vier Skalare; `refreshReorgPoints3d` (12) bindet XYZ, reorganisierte Karte, Information, beide Linientiefen, Punktzahl und sechs Skalare. Das spricht für eine Prüfung von Zuordnungen vor der Fusion, nicht bloß für Glättung. Bindungen beweisen weder die Zugriffsrichtung noch Formeln, Schwellen oder die tatsächlich gewählte Gen1-Laufzeitroute. Keine Übernahme von Herstellercode.

## Umsetzung in Reihenfolge

1. Linux-Direktempfang wiederverwenden: Raptor, sieben Linien, 1920 × 1200 bei 50 Hz, gleiches PTS, IR1-RLE mit unteren Bits und IR2-JPEG mit Blockübertrag. Defekte Paare melden statt Bildverschiebung. Kühlung, Abschaltung und RAW unverändert schützen.
2. IR1 vor Kameratausch und Spiegelung mit 10 Bit verfeinern. Gebundene Kalibrierung, Verzerrung, Laserflächen, Markerbegrenzungen und Temperaturzustand respektieren. Keine Flash-Schreibvorgänge.
3. Eigener Algorithmus: eindeutige Stereotreffer als feste Stützstellen verwenden. Mehrdeutige gemessene Peaks gegen den Verlauf derselben Laserlinie in beiden Bildern und die Tiefe prüfen. Keine rekursiven Stützstellen, Doppelbelegung, erfundenen XYZ oder nachträgliche Glättung. Gemeinsame geometrische Verfeinerung beider Ansichten.
4. Ersatz statt zweiter Pipeline: `experimental-ir1-bulk`, `ODS_RAPTOR_IR_TEST=BULK`, `ODS_RAPTOR_PRECISION=LINES`. RAW-Kennung `laser_geometry=lines-v2`; Replay durch Aufzeichnung bestimmt, alte Daten nicht umdeuten. Bis zur Abnahme nur explizite Auswahl.

## Implementierte Entscheidungsregel im Messkern

`scan-cal/src/triangulate/recovery.rs` ergänzt nur beim ersten Vergleich mehrdeutige Zuordnungen mit höchstens 0,9 px Restfehler. Vor der gemeinsamen Verfeinerung bleiben die eindeutigen, nach Kontinuitätsprüfung vorhandenen Punkte fest. Die nächstgelegenen Stützstellen müssen dieselbe Laserlinie, verschiedene eindeutige Zeilen und eine zweite Bildbeobachtung haben. Höchstens sechs Primärzeilen pro Seite, insgesamt zwölf Sekundärzeilen, streng geordnete Projektion. Die Spalten dürfen je Bild höchstens 0,5 px vom lokalen Verlauf abweichen. Tiefenspanne der Stützen höchstens 2 mm, beide unabhängigen Strahl-Flächen-Schnitte jeweils höchstens 0,25 mm vom erwarteten Verlauf. Diese Entwicklungsgrenzen sind **keine Genauigkeitsangaben**. Interpolation dient ausschließlich der Entscheidung, nicht als ausgegebener Messwert.

Bei mehreren gestützten Kandidaten je Primärpeak, mehrfach beanspruchter Linie/Zeile oder belegtem Sekundärschlüssel wird kein Zusatzpunkt ausgegeben. Der Schlüssel bezeichnet bei Zwischenzeilen den näheren Stützpeak, nicht das vollständige Intervall. Auflösung kleiner Stufen unterhalb der Grenzen und Wiederverwendung des anderen Intervallendes bleiben gesondert zu prüfen.

## Erster Offlinevergleich (Release)

`scan-cli process --compare-lines <INPUT.raptor-raw> [PAIRS]` auf `capture-2141426-128730320251.raptor-raw`, ohne Paarlimit: 834 identische Stereopaare, keine Dekodierfehler, zwei ungepaarte Einzelbilder. Ursache der ungepaarten Bilder offen.

| Verfahren | Punkte vor Fusion | Rekonstruktion ms/Paar |
| --- | ---: | ---: |
| Bisher | 459.666 | 6,249 |
| Joint V1 | 459.639 | 6,822 |
| Lines V2 | 460.360 | 6,848 |

Netto +694 Punkte gegenüber bisher. Die Laufzeit umfasst nicht die gesamte Live-Kette. Keine geometrische Referenz in diesem Vergleich, daher keine Freigabe als Standard.

## Geometrischer Vergleich vor der Fusion

`--compare-lines` vergleicht pro Bild eindeutige (Laserindex, Primärzeile)-Treffer. Gleiche Zeile ist keine Garantie für identischen Peak. Bei mehrfach besetzten Joint- oder Lines-Feldern keine Zuordnung nach Listenreihenfolge. Kamera-Z, mm; P95 der Beträge nach nächstem Rang. Bewegung zwischen Bildern ist hier irrelevant.

| Laser ab 0 | zusätzliche Treffer ggü. Joint | Paare mit Alt | Median ΔZ Lines − Alt | P95 Betrag |
|---|---:|---:|---:|---:|
| 0 | 22 | 33789 | -0.110140 | 0.373640 |
| 1 | 47 | 49214 | -0.112218 | 0.341776 |
| 2 | 53 | 78900 | -0.116166 | 0.371259 |
| 3 | 250 | 88964 | -0.088549 | 0.416853 |
| 4 | 159 | 92931 | -0.065743 | 0.442696 |
| 5 | 137 | 71804 | -0.041600 | 0.492746 |
| 6 | 53 | 41102 | -0.017921 | 0.492402 |

Keine verlorenen oder verschobenen eindeutigen Joint-Treffer. Die Z-Differenzen zur Altversion sind keine Fehler gegen ein Sollmaß.

Stationäre Kontrolle: `stationary_precision_comparison` wie im Kamerarollen-Dokument, RAW 1941641-121180466798. 240 Stichproben, ohne Masken, 135–520 mm. Alle Joint-Punkte blieben exakt erhalten. Erste 120: je Zeile und Laser oberer Median aus mindestens zehn eindeutigen Joint-Z-Werten. Letzte 120: Abweichung davon, getrennt nach zusätzlich oder bereits bei Joint vorhanden. Gleiche Zeile, unterschiedliche Frames, keine unabhängige Referenz.

| Index/Zeile | Zusatz n | Zusatz RMS mm | Kontroll-n | Kontroll-RMS mm |
|---|---:|---:|---:|---:|
| 4/96 | 74 | 0,022819 | 38 | 0,020878 |
| 6/144 | 3 | 0,181495 | 115 | 0,093475 |

Die Zusatztreffer konzentrieren sich auf zwei Zeilen. Auf 6/144 ist bereits der Kontrollverlauf instabil. Vor Verfahrensänderung die jeweiligen Peak-Identitäten und Bildprofile prüfen. Keine zeilenspezifische Korrektur aus diesen Daten ableiten.

## Profile V3 – native Kontrastmessung im IR1-Profil

REA 7.2.0, `lib_orbbec_scan.dll`, Dateifenster (Offset/Länge dezimal):
76469850/1700 enthält getrennte Subpixel- und Kontrastpuffer sowie Ableitungsnamen;
76477600/1700 nennt `contrastKernel`, `detectLinesKernel`, `interpoLinesKernel`,
`undistortK3Kernel` und `undistortPolyKernel`. Keine Aussage über die aktive
Gen1-Route, Reihenfolge oder exakte Schwerpunktformel. Eigenständiges Verfahren:

- `experimental-ir1-bulk`, `ODS_RAPTOR_IR_TEST=BULK`, `ODS_RAPTOR_PRECISION=PROFILE`,
  RAW `laser_geometry=profile-v3`. Lines V2 und Joint V1 bleiben separat reproduzierbar.
- Detektor und Vorschau weiter Gray8. Vor Kameratausch pro vertikalem IR1-Treffer
  native DN = 4 × Gray8 + Low2, auch für den Hintergrund. Je Seite Minimum
  bei Abstand 5/9/13, dann Maximum beider Seiten. Profil einschließlich je eines
  Randpixels; für Randpixel Hintergrund des nächstliegenden Kernpixels.
- Schwerpunkt aus positivem Überschuss: Einzelpixel gegen Hintergrund, breitere
  Treffer gegen max(Hintergrund + 4 × Offset, 4 × Minimum) minus 4 native DN.
  Ohne Masse bleibt das Zentrum erhalten. Kein neuer Punktfilter. Kein simuliertes
  10-Bit-IR2. Danach Lines-V2-Zuordnung und gemeinsame Verfeinerung.

`stationary_precision_comparison`, RAW 1941641-121180466798: feste Korrespondenzen,
240 Bilder alle zehn Paare ab Paar 100 bzw. 105 (`SCAN_STATIONARY_INTERLEAVED=1`).
Mindestens 105 eindeutige Beobachtungen je Hälfte und Gruppe (Laser, Zeile).
RMS der Gruppen-RMSE für späte Z gegen jeweiligen frühen Mittelwert, mm:

| Start | Gruppen | Joint 8 Bit | bisheriges 10 Bit | Profile V3 | besser als bisheriges 10 Bit |
|---|---:|---:|---:|---:|---:|
| 100 | 431 | 0,031008 | 0,030708 | 0,030481 | 299 |
| 105 | 432 | 0,029822 | 0,029419 | 0,029135 | 297 |

Volle Randgewichte ohne Kontrastschwelle für breite Treffer verworfen (0,032074 mm
ab Paar 100). Index 2 in beiden Durchläufen geringfügig schlechter, 3–6 besser,
0/1 nicht ausreichend besetzt. Zwei disjunkte Bildmengen derselben Szene, kein
absoluter Genauigkeitsnachweis, keine Prüfung der freien Zuordnung damit.

`--compare-lines`, RAW 2141426-128730320251: 834 Paare, zwei Einzelbilder übrig,
Lines V2 460360 Punkte / 6,385 ms, Profil 460472 / 6,438 ms pro Paar (Release,
freie Zuordnung, vor Fusion). Die zeilenweise CLI-Geometrietabelle bleibt auf
Lines V2 bezogen. Hardware-Dauerlauf und unabhängige Maßprüfung stehen aus.

## Stativ – Live-Vergleich am Raptor FW 1.5.9

Einmalige kurze Stop-Prüfung mit 75 Paaren: Betreiber bestätigte das Erlöschen. Danach zwei getrennte WorkerBackend-Läufe, BULK 1920×1200, Full RAW, sieben Linien. Bei beiden Readback 3/152/151=0, 62=2, Ready nach 84 ms (kein optischer Zeitmesswert). Stämme `capture-267353-13183172936` (LINES) und `capture-270055-13292828755` (PROFILE), gleiche Reihenfolge unten. Kein Projekt-Save.

| Modus | RAW-Paare gleicher PTS | Derived | mit Pose | ab 350 ms nach Resume mit Pose | größter Abstand ab 350 ms |
|---|---:|---:|---:|---:|---:|
| Lines V2, 12 s | 602 | 596 | 589 | 582 | 20,267 ms |
| Profile V3, 60 s | 3002 | 2996 | 2989 | 2982 | 20,155 ms |

Jeweils vollständige PTS-Übereinstimmung, keine gemeldeten IR-Sequenzverluste, ab 350 ms 49,986 Hz zwischen erster und letzter registrierter Paarzeit. Je zwei Frames ohne Pose und ein Paar ohne Derived vor Resume. Danach je fünf ohne Pose und fünf ohne Derived: LINES IR1 17–21, PROFILE 16–20 ohne Derived. Größte Posenlücke 140,066/140,081 ms. Ursache offen, kein USB-Sequenzverlust. Fusion-Skip-Zähler bei Stichproben null, keine Journal-Einzelprüfung. RAW sauber geschlossen, Derived-Referenzen passend. Je zwei IMU-Zeitlücken. Gesamturteil FAIL / INCOMPLETE wegen fehlendem RGB.

`stationary_precision_comparison` wie oben, je 240 Bilder, Start 100. Feste Korrespondenzen, gepaarte Varianten auf demselben RAW, nicht zwei ungleiche Live-Läufe gegeneinander. Bisherige 10 Bit → Profile V3 in mm: LINES-RAW fortlaufend (`SCAN_STATIONARY_CONSECUTIVE=1`) 0,053022 → 0,052045; PROFILE-RAW fortlaufend 0,053975 → 0,053145 und jedes zehnte Paar 0,054236 → 0,053493. In allen drei Stichproben niedrigerer Gruppen-RMS je Blatt 0–6, aber nicht je Gruppe. Anders als in der früheren Szene ist auch Blatt 2 besser. Keine absolute Referenz, kein Nachweis geometrischer Genauigkeit oder vollständiger Fusion.

## Abnahme

Synthetische Mehrdeutigkeit, Tiefensprung, fehlende Stützung, konkurrierende Treffer, defekte Eingaben testen. Identische RAW-Paare mit bisheriger, Joint- und neuer Variante vergleichen. Punktzahl und Laufzeit getrennt von Genauigkeit ausweisen. Vor Standardumschaltung: Dauerlauf mit PTS-, Decode-, Tracking-, Journal- und Fusionsbilanz; unabhängiger Prüfkörper mit dokumentierter Messunsicherheit, identischer starrer Ausrichtung ohne Skalierung, RMS/P95 je Linie, Abdeckung innerhalb fester Toleranz, Stufenhöhe und Kantenbreite über mehrere Lagen und Temperaturen. Keine Freigabe allein wegen mehr Punkten oder kleinerer Streuung.
