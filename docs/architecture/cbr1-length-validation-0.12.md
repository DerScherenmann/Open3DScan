# CBR1 – Längenprüfung über alle neun Posen

[ISO 10360-13:2021](https://www.iso.org/standard/74957.html) beschreibt Abnahme und Wiederholungsprüfung optischer 3D-Koordinatenmesssysteme. Die folgende interne Prüfung ist keine Normprüfung. Sie verwendet die QR-Sollkoordinaten derselben Platte, keinen unabhängigen rückführbaren Prüfkörper. Keine Konformitäts- oder Unsicherheitsaussage.

`scan_cal::calibrate_solve::validate_cbr1_lengths` trainiert pro Durchgang ohne die zu prüfende Pose. Identische Punktpaare für Werk und Kandidat; ungültige Zuordnungen oder Triangulationen brechen die Prüfung ab. Direkte euklidische 3D-Länge minus QR-Länge, kein nachträglicher Maßstabsfit. Punktpaare teilen Messpunkte und sind statistisch abhängig. Getrennte Posen sind nicht zwingend unabhängige Plattenstellungen. Kein Schreiben oder Aktivieren eines Profils.

Reproduktion: `SCAN_CBR1_ARCHIVE=<Verzeichnis> cargo test --release --offline --locked -p scan-backend --lib private_cbr1_lengths -- --ignored --nocapture`. Privater Satz `cbr1-1797981667558789577-219072`, neun archivierte Stereopaare. Wiederherstellung über den vorhandenen Kalibrierpfad, nicht die experimentelle Joint-10-Bit-Rekonstruktion. RMS über alle Paare bzw. Lasersamples gewichtet nach deren Anzahl.

| Modell | 3331 Längen RMS mm | größter Betrag mm | Laser-Tiefe RMS mm | Lasersamples |
|---|---:|---:|---:|---:|
| Werk | 0,08511 | 0,50067 | 0,34942 | 14794 |
| Nur Laser | 0,08511 | 0,50067 | 0,27374 | 14794 |
| Stereo und Laser | 0,06760 | 0,53110 | 0,26638 | 14781 |

Die Stereoänderung verbessert acht von neun Längen-RMS-Werten. Pose 2 verschlechtert sich von 0,0393 auf 0,0401 mm; Pose 5 verbleibt bei 0,0986 mm und Laser-Tiefe 0,4592 mm. Der maximale Betrag steigt. Laserzahlen sind wegen abweichender Stichproben kein gepaarter Nachweis. Vor Freigabe Maximalabweichung lokalisieren, identische Laserbeobachtungen vergleichen und separaten Referenzkörper prüfen. Kein Ersatz der bestehenden Freigabegrenzen. Kein Nachweis der Genauigkeit eines fertigen Meshs.

## Gepaarte Laserbeobachtungen

Pro zurückgehaltener Pose bleibt der ursprüngliche Beobachtungsindex erhalten. Fehlende Tiefenfehler sind `None`, nicht null Millimeter. Die Verfügbarkeitsmaske (Werk 1, nur Laser 2, Stereo und Laser 4) ergibt 14781 Fälle mit Maske 7 und 13 mit Maske 3. Warum das Stereomodell diese 13 Fälle nicht auswertet, ist noch offen. Nur Maske 7 geht in den folgenden Vergleich ein. Tiefen-RMS in mm, Laserindex ab 0:

| Index | Anzahl | Werk | Nur Laser | Stereo und Laser |
|---|---:|---:|---:|---:|
| 0 | 2139 | 0,527271 | 0,332555 | 0,330639 |
| 1 | 2357 | 0,398664 | 0,256293 | 0,250939 |
| 2 | 2233 | 0,279883 | 0,182192 | 0,173604 |
| 3 | 2186 | 0,223236 | 0,177826 | 0,162353 |
| 4 | 1957 | 0,246786 | 0,257767 | 0,246068 |
| 5 | 2233 | 0,299946 | 0,330719 | 0,317526 |
| 6 | 1676 | 0,371491 | 0,344477 | 0,343755 |
| Gesamt | 14781 | 0,349405 | 0,273762 | 0,266383 |

Insgesamt sinkt der Tiefen-RMS gegenüber Werk um 23,76 %, bei Index 5 steigt er um 5,86 %. Die Plattenpose hängt vom Kameramodell ab. Der Vergleich prüft daher die interne Konsistenz und ist keine unabhängige Abnahme.

Die größte absolute Längenabweichung liegt bei beiden Kameramodellen in Aufnahme 6 (Zählung ab 1), CBR1-Punkte 33 und 35 (ab 0), Soll 60,07124 mm. Werk misst +0,50067 mm zu lang, Stereo +0,53110 mm. Das ist nicht die Aufnahme mit dem höchsten Längen-RMS. Vor einer Freigabe die Einzelpunkte und die sechste Laserlinie getrennt untersuchen.

## Einzelpunkte und Laserlinie 6 nach Position

`endpoint_rms` prüft die übrigen Strecken ohne das untersuchte Paar. In Position 6 ergibt sich für Werk → Stereo folgender Längen-RMS in mm: nur Punkt 33 (28 Strecken) 0,18217 → 0,18383; nur Punkt 35 (28) 0,18210 → 0,19928; weder noch (378) 0,08818 → 0,06510. In den anderen Positionen mit beiden Punkten (3, 5, 7, 9) verbessern sich beide Gruppen. Die Strecken teilen Endpunkte; sie sind keine unabhängigen Wiederholungen. Kein Grund für einen generellen Ausschluss der Punkte.

Laserindex 5, gepaarter Tiefen-RMS in mm:

| Position | n | Werk | Nur Laser | Stereo und Laser |
|---|---:|---:|---:|---:|
| 1 | 132 | 0,31049 | 0,30363 | 0,30353 |
| 2 | 269 | 0,22817 | 0,23020 | 0,23033 |
| 3 | 235 | 0,11864 | 0,15796 | 0,14093 |
| 4 | 339 | 0,21364 | 0,27279 | 0,24083 |
| 5 | 147 | 0,54119 | 0,58101 | 0,55658 |
| 6 | 450 | 0,45137 | 0,51523 | 0,49478 |
| 7 | 260 | 0,14348 | 0,13715 | 0,13551 |
| 8 | 228 | 0,17344 | 0,13477 | 0,14927 |
| 9 | 173 | 0,22090 | 0,22306 | 0,22577 |

Position 6 trägt 76,25 % zum Nettoanstieg der Fehlerquadratsumme bei (je Position n × (RMS² Stereo und Laser − RMS² Werk), einschließlich negativer Beiträge). Position 5 hat den höchsten absoluten RMS. Auch ohne geänderte Stereoextrinsik verschlechtert sich Linie 6 an Position 6. Die Ursache ist damit nicht allein eine Änderung der Stereoextrinsik. Ein kausaler Zusammenhang mit der Punktlokalisierung ist nicht belegt. Keine Änderungen an Messdaten oder Aktivierung.

## Optische Gegenprobe: radialer Halbkontrast (nur Test)

Den obigen Archivtest einmal ohne und einmal mit `SCAN_CBR1_EDGE_TEST=1` starten. Eingabe: dieselben neun dekodierten 8-Bit-Stereopaare, identische Punkt-IDs, unveränderte Laserbeobachtungen. Die Alternative sucht auf 64 Richtungen zwischen 0,4 und 1,6 flächengleichen Radien den halben lokalen Kontrast per bilinearer Abtastung und zwölf Bisektionen. Acht Zentrierungsdurchläufe. Bei fehlender Bildabdeckung oder weniger als 10 DN Kontrast in einer Richtung bleibt der Originalschwerpunkt erhalten (73 von 486 Kamerabeobachtungen; 413 neu lokalisiert). Kein Punkt entfernt. Ein einzelner monotoner Rand pro Strahl ist nicht garantiert. Perspektivische Exzentrizität ist nicht korrigiert.

Position 6, Punkte 33/35: Spitzenwert in allen vier Ausschnitten 255 DN. Anteil ≥252 DN im erkannten Punkt auf Rohkamera 0: 19,26/20,56 %, Rohkamera 1: 17,60/18,41 %. Kamera 0 zweimal Rückfall; auf Kamera 1 ändern sich die horizontalen Zentren um −1,19/+1,26 px. Die Sättigung ist beobachtet, ihre Kausalität nicht belegt.

| 3331 Strecken, mm | RMS Werk | RMS Stereo | Max. Betrag Werk | Max. Betrag Stereo |
|---|---:|---:|---:|---:|
| Schwerpunkt | 0,08511 | 0,06760 | 0,50067 | 0,53110 |
| Radial mit Rückfall | 0,09128 | 0,08122 | 0,82989 | 0,79046 |

Paar 33/35 in Position 6 mit Stereo: +0,53110 → +0,56772 mm. Alternative nicht übernehmen. Die Laserstichproben unterscheiden sich zwischen den Läufen; kein direkter Vergleich ihrer Tiefen-RMS. Kein Test des 10-Bit-Pfads.

## Perspektive und Verfügbarkeit der 10-Bit-Daten

`SCAN_CBR1_DISK_TEST=1` statt `SCAN_CBR1_EDGE_TEST` beim Archivtest. Aus der ursprünglichen Plattenpose und der Werksgeometrie je Kamera 256 Randpunkte eines 5-mm-Kreises einschließlich Verzeichnung projizieren. Differenz aus Flächenschwerpunkt des Bildpolygons und projiziertem Kreismittelpunkt vom gemessenen Schwerpunkt abziehen. Kein Ersatz durch die Sollposition. Annahme gleichmäßiger Helligkeit; keine Korrektur von Reflexen oder Sättigung. Synthetische Prüfung gegen analytische Ellipsenextrema, beide Neigungen, frontale und degenerierte Fälle.

Größter modellierter Versatz 0,07745 px in Position 6. Bei identischen 3331 Strecken steigt der Werks-RMS von 0,085109 auf 0,088138 mm. Stereo-RMS 0,067596 → 0,067593 mm, maximaler Betrag 0,531104 → 0,531410 mm (33/35, Position 6). Keine belastbare Verbesserung, daher nur als Test. Die Laserbeobachtungen werden nicht neu extrahiert.

Zusatzprüfung am ursprünglichen ersten Rohkanal vor Kamera-Mapping: alle neun Bilder erfolgreich als Raptor-10-Bit dekodiert. Die oberen acht Bits stimmen pixelweise mit dem bisherigen Graubild überein; 15 355 386 Pixel haben mindestens ein gesetztes unteres Bit. Damit ist eine spätere A/B-Auswertung ohne neue Aufnahme möglich. Weder effektive Sensorauflösung noch Genauigkeitsgewinn sind damit nachgewiesen. Die unteren Bits gingen nicht in den Perspektivvergleich ein.

## Isolierter Vergleich der 10-Bit-Punktschwerpunkte

`private_cbr1_lengths` ohne Zusatzoption und mit `SCAN_CBR1_TEN_TEST=1` ausführen. Kein gleichzeitiger Disk- oder Kantentest. `cbr1::precision::paired_centers` benutzt die originalen Komponenten, Schwellen, Gewichtsgrenzen und die Reihenfolge nach Deduplizierung. Nur der Schwerpunkt des ersten Rohkanals ändert sich: Gewicht in Viertel-DN = max(0, min(I10, 4·Obergrenze) − 4·Schwelle) + 4. Bei gelöschten unteren Bits identisch zum bisherigen Gewicht bis auf konstanten Faktor. Keine erneute Zuordnung zur Platte. Kameratausch und Spiegelung erst beim Übertragen der Zentren berücksichtigen. JPEG-Kanal und ursprüngliche Laserbeobachtungen unverändert, je Durchlauf erneute Kalibrierung auf acht Positionen und Prüfung auf der neunten.

Alle 243 Zentren im ersten Rohkanal zugeordnet, größte Änderung 0,02419 px. 3331 identische Strecken, Fehler in mm:

| Schwerpunkt | Werk RMS | Stereo RMS | Werk max. Betrag | Stereo max. Betrag |
|---|---:|---:|---:|---:|
| 8 Bit | 0,085109 | 0,067596 | 0,500672 | 0,531104 |
| 10 Bit | 0,084640 | 0,067073 | 0,493324 | 0,523664 |

Stereo-RMS sinkt in Positionen 1–6 und 9, nicht in 7 und 8. Das Maximum bleibt bei 33/35 in Position 6 über dem Werkswert. Der kleine Unterschied auf derselben Platte rechtfertigt keine Standardaktivierung. Keine Aussage über die Unsicherheit einzelner Punkte, unabhängige Abnahme oder die fertige Oberfläche. Synthetischer Test: gleiche acht obere Bits bei asymmetrischem Viertel-DN-Signal, unveränderte Segmentierung, Fehler bei falscher Länge oder Werten über 1023.

## 10-Bit-Laserlinien: Kontrolle über den zweiten Strahl

Archivtest mit `SCAN_CBR1_STRIPE_TEST=1` ohne andere Varianten. Das Archiv hat `swap_cameras=true`: RLE ist nach Zuordnung Kalibrierkamera IR2, JPEG ist IR1. Originale RLE-Peaks mit Schritt 1, Breite 1–22 nach Zeile und exakter ursprünglicher Spalte zugeordnet, dann mit `DepthPipeline::refine_ir1_10bit` vor der Spiegelung verfeinert. Keine neue Linienwahl. 14778 von 14794 Spalten änderten sich. Neun Durchläufe mit je acht Trainingspositionen, Stereooptimierung aktiv.

`project_laser_obs_to_board_plane` schneidet den **ersten** Strahl mit der Platte; die zweite Position prüft die Reprojektion (3,2 px). Kein primärer Tiefenfehler und keine Verfügbarkeit des trainierten Modells änderte sich. Neue Kontrollgröße: Schnitt des zweiten Strahls mit dem gekrümmten Laserblatt, senkrechter Abstand zur geschätzten Platte, nicht Kamera-Z. Nur nach gültiger Primärprüfung, mit positivem Z in IR2 und 70–850 mm in IR1. 13 in beiden Varianten nicht auswertbar, keine einseitigen Ausfälle. Unabhängige Messungen der Plattenpose liegen nicht vor.

| Laserindex | n | RMS 8 Bit mm | RMS 10 Bit mm |
|---|---:|---:|---:|
| 0 | 2139 | 0,44209096 | 0,44215358 |
| 1 | 2357 | 0,36915825 | 0,36920560 |
| 2 | 2233 | 0,32876050 | 0,32872076 |
| 3 | 2186 | 0,29133612 | 0,29123550 |
| 4 | 1957 | 0,31924741 | 0,31916737 |
| 5 | 2233 | 0,34841823 | 0,34842934 |
| 6 | 1676 | 0,39014229 | 0,39014565 |
| Gesamt | 14781 | 0,35775404 | 0,35774799 |

Keine praktisch belastbare Verbesserung. Dies ist kein Test eines gemeinsamen Fits: Die nächste Vergleichsvariante muss beide Strahlen an ihren jeweiligen Zeilen zur Schätzung des Laserblatts verwenden, ohne denselben 3D-Punkt für versetzte Bildzeilen vorauszusetzen. Keine Aktivierung.

## Beidseitiger Laserflächenfit auf denselben 10-Bit-Daten

`SCAN_CBR1_STRIPE_TEST=1` gibt zusätzlich `TRAIN` und `DUAL` aus. `validate_cbr1_dual_lengths` ist nur für Offline-Vergleiche. Nach dem bisherigen primären Test schneidet der zweite entzerrte Strahl aus seinem eigenen Kamerazentrum die Platte an der gemessenen Zeile. Positive Strahltiefe, primäres Z 70–850 mm, dieselben Plattengrenzen und 7,5 mm Abstand von Punktzentren. Beide Schnitte gehen mit gleichem Anfangsgewicht in den robusten Flächenfit ein, keine kalibrierten Varianzen. Die Mindestanzahl zählt nur primäre Beobachtungen. Die neun überlappenden Trainingssätze enthalten zusammen 118268 primäre und 118124 zusätzliche Schnitte; in 144 Fällen bleibt nur der primäre erhalten. Keine unabhängigen Stichproben.

Prüfung auf jeweils zurückgehaltener Position, unveränderte Stereoextrinsik zwischen den Fitvarianten. 14781 gemeinsame Beobachtungen, 13 in allen vier Auswertungen ohne Wert. RMS in mm. Primär: Z-Abweichung (JPEG); sekundär: normaler Plattenabstand (RLE). Nur innerhalb der jeweiligen Spaltenpaare vergleichen!

| Index | n | Primär alt | Primär dual | Sekundär alt | Sekundär dual |
|---|---:|---:|---:|---:|---:|
| 0 | 2139 | 0,330639 | 0,351673 | 0,442154 | 0,377857 |
| 1 | 2357 | 0,250939 | 0,283111 | 0,369206 | 0,278754 |
| 2 | 2233 | 0,173604 | 0,217847 | 0,328721 | 0,223607 |
| 3 | 2186 | 0,162353 | 0,210215 | 0,291235 | 0,196429 |
| 4 | 1957 | 0,246068 | 0,278387 | 0,319167 | 0,247973 |
| 5 | 2233 | 0,317526 | 0,345737 | 0,348429 | 0,307510 |
| 6 | 1676 | 0,343755 | 0,351424 | 0,390146 | 0,330467 |
| Gesamt | 14781 | 0,266383 | 0,294458 | 0,357748 | 0,284820 |

Auf allen sieben Linien sinkt der sekundäre Fehler und steigt der primäre. Keine Freigabe. Die beiden Kennzahlen nicht mitteln. Nächster Prüfmaßstab: derselbe vorzeichenbehaftete Normalabstand für beide Einzelstrahlen und die tatsächliche gemeinsame Rekonstruktion. Die interne Plattenprüfung ist keine unabhängige Abnahme des Gesamtsystems.

## Einheitliche Plattennormale und gemeinsame Rekonstruktion

Gleicher Aufruf `SCAN_CBR1_STRIPE_TEST=1`. Für jeden 3D-Punkt Z nach Rücktransformation in das Koordinatensystem der Platte. Vorzeichen beziehen sich auf deren lokale Normale. Unveränderte CBR1-Korrespondenzen und gemessene Zeilen, `joint::refine` ohne erneute Suche oder Zeileninterpolation des Live-Pfads. Keine Rundung nichtganzzahliger Primärzeilen. Dies prüft die Geometrie, nicht den gesamten Live-Extraktor.

Von 14794 Beobachtungen sind 13 für beide Modelle nicht auswertbar. Bei 12026 gelingt der gemeinsame Fit in beiden Modellen, bei 426 nur im bisherigen, bei 568 nur im beidseitigen und bei 1761 in keinem. Für die Vollauswertung dient der jeweilige Primärpunkt als Rückfall. Mittel und RMS in mm:

| Gruppe | Punkt | Mittel bisher | Mittel dual | RMS bisher | RMS dual |
|---|---|---:|---:|---:|---:|
| 14781 | Primär | 0,000559 | 0,124271 | 0,254856 | 0,281810 |
| 14781 | Sekundär | 0,247233 | 0,124722 | 0,357748 | 0,284820 |
| 14781 | Joint | 0,087146 | 0,122276 | 0,229826 | 0,231539 |
| 12026 | Primär | 0,012463 | 0,135776 | 0,183835 | 0,228377 |
| 12026 | Sekundär | 0,234566 | 0,112852 | 0,300127 | 0,218169 |
| 12026 | Joint | 0,122021 | 0,123734 | 0,146963 | 0,148632 |

Bei bisheriger Kalibrierung sinkt der RMS durch Joint mit Rückfall um 9,82 % gegenüber dem Primärpunkt, der vorzeichenbehaftete Mittelwert steigt aber. Der duale Flächenfit erhöht den Joint-RMS um 0,75 %. Größte Verschlechterung auf Index 5 (0,22931 → 0,24888 mm). Sekundärer Mittelwert bisher bei allen sieben Linien positiv (0,1870 bis 0,2790 mm). Kein Beleg für einen festen Korrekturwert oder eine Ursache. Vor einer Modelländerung Zeilenwahl, Tiefe und Neigung getrennt prüfen. Die Teilmenge erfolgreicher Fits hat bereits geringere Primärfehler und ist nicht repräsentativ. Keine Standardänderung.

## Abhängigkeit von Bildzeile und Plattenabstand

`SCAN_CBR1_STRIPE_TEST=1`, Ausgabe `VIEW`, bisheriger Fit, 10-Bit-Streifen. 14781 gemeinsame Beobachtungen pro Aufteilung, Summen geprüft. Δu, Δv = gemessene Sekundärposition minus Projektion des primären Plattenschnitts in Kalibrierpixeln, nicht Rohbildrichtung. Z ist die Tiefe dieses Schnitts in IR1; Neigung ist der spitze Winkel zwischen Plattennormaler und IR1-Achse. Vollständige Ausgabe enthält Mittelwerte Z, Neigung, Δu, Δv, drei signierte Normalabstände und deren RMS (primär, sekundär, Joint mit Rückfall). Gruppen ab 0, Trennwerte gehören zur höheren Gruppe: z 250/325 mm, tilt 10/20°, u 640/1280 px, v 400/800 px, row |Δv| 0,1/0,5 px, signed Δv −0,1/+0,1 px. Positionen ab 1.

| Gruppe | n | Z mm | Neigung ° | Δu px | Δv px | Sekundärmittel mm | Primär-RMS mm | Joint-RMS mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| pose 1 | 1651 | 214,20659 | 11,96472 | 0,73396 | -0,05408 | 0,24276 | 0,33287 | 0,32564 |
| pose 2 | 1566 | 257,70147 | 12,44350 | 0,50145 | -0,04722 | 0,23765 | 0,24566 | 0,23516 |
| pose 3 | 1574 | 295,97658 | 7,36197 | 0,42918 | -0,03962 | 0,25212 | 0,10589 | 0,14590 |
| pose 4 | 2027 | 322,90198 | 2,96862 | 0,28267 | -0,03184 | 0,25060 | 0,17146 | 0,13638 |
| pose 5 | 1289 | 370,46948 | 8,61659 | 0,22320 | 0,00354 | 0,20525 | 0,45526 | 0,35904 |
| pose 6 | 2174 | 344,04865 | 28,19179 | 0,33291 | -0,04454 | 0,24422 | 0,27202 | 0,23261 |
| pose 7 | 1548 | 315,24928 | 2,72127 | 0,31254 | -0,04421 | 0,25029 | 0,17295 | 0,16474 |
| pose 8 | 1295 | 323,86886 | 11,61117 | 0,35813 | -0,04881 | 0,28465 | 0,17589 | 0,18053 |
| pose 9 | 1657 | 256,03148 | 13,87319 | 0,52693 | 0,00381 | 0,25648 | 0,23431 | 0,21951 |
| row 0 | 2830 | 300,85001 | 11,74874 | 0,41679 | 0,00042 | 0,25551 | 0,24675 | 0,21835 |
| row 1 | 10934 | 300,09189 | 11,51756 | 0,40830 | -0,02361 | 0,24651 | 0,24429 | 0,21707 |
| row 2 | 1017 | 297,10121 | 12,09052 | 0,42656 | -0,24661 | 0,23198 | 0,36466 | 0,35839 |
| signed 0 | 6519 | 299,88605 | 11,61091 | 0,41427 | -0,32900 | 0,24841 | 0,25625 | 0,23300 |
| signed 1 | 2830 | 300,85001 | 11,74874 | 0,41679 | 0,00042 | 0,25551 | 0,24675 | 0,21835 |
| signed 2 | 5432 | 299,77899 | 11,51280 | 0,40457 | 0,30115 | 0,24151 | 0,25733 | 0,23181 |
| tilt 0 | 6438 | 324,00287 | 5,11408 | 0,31377 | -0,02963 | 0,24182 | 0,24635 | 0,20832 |
| tilt 1 | 6169 | 259,50234 | 12,52466 | 0,54043 | -0,03568 | 0,25394 | 0,25732 | 0,24940 |
| tilt 2 | 2174 | 344,04865 | 28,19179 | 0,33291 | -0,04454 | 0,24422 | 0,27202 | 0,23261 |
| u 0 | 3530 | 276,58989 | 11,13558 | 0,45441 | -0,03244 | 0,25733 | 0,28899 | 0,26526 |
| u 1 | 11141 | 306,65567 | 11,77826 | 0,39924 | -0,03581 | 0,24639 | 0,23662 | 0,21383 |
| u 2 | 110 | 381,35466 | 8,61659 | 0,23385 | 0,05218 | 0,00898 | 0,61401 | 0,45681 |
| v 0 | 4570 | 294,73758 | 13,27622 | 0,42233 | -0,05820 | 0,24855 | 0,28398 | 0,25513 |
| v 1 | 5834 | 305,56139 | 11,56953 | 0,39768 | -0,03580 | 0,23273 | 0,20212 | 0,18060 |
| v 2 | 4377 | 298,18740 | 9,89470 | 0,41755 | -0,00751 | 0,26520 | 0,28405 | 0,25873 |
| z 0 | 2349 | 223,67134 | 12,40279 | 0,67015 | -0,03112 | 0,24144 | 0,32430 | 0,31552 |
| z 1 | 8458 | 296,99150 | 8,49001 | 0,39553 | -0,03753 | 0,26974 | 0,18299 | 0,17837 |
| z 2 | 3974 | 351,63667 | 17,74922 | 0,29143 | -0,02949 | 0,20275 | 0,32886 | 0,26439 |

Bei |Δv| < 0,1 px bleibt das Sekundärmittel +0,25551 mm. Zeilenwahl allein erklärt den Versatz nicht. Ein konstantes Pixeloffset passt schlechter als ein tiefenabhängiger Verlauf. Explorative Rechnung auf den neun Positionsmitteln: pro ausgelassener Position auf den acht übrigen mit gleichem Gewicht `a = Σ(f·Δu)/Σ(f²)` für `f=(300 mm/Z)^m` schätzen. RMS der neun Vorhersagefehler `a·f−Δu` für m=0/1/2: 0,16626/0,09259/0,03303 px. Kein unabhängiger Test: überlappende Kalibriertrainingsdaten, Modellwahl nach Sichtung, ungleiche Abdeckung (nur 110 Punkte in u 2). Kein Korrekturwert. Auch eine konstante axiale Differenz der effektiven Reflexionsebenen kann näherungsweise inverse quadratische Disparität ergeben. Plattenaufbau, optische Zentren und Kamerageometrie sind damit nicht getrennt. Joint verschlechtert den RMS an Position 3 und 8; nicht pauschal aktivieren.

## Kontrolle ohne Laserflächen im Tiefenschritt

`SCAN_CBR1_STRIPE_TEST=1` zum obigen Archivtest ergänzen. `CONTROL` gibt Gruppe, nullbasierte Pose, Sollzahl, gültige Zahl und [Σ Normalabstand, Σ Normalabstand², Σ Strahlabstand²] aus. Pro ausgelassener Pose: Punktmuster in 3D starr ausrichten, beide entzerrten Strahlen der ursprünglichen Linienkorrespondenz triangulieren, Mittelpunkt in Plattenkoordinaten auswerten. Vor den Laserprüfungen, auch für die 13 sonst nicht gemeinsam bewerteten Beobachtungen. Die Prüfung verlangt identische Kontrollwerte bei ein- und beidseitigem Laserfit. Die ursprüngliche Zuordnung ist weiterhin modellabhängig.

| Gruppe | n | Mittel normal mm | RMS normal mm | RMS Strahlabstand mm |
|---|---:|---:|---:|---:|
| gray8 | 14794 | +0,124374 | 0,147603 | 0,044981 |
| all (IR1 10 Bit) | 14794 | +0,124372 | 0,147606 | 0,044981 |
| close (Teilmenge von all, Strahlabstand < 0,02 mm) | 4096 | +0,126385 | 0,147825 | 0,011560 |

Die neun Mittel von `all` reichen von +0,11116 bis +0,14060 mm. Als reine Diagnose den Mittelwert der jeweils acht anderen Positionsmittel abziehen: RMS über die neun verbleibenden Positionsmittel 0,01131 mm, über Einzelwerte 0,07966 mm. Wegen überlappender Trainingsdaten keine unabhängige Validierung und keine zulässige globale Korrektur. Das Vorzeichen gilt für die Plattennormale, nicht die Kameratiefe. Zwei verschiedene Zeilen können verschiedene Oberflächenpunkte abtasten. Weder der Laserfit allein noch die zusätzlichen Bits erklären den Versatz. Plattenaufbau, spektrale Unterschiede und systematische Zuordnungsfehler bleiben zu trennen. Keine Änderung der aktiven Kalibrierung.

## Epipolare Zeilenkontrolle auf der 10-Bit-Seite

Im selben `SCAN_CBR1_STRIPE_TEST=1`-Lauf wird der sekundäre Peak mit Peaks der unmittelbar benachbarten Zeilen (bis 2 px Spaltendifferenz) verbunden. Gesucht ist ein Vorzeichenwechsel von `(t × R·r1) · r2` mit den pro Interpolationsschritt neu entzerrten Strahlen. 28 Bisektionen im Bildsegment, keine Extrapolation, keine Laserfläche in der Tiefenrechnung. Dieser Test prüft die Zeilenwahl, nicht die ursprüngliche Linienidentität. `EPI` je Pose: [kein Schnitt, mehrdeutig, ohne Vergleich, gepaart], dann Summen [alt, neu, alt², neu², Differenz², neuer Strahlabstand²] in mm bzw. mm².

Von 14.794 Beobachtungen: 37 ohne Schnitt, keine mehrdeutig, 14.757 direkt vergleichbar. Die 37 bleiben im vollständigen Kontrolllauf. Bei identischen Indizes steigt der signierte Mittelwert von +0,124441 auf +0,128168 mm, der Normalen-RMS von 0,147422 auf 0,150096 mm (+1,81 %; schlechter in allen neun Posen). RMS der punktweisen Änderung 0,021950 mm. Der konstruktiv erzwungene kleine Strahlabstand (RMS 0,00000166 mm) ist keine Messgenauigkeit. Die Zeileninterpolation beseitigt den Versatz nicht; keine Aktivierung und keine Pauschalkorrektur. Ein unabhängiger Prüfkörper bleibt erforderlich.

## Lokale Gegenprobe mit den Stereopunkten der Platte

`SCAN_CBR1_STRIPE_TEST=1` protokolliert je Pose `LOCAL laser` und `LOCAL dot`: Gesamtzahl, vergleichbare Zahl, Summen `[z, z−h, z², (z−h)², h²]` in mm bzw. mm². `z` ist die Höhe im gemeinsam ausgerichteten Plattenkoordinatensystem, `h` die baryzentrisch interpolierte Höhe gemessener Punktzentren. Nach XY-Abstand sortieren, erstes nicht entartetes einschließendes Dreieck verwenden, nicht extrapolieren. Keine Auswahl nach Höhenfehler. Für die Punktgegenprobe das jeweilige Zentrum aus der Interpolation entfernen; die Plattenausrichtung bleibt gemeinsam. Keine unabhängige Referenzmessung.

| Messung | Vergleichbar / gesamt | Mittel global → lokal (mm) | RMS global → lokal (mm) | Streuung um jeweiliges Mittel (mm, Nenner n) |
|---|---:|---:|---:|---:|
| Stereo-Laser, 10-Bit-Variante | 11861 / 14794 | +0,12581 → +0,11633 | 0,14868 → 0,14318 | 0,07924 → 0,08348 |
| Punktzentren ohne Eigenbeitrag zur Interpolation | 158 / 243 | +0,00844 → +0,00752 | 0,04637 → 0,05158 | 0,04560 → 0,05103 |

Die 2933 Laser- und 85 Punktbeobachtungen ohne unterstützendes Dreieck bleiben in den ursprünglichen Auswertungen. Lokaler Laser-RMS in sieben von neun Posen kleiner, bei der Punktgegenprobe nur in drei. Die neun lokalen Laser-Mittel bleiben positiv (+0,08460 bis +0,13721 mm). Die Streuung steigt in beiden Gruppen. Ein mit dieser Punktdichte rekonstruierbarer gemeinsamer Höhenverlauf erklärt den Versatz nicht vollständig; kein Beweis für einen Materialschichtabstand. Keine lokale Korrektur im Standardpfad. Zur Trennung von Platten- und Kameraeffekten dieselbe Oberfläche in verschiedenen Bildbereichen und ein unabhängiges, maßlich bekanntes mattes Normal prüfen.

## Ortsabhängigkeit des Stereo-Versatzes: Prognose statt Anpassungsfehler

`SCAN_CBR1_STRIPE_TEST=1`, `SPATIAL` meldet nullbasierten Index, Anzahl und Fehlerquadratsummen in mm² [Konstante, Platte, IR1, IR2]. Pro Testpose werden **alle** neun Beobachtungsgruppen mit der ausschließlich aus den übrigen acht Posen geschätzten Stereogeometrie ausgewertet. Nicht die Resultate verschiedener Folds mischen: deren Kamerafit hätte sonst die Testpunkte gesehen. Die Testpunkte der Platte definieren weiterhin das lokale Bezugssystem. Gleiche Gewichtung je Beobachtung, ohne Ausreißerschnitt. Fehlende Geometrie oder singuläre Anpassung macht den Vergleich ungültig. Synthetischer Test mit gezieltem Versatz nur in der Testpose.

Zielwert ist die signierte Höhe des Stereo-Mittelpunkts über der Punktebene. Auf den acht Trainingsposen entweder einen Mittelwert oder `1,x,y,x²,xy,y²` per kleinster Quadrate anpassen. Platten-XY aus dem Schnitt des primären Strahls mit der Punktebene, nicht aus der beobachteten Stereotiefe. IR1/IR2 bezeichnen die entzerrten Strahlkoordinaten in Kalibrierreihenfolge, nicht die USB-Reihenfolge. Alle 14.794 Werte ausgewertet.

| Modell | Prognose-RMS gepoolt (mm) | RMS mit gleichem Gewicht je Pose (mm) | Posen besser als Konstante |
|---|---:|---:|---:|
| Konstante | 0,079660 | 0,081761 | – |
| Platte | 0,079150 | 0,081386 | 6/9 |
| IR1 | 0,079679 | 0,081848 | 5/9 |
| IR2 | 0,079267 | 0,081473 | 5/9 |

Die beste gepoolte Reduktion beträgt nur 0,64 %. An Position 5 (Index 4) verschlechtern sich alle drei Ortsmodelle gegenüber der Konstanten (0,155615 mm); 8,71 % der Beobachtungen verursachen dort 33,25 % der Fehlerquadratsumme der Konstanten. Positionen 5 und 6 zusammen: 56,62 %. Kein eindeutiger Nachweis für Kamera- oder Plattenursache: korrelierte Koordinaten, nur neun Posen, keine unabhängige Referenz. Die Prognosefehler sind weder absolute Scannermaße noch Messunsicherheiten. Keine Änderung der Verzerrungsparameter. Nächste Kontrolle: Verteilung der Fehler nach Laserlinie und Bildprofil in den beiden auffälligen Posen.

## Profilkontrolle beider Kameras, insbesondere Position 5 und 6

Zusätzlich zu `SCAN_CBR1_STRIPE_TEST=1` optional `SCAN_CBR1_PROFILE_CSV=<neuer Pfad>` setzen (exklusives Anlegen). Pro Beobachtung: Position ab 1, Laserindex ab 0, Beobachtungsindex ab 0, signierter Prognosefehler des Konstantenmodells in mm, dann für RLE (10 Bit) und JPEG (8 Bit) jeweils Peak, Hintergrund in DN, Breite in px, digitaler Maximalwert erreicht (1/0). Rückabbildung von Tausch und horizontaler Spiegelung. Peak ±2 px um gerundetes Zentrum, Hintergrund Mittel bei ±7 und ±8 px, Breite zwischen linear interpolierten ersten Halbhöhenkreuzungen über Hintergrund. 14.794 eindeutige (Position, Index), keine fehlenden Profile; 6 RLE- und 10 JPEG-Breiten nicht bestimmbar (NaN). Kein Ausschluss aus dem RMS. Digitaler Anschlag ist kein Nachweis physikalischer Sensorsättigung.

| Position | n | Median Peak RLE/JPEG | Median Breite RLE/JPEG | Maximum erreicht RLE/JPEG | Prognose-RMS mm |
|---|---:|---:|---:|---:|---:|
| 1 | 1651 | 1023/255 | 3,186/3,155 | 98,97/88,98 % | 0,02777 |
| 5 | 1289 | 674/186 | 4,350/4,121 | 3,26/6,21 % | 0,15562 |
| 6 | 2177 | 828/213 | 4,182/3,889 | 17,04/16,31 % | 0,10040 |

Position 5, RMS je Laser 0–6 in mm: 0,1567 / 0,1548 / 0,1518 / 0,1535 / 0,1539 / 0,1635 / 0,1557. Position 6: 0,0911 / 0,0965 / 0,1003 / 0,1034 / 0,1060 / 0,1040 / keine Beobachtung. Ohne digitalen Anschlag in beiden Bildern bleiben 1171 bzw. 1540 Beobachtungen mit RMS 0,15755 bzw. 0,10120 mm. Kein einzelner Laser oder digitaler Anschlag als alleinige Erklärung.

Innerhalb jeder der 62 besetzten (Pose, Laser)-Gruppen nach Merkmal sortiert, unten/oben je floor(n/4) inklusive Bindungen am Rand, nur endliche Merkmale, Fehler danach über alle Gruppen gepoolt. RMS unten/oben in mm: Kontrast Peak−Hintergrund RLE 0,08047/0,07893, JPEG 0,07859/0,07733; Breite RLE 0,07839/0,08131, JPEG 0,07853/0,08141. Keine eindeutige Richtung für beide Problemposen: z. B. RLE-Breite an Position 5 0,15782/0,15058 und Position 6 0,10165/0,10256. Entfernung, Neigung und Bildposition variieren weiterhin. Keine automatische Belichtungsänderung oder Qualitätsfilterung. Nächste Trennung: lokale Tiefensensitivität beider Spalten in mm/px statt bloßem Vergleich des Millimeterfehlers über unterschiedliche Distanzen.

## Empfindlichkeit des Stereo-Mittelpunkts gegenüber beiden Rohbildspalten

Die Profil-CSV enthält zusätzlich `rle_dz,rle_dn,jpeg_dz,jpeg_dn`: signierte Ableitungen der optischen Tiefe in der ersten Kalibrierkamera und der Höhe über der Punktebene nach steigender Rohbildspalte (mm/px). Jeweils dieselbe Zeile, Zuordnung und Plattenpose; Entzerrung und Triangulation neu bei ±0,0001 px. Rücktausch und Vorzeichen bei Spiegelung berücksichtigt. Test gegen ±Z²/(f·Basis) mit unterschiedlichen Brennweiten, beiden Tiefen, allen Tausch-/Spiegelkombinationen und parallelen Strahlen. 14.794 vollständige Ableitungssätze, bisherige CSV-Werte unverändert.

Betragsmediane, dann RMS des Konstantenmodellfehlers e und RMS von `e / hypot(rle_dn, jpeg_dn)`. Letzteres ist der Betrag der kleinsten linearisierten gemeinsamen Spaltenänderung in px, die den Fehler ausgleichen könnte, keine gemessene Lokalisierungsstreuung. Keine Annahme statistischer Unabhängigkeit. Nicht auf Joint- oder Laserflächengeometrie übertragen.

| Pose | RLE Z | RLE normal | JPEG Z | JPEG normal | RMS mm | RMS px-Äquivalent |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 0,17421 | 0,16568 | 0,15574 | 0,16886 | 0,02777 | 0,11689 |
| 2 | 0,25027 | 0,24093 | 0,22812 | 0,24386 | 0,04404 | 0,12809 |
| 3 | 0,32754 | 0,32261 | 0,30238 | 0,31586 | 0,05503 | 0,12125 |
| 4 | 0,39334 | 0,39038 | 0,36060 | 0,36276 | 0,06722 | 0,12641 |
| 5 | 0,51175 | 0,50572 | 0,47921 | 0,50098 | 0,15562 | 0,21774 |
| 6 | 0,44234 | 0,39604 | 0,40088 | 0,43551 | 0,10040 | 0,16878 |
| 7 | 0,36927 | 0,36956 | 0,34453 | 0,33838 | 0,08573 | 0,17047 |
| 8 | 0,39238 | 0,38956 | 0,36375 | 0,36512 | 0,08518 | 0,15966 |
| 9 | 0,24709 | 0,23757 | 0,22325 | 0,23230 | 0,03174 | 0,09496 |

Pose 5 gegenüber 1: RMS der Norm des Normalengradienten 0,71489 statt 0,23757 mm/px (Faktor 3,01); RMS des Höhenfehlers Faktor 5,60, nach punktweiser Normierung noch Faktor 1,86. Anteil Posen 5+6 an der Fehlerquadratsumme in mm 56,62 %, in px-Äquivalenten 38,47 %. Pose 7 liegt normiert leicht über Pose 6. Geometrieverstärkung ist relevant, aber nicht die einzige plausible Ursache. Die Bezugsfläche, Punktdetektion und Zuordnung können ebenfalls zum Fehler beitragen. Keine Gewichtung, keine Anpassung der aktiven Kalibrierung.

## Gemeinsame Lasertriangulation: signierte Empfindlichkeit und Schrittweitenkontrolle

`JointModel::response` teilt die numerische Ableitung mit `from_sources`. XYZ nach (u1,u2,v2) bei fester Primärzeile und Korrespondenz, ohne Rauschannahme. Die CSV ergänzt `primary_mm,joint_mm` (signierte Normalabstände) und je vier Spalten wie beim Stereo-Mittelpunkt für Joint (`joint_*` ±0,0001 px, `half_*` ±0,00005 px). Gleiche Rohbildreihenfolge und Spiegelung; keine Interpolation der zweiten Zeile. Primär- und Joint-Abstände sind direkt zur Punktebene gemessen, **nicht** der konstantenbereinigte Prognosefehler `error`. Fehlende Fits oder Ableitungen bleiben NaN.

| Pose | Primär | Joint | Ableitung bei vollem Schritt | Median Betrag RLE/JPEG normal mm/px | RMS Primär → Joint mit Primärrückfall mm |
|---|---:|---:|---:|---:|---:|
| 1 | 1651 | 967 | 965 | 0,16881/0,16612 | 0,33287 → 0,32564 |
| 2 | 1566 | 1251 | 1251 | 0,24334/0,24199 | 0,24566 → 0,23516 |
| 3 | 1574 | 1477 | 1475 | 0,31976/0,31856 | 0,10589 → 0,14590 |
| 4 | 2027 | 1865 | 1865 | 0,37602/0,37741 | 0,17146 → 0,13638 |
| 5 | 1289 | 1087 | 1087 | 0,50384/0,50174 | 0,45526 → 0,35904 |
| 6 | 2174 | 1864 | 1862 | 0,41189/0,42142 | 0,27202 → 0,23261 |
| 7 | 1548 | 1378 | 1376 | 0,35636/0,35174 | 0,17295 → 0,16474 |
| 8 | 1295 | 1174 | 1174 | 0,37780/0,37687 | 0,17589 → 0,18053 |
| 9 | 1657 | 1389 | 1389 | 0,23399/0,23435 | 0,23431 → 0,21951 |
| gesamt | 14781 | 12452 | 12444 | 0,35891/0,35130 | 0,25486 → 0,22983 |

Auf den 12.444 Fällen mit beiden Ableitungen allein 0,18924 → 0,14651 mm; diese Teilmenge überschätzt die Verbesserung gegenüber allen 14.781 primär auswertbaren Beobachtungen. 13 weitere Beobachtungen ohne Primärwert. Halbierung ermöglicht drei zusätzliche Ableitungen. Euklidische Änderung des zweikomponentigen Normalengradienten: Median 1,58e−9 mm/px, acht Fälle über 0,01 mm/px (Diagnosezählung, kein Filter). Extremfall Pose 4, Laserindex 2, Beobachtungsindex 1645: RLE/JPEG normal +32,186/+32,956 → +64,933/+65,703 mm/px. Verdoppelung statt Konvergenz spricht für einen unstetigen Fit; kein Beleg für entsprechende physische Messunsicherheit. Vor Gewichtung den Wechsel zwischen Optimierungsschritten und Fitgrenzen untersuchen. Keine Änderung der Messpunkte, keine Aktivierung. Wiederholmessung und unabhängige Maßprüfung bleiben getrennte Aufgaben.

## Stetigere Auswahl des Joint-Punkts (experimentell)

Bei unverändertem Match konnte die Wahl des kleinsten ungewichteten Reprojektionsfehlers unter vier diskreten Huber-Iterierten zwischen zwei Tiefen umspringen. Regression `joint_response_is_continuous_for_oblique_baseline`: schräger Basisvektor, konstantes Laserblatt, 0,0001 px Änderung von u2 ergab zuvor 0,249294 mm Tiefensprung. Jetzt wird das quadratische Sekantenmodell im von denselben vier Stützstellen aufgespannten Intervall minimiert. Der Punkt wird auf dem tatsächlichen Laserblatt neu geschnitten und muss die ursprüngliche Reprojektion verbessern. Regression unter 0,01 mm. Das garantiert keine Differenzierbarkeit an Intervall-, Huber- oder Gültigkeitsgrenzen.

Wiederholung des Profiltests auf denselben neun zurückgehaltenen Einzelposen: alle 14.794 CSV-Zeilen bis einschließlich Primärresiduum identisch (fehlende Werte paarweise gleich behandelt), dieselben 12.452 Joint-Treffer. Bei 12.444 beidseitig prüfbaren Gradienten sinkt die maximale Änderung bei Schrittweitenhalbierung von 46,31213 auf 0,05687 mm/px, Median jetzt 1,22e−9. Über 0,01 bleiben drei statt acht Fälle (Pose/Laserindex/Beobachtung: 6/5/1637, 1/2/86, 8/3/536). Keine Aussonderung. Bei 4/2/1645 jetzt −0,37135/+0,38973 mm/px für beide Schritte.

Normalen-RMS einschließlich Rückfall auf Primärwert (14.781): vor Änderung 0,22982648, danach 0,22983067 mm, also minimal schlechter. Primär allein 0,25485593 mm. Gegenüber Primär bleiben Posen 3 und 8 schlechter. Numerische Stabilisierung, keine zusätzliche Maßverbesserung. Kein Wechsel des Standardverfahrens, keine Änderung der gespeicherten Kalibrierung, keine unabhängige Abnahme nach ISO 10360-13.

## Versuchsweise Korrektur der sekundären Laserspalte

Bei Pose 3 sinkt die Streuung primär → Joint von 0,1035 auf 0,0647 mm, gleichzeitig steigt der signierte Mittelwert von +0,0225 auf +0,1307 mm. Bei Pose 8 ebenfalls weniger Streuung, aber −0,0115 → +0,1093 mm. Hypothese: systematische relative Spaltenabweichung statt reinem Rauschen. Explorativ, da die neun Posen schon für die Hypothesenbildung bekannt waren.

`private_cbr1_lengths` mit `SCAN_CBR1_STRIPE_TEST=1` und neuer `SCAN_CBR1_PROFILE_CSV`: pro Trainingsteil und Pose Mittelwert des kalibrierten u2 minus Projektion des primären Plattenschnitts, dann gleiches Gewicht für jede der acht Trainingsposen. Ohne Unterstützung in jeder Pose kein Schätzwert. Nur beim erneuten Joint-Fit der neunten Pose diesen Wert von u2 abziehen. Keine geänderte Zuordnung, kein Eingriff in Marker, Kameraparameter oder Originalbilder. Neue Spalten `secondary_bias_px`, `offset_joint_mm` (fehlender Fit = NaN). Test mit künstlichem Versatz von +0,25 px im Training und −0,5 px in der Testpose prüft Trennung und Vorzeichen.

| Pose | Δu Training px | Primär RMS mm | Joint mm | Joint korrigiert mm | Fits korrigiert / Primär |
|---|---:|---:|---:|---:|---:|
| 1 | 0,369606 | 0,332871 | 0,325645 | 0,320189 | 1008 / 1651 |
| 2 | 0,402140 | 0,245655 | 0,235150 | 0,207407 | 1283 / 1566 |
| 3 | 0,409157 | 0,105892 | 0,145881 | 0,057715 | 1452 / 1574 |
| 4 | 0,426251 | 0,171462 | 0,136357 | 0,106954 | 1858 / 2027 |
| 5 | 0,437155 | 0,455263 | 0,359046 | 0,358030 | 1090 / 1289 |
| 6 | 0,421015 | 0,272021 | 0,232620 | 0,202871 | 1876 / 2174 |
| 7 | 0,424344 | 0,172952 | 0,164734 | 0,122062 | 1392 / 1548 |
| 8 | 0,418013 | 0,175892 | 0,180578 | 0,112354 | 1189 / 1295 |
| 9 | 0,395795 | 0,234309 | 0,219535 | 0,187262 | 1438 / 1657 |
| Gesamt | je Fold | 0,254856 | 0,229831 | 0,204357 | 12586 / 14781 |

Alle 14.794 alten Zeilenwerte bis einschließlich Halbierung unverändert. 13 ohne Primärwert. Beide Varianten verwenden bei fehlendem Fit den Primärwert. 12.108 gemeinsame Fits (RMS 0,146904 → 0,093639 mm), 478 neu, 344 nur vorher, 1.851 beidseitig Rückfall. Über alle Primärwerte signierter Mittelwert +0,087150 → −0,017401 mm. Der maximale Absolutfehler bleibt 3,035478 mm. Bei den gemeinsamen Fits steigt er von 0,626170 auf 0,636849 mm. Laserindex 5 verschlechtert sich über alle Posen von 0,22932 auf 0,23012 mm. Keine Freigabe. Die relative Abweichung identifiziert weder eine einzelne Kamera als Ursache noch einen echten Hauptpunktversatz. Vor Übernahme Pixelkonventionen, Kalibrierung der Punktzentren und Laserprofile getrennt prüfen; unabhängiger Prüfkörper erforderlich.

## Gegenprobe: Linienmitte auf halber Höhe statt Schwerpunkt

`private_cbr1_lengths` mit `SCAN_CBR1_STRIPE_TEST=1` und `SCAN_CBR1_HALF_CSV` (neuer Pfad). CBR1 spiegelt Punkte und Streifen jeweils mit `width - 1 - u`; der adaptive Schwerpunkt und die 10-Bit-Nachrechnung gewichten ganzzahlige Pixelindizes. Kein unterschiedliches halbes Pixel an diesen Stellen gefunden. Ein synthetischer Spiegeltest kontrolliert auch die alternative Mitte.

Offline auf denselben neun Bildpaaren: je identifizierter Linie im vorhandenen 17-Pixel-Fenster beide Flanken auf halber Höhe über Hintergrund linear schneiden und mitteln. Alle 14.794 Beobachtungen je Versuch behalten, bei fehlendem Schnitt Originalposition verwenden (JPEG 10, RLE 6). Keine neue Zuordnung. `du1,du2` in Kalibrierpixeln dokumentieren beide möglichen Änderungen, auch wenn nur eine angewandt wird. Mittlere Änderung JPEG −0,00547 px, RLE −0,02226 px. Laserflächen und Spaltenkorrektur je Versuch neu auf acht Posen bestimmen, neunte prüfen. Keine Änderung der Punktabstände der Kalibriermarken.

| Ersetzte Mitte | Primär verfügbar | Δu Training px | Primär / Joint / korrigiert, gemeinsames RMS mm | korrigiert auf jeweils verfügbaren mm |
|---|---:|---:|---:|---:|
| keine | 14781 | 0,370–0,437 | 0,246351 / 0,220328 / 0,193629 | 0,204357 |
| JPEG | 14767 | 0,374–0,439 | 0,271138 / 0,237527 / 0,211106 | 0,216051 |
| RLE | 14766 | 0,349–0,418 | 0,246409 / 0,222835 / 0,200315 | 0,201547 |
| beide | 14769 | 0,354–0,420 | 0,271197 / 0,239603 / 0,217502 | 0,217641 |

Schnittmenge 14.758 über Pose, Originalindex und Linie; bei fehlendem Joint-Fit weiterhin Primärwert. Das scheinbar bessere RLE-Ergebnis in der letzten Spalte hält dem gepaarten Vergleich nicht stand. 23 bisher auswertbare Beobachtungen außerhalb der Schnittmenge tragen 10,36 % der ursprünglichen korrigierten Fehlerquadratsumme bei (RMS 1,66777 mm), davon 15 in Pose 1. Einzelne alternative Mitten weichen um mehr als vier Pixel ab. Profilform und Nachbarmaxima dort separat prüfen, nicht versteckt aussortieren. Die alternative Mitte beseitigt den relativen Versatz nicht; keine Übernahme in die Aufnahme oder aktive Kalibrierung.

## Schwache Einzelpixel neben starken Linien (nur Offline-Diagnose)

`private_cbr1_lengths` mit `SCAN_CBR1_STRIPE_TEST=1`, `SCAN_CBR1_PROFILE_CSV`, `SCAN_CBR1_WINDOWS_CSV` und `SCAN_CBR1_SATELLITE_CSV` (je neuer Pfad). 29.588 Fenster à 49 DN-Werte in Rohbildrichtung, vollständig über Pose, Beobachtungsindex und Linie zugeordnet. Kontroll-CSV bytegleich zur Ausgangsmessung. Bei globalem Index 2009 lag im JPEG am gerundeten Treffer 42 DN, sechs Pixel weiter 255 DN; auf RLE 169 DN und fünf Pixel weiter 1023 DN. Zwei schwache lokale Treffer können die bisherige geometrische Stereo-Prüfung bestehen. Kein Beweis für einen JPEG-spezifischen Fehler.

Versuch: adaptive Schwelle aus ±5/9/13 Pixeln wie im Kalibrierpfad, nur vollständige Läufe im inneren Fenster. Am gerundeten Schwerpunkt isolierter Einzelpixel; genau ein Nachbar mit mindestens drei Pixeln, mindestens zehnfacher Summe der Gewichte und 3–8 px Abstand. Diese Kriterien sind Versuchseinstellungen, keine Produktionsfilter. Nur bei beidseitigem Befund die zwei Spalten in einer Kopie durch die stärkeren Schwerpunkte ersetzen, Zeilen und Laserindex belassen. Erneut neun Aufteilungen mit je acht Trainingsposen. Alle 14.794 Beobachtungen erhalten, identische 14.781 primär auswertbar. RMS normal in mm mit Primärrückfall:

| Variante | Primär | Joint | Joint mit Δu | Maximum mit Δu |
|---|---:|---:|---:|---:|
| Ausgang | 0,254856 | 0,229831 | 0,204357 | 3,035478 |
| beidseitig (auch mit gleichem Vorzeichen) | 0,245827 | 0,219714 | 0,192805 | 2,136947 |
| Verschiebungsdifferenz ≤1 px | 0,249718 | 0,224061 | 0,197743 | 3,037846 |

19 beidseitige Kandidaten, davon 18 aus den zuvor betrachteten 23 Fällen. Bei 18/19 kleinerer Absolutfehler, RMS dieser 19 von 1,915393 auf 0,348564 mm; Index 1550 verschlechtert sich von 0,534 auf 0,722 mm. Index 2009 von −3,035 auf −0,025 mm. Nur drei dieser 19 mit korrigiertem Joint-Fit, sonst Primärrückfall. Fünf neue RLE-Zentren sind auf derselben Zeile bereits in einer anderen Beobachtung enthalten (Rohspalte innerhalb 1e−6 px; globale Indizes 258→262, 576→578, 1301→1305, 1494→1498, 14420→14424); JPEG keine. Keine unabhängigen Mehrfachmessungen unterstellen. Vor Übernahme eindeutige Zuordnung und Unterstützung durch benachbarte Zeilen prüfen. Die Daten dienen der Hypothesenbildung, nicht einer unabhängigen Freigabe.

## Eindeutige Zuordnung und Stützung durch Nachbarzeilen

`SCAN_CBR1_SATELLITE_CSV` enthält zusätzlich `unique` und `supported`. Nur im Offline-Test: Hat auf derselben Zeile derselben Pose auch nur eine Kamera einen anderen Originaltreffer oder einen konkurrierenden Vorschlag im Abstand ≤0,5 px vom Ziel, bleibt das ursprüngliche Paar unverändert. Kein Vorrang nach Iterationsreihenfolge. `supported` verlangt zusätzlich in beiden Bildern ober- und unterhalb jeweils genau eine Spur innerhalb ±2 px, deren interpolierte Mitte höchstens 0,5 px abweicht. Die Verschiebungen dieser beiden Varianten sind die tatsächlich angewandten Werte.

Von 19 Vorschlägen kollidieren fünf mit bestehenden RLE-Treffern und zwei miteinander (1615 und 1619, Zielspalte 1593,763 auf Zeile 1122). Alle zwölf übrigen bestehen auch die Nachbarprüfung. Beide Varianten haben dieselben 14.781 auswertbaren Beobachtungen wie zuvor. RMS normal in mm: primär 0,249486, Joint 0,223810, Joint mit Δu und Primärrückfall 0,197460 (Maximum 2,715913). Gegenüber 0,204357 ohne Neuzuordnung sinkt der letzte RMS um 3,37 %. Der niedrigere Wert 0,192805 ohne Kollisionsprüfung rechtfertigt keine Mehrfachbelegung. Von den zwölf geänderten Paaren profitieren elf, Index 1550 verschlechtert sich weiterhin. Nur drei der zwölf liefern einen korrigierten Joint-Fit, neun nutzen den Primärrückfall.

Kontrolle aller auswertbaren Beobachtungen auf exakt gleiche Rohkoordinaten pro Pose und Kamera: keine neuen Doppelbelegungen, aber zwei bereits im Original geteilte RLE-Treffer. 1615/1619 (Pose 1, JPEG-Zeilen 1176/1178) teilen Zeile 1122 und bilden die beiden größten Restfehler. 8142/8146 (Pose 6, JPEG-Zeilen 50/52) teilen die Randzeile 0. Kein entsprechender JPEG-Fall. Das sind keine vier unabhängigen sekundären Messungen. Die Zuordnung an der projizierten Zeile ist getrennt von der Spaltenkorrektur zu prüfen. Keine Änderung der aktiven Kalibrierung, kein unabhängiger Maßhaltigkeitsnachweis.

## Neuzuordnung auf die projizierte Bildzeile (Offline-Variante `projected`)

Die bisherige Suche in `evaluate_cbr1_laser_on_board` minimiert für jeden Primärtreffer einzeln den Pixelabstand in fünf Zeilen. Zwei verschiedene Primärzeilen können daher denselben Sekundärtreffer wählen. Die neue Variante von `SCAN_CBR1_SATELLITE_CSV` projiziert den Schnitt des korrigierten Primärstrahls mit der Werkslaserfläche ins zweite Bild. Sie verwendet nicht den Fehler zur Prüfplatte zur Auswahl. Auf der nächstgelegenen Zeile muss genau ein gemessener 10-Bit-verfeinerter Treffer innerhalb ±2 px um den starken Sekundärkandidaten liegen. Kein Klemmen am Bildrand, kein Gleichstand, maximal zwei Zeilen Änderung. Danach beidseitige Nachbar- und Kollisionsprüfung. Die CSV enthält die tatsächlichen Spaltenänderungen; `ROW` im Testprotokoll nennt Ausgangszeile, Projektion und Kandidat.

Alle fünf vorherigen CSV-Varianten unverändert. 19 von 19 Vorschlägen ohne neue Kollision, 18 kleinere Absolutfehler gegenüber dem Ausgang, Index 1550 weiterhin schlechter. 13 korrigierte Joint-Fits, sechs Primärrückfälle. Für 1615/1619 wurden statt Zeile 1122 getrennt 1121/1123 gemessen; Fehler 2,716/2,318 → 0,828/0,880 mm. Über dieselben 14.781 Beobachtungen RMS normal in mm: primär 0,245827, Joint 0,219726, Joint mit Δu und Rückfall 0,192798 (Maximum 2,136947). Damit 2,36 % weniger RMS als `supported`. Der Vergleich mit `paired` (0,192805) zeigt nahezu gleichen RMS; der Vorteil ist die eindeutige Belegung bei diesen Kandidaten. Nicht alle Ausgangskonflikte gelöst: 8142/8146 teilen weiterhin die Randzeile. Kein Produktivwechsel, kein unabhängiger Prüfkörper.

## Vollständige Linienprofile statt abgeschnittener Fenster (Offline-Test)

Zwei getrennte Kontrollen über `SCAN_CBR1_SATELLITE_CSV` mit unveränderten Kollisions-, Projektions- und Nachbarprüfungen. `weak3` erlaubt schwache Läufe bis drei Pixel und vergleicht die gesamte Gewichtssumme statt nur eines Pixels mit dem stärkeren Nachbarn (Faktor 10). Index 1067: RLE-Lauf mit zwei Pixeln, JPEG mit einem. Absolutfehler von 1,8328 auf 0,0462 mm, RMS mit Δu und Primärrückfall 0,192203 mm.

Bei 183 und 607 berührt der helle JPEG-Lauf links bzw. rechts die Grenze ±11 px des auswertbaren Fensters. Er wurde zu Recht nicht als vollständig betrachtet. `extended` liest ±32 statt ±24 px aus der Originalzeile; mit Hintergrundabgriffen bis ±13 px sind ±19 px auswertbar. Der zulässige Schwerpunktabstand bleibt 3–8 px. Kein Auffüllen abgeschnittener Läufe. Fehler bei 183 von +1,9775 auf +0,0062 mm und bei 607 von −2,1369 auf +0,0698 mm.

Die vorherigen CSV-Varianten bleiben identisch. 14.794 Beobachtungen, dieselben 14.781 auswertbar; 22 Änderungen, 21 absolut besser als im Ausgang, 1550 bleibt schlechter. 16 Joint-Fits mit Δu, sechs Primärrückfälle unter den geänderten Paaren. RMS normal in mm: primär 0,244178, Joint 0,217884, Joint mit Δu und Rückfall 0,190692. Maximum 1,824209 mm bei 8101. Alle verbleibenden Absolutfehler über 1 mm liegen in Pose 5 oder 6. Für diese systematische Häufung sind weitere Kontrollen nötig; kein Nachweis an einem unabhängigen Bauteil.

## Vergleich: Stereostrahl-Mittelpunkt mit trainiertem Spaltenversatz

Alle 59 Fälle über 1 mm sind Primärrückfälle, keine erfolgreichen Joint-Fits. Bei Pose 5 sind die großen Fehler auf Linien 0/1 negativ und 4/5/6 positiv; Pose 6 betrifft Linie 5 am oberen Bildrand. Die Ursache des jeweiligen abgelehnten Fits ist damit noch nicht bestimmt.

`private_cbr1_lengths` mit `SCAN_CBR1_STRIPE_TEST=1`, `SCAN_CBR1_SATELLITE_CSV` und zusätzlich `SCAN_CBR1_STEREO_CSV` (je neuer Dateipfad). Für `extended` beide beobachteten Strahlen nach Entzerrung triangulieren, einmal unverändert, einmal nach Abzug des aus den acht anderen Posen bestimmten Δu von der sekundären kalibrierten Spalte vor Entzerrung. CSV: Pose, Index, Linie, jeweils signierter Normalabstand und kürzester Strahlabstand in mm. Keine Laserfläche im Tiefenschritt; Auswahl und Zuordnung der Linien bleiben modellabhängig. Dieselben Daten wie zuvor, kein unabhängiger Prüfkörper. Bisherige Varianten unverändert kontrolliert.

| Tiefenschritt auf denselben 14.781 Indizes | Mittel mm | RMS mm | Max. Betrag mm |
|---|---:|---:|---:|
| Joint + Δu, sonst primär | −0,016398 | 0,190692 | 1,824209 |
| Stereo | +0,124462 | 0,147419 | 0,629206 |
| Stereo + Δu | −0,014893 | 0,092063 | 0,645407 |
| Joint + Δu, sonst Stereo + Δu | −0,016153 | 0,093309 | 0,641444 |

Stereo + Δu verbessert gegenüber Joint mit Primärrückfall alle neun Posen im RMS, aber nur 8.216 Einzelwerte im Betrag. Median absolut 0,059720 → 0,052872 mm. Bei den 2.178 Primärrückfällen RMS 0,442491 → 0,090033 mm. Alle 59 großen Fehler sinken unter 0,5 mm. Pose 5 bleibt mit −0,109623 mm Mittel und 0,190311 mm RMS auffällig. Gegenüber Stereo ohne Δu steigt der maximale Betrag. Über sämtliche 14.794 Stereopaare einschließlich der 13 ohne Primärvergleich RMS 0,092226, Maximum 0,678578 mm mit Δu. Keine Auswahl nach Testfehler, kein Wechsel im Livebetrieb. Externe Validierung insbesondere über Entfernung, Randbereiche, scharfe Kanten und nicht ebene Geometrie erforderlich.

## Entfernungsabhängige Spaltenkorrektur (nur Offline-Kontrolle)

Bei ideal rectifiziertem Stereo gilt Z = f B / d, daher entspricht eine kleine konstante Tiefenabweichung näherungsweise einem Versatz proportional zu 1/Z². Hypothese, kein Nachweis eines Sensorfehlers. Pro Trainingspose Δu · Z² mitteln (Z des primären Plattenschnitts in mm), dann die acht Posen gleich gewichten. Diesen Koeffizienten durch das Quadrat der **unkorrigierten Stereotiefe der Messung** teilen und vor Entzerrung von der beobachteten sekundären Spalte abziehen. Keine Solltiefe der Prüfpose zur Vorhersage. Die Ausgangszuordnung bleibt plattenabhängig. `depth_stereo_control` liefert bei fehlender Schätzung oder außerhalb 70–850 mm keinen Wert. Test: gezielte Verschiebung nur der Prüfpose ändert ihren Trainingskoeffizienten nicht; Verschiebung der Trainingsposen ändert ihn.

Wie oben mit `SCAN_CBR1_STEREO_CSV`, angehängt: `depth_mm` (signierter Normalfehler), `depth_gap_mm`, `raw_z_mm`, `du_px`. Bisherige Spalten und Vergleichsvarianten identisch. 14.794 von 14.794 auswertbar. Vergleich auf identischen 14.781 Indizes mit Primärreferenz, mm:

| Δu | Mittel | RMS | Median Betrag | Maximum Betrag |
|---|---:|---:|---:|---:|
| konstant | −0,014893 | 0,092063 | 0,052872 | 0,645407 |
| proportional zu 1/Z² | +0,000119 | 0,079200 | 0,038924 | 0,552861 |

9.229 kleinere Absolutfehler, RMS in acht von neun Posen niedriger. Pose 3 schlechter (0,052670 → 0,054413), Pose 5 weiterhin am schwächsten (0,190311 → 0,156595; Mittel −0,109623 → −0,016037). Über alle 14.794 RMS 0,092226 → 0,079372, Maximum 0,678578 → 0,646097. Der gepoolte Mittelwert verdeckt gegenläufige Posenfehler. Ähnliche Größenordnung wie die frühere konstante Normalenkorrektur, keine Überlegenheit gegenüber dieser auf identischen Daten nachgewiesen. Keine Freigabe oder unabhängige Normprüfung.

## Woher kommt der RMS-Gewinn? Zerlegung ohne Punktselektion

`python3 tools/cbr1_components.py <SCAN_CBR1_STEREO_CSV> --expected 14794` verlangt eindeutige, lückenlose Indizes je Pose, die erwartete Gesamtzahl und endliche Normalfehler aller drei Varianten. Keine Ergänzung fehlender Linien (Pose 6 enthält sechs). Pro Wert e die drei Beiträge P = Posenmittel, L = Linienmittel innerhalb der Pose minus P und R = e minus Linienmittel bilden. Mit Beobachtungsgewicht gilt für die Mittel der Quadrate e² = P² + L² + R² im Mittel, nicht punktweise. Das Werkzeug prüft die Identität. Keine Korrektur aus Prüfwerten, keine unabhängigen Varianz- oder Unsicherheitskomponenten.

| Modell | RMS mm | Mittel P² mm² | Mittel L² mm² | Mittel R² mm² |
|---|---:|---:|---:|---:|
| Stereo | 0,147467 | 0,015573988 | 0,000226494 | 0,005946165 |
| Δu konstant | 0,092226 | 0,002436259 | 0,000136337 | 0,005933068 |
| Δu ∝ 1/Z² | 0,079372 | 0,000184377 | 0,000162984 | 0,005952571 |

Der Gewinn steckt im Posenmittel, nicht in der lokalen Streuung. R erklärt 94,49 % der verbleibenden Quadratsumme; Posen 5 und 6 liefern 59,26 % der R-Quadratsumme. Zusatzkontrolle über `SCAN_CBR1_WINDOWS_CSV`: innerhalb jeder Pose und Linie nach primärer JPEG-Zeile sortieren, nur direkt aufeinanderfolgende Paare mit Abstand zwei Zeilen für die Korrelation von R verwenden. Pose 5: 479 Paare, Pearson 0,055, RMS der Differenzen 0,22284 mm; Pose 6: 2.155 Paare, 0,029 und 0,13775 mm. Keine zeitliche Wiederholprüfung; weder Zufallsrauschen noch ein bestimmter Sensor als Ursache nachgewiesen. Weitere Versuche zur Linienmitte separat gegen R und absolute Fehler prüfen.

## Helligkeitsspitzen und Linienmitte – getrennte Kameraprobe

Im obigen Stereo-Replay optional `SCAN_CBR1_CENTER=jpeg`, `rle` oder `both` zusätzlich setzen, je Lauf neue CSV-Pfade. Nur `extended` nach der Zuordnung verändern. Im Rohbild den zusammenhängenden Lauf am gerundeten Treffer verwenden, mit den bisherigen adaptiven Gewichten (inkl. RLE-Restbits). Jeden Beitrag zum Schwerpunkt auf die Hälfte des höchsten Laufgewichts begrenzen. Bei Einzelpixel, fehlendem Kontext oder unvollständigem Lauf ursprüngliche Spalte behalten. Keine Mittelung über Bildzeilen. Korrektur ∝ 1/Z² je Durchlauf neu aus den anderen acht Posen bestimmen. Vergleich aller 14.794 identischen IDs; ohne Schalter exakt vorherige Stereo-Werte, andere sieben Zuordnungsvarianten unverändert.

| Schwerpunkt begrenzt | Normalen-RMS mm | max. absolut mm | R mm² | über 0,3 mm absolut | Posen mit geringerem RMS |
|---|---:|---:|---:|---:|---:|
| nein | 0,079372 | 0,646097 | 0,005952571 | 71 | – |
| JPEG | 0,077683 | 0,671747 | 0,005685666 | 76 | 6/9 |
| RLE | 0,076383 | 0,669686 | 0,005455348 | 57 | 7/9 |
| beide | 0,074237 | 0,695323 | 0,005151568 | 57 | 6/9 |

Beidseitig sinkt R um 13,46 % und der RMS um 6,47 %, aber Posen 1, 2 und 9 verschlechtern sich. Maximum immer Pose 4, Index 133, Linie 6: JPEG-Spitze 40 DN, RLE-Spitze 256 DN im zentralen Profil, kein Vollanschlag. Primärpfad bereits vorher dort nicht auswertbar. Bei JPEG-Änderung zusätzlich vier nicht auswertbare Primärwerte (Pose/Index 1/1368, 2/1183, 5/1256, 9/1495); nicht aus der Stereoauswertung entfernt. Keine Freigabe. Dieser Test prüft die Lage zur geschätzten Plattenebene, nicht die absolute Meshgenauigkeit oder Konformität mit einer Prüfnorm.

## Geteilte Sekundärtreffer im vollständigen Stereo-Kollektiv

`SHARED` protokolliert exakte Mehrfachbelegung der ursprünglichen verfeinerten RLE-Koordinaten je Pose. Über alle 14.794 Paare (anders als oben einschließlich nicht primär auswertbarer Werte) drei Gruppen: Pose 1 Indizes 1615/1619, Pose 4 Indizes 133/139, Pose 6 Indizes 28/32. Die ursprüngliche Suche in `evaluate_cbr1_laser_on_board` reserviert Treffer nicht über Primärzeilen hinweg.

Offline-Gegenprobe `SCAN_CBR1_SHARED_TEST=1` zusätzlich zum Stereo-Replay, nur für noch unveränderte `extended`-Beobachtungen: Werkslaserprojektion horizontal innerhalb ±2 px, eindeutiger gemessener Treffer innerhalb ±2 px um Originalspalte auf nächster projizierter Zeile, Zeilenwechsel maximal zwei, keine konkurrierende Belegung innerhalb 0,5 px. Keine Wahl anhand des Plattenfehlers. Ein Wechsel (`REPAIR`): Pose 4 Index 133 von Zeile 473 auf 471, Spalte 1255,442 → 1254,074 kalibriert. Index 139 bleibt auf 473. Pose 6 Index 28 projiziert außerhalb des Sensors (−1,869), nicht an den Bildrand klemmen.

Ergebnis negativ: Bei Index 133 sinkt der Strahlabstand mit Tiefenkorrektur von 0,24654 auf 0,04436 mm, der signierte Normalenfehler steigt betragsmäßig von −0,64610 auf −1,12107 mm. Gesamt-RMS 0,079372 → 0,079729 mm. Mit beidseitiger Gewichtsbegrenzung 0,074237 → 0,074569 mm, Maximum 1,10268 mm. Kleinere Strahlabstände beweisen keine korrekte Tiefenzuordnung. Kein Einsatz im Standardpfad. Kontrolllauf ohne Zusatzschalter: beide CSVs bytegleich zum vorherigen Stand.

## Primärpfad: erste nicht bestandene Plattenprüfung

`LengthFold.primary_miss` wiederholt für fehlende Primärwerte die identische Prüfsequenz mit dem aus den Testmarken ausgerichteten Plattenmodell. `BoardMiss` unterscheidet Parallelität, Tiefe, XY-Fenster, Markenabstand, Projektion, Stereoabstand und sonstigen Primärausfall. Nur die erste Ursache wird protokolliert. Im Stereo-Replay `MISS` nach Pose, Index und Linie lesen; Markenindex ab 0, vier große Marken nach den 38 kleinen. Positionen und Abstände sind Modellwerte, keine unabhängig gemessenen Abstände.

| `extended` | außerhalb XY-Fenster | zu nah an Marke | sonstige erste Ursache | Stereo-IDs |
|---|---:|---:|---:|---:|
| bisherige Mitte | 7 | 6 | 0 | 14.794 |
| `SCAN_CBR1_CENTER=both` | 7 | 10 | 0 | 14.794 |

Die sieben Fensterfälle überschreiten im Ausgangslauf die erlaubten XY-Grenzen um 1,20–21,30 µm. Der größte Normalenfehler (Pose 4, Index 133) hat Y = −8,001195 mm gegenüber der Grenze −8 mm. Diese Grenze ist nicht die nachgewiesene physische Glaskante. Der Stereo-Normalen-RMS dieser sieben liegt bei 0,255176 mm, der sechs Markenfälle bei 0,069347 mm. Die vier zusätzlichen Primärausfälle bei beidseitiger Begrenzung unterschreiten nur die 7,5-mm-Markenfreistellung als erste Prüfung. Das erklärt den Wechsel der auswertbaren Menge, nicht die Ursache des größten Tiefenfehlers. Keine Aufweichung der Prüfgrenzen. Beide Varianten reproduzieren ihre jeweiligen Stereo- und Satelliten-CSV bytegenau. Keine unabhängige Normabnahme.

## Ortsvergleich mit fester Zuordnung zur Referenz

Beim Stereo-Test zusätzlich `SCAN_CBR1_ZONES_CSV` auf neue Dateien setzen (A: ohne `SCAN_CBR1_CENTER`, B: `both`). `python3 tools/cbr1_zones.py A.csv B.csv --expected 14794` verlangt vollständige, eindeutige Beobachtungen und identische Linien je Pose/Index. XY aus dem Schnitt des primären Strahls mit der aus den Marken bestimmten Platte vor der Fensterprüfung. Für A und B nur XY aus A zur Gruppierung verwenden, nicht das geschätzte Stereo-Z. Diagnoseband: kleinster Abstand zur Grenze des Auswertefensters, unter 0 außerhalb, 0 bis unter 10 mm Rand, sonst innen. Kein physischer Plattenrand und keine Aussonderung. Die bisherigen beiden CSV-Exporte blieben für A und B bytegleich.

| Bereich | Anzahl | RMS A/B mm | max. absolut A/B mm |
|---|---:|---:|---:|
| Innen | 13.720 | 0,078725 / 0,073646 | 0,552861 / 0,527236 |
| Rand | 1.067 | 0,085031 / 0,078722 | 0,403527 / 0,387887 |
| Außerhalb | 7 | 0,255176 / 0,268497 | 0,646097 / 0,695323 |

Zusatzkontrolle: pro (Pose, Linie) mit beiden Bereichen je Bereich die mittlere quadratische Abweichung bilden, dann die 47 Gruppen gleich gewichten und die Wurzel ziehen. 892 Randbeobachtungen haben eine solche Vergleichsgruppe. A innen/Rand 0,087344/0,091981 mm, B 0,081276/0,082221 mm. Rand schlechter in 25/47 bzw. 23/47 Gruppen. Kein durchgängiger Randeffekt. B verschlechtert innen die Posen 1, 2 und 9, am Rand Pose 9. Pose 5 fällt bereits innen auf (A 0,155806 mm); sie hat zugleich die größte mediane unkorrektierte Stereotiefe (371,2 mm). Tiefe, Neigung, Signalprofil und Pose sind nicht unabhängig variiert. Keine Ursachenzuweisung und keine Freigabe anhand dieser Serie.

## Empfindlichkeit einschließlich der Tiefenkorrektur und Vollskalenprobe

`SCAN_CBR1_ZONES_CSV` ergänzt `dn0,dn1,dn0_half,dn1_half` (mm/px, Rohkamera-Reihenfolge). Anders als bei der früheren Konstantenprobe jetzt die komplette Funktion einschließlich `scale/Z²` nach jeder Spaltenänderung erneut auswerten. Zeilen und Zuordnung fest. Zentrale Differenzen mit 1e−4 und 5e−5 px, maximale absolute Differenz über alle drei Läufe < 2,7e−8 mm/px. Analytische Kontrolle bei rektifizierten Kameras: korrigiertes Z = Z²/(Z+k), k = scale/(Basis·f₂), Ableitungsfaktor Z(Z+2k)/(Z+k)². Kontrollläufe A/B: Stereo- und Satelliten-CSV unverändert.

Je 14.794 Werte. Pixeläquivalent = `depth_mm/hypot(dn0,dn1)` je Beobachtung, dann RMS. Kein gemessenes Sensorrauschen. A: Pose 5 gegenüber 1 Faktor 6,17 im Normalen-RMS, 3,01 in der geometrischen Empfindlichkeit (RMS der Gradientennorm), noch Faktor 2,05 im Pixeläquivalent (0,21909 vs. 0,10688). B: 0,20362 vs. 0,12090. Die größere Tiefe allein erklärt den Unterschied unter dem Modell gleicher Spaltenfehler nicht.

Zusatzprobe nach Sichtung der Daten, nicht unabhängig: Unter den 14.772 Paaren ohne Neuzuordnung zeigen 6.763 beidseitig Vollskala im zentralen Fünfpixelfenster. Dort steigt das Pixeläquivalent A→B von 0,11923 auf 0,12100 px, bei 4.556 ohne Vollskala sinkt es von 0,17620 auf 0,16316 px. Diese Gruppen sind ungleich über Posen verteilt. Vollskala im dekodierten JPEG beweist keine Sensorsättigung.

`SCAN_CBR1_CENTER=mixed`: auf allen Paaren nach Neuzuordnung bisherige Schwerpunkte bei beidseitiger Vollskala oder fehlendem Profil belassen, sonst Variante B. Keine Beobachtung entfernt.

| Variante | RMS mm | RMS px-Äquivalent | max. absolut mm | primär nicht verfügbar |
|---|---:|---:|---:|---:|
| A | 0,079372 | 0,145510 | 0,646097 | 13 |
| B (`both`) | 0,074237 | 0,139335 | 0,695323 | 17 |
| `mixed` | 0,074666 | 0,138980 | 0,693160 | 14 |

`mixed` mindert gegenüber B die Verschlechterung der Posen 1, 2 und 9, beseitigt sie nicht. Die bessere normierte Kennzahl ist kein besseres Gesamtergebnis in mm. Keine Freigabe und keine Änderung der aktiven Kalibrierung.

## Profilbreite relativ zum Kontrast bei fester Pose und Linie

`python3 tools/cbr1_profile_risk.py zones.csv profiles-A.csv satellite-A.csv` – für B nur die Zonen-Datei tauschen. Die Profile und Neuzuordnungen beziehen sich für beide auf die Ausgangsmessung A ohne CENTER-Schalter. Maß je Kamera: Halbwertsbreite geteilt durch (Peak−Hintergrund)/Vollskala. Mit dn0 und dn1 der jeweiligen Variante multiplizieren, euklidische Norm durch Gradientennorm teilen. Keine Anpassung an Fehlerwerte. Je (Pose, Laserlinie) vier gleich große Rangbereiche, Bindungen anteilig, dann gleiche Gewichtung der 62 Gruppen vor der Wurzel. Da sich die Gradienten geringfügig unterscheiden, sind Quartile nicht als paarweiser A/B-Test zu lesen.

14.772 auswertbare Profilpaare. 22 neu zugeordnete Beobachtungen separat, weil das ursprüngliche Profil nicht mehr am verwendeten Treffer liegt; alle 14.794 im Gesamt-RMS. RMS des Pixeläquivalents von niedrigem zu hohem Profilwert:

| Variante | Q1 | Q2 | Q3 | Q4 | Q4 > Q1 |
|---|---:|---:|---:|---:|---:|
| A | 0,146465 | 0,146168 | 0,144691 | 0,153007 | 43/62 |
| B | 0,138407 | 0,138332 | 0,140761 | 0,148564 | 45/62 |

Pose 5 widerspricht der erwarteten Rangfolge: Q1→Q4 A 0,233326→0,220725, B 0,209913→0,206792 px. Keine monotone, allgemein brauchbare Gewichtung; weder physikalisches Sigma noch Ausschlussregel. Dieselbe Plattenserie wie zuvor, keine unabhängige Abnahme.

## Dreizeiliger Linienfit auf der Kalibrierplatte (nur Archivtest)

Wie B, aber `SCAN_CBR1_CENTER=trace`. Je Rohkamera separat am selben gerundeten x die begrenzten Schwerpunkte der Zeilen y−1, y und y+1 ermitteln. Nur wenn beide Nachbarn höchstens 2 px vom mittleren Schwerpunkt und ihr Mittel höchstens 0,5 px davon abweichen, den Achsenabschnitt einer lokalen Ausgleichsgeraden bei y verwenden (arithmetisches Mittel der drei Spalten). Ansonsten B, bei fehlendem Zentrum die ursprüngliche Zuordnung. Kein Punkt entfernt. Gleicher Test der invers-quadratischen Korrektur mit acht Trainingsposen und einer Prüfpose. Jeweils 14.794 identische IDs und Linien. Betrags-P95: sortierter Index floor(0,95·n), ab null.

| Variante | RMS normal mm | P95 absolut mm | Maximum absolut mm |
|---|---:|---:|---:|
| A | 0,079372 | 0,167958 | 0,646097 |
| B | 0,074237 | 0,154878 | 0,695323 |
| trace | 0,057330 | 0,117809 | 0,717864 |

Alle neun Posen im RMS besser als A und B, Position 5 von 0,156595 über 0,145537 auf 0,109500 mm. Trotzdem 5.570 Einzelbeträge größer als A. Maximum erneut an Position 4, Index 133, Linie 6 (geteilter Sekundärtreffer außerhalb des Solverfensters). Feste A-Zonen: innen RMS 0,078725→0,056434, Rand 0,085031→0,064183, außerhalb 0,255176→0,275805 mm. Kontrolllauf B Zonen-CSV bytegleich zur Vorversion; trace Stereo- und Zonen-CSV bytegleich wiederholt.

Die Nachbarzeilen liefern nutzbare Information auf Ebenen, aber auch räumliche Korrelation. Keine Aussage über Detailerhaltung an Kanten, über absoluten Maßfehler eines Bauteils oder über die physische Ursache der höheren Abweichung in Pose 5. Kein Wechsel der produktiven Kalibrierung.

## Fünf Zeilen mit Geradenprüfung (Archivtest `SCAN_CBR1_CENTER=guard`)

Wie trace, jedoch begrenzte Schwerpunkte bei y−2 bis y+2. Lineare Ausgleichsgerade, Achsenabschnitt am mittleren Pixel nur bei fünf vollständigen Zentren mit maximal 0,35 px absolutem Residuum. Sonst mittlerer Einzelzeilenwert wie B. Experimentelle Toleranz, keine kalibrierte Unsicherheit. Synthetische Stufe nach der mittleren Zeile um ±1 px: trace verschiebt die Mitte um ±1/3 px, guard nicht. Gegenbeispiel bei +0,5 px: guard verschiebt um +0,2 px. Kein allgemeiner Kantenschutz.

14.794 identische IDs und Linien. RMS normal 0,052331 mm, P95 absolut 0,102124 mm, Maximum 0,704890 mm (Pose 4, Index 133). Alle neun Posen im RMS besser als trace: 0,020890 / 0,031113 / 0,037731 / 0,046172 / 0,108734 / 0,060659 / 0,051184 / 0,052172 / 0,022854 mm. Gegen A innen/Rand/außen RMS 0,051535 / 0,057789 / 0,270366 mm. Randmaximum schlechter als A (0,449968 vs. 0,403527 mm). Wiederverwendete Plattenserie, keine unabhängige Maßprüfung; Bauteilgegenprobe siehe raptor-tracking-replay-0.12.md. Keine Freigabe.

## Stufentest auf fünf Zeilen (`SCAN_CBR1_CENTER=step`)

`tools/cbr1_trace.rs`: Alternativ zur Geraden zwei parallele Segmente mit Sprung unmittelbar vor oder nach der mittleren Zeile. Ab 0,25 px geschätztem Sprung und mindestens 90 % weniger Fehlerquadratsumme bleibt der begrenzte Einzelzeilenwert erhalten, sonst wie guard. Beim synthetischen Halbpixel-Sprung bleibt die Mitte bei 24,0 statt 24,2 px. Keine Messung entfernt.

CBR1, dieselben 14.794 IDs: RMS normal 0,052331 → 0,056050 mm (+7,11 %), in jeder der neun Posen schlechter. Absolutes P95 0,102124 → 0,111270 mm, Maximum 0,704890 → 0,704223 mm (weiterhin Pose 4, Index 133). Guard-Kontrolllauf bytegleich im Zonenexport.

| Geänderte Zentren anhand du1/du2 (extended) | n | RMS guard → step (mm) |
|---|---:|---:|
| keine | 13364 | 0,052311 → 0,052309 |
| nur JPEG (754) oder nur RLE (634) | 1388 | 0,052285 → 0,082284 |
| beide | 42 | 0,059695 → 0,110426 |

Die Kalibrierkorrektur wird pro Variante neu geschätzt. Auch beidseitige Änderungen sind kein hinreichender Kantennachweis: bei 33 der 42 wächst der absolute Fehler. Das ist keine Prüfung der räumlichen Übereinstimmung beider Sprünge. Kein Standardwechsel.

## Kontrollierte Bildstufen mit bekannter Mitte

`rustc --edition 2024 -O tools/cbr1_edge_sweep.rs -o "$TMPDIR/edge_sweep" && "$TMPDIR/edge_sweep"` (Tests mit `--test`). 32 Subpixelphasen × fünf Steigungen von −0,4 bis +0,4 px/Zeile × drei Gaußbreiten σ = 0,8/1,3/2 px × beide Seiten × beide Vorzeichen. Bei Nullsprung sind Seite und Vorzeichen Wiederholungen. Je Pixel acht horizontale Abtastungen, Grundwert 40, Amplitude 160, deterministisches additives Rauschen ±0 oder ±3 in 8-Bit-Einheiten, 8 Bit aus denselben 10-Bit-Werten. Kein JPEG, kein Speckle, keine vertikale Unschärfe, kein kalibriertes Sensormodell. Bekannte mittlere Suchspalte; keine Prüfung der Assoziation. 30.720 Auswertungen ohne fehlende Mitte, Ausgabe bei Wiederholung identisch. RMS in Pixeln; changed = andere Mitte als guard, keine Erkennungsquote.

```text
bits noise jump n single_rms trace_rms guard_rms step_rms changed
8 0 0 1920 0.017676 0.010176 0.008180 0.008180 0
8 0 0.25 1920 0.017676 0.083941 0.100313 0.073171 940
8 0 0.5 1920 0.017676 0.166955 0.200144 0.017676 1920
8 0 1 1920 0.017676 0.259138 0.017676 0.017676 0
8 3 0 1920 0.034172 0.019767 0.015140 0.015140 0
8 3 0.25 1920 0.034172 0.085856 0.101321 0.082904 696
8 3 0.5 1920 0.034172 0.168079 0.200811 0.055532 1822
8 3 1 1920 0.034172 0.235087 0.097409 0.034172 103
10 0 0 1920 0.016544 0.009591 0.007470 0.007470 0
10 0 0.25 1920 0.016544 0.083882 0.100276 0.073088 936
10 0 0.5 1920 0.016544 0.166942 0.200138 0.016544 1920
10 0 1 1920 0.016544 0.258810 0.016544 0.016544 0
10 3 0 1920 0.033995 0.019729 0.015130 0.015130 0
10 3 0.25 1920 0.033995 0.085861 0.101308 0.083202 684
10 3 0.5 1920 0.033995 0.168075 0.200809 0.053965 1831
10 3 1 1920 0.033995 0.235154 0.094645 0.033995 96
```

Ohne Stufe ändert step in diesem Modell nichts gegenüber guard, obwohl das Plattenarchiv zahlreiche Änderungen zeigt. Der synthetische Test bildet die realen Störungen also nicht hinreichend ab. Bei 0,5 px unter Rauschen reduziert step den Fehler deutlich, bleibt aber hinter der Einzelzeile zurück. 0,25 px ist an der Entscheidungsschwelle besonders kritisch. Keine Ableitung von Millimeterpräzision oder Freigabe aus diesen Bildfehlern.

## Digitale Obergrenze und Blockphase der Originalprofile

`python3 tools/cbr1_step_phase.py windows.csv guard69.csv step70.csv` mit dem ursprünglichen `SCAN_CBR1_WINDOWS_CSV` und den beiden `SCAN_CBR1_SATELLITE_CSV` (guard, step). Identitätsprüfung über Pose, Index, Linie und Kamera; `extended`, swap=true. Gezählt wird eine Änderung von du1 (JPEG) bzw. du2 (RLE), nicht jeder intern erkannte Sprung. Fenster beziehen sich auf die ursprüngliche Zuordnung, nicht auf neu zugeordnete Zentren. Obergrenze: mindestens ein Pixel bei ±2 Spalten um das gerundete Zentrum mit exakt 255 bzw. 1023 DN; kein Beweis für Sensorsättigung.

| Kamera | mit Obergrenze | ohne Obergrenze | Zeile mod 8 = 0 | übrige vorhandene Phasen |
|---|---:|---:|---:|---:|
| JPEG | 390/8641 (4,513 %) | 406/6153 (6,598 %) | 195/3656 (5,334 %) | 601/11138 (5,396 %) |
| RLE | 313/8338 (3,754 %) | 363/6456 (5,623 %) | 76/1786 (4,255 %) | 600/13008 (4,613 %) |

Keine Häufung am ersten Blockzeilenpixel. JPEG nur gerade Zeilen (0,2,4,6), letzte Zeile vor Blockwechsel nicht geprüft. Die geringere Änderungsquote am digitalen Maximum gilt in jeder beobachteten Phase beider Kameras. Helligkeit, Linienbreite und Pose nicht kontrolliert; keine Kausal- oder Genauigkeitsaussage, kein Filter.

## Vollständige Zeilen als Offline-Kontrolle

Zusätzlich `SCAN_CBR1_ALL_ROWS=1` bei `private_cbr1_lengths` mit `SCAN_CBR1_STRIPE_TEST=1` und je `SCAN_CBR1_CENTER=guard` bzw. `step`. Neue CSV-Pfade pro Lauf. `evaluate_cbr1_laser_on_board_all_rows` nutzt dieselben geometrischen Bedingungen, aber Schrittweite 1 statt 2 auf der Primärseite. Der Archivtest überspringt außerdem die spätere Ausdünnung und prüft vor jeder Änderung, dass die alte Auswahl aus den geraden Zeilen exakt dieselben Stereo-Koordinaten und Linien ergibt. Kein Wechsel in der aktiven Kalibrierung.

Neun Posen, 50.753 Beobachtungen, davon 25.376 auf ungeraden JPEG-Zeilen. Die 14.794 alten Beobachtungen bleiben enthalten. Die folgenden RMS-Werte normal zur Platte (mm) trennen geänderte Grundgesamtheit und geänderte Verarbeitung:

| Berechnung / Auswertung | guard | step |
|---|---:|---:|
| alte Auswahl / alte Auswahl | 0,052331 | 0,056050 |
| alle / alte Auswahl | 0,052796 | 0,056486 |
| alle / alle | 0,051238 | 0,055095 |

Die Gesamtzahl lässt keine Genauigkeitssteigerung ableiten. Die dichte Verarbeitung verändert auch den Nachbarschaftskontext und die pro Fold geschätzte Korrektur. Keine unabhängige Referenz.

`cbr1_step_phase.py` mit dichten Fenstern und beiden dichten Varianten: JPEG-Zeilen 7 und 0 zusammen 719/12708 (5,658 %) gegenüber 1985/38045 (5,218 %) innen; RLE-Gegenprobe 608/12773 (4,760 %) gegenüber 1744/37980 (4,592 %). JPEG-Phase 7 allein 372/6358 (5,851 %). Kleiner deskriptiver Unterschied, keine isolierte JPEG-Ursache; benachbarte Zeilen sind abhängig. Kein Blockfilter.

## Überlappende Zeilenfenster im Training

Dichte guard-Reihe: Pearson-Korrelation der vorzeichenbehafteten Ebenenfehler (Zonen-CSV `depth_mm`) in derselben Pose und Laserlinie, Abstand über Original-JPEG-Zeile `v`. Nur eindeutige (Pose, Linie, v) für diese Paarstatistik, kein Ausschluss im Kalibriervergleich. Gepoolt ohne Trendabzug; keine unabhängige Sensorrauschmessung.

| Abstand in Zeilen | 1 | 2 | 3 | 4 | 5 | 8 | 16 | 32 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Paare | 50324 | 50112 | 49901 | 49693 | 49493 | 48895 | 47351 | 44426 |
| r | 0,7516 | 0,6085 | 0,4166 | 0,2765 | 0,1841 | 0,1489 | 0,1353 | 0,1331 |

A/B wie oben, `SCAN_CBR1_CENTER=guard` und `SCAN_CBR1_ALL_ROWS=1`, nur B zusätzlich `SCAN_CBR1_OVERLAP=1`. Nur für die beiden sekundären Offset-Schätzungen im Training: pro Beobachtung 5 geteilt durch die Summe von max(0, 5−|Δv|) derselben Pose und Linie einschließlich eigener Zeile. Normierung innerhalb jeder Pose, Posen weiterhin gleichgewichtet. Nominale Fenster, nicht tatsächliche Kovarianz: Einzelzeilenrückfälle und Sekundärfenster nicht modelliert. Testpose bleibt ausgeschlossen, Bewertung ungewichtet.

50.753 identische IDs, Linien und Plattenkoordinaten, Kontroll-CSV bytegleich zum Vorlauf. RMS 0,051237930 → 0,051237083 mm (−0,00165 %); P95 absolut 0,100633 → 0,100653 mm. RMS in Posen 3, 6 und 8 schlechter. Kein praktisch belegter Vorteil der Umgewichtung für diesen Offset; keine Änderung an aktiven Profilen oder Standardverfahren.

## Übertragbarkeit der Abweichungen zwischen Posen

`python3 tools/cbr1_field.py stereo.csv windows.csv --expected 50753` (dicht, guard). Original-JPEG-Koordinaten vor Neuzuordnung, 160×120 px pro Feld, unkorrigiertes Stereo-Z in 50-mm-Gruppen. Pro Zelle und Pose ein Mittelwert des vorzeichenbehafteten Plattenfehlers `depth_mm`. Vergleich gegen den gleichgewichteten Mittelwert der anderen Posen dieser Zelle (mindestens zwei). Keine Korrektur der Messdaten. Deskriptiv: zugrunde liegende Kalibrier-Folds teilen Trainingsdaten; keine unabhängige Validierung. RMS jeweils über dieselben unterstützten Posen-Zellen, nicht über Einzelpunkte.

```text
model pose_cells supported same_sign rms_mm difference_rms_mm
line 62 62 31 0.018794 0.019482
depth 13 11 7 0.014999 0.016509
field 451 446 231 0.023743 0.025186
line_row 562 562 329 0.023940 0.024395
line_field 576 480 286 0.025103 0.026431
line_field_depth 587 240 139 0.026024 0.028806
```

Kein Modell reduziert den RMS der Zellmittel. Bildfeld allein: 51,79 % gleiches Vorzeichen; Gegenprobe step 222/446 und 0,023610 → 0,025156 mm. Keine feste Feldkorrektur. Das schließt feiner strukturierte Verzerrung nicht aus.

Pose 5 (mittleres raw_z_mm 370,6 mm) liefert 5156/50753 Beobachtungen, aber 40,97 % der Summe der quadrierten guard-Fehler. RMS je Linie 0,0988–0,1094 mm, absoluter Median über alle Linien 0,06216 mm. Aus Zonen-CSV: RMS von hypot(dn0,dn1) 0,71494 mm/px. RMS von depth_mm/hypot(dn0,dn1) 0,14399 px gegenüber 0,07217–0,10896 px in den anderen Posen. Nur linearisierte äquivalente Verschiebung, keine gemessene Pixelunsicherheit. Die erhöhte geometrische Empfindlichkeit allein erklärt den Unterschied nicht. Plattenstellung und Entfernung sind nicht unabhängig variiert.

## Pose 5: Kontrast und Halbwertsbreite getrennt je Kamera

`python3 tools/cbr1_profile_risk.py guard-zones.csv profiles.csv reference-satellite.csv --metric jpeg_contrast` (auch rle_contrast, jpeg_width, rle_width, combined). Alle Exporte dicht, Profile vor Umzentrierung, Satelliten-CSV **ohne** SCAN_CBR1_CENTER, damit du1/du2 nur Neuzuordnungen kennzeichnen. Guard-Satelliten-CSV wäre hier falsch: enthält auch reguläre Subpixelverschiebungen. Pro Pose und Linie nach aufsteigendem (Peak−Hintergrund)/Digitalmaximum bzw. Breite sortiert, Quartile mit geteilter Masse bei Gleichstand. RMS der geometrisch normierten Abweichung (äquivalente px), Linien gleich gewichtet. Keine Fehlerkorrektur.

Pose 5: Median Peak RLE 674/1023, JPEG 188/255, mediane Breite 4,36 bzw. 4,05 px. Innerhalb der sieben Linien:

| Merkmal | Q1 | Q2 | Q3 | Q4 | Linien Q4 schlechter als Q1 |
|---|---:|---:|---:|---:|---:|
| JPEG Kontrast | 0,143074 | 0,144951 | 0,143085 | 0,147667 | 4 |
| RLE Kontrast | 0,141499 | 0,146456 | 0,146464 | 0,144349 | 3 |
| JPEG Breite | 0,142753 | 0,142810 | 0,140661 | 0,152319 | 5 |
| RLE Breite | 0,142334 | 0,145137 | 0,147031 | 0,144284 | 4 |

Kein monotoner Kontrasteffekt; das breiteste JPEG-Quartil allein erklärt nicht das hohe Grundniveau. Über alle 62 Pose-Linien-Gruppen ist das breiteste Quartil bei JPEG 43-mal und bei RLE 47-mal schlechter als das schmalste. Korrelation, kein Beweis optischer Defokussierung. Keine Belichtungsänderung oder Filterung.

Gesamt 50.753 Beobachtungen, RMS 0,100455 px. Für combined zwei neu zugeordnete Beobachtungen separat, 51 nicht auswertbare Profilpaare (36/12/3 in Posen 1/2/9; keine in Pose 5) separat, aber in Gesamtwerten enthalten. Diese 51 tragen 6,22 % der normierten und 1,84 % der metrischen Fehlerquadratsumme bei. Maximaler Betrag in dieser Gruppe 0,660364 mm (Pose 2, Index 2507, Linie 1).

## Gaußprofil gegen begrenzten Schwerpunkt (nur Offline-Test)

`tools/cbr1_trace.rs`, `SCAN_CBR1_CENTER=gauss` statt `guard`, jeweils `SCAN_CBR1_ALL_ROWS=1`, `SCAN_CBR1_STRIPE_TEST=1` im Archivtest `private_cbr1_lengths`. Gleicher Fünfzeilenvergleich; pro Zeile quadratischer Fit von log(Signal) mit Signal² als Gewicht, Hintergrundmittel aus ±10…12 px. Rückfall auf begrenzten Schwerpunkt bei weniger als fünf Samples, Sättigung, nichtpositivem Signal, ungültiger Parabel, Scheitel außerhalb des Laufs, Verschiebung >0,5 px oder relativem L2-Fehler >10 %. Experimentelle Grenzen, keine Unsicherheitskalibrierung.

`tools/cbr1_edge_sweep.rs`: gerade synthetische Gaußlinien mit ±3 DN Rauschen, je 1.920 Fälle: RMS 8 Bit 0,015140 → 0,008091 px; 10 Bit 0,015130 → 0,008056 px. Bei 0,5 px Stufe weiter 0,200215 bzw. 0,200186 px. Das synthetische Profil begünstigt das Modell.

Archiv: alle 50.753 eindeutigen Schlüssel (Pose, Index, Linie) paarweise identisch. 16.041 Zentrenpaare beidseitig verändert, 6.455 nur JPEG, 5.971 nur RLE, 22.286 unverändert. Plattenkoordinaten ändern sich genau bei den 22.496 veränderten Primärstrahlen und sind daher kein stabiler Vergleichsschlüssel. Wiederholung der guard-Zonentabelle byteidentisch zur bisherigen Kontrolle.

| Abstand zur Plattenebene (mm) | guard | gauss |
|---|---:|---:|
| RMS | 0,051238 | 0,054762 |
| P95 Betrag | 0,100633 | 0,108985 |
| Maximum Betrag | 0,705173 | 0,750762 |
| RMS Pose 5 | 0,102898 | 0,108516 |

Nur Posen 1, 2 und 9 besser, Gesamt-RMS um 6,88 % schlechter. Keine Übernahme in die aktive Kalibrierung. Interne Plattenkontrolle, keine unabhängige Abnahme des Scanners oder des Meshs.

## Einzelkamera-Kontrolle des Gaußmodells

Vier Archivdurchläufe wie oben, nur `SCAN_CBR1_CENTER` variiert. `gauss-jpeg` ändert nur IR2/JPEG (kalibrierte Primärkamera), `gauss-rle` nur IR1/RLE (sekundär), jeweils gegen `guard` auf der anderen Seite. Für alle 50.753 Beobachtungen stimmten Pose, Index und Linie überein; du1 und du2 der Variante `extended` entsprachen jeweils exakt dem zugehörigen Einzelwert der beiden Kontrollen. Beide Kontroll-Zonentabellen waren bytegleich zum vorigen Versuch.

| Modus | RMS mm | P95 Betrag mm | Max. Betrag mm | RMS gegenüber guard |
|---|---:|---:|---:|---:|
| guard | 0,051238 | 0,100633 | 0,705173 | Referenz |
| gauss-jpeg | 0,052514 | 0,103408 | 0,739297 | +2,49 % |
| gauss-rle | 0,053704 | 0,106403 | 0,716641 | +4,81 % |
| gauss | 0,054762 | 0,108985 | 0,750762 | +6,88 % |

Über die Posen zusammengefasst steigt der RMS bei jeder der sieben Laserlinien in beiden Einzelversuchen. Nach Pose verbessert sich JPEG nur in Pose 2, RLE in 1, 2 und 9. Die Verschlechterung entsteht also schon bei einseitigem Modellwechsel. Kein Beleg für schlechtere Hardware oder einen ursächlichen Kompressionseffekt: Kamera, Blickrichtung und Kodierung wurden nicht vertauscht. Keine Auswahl des Verfahrens anhand der Testpose, kein Wechsel im Produktivpfad.

## Einfluss der Zeilenauswahl auf den Gaußvergleich

`SCAN_CBR1_CENTER=gauss-fixed` nutzt die Kontinuitätsentscheidung von `guard` (max. 0,35 px Abweichung zur Geraden), wertet die einmal ausgewählten ein oder fünf Zeilen aber mit dem Gaußschätzer samt unverändertem Rückfall aus. Der synthetische Regressionstest `fixed_support_uses_guard_decision_near_jump` reproduziert bei 0,875 px Stufe eine Differenz von rund 0,35 px durch Umschalten. Das ist keine reale Stufenmessung.

Drei Archivläufe, 50.753 gleiche Schlüssel, Zonentabellen beider Kontrollen bytegleich zu vorher. Gegenüber `gauss` ändern sich 674 Zentrenpaare (1,328 %; 268 nur JPEG, 399 nur RLE, 7 beide). RMS 0,053222 mm, P95 Betrag 0,105777 mm, Maximum 0,711698 mm. Das beseitigt 44,53 % des zusätzlichen mittleren Fehlerquadrats von `gauss` gegenüber `guard` einschließlich der erneuten Offsetbestimmung. Der RMS bleibt 3,87 % schlechter als `guard`. Damit ist die wechselnde Zeilenauswahl eine Teilursache des schlechteren Versuchsergebnisses, keine Erklärung für USB-Aussetzer. Nur offline; keine Änderung der aktiven Kalibrierung.

## Stetiges Zeilengewicht statt harter Umschaltung

`SCAN_CBR1_CENTER=soft` bzw. `symmetric`, sonst wie zuvor. Bei vollständigen fünf Zeilen und maximaler Abweichung d zur Ausgleichsgeraden: t = clamp((Ende − d)/0,20 px, 0, 1); Anteil des Fünfzeilenmittels t²(3−2t), Rest zentrale Messung. Ohne vollständige Nachbarschaft nur zentrale Messung. Keine Gaußanpassung. Die Stetigkeit gilt nur für die Gewichtung, nicht für die vorgelagerte Peakzuordnung.

| Modus (Intervall px) | RMS mm | P95 Betrag mm | Maximum Betrag mm |
|---|---:|---:|---:|
| guard (hart 0,35) | 0,051238 | 0,100633 | 0,705173 |
| soft (0,20–0,40) | 0,052916 | 0,104744 | 0,714633 |
| symmetric (0,25–0,45) | 0,050323 | 0,100275 | 0,705696 |

50.753 identische Schlüssel, Kontrollläufe guard und soft bytegleich zu ihren vorigen Zonentabellen. Symmetrische Variante RMS −1,79 %, Pose 5 von 0,102898 auf 0,099093 mm. Explorativ, derselbe Datensatz wurde mehrfach untersucht.

`tools/cbr1_edge_sweep.rs`: guard springt im 8-Bit-Test bei 0,872 px um 0,349 px, soft bleibt im getesteten Verlauf unter 0,05 px je Schritt. Bei 1 px Stufe und ±3 DN Rauschen steigt dagegen der RMS mit symmetric bei 10 Bit von 0,094645 auf 0,111972 px, mit soft fällt er auf 0,051395 px. Ohne Rauschen 0,016544 / 0,078779 / 0,021097 px (guard / symmetric / soft). Der bessere Plattenwert reicht angesichts schlechterer Stufentreue nicht zur Freigabe. Keine Änderung der aktiven Kalibrierung.

## Stufenmodell mit vier zusätzlichen Kontextzeilen

`SCAN_CBR1_CENTER=sustained` gegen `symmetric`, sonst gleicher Archivtest. Auf neun aufeinanderfolgenden Zeilen wird eine Gerade mit zwei parallelen Segmenten verglichen (Trennung unmittelbar vor oder nach der Zielzeile). Nach Projektion von Konstante und Steigung aus Daten und Stufenschablone ergibt die skalierte Schablone die Sprunghöhe. Je Trennung Produkt zweier kubischer Rampen: erklärte Fehlerquadratsumme 80–95 %, Betrag der Höhe 0,15–0,35 px. Das größere Produkt gewichtet die zentrale Zeile gegen `symmetric`. Die vier äußeren Zeilen gehen nicht ins Mittel ein. Fehlt Kontext, bleibt `symmetric` erhalten. Experimentelle Werte, keine Wahrscheinlichkeiten.

`tools/cbr1_edge_sweep.rs`: identische fünf Innenzeilen mit vier ergänzten Zeilen; alle bisherigen Ergebnisspalten reproduziert. RMS in px bei 10 Bit und ±3 DN, je 1.920 Fälle:

| Sprung px | guard | symmetric | sustained | step |
|---|---:|---:|---:|---:|
| 0 | 0,015130 | 0,015130 | 0,015133 | 0,015130 |
| 0,25 | 0,101308 | 0,101308 | 0,083064 | 0,083202 |
| 0,50 | 0,200809 | 0,200446 | 0,059191 | 0,053965 |
| 1 | 0,094645 | 0,111972 | 0,041302 | 0,033995 |

Die simulierten Stufen entsprechen dem Modell; keine unabhängige 3D-Kantenprüfung. Auf der Platte 50.753 gepaarte Schlüssel; `symmetric` bytegleich zur vorigen Zonentabelle. `sustained` RMS 0,050486 mm (+0,32 % gegen symmetric, −1,47 % gegen guard), P95 Betrag 0,100535 mm, Maximum 0,705664 mm. In allen neun Posen etwas schlechter als symmetric. Von 988 veränderten Paaren betreffen 443 nur JPEG, 539 nur RLE und 6 beide. Das ist keine Stereo-Bestätigung von Kanten. Für eine solche Prüfung wären korrespondierende Zeilen und die Projektion eines Tiefensprungs in beide Kameras zu berücksichtigen. Keine Freigabe für die aktive Kalibrierung.

## Stereo-Prüfung der Stufenhypothese

`SCAN_CBR1_CENTER=stereo-step` projiziert beide geschätzten Abschnittsenden am JPEG-Schnitt über die werkseitige gekrümmte Laserfläche, Extrinsik und RLE-Kamera inklusive Verzeichnung und Spiegelung. Beide projizierten Zeilen müssen innerhalb ±0,75 px des RLE-Schnitts liegen. Die projizierte Spaltendifferenz abzüglich RLE-Steigung × Zeilendifferenz muss 0,5–2 mal dem vorzeichenbehafteten RLE-Sprung entsprechen. Die kleinere Modellgewichtung gilt für beide Augen, sonst bleibt `symmetric`. Nur ein relativer Vergleich auf bereits zugeordneten Beobachtungen, keine absolute Korrespondenzprüfung. Versuchstoleranzen, keine Kalibrierunsicherheiten.

Archiv: `symmetric` bytegleich zur Kontrolle. 50.753 identische Schlüssel. Nur zwei Zentrenpaare ändern sich statt 988 im Einzeltest. Beide Plattenabweichungen steigen im Betrag (Pose/Index/Linie 2/1162/1: 0,077563 → 0,089536 mm; 4/3785/4: 0,042927 → 0,044731 mm). Gesamt-RMS 0,05032346 statt 0,05032304 mm, praktisch unverändert. Kein Nachweis realer Kanten.

`tools/cbr1_edge_sweep.rs`, Test `mirrored_stereo_sweep_includes_unconfirmed_cases` mit `--nocapture`: idealisierte Spiegelprojektion, unterschiedliche Rauschfolgen ±3 DN, 8/10 Bit ohne JPEG-Codec, je 1.920 Fälle einschließlich Rückfällen. Disparitäts-RMS in Pixeln, keine Millimeter:

| Sprung je Auge | bestätigt | symmetric | stereo-step |
|---|---:|---:|---:|
| 0 | 0 | 0,022523 | 0,022523 |
| 0,25 | 921 | 0,201478 | 0,183910 |
| 0,50 | 1827 | 0,400038 | 0,129735 |
| 1 | 1753 | 0,195092 | 0,068964 |

Keine Übernahme in die aktive Kalibrierung. Reale Stufen mit bekanntem Maß, Verdeckungen und Wiederholungsmessungen fehlen für die Abnahme.

## CBR1: gebrochene IR1-Zeile statt Rundung

`private_cbr1_lengths`, `SCAN_CBR1_ALL_ROWS=1`, `SCAN_CBR1_CENTER=fractional` gegen `symmetric`, jeweils `extended` und `depth_stereo_control`. Die Werkslaserfläche projiziert das symmetrische JPEG-Zentrum in die RLE-Kamera, ohne die Testplattenhöhe zu verwenden. Zwischen gemessener 10-Bit-Zeile und direkter Nachbarzeile linear interpolieren (Zielabstand höchstens eine Zeile, Spaltendifferenz höchstens 2 px, beide Zentren erforderlich). Sonst symmetrische Kontrolle behalten. Nur im Test; keine Kantenfreigabe.

Identische 50.753 Schlüssel (Pose, Index, Linie), 50.602 Interpolationen, keine verlorenen Beobachtungen. Wiederholung mit identischen numerischen Stereo-CSV-Werten. Disparitätskorrektur je Variante auf den übrigen acht Posen neu gelernt.

| mm | symmetrisch | gebrochene Zeile |
|---|---:|---:|
| Normalenfehler RMS | 0,050323 | 0,049987 |
| Betrag P95 | 0,100275 | 0,099468 |
| Betrag Maximum | 0,705696 | 0,706146 |
| Strahlabstand RMS | 0,044471 | 0,012375 |

Normalen-RMS −0,668 %, acht von neun Posen besser, Pose 4 schlechter (0,045610 → 0,045721 mm). Der stark reduzierte Strahlabstand ist durch die Projektionsbedingung mitbedingt und kein unabhängiger Genauigkeitsnachweis. Dieselbe Platte wurde zur Entwicklung benutzt. Keine Abnahme nach ISO 10360-13, keine Aussage über reale Kanten oder Maßhaltigkeit eines Meshes.

## Mehrfach belegte Zeilen: Gegenprobe zu Pose 4

Pose 4, Linie 6: Indizes 268/274/280 nutzen exakt dieselbe sekundäre Messung (1255,44152; 473), obwohl die Werksprojektionen bei Zeilen 471,25/472,32/473,39 liegen. Index 274 allein erhöht die Summe der Fehlerquadrate um 0,10964 mm², netto über Pose 4 +0,04116 mm². Über alle Posen verschlechtert `fractional` gegenüber `symmetric` den Normalen-RMS bei 4826 Beobachtungen mit geteilter Ausgangsmessung (0,060506 → 0,061709 mm), bei den übrigen 45927 verbessert er sich (0,049131 → 0,048591 mm).

Zwei zusätzliche `SCAN_CBR1_CENTER`-Gegenproben mit identischem Aufbau und jeweils 50753 Schlüsseln:

- `bracket`: für Abstände >1 bis 2 Zeilen beide Nachbarzeilen separat und eindeutig innerhalb ±2 Spalten suchen. Drei zusätzliche Treffer. Bei Index 268 sinkt der Strahlabstand von 0,24605 auf 0,00816 mm, aber der absolute Normalenfehler steigt von 0,70615 auf 1,00900 mm. Gesamt-RMS 0,050088 mm. Nicht übernehmen.
- `fractional-unique`: bei exakt geteilter Ausgangskoordinate innerhalb der Pose symmetrische Messung beibehalten, sonst `fractional`. 45892 Interpolationen, kein Entfall. Unkorrigierte Stereo-Residuen je Schlüssel gegen den jeweils gewählten Kontrolllauf exakt geprüft. Korrektur neu trainiert je Fold. Normalen-RMS 0,049841 mm (−0,957 % gegenüber `symmetric`), P95 absolut 0,099378 mm, Maximum 0,705989 mm, Strahlabstand RMS 0,025220 mm. Alle neun Posen im RMS besser als `symmetric`, Pose 4 jetzt 0,045534 mm. Maximum weiterhin leicht schlechter als `symmetric`.

Die Regel wurde nach Sichtung dieser Platte gewählt; die neun Folds ersetzen keine unabhängige Bestätigung. Exakte Gleichheit der Ausgangskoordinate erfasst nicht alle überlappenden Fenster. Keine aktive Profiländerung.

## Gemeinsame Reservierung der Sekundärtreffer

`private_cbr1_lengths`, `SCAN_CBR1_ALL_ROWS=1`, `SCAN_CBR1_CENTER=fractional-unique`, `extended`, Vergleich mit/ohne `SCAN_CBR1_GROUP_TEST=1` (nicht mit `SCAN_CBR1_SHARED_TEST` kombinieren). `evaluate_cbr1_laser_on_board` minimiert den Bildabstand je Primärtreffer unabhängig. Die Gegenprobe reserviert die Ausgangskoordinaten in der Pose und prüft Vorschläge der Werkslaserprojektion für mehrfach belegte IR1-RLE-Peaks gemeinsam. Nur vollständig auflösbare Gruppen mit eindeutigen Zielansprüchen, maximal zwei Zeilen Versatz und gemessenem Peak in ±2 Spalten; kein Freigeben alter Treffer für andere Gruppen. Keine Verwendung des Testplattenfehlers für den Wechsel. Dieselbe Zuordnungskontrolle wie zuvor für die anschließende Interpolation: ursprünglich geteilte Treffer bleiben bei symmetrischer Zentrierung.

Alle 50753 Schlüssel erhalten, Kontrolle ohne Schalter numerisch identisch. 1223 Zeilenwechsel (1221 aus Zweier-, zwei aus Dreiergruppen); danach noch 2487 Beobachtungen mit geteilter Sekundärkoordinate vor der Zentrierung. Nur 561 der 1223 Wechsel haben kleineren absoluten Normalenfehler. RMS dieser Teilmenge 0,064537 → 0,080716 mm. Gesamt-RMS 0,049841 → 0,050411 mm, Betrag P95 0,099378 → 0,099831 mm, Maximum 0,705989 → 1,066870 mm (Pose 4, Index 268). Nur Posen 3 und 8 verbessern sich im RMS. Strahlabstand RMS dagegen 0,025220 → 0,023434 mm.

Entscheidung: keine Freigabe. Eindeutigkeit im ganzzahligen Zeilenraster ist kein ausreichendes physikalisches Kriterium. Eine gemeinsame Sekundärmessung ist nicht zwangsläufig eine Fehlzuordnung. Für weitere Vergleiche die Stützstellen und ihre Abhängigkeit erhalten, nicht durch erzwungene Zeilenwechsel ersetzen.

## Anteilige Stimmen gleicher sekundärer Zentren

`private_cbr1_lengths`, `SCAN_CBR1_ALL_ROWS=1`, `SCAN_CBR1_CENTER=fractional-unique`, `extended`, B zusätzlich `SCAN_CBR1_CLAIMS=1`, ohne Gruppenwechsel oder Überlappungsgewicht. Beide Offset-Schätzer zählen pro Trainingspose jede bitgleiche sekundäre UV-Koordinate nach Verfeinerung insgesamt einmal (1/n je verwendeter Beobachtung). Nur tatsächlich in den Offset eingegangene Beobachtungen zählen im Nenner. Posen bleiben gleichgewichtet. Keine Gewichtung der zurückgehaltenen Testdaten, keine Änderung der Laserflächenanpassung. Dies ist eine Abhängigkeitsprobe, kein kalibriertes Varianzmodell; teilweise überlappende Fenster und unterschiedliche Zentren derselben ursprünglichen Stützstelle bleiben unberücksichtigt.

Kontroll-Stereo-CSV bytegleich zur vorherigen `fractional-unique`-Messung, 50753 identische Schlüssel und unkorrigierte Normalenfehler in A/B. Korrigierter Normalen-RMS 0,049841316 → 0,049836108 mm (−0,01045 %), Betrag P95 0,099378 → 0,099299 mm, Maximum 0,705989 → 0,705593 mm. 25551 Einzelbeträge kleiner, sechs Posen im RMS besser, 3/6/8 schlechter. Kein belastbarer praktischer Gewinn, keine Freigabe.

Kontrolle A, Pose 5: 5156 Beobachtungen, 38,938 % der gesamten Fehlerquadratsumme. Vorzeichenmittel −0,005814 mm, Populationsstandardabweichung 0,097404 mm. Ein konstanter Versatz erklärt die Streuung nicht. Keine Aussage über Wiederholpräzision aus unterschiedlichen Punkten derselben Ansicht.

## Übertragung der Profilmerkmale auf andere Ansichten

`python3 tools/cbr1_profile_risk.py control95-zones.csv dense73p.csv ref76.csv --metric rle_width --holdout` (Zonen: `fractional-unique`, Profile vor Verfeinerung, `ref76` ohne CENTER zur Kennzeichnung der Neuzuordnungen). Ziel: Betrag des Plattennormalenfehlers geteilt durch hypot(dn0,dn1), äquivalente px, keine gemessene Pixelunsicherheit. Pro Laser Mittel der Trainingsposen gegen Mittel je Laser und Merkmalsquartil; Quartile aus gepoolten Trainingsrängen mit gleichem Rang für Bindungen, leere Klasse fällt auf Lasermittel zurück. Ausschließlich für diesen Prädiktor wird je eine ganze Pose zurückgehalten. Die vorgelagerten Residuen stammen aus separaten Kalibrierungsfolds, keine verschachtelte unabhängige Validierung. `sensitivity` ist die lokale geometrische Empfindlichkeit in mm/px, nicht die Entfernung allein; die Normalisierung verwendet dieselbe Größe.

Änderung des mittleren quadratischen **Vorhersagefehlers** gegenüber dem Lasermittel, neun Posen gleich gewichtet. Je Zeile identische Beobachtungen für A/B; ungültige Profile und Neuzuordnungen separat ausgewiesen. Nicht zwischen unterschiedlichen Teilmengen als absoluter Fehler vergleichen.

| Merkmal | n | Posen besser | MSE gesamt % | MSE Pose 5 % |
|---|---:|---:|---:|---:|
| combined | 50700 | 2 | +22,725 | +13,977 |
| jpeg_contrast | 50715 | 2 | +8,805 | −3,366 |
| jpeg_width | 50709 | 2 | +8,209 | −3,631 |
| rle_contrast | 50731 | 2 | +64,926 | +33,376 |
| rle_width | 50728 | 2 | +7,657 | −6,221 |
| sensitivity | 50751 | 6 | −1,546 | −0,727 |

Kein globales Fusionsgewicht aus diesen Quartilen ableiten. Die Breite hilft der Vorhersage in Pose 5, überträgt sich aber mit diesem Modell nicht zuverlässig. Kein Eingriff in Kalibrierung, Punktzahl oder 3D-Geometrie.

## Transfer stationärer Bildstreuung auf die Plattennormalenfehler

`python3 tools/cbr1_profile_risk.py control95-zones.csv dense73p.csv ref76.csv --stationary station98.log` (TRACK-Log aus `raptor-camera-roles-0.12.md`). Pro Kamera Mittel der zugehörigen Reihen aus insgesamt 927 Reihen bzw. Fit a/√C in nativen DN. Projektion mit hypot(dn0·SD1,dn1·SD2) unter hypothetischer Unabhängigkeit. Keine Kalibrierungs-, Zuordnungs- oder Poseanteile. Vergleich mit dem **Betrag** des Plattenresiduums als Diagnose, nicht als direkte Beobachtung einer Standardabweichung.

50706 vergleichbar, 45 unbekannter Kontrast, 2 Neuzuordnungen separat. RMS Plattenresiduum 0,049389 mm; RMS der projizierten Skalen konstant 0,022322 mm, kontrastabhängig 0,012731 mm. Unskaliert ist die Betragsprognose mit Kontrast in allen neun Posen schlechter (gepoolter RMSE 0,035257 → 0,040344 mm). Kontrolle gegen bloßen Skalenunterschied: je Modell ein Faktor per kleinsten Quadraten ohne Achsenabschnitt auf den anderen acht Posen, gepoolter Test-RMSE 0,032042 → 0,031484 mm, nur vier von neun Posen besser. Keine verschachtelte Validierung. Die Eingangsprofile liegen vor der Verfeinerung; spektrale Unterschiede, Vollcode und abweichende Oberflächen bleiben mögliche Einflussgrößen. Keine Änderung der Messpunkte, aktiven Kalibrierung oder Fusionsgewichte.

## Pose 5: Räumliche Vorhersagbarkeit innerhalb der Aufnahme

`python3 tools/cbr1_field.py control95st.csv dense73w.csv --expected 50753 --blocked 64 16`. Signierte Plattenresiduen des fractional-unique-Versuchs, ursprüngliche JPEG-Zeilen. Pro Pose und Laser jeweils ein ganzes Band von 64 Zeilen ab Vielfachen von 64 samt 16 Zeilen Puffer beiderseits vom Fit ausschließen. Auf den übrigen Zeilen Mittelwert oder linearen Trend fitten; alternativ zwischen den mittleren Zeilen und Fehlern der unmittelbar außerhalb des Puffers liegenden 64er-Bänder interpolieren. Für den Vergleich identische Punkte mit beiden belegten Nachbarbändern. Kein Ersetzen von Messdaten. `raw_mm` in dieser Ausgabe bezeichnet den Ausgangsfehler **vor der Diagnose**, also die CSV-Spalte `depth_mm`.

| Gruppe | unterstützt / gesamt | Ausgang RMS mm | Mittel | Trend | lokal |
|---|---:|---:|---:|---:|---:|
| alle | 40346 / 50753 | 0,050054 | 0,047355 | 0,047105 | 0,048067 |
| Pose 4 | 3038 / 4061 | 0,040757 | 0,030431 | 0,030532 | 0,031102 |
| Pose 5 | 4416 / 5156 | 0,097580 | 0,096194 | 0,096316 | 0,098373 |

Pose 5 auch bei Band/Puffer 16/8, 32/16, 128/16 und 64/32 lokal schlechter als Ausgangswert. Über sämtliche 5156 Punkte liegt der Median des Absolutfehlers je Laser zwischen 0,0590 und 0,0693 mm. Die 52 größten Beträge stellen rund 12 % der Fehlerquadratsumme. Keine einzelne Linie erklärt die Abweichung.

Gegenprobe: dieselbe JPEG-Zeile und Pose, mindestens zwei andere Laser, deren Linienmittel gleich gewichtet, Ziellaser vollständig ausgespart. In allen neun Posen schlechter als keine Korrektur; Pose 5 bei 5123 Punkten 0,097549 → 0,108156 mm. Kein Grund für eine pauschale Zeilenkorrektur. Kein Beweis unabhängigen Rauschens: Eine einzelne Ansicht kann feine ortsfeste Muster nicht von zeitlicher Streuung trennen. Die Platte liefert hier selbst die Referenz; keine Übertragung dieser Fits in die aktive Kalibrierung.

## Reichweite und gegenläufige Bildfehler

`python3 tools/cbr1_distance.py control95st.csv control95-zones.csv --expected 50753 --poses 5 6`. Gleiche Pose, Index, Linie und signiertes Residuum in beiden Tabellen erforderlich. Für a=dn0 und b=dn1: lokale Empfindlichkeit hypot(a,b), gleichläufig a+b, gegenläufig a−b (pro Pixel **je** Auge). In dieser Reihenfolge Median der Norm und RMS der beiden Kombinationen in mm/px. Äquivalenter Pixelfehler = RMS von depth_mm/hypot(a,b), kein gemessener Sensorfehler.

| Pose | Median Roh-Z mm | Norm | gleich | gegen | äquivalent px |
|---|---:|---:|---:|---:|---:|
| 1 | 213,937 | 0,237422 | 0,015122 | 0,335598 | 0,108821 |
| 5 | 371,335 | 0,714347 | 0,042083 | 1,010213 | 0,136532 |
| 6 | 341,900 | 0,590311 | 0,055368 | 0,838986 | 0,101068 |

Pose 5: linearisiert ±0,1 px gegensinnig je Kamera ergeben 0,1010 mm RMS entlang der Plattennormalen; gleichsinnig 0,0042 mm. Keine zeitliche Verschiebung nachgewiesen. Die Norm erklärt nicht den ganzen Fehler.

Vergleich je Laser nur im Schnitt der beobachteten Z-Intervalle, dann gleiches Gewicht pro gemeinsamer Z-Klasse in beiden Posen (kleinere Besetzung, alle Werte der Klasse). Pose 5 hat mit **keiner** der acht anderen Posen einen solchen Schnitt. Selbst bei Laser 5 endet Pose 6 bei 375,01 mm und Pose 5 beginnt bei 376,91 mm. Ein 10-mm-Raster allein hätte fälschlich Überlappung suggeriert. Positivkontrolle `--poses 4 8`, 1-mm-Klassen: 3829/953 unterstützte Punkte, gemeinsame Masse 939, RMS 0,055441/0,047251 mm. Keine punktweise Korrespondenz. Für eine Reichweitenprüfung weitere geneigte und wiederholte Ansichten mit überlappenden Z-Bereichen pro Laser vorsehen. Keine extrapolierte Korrektur oder Änderung des aktiven Profils.

## Erfassungsprüfung mit gemeinsamer Werksgeometrie

`scan_cal::calibrate_solve::coverage::depth_support` berechnet für jede Beobachtung das unkorrigierte Stereo-Z mit einer festen Kalibrierung, ohne Laserflächenfit. Ungültige Tiefe bleibt None. Für dieselbe Laserlinie in anderen Posen getrennt: Anzahl umfassender Min-Max-Intervalle sowie kleinster Abstand zu einer tatsächlichen Beobachtung und deren Posenindex. Keine Schwelle, keine Annahme durchgehend belegter Intervalle. Die Messung erfolgt in optischem Z, nicht entlang des Strahls. Eine andere Pose ist keine nachgewiesene unabhängige Wiederholung.

Archivtest `private_cbr1_lengths`, `extended`, `SCAN_CBR1_ALL_ROWS=1`, `SCAN_CBR1_CENTER=fractional-unique`, Ausgabe COVERAGE. Alle 50753 Tiefen gültig. Im Intervall mindestens einer anderen Pose liegen 22418 (44,17 %), außerhalb 28335. Je Pose 1–9 abgedeckt: 0/6603, 6271/6271, 0/6304, 4061/4061, 0/5156, 1927/4355, 5634/6199, 2170/5180, 2355/6624. Oberer Median des kleinsten Z-Abstands bei Pose 1/3/5: 28,620 / 14,362 / 23,125 mm. Bei Pose 2 trotz kompletter Intervallabdeckung maximal 1,494 mm Abstand. Priorität für zusätzliche Ansichten: nahe, mittlere und ferne Bereiche der Posen 1, 3 und 5, jeweils mit veränderter Neigung; Abdeckung je Linie nach Aufnahme erneut prüfen. Kein Maß für Normkonformität oder Genauigkeit. Stereo-, Zonen- und Varianten-CSV bytegleich zum Kontrolllauf ohne Diagnose. Keine Änderung der Aktivierung oder der gespeicherten Kalibrierung.

## Bericht im Assistenten

`restore::scores` ergänzt bei unvollständiger Tiefenabdeckung die vorhandenen Warnungen des Abschlussberichts sowohl nach Solve als auch bei RAW-Review. Auswertung mit Werksgeometrie außerhalb des Aufnahmepfads; keine Änderung von Freigabekriterien. Originale Slotnummern, ungültige Tiefen gesondert. `CBR1_SESSION=<Archiv> CBR1_EXPECT_GAPS=1 cargo test --release --offline --locked -p scan-backend --lib review_and_retake_from_saved_set -- --ignored --nocapture`: reguläre Extraktion 7068/14794, null ungültig, keine Überlappung für 1, 3, 5. Nicht mit dem dichteren experimentellen Zeilenlauf vergleichen. Backend-Bericht geprüft, keine visuelle GUI-Abnahme.

Beim parallelen Archivtest trat AlreadyExists auf. Gleiche Zeitstempel im selben Prozess ergaben bisher denselben Namen. Exklusives mkdir mit begrenzten, sortierbaren Ausweichnamen bei AlreadyExists; andere Fehler werden weitergegeben. Regression mit festem Zeitstempel und zwei getrennten Verzeichnissen. Keine Wiederverwendung oder Migration bestehender Archive.

## Priorisierung zusätzlicher Ansichten

`calibration_worker/restore/recommend.rs` ergänzt den Solve- und Review-Bericht. Nur Positionen ganz ohne bestätigte Überlappung: pro beobachteter Linie Median des kleinsten absoluten Z-Abstands zu einer Messung derselben Linie einer anderen Position, danach Median über Linien. Absteigend, Gleichstand nach Slot. Fehlende Vergleichsbeobachtung einer gültigen Tiefe verhindert die Empfehlung für diese Position. Kein erfundener Abstand für fehlende Daten, keine Gewichtung nach Linienlänge. Die Reihenfolge schätzt Lücken ein, nicht den erreichbaren Genauigkeitsgewinn.

Im regulären Neun-Positionen-Archiv: 1 (205 mm), 5 (366 mm), 3 (290 mm). Die Angaben sind die gemessenen Plattenabstände der ursprünglichen Positionen, **nicht** das optische Stereo-Z der Laserstrahlen oder eine Verschiebeanweisung. Zusätzliche Neigung erst mit neuen Beobachtungen prüfbar. Die neun Slots bleiben unverändert; eine Wiederholung ersetzt die aktive Slotbelegung und ist keine zusätzliche Ansicht. Keine neue Aufnahme nötig, um den Bericht aus dem Archiv zu erzeugen. Getestet im Backend, nicht grafisch.

## Wiederholungen als Zusatzaufnahmen: Position 5

`CBR1_SESSION=<Basis> CBR1_EXTRA=<ArchivA>:<ArchivB> cargo test --release --offline --locked -p scan-backend --lib private_cbr1_series -- --ignored --nocapture`. Vollständige Archive mit gleicher Geräte-, Platten- und Werksreferenz laden. Gleiche geordnete Punkt- und Laserbeobachtungen unabhängig von Beschriftung und IMU nur einmal zählen. Im Versuch waren acht Slots identische Kopien, ausschließlich Slot 5 enthielt zwei zusätzliche Aufnahmen. Keine Aktivierung, kein Schreiben in die Archive.

Jeweils eine Originalaufnahme aus dem Fit mit verfeinerten Stereoextrinsiken herausnehmen. Die acht nicht wiederholten Positionen separat zusammenfassen (2.866 Punktabstände und 13.492 beidseitig auswertbare primäre Z-Residuen, nach Originalindex gepaart). Tiefenüberdeckung dagegen für alle neun ursprünglichen Positionen mit fester Werkskalibrierung, Nenner 14.794. Alle Fehler in mm.

| Zusatzaufnahme | Überdeckung | Länge RMS | Länge max abs | Laser Z RMS | Laser Z max abs |
|---|---:|---:|---:|---:|---:|
| keine | 7068 | 0,0610870 | 0,5311043 | 0,2399783 | 3,1572076 |
| 376,94 mm | 7068 | 0,0610473 | 0,5332872 | 0,2395434 | 3,1768261 |
| 365,95 mm | 8358 | 0,0611821 | 0,5306961 | 0,2386662 | 3,1627496 |
| beide | 8358 | 0,0610771 | 0,5325111 | 0,2386999 | 3,1799014 |

Mit beiden Wiederholungen sinkt der Z-RMS an vier der acht anderen Positionen, an vier steigt er. Position 5 selbst (ähnliche Ansichten im Training) verschlechtert sich von 0,4592485 auf 0,4604501 mm. Mehr Tiefenüberdeckung ist kein hinreichendes Freigabekriterium. Keine automatische Mehrfachgewichtung. Nächster Vergleich: zusätzliche Neigungen statt gleicher Sollposition, unabhängiger Prüfkörper für absolute Maßhaltigkeit. Keine Normabnahme.

## Adaptive Reihenfolge nach tatsächlichen Stereo-Z-Stichproben

`coverage::rank_extra_views` im Offline-Test `private_cbr1_series`: Für jede ursprüngliche Beobachtung mit gültiger Vergleichstiefe auf derselben Laserlinie in einer anderen Ausgangsposition zählt der kleinste absolute Abstand in Stereo-Z. Keine Interpolation zwischen Bereichsgrenzen. Jede Kombination aus Ausgangsposition und Linie erhält gleiches Gewicht, darin jede vergleichbare Beobachtung gleiches Gewicht. Greedy-Auswahl nach mittlerer Abstandsreduktion, nach jeder Wahl neu bewerten, bei Gleichstand kleinerer Eingabeindex. Originalziele bleiben fest, die bereits deduplizierten Kandidaten werden auch bei Nullgewinn vollständig ausgegeben. Speicherbedarf proportional zu Kandidatenzahl mal vergleichbaren Ausgangsmessungen, nicht für den Live-Thread.

Beide Archivreihenfolgen ergaben dieselbe erste Wahl: 365,95 mm verkleinert die Lücke bei 1.928 von 14.794 Messungen, gruppengemittelt um 2,4801 mm. Danach verkleinert 376,94 mm keine weitere Lücke. Dieser Abstand ist **kein Messfehler**. Der Test misst weder zusätzliche Blickwinkel noch die Stabilität des Fits. Die Reihenfolge verwendet keine Prüffehler, aber alle Ausgangsansichten; sie ist keine unabhängige Kreuzvalidierung der Auswahl. Keine automatische Ablehnung, Kalibrieränderung oder Normfreigabe.

## Neigung, Bildfeld und Stabilität der Stereoextrinsik

`private_cbr1_series` wie oben. `view_differences` vergleicht aus Stereopunkten mit Werkskalibrierung bestimmte Plattennormalen (kleinster ungerichteter Ebenenwinkel, keine Rollinformation). Mittlerer Pixelabstand jedes neuen Punktzentrums zum nächsten bisherigen Zentrum pro kalibriertem Auge, unabhängig von Punkt-ID: Stichprobenverteilung, keine Flächenquote und kein Reprojektionsfehler. Einzeln gegen die Basis: 365,95 mm → 0,366°, 41,05/43,61 px; 376,94 mm → 2,902°, 31,44/30,44 px. Nach der ersten Wahl verbleiben bei 376,94 mm noch 2,672° trotz fehlendem weiteren Tiefengewinn.

Acht Fits mit Auslassung je einer der nicht wiederholten Positionen, 28 paarweise Vergleiche der IR1→IR2-Parameter. Getrennte Maxima, keine Standardunsicherheit:

| Serie | Translation mm | Rotation ° |
|---|---:|---:|
| Basis | 0,023795 | 0,004085 |
| + 376,94 mm | 0,024166 | 0,004060 |
| + 365,95 mm | 0,020103 | 0,003534 |
| beide | 0,021063 | 0,003454 |

Erste Spur/acos-Diagnose meldete überall 0°. Test mit 0,001° und Faktor 1,000001 reproduziert das Maskieren kleiner Winkel. Nur die Offline-Diagnose nutzt nun atan2 aus antisymmetrischem Anteil und um die RMS-Zeilenlänge korrigierter Spur der relativen Matrix (gleichmäßige Skalierung; keine Reparatur beliebiger Scherungen). Keine Änderung der Aktivierungsgrenzen oder gespeicherten Werte. Überlappende Trainingsmengen; Streuung beschreibt Sensitivität, nicht Maßhaltigkeit. Keine automatische Auswahl nach gemischten Einheiten.

## Nachprüfung: Rotationsänderung im regulären CBR1-Bericht

`calibrate_solve::rotation_angle_deg` wird erst **nach** dem Fit für Bericht und Freigabe aufgerufen. Die bisherige Rechnung `acos(clamp((Spur−1)/2))` meldete bei allen vier realen Serien exakt null. Regression: 0,001° bei gemeinsamer Skalierung 1,000001 wurde zu 0°. Die oben erprobte atan2-Berechnung wird jetzt gemeinsam von Freigabe und Offline-Vergleich verwendet. Nichtpositive oder nichtendliche Determinanten sowie nichtendliche Winkel oder Grenzwerte verhindern die Freigabe. Kein Ersatz für die Prüfung der Orthogonalität; keine Korrektur der gespeicherten Matrizen.

`private_cbr1_series` mit Stereo-Verfeinerung, Winkel gegen Werksparameter: Basis 0,011815947°, +376,94 mm 0,014127161°, +365,95 mm 0,011029461°, beide 0,013075504°. Alle bestehen mit dem unveränderten 1,5°-Grenzwert. Kontrolllauf mit jeweils halbem berechnetem Winkel als Testgrenze blockierte ausdrücklich wegen Rotation und ergab identische Kalibrierparameter. Zusätzliche synthetische Prüfung bei 1,5001° und 179,999°. Keine Änderung des Optimierers, keine Profilaktivierung und kein Nachweis einer verbesserten Oberfläche.

## Statischer RAW-Vergleich der Kalibrierungsserien

Für jeden A/B-Lauf `CBR1_AB_DIR` auf ein neues privates leeres Verzeichnis setzen und exportieren. `private_cbr1_series` wie oben schreibt bei bestandener Freigabe mit `create_new` base.actcal und extra.actcal (ACTCAL01), ohne ein Profil zu installieren. Anschließend `SCAN_STATIONARY_RAW=<capture-1941641-121180466798.raptor-raw> cargo test --release --offline --locked -p scan-cli --bin scan-cli stationary_precision_comparison -- --ignored --nocapture`. Basis-SHA256 beginnt in allen drei Läufen mit `042f2bdb9ecb`. Beide Modelle sind neu berechnet, nicht die eingebettete aktive Kalibrierung. Intrinsik, Verzerrung und Seitenzuordnung mit dem RAW abgeglichen.

240 Paare (ab Paar 100 jedes zehnte, kein FPS-Test), identische Joint10-Eingangsreihen, keine Markermasken. Gesamtzahl aller rekonstruierten Punkte vor Vergleich: Basis 161933. Für die Z-Analyse je Frame, Linie und Zeile nur eindeutige Treffer mit bitgleichen primären und sekundären Quellpositionen. Fehlend = nur ein Modell liefert einen Treffer, mehrfach = mindestens ein Modell liefert mehrere. Zeitreihen benötigen mindestens 105 von 120 Paaren je Hälfte; RMSE der späteren Z-Werte gegen den eigenen frühen Mittelwert, Median über Reihen. Die Schnittmenge ist pro Vergleich unterschiedlich, daher auch die Basiswerte.

| Zusatz | Punkte | exakt | fehlend / mehrfach / andere Quelle | Reihen besser / geprüft | Median RMSE Basis → Zusatz µm | Median ΔZ / P95 abs µm |
|---|---:|---:|---:|---:|---:|---:|
| 365,95 mm | 160052 | 158127 | 4868 / 36 / 359 | 269/595 | 20,177 → 20,179 | −3,519 / 6,647 |
| 376,94 mm | 160648 | 158070 | 5489 / 36 / 401 | 207/591 | 20,627 → 20,662 | +8,045 / 20,612 |
| beide | 158558 | 155008 | 8655 / 36 / 839 | 242/578 | 20,174 → 20,183 | +3,723 / 16,497 |

Kein belegter Vorteil für die zeitliche Wiederholbarkeit. Punktzahl ist weder Flächenvollständigkeit noch Genauigkeit; ΔZ ist Modellunterschied, kein Sollfehler. Keine Freigabe nach Parameterstabilität allein. Offene Trennung: Effekte von Stereoextrinsik und Laserflächen auf Zuordnung und Ausbeute. Kein Test bewegter Fusion oder unabhängiger Referenzgeometrie.

## 2×2-Kontrolle: Stereoextrinsik gegen Laserflächen

Gleicher Aufruf und statischer RAW-Ausschnitt wie oben. `FACT` in `scan-cli/src/recording_tests/calibration_ab.rs` bildet im Arbeitsspeicher vier Modelle: Basis, nur IR1→IR2 aus Zusatzfit, nur sieben Laserflächen inklusive Krümmung aus Zusatzfit, vollständiger Zusatzfit. Test bricht ab, falls beide Komponenten zusammen nicht exakt das Zusatzmodell ergeben. Mischmodelle sind Diagnosekontrollen, nicht für Aktivierung. Nettoänderungen gegenüber 161933 Punkten; Interaktion = beide − Stereo − Flächen + Basis auf absoluten Punktzahlen.

| Zusatz | nur Stereo Δ | nur Flächen Δ | Interaktion | gesamt Δ | Anteil IDs 0+6 am Nettorückgang |
|---|---:|---:|---:|---:|---:|
| 365,95 mm | −273 | −1672 | +64 | −1881 | 92,61 % |
| 376,94 mm | −335 | −664 | −286 | −1285 | 82,72 % |
| beide | −396 | −2684 | −295 | −3375 | 82,16 % |

Beide Zusatzaufnahmen: ID 0 von 11116 auf 10092, ID 6 von 26659 auf 24910. Über alle vier Modelle 154625 exakt gleiche Quellzuordnungen; 578 zeitlich auswertbare Reihen. Median des Z-RMSE in µm: 20,174 / 20,182 / 20,175 / 20,183. Die Vierfach-Schnittmenge kann sich vom paarweisen Vergleich unterscheiden. Keine relevante Verbesserung belegt. Nettozahlen unterscheiden weder entfallene Fehlzuordnungen von fehlenden gültigen Punkten noch Verschiebungen zwischen Linien. Nächste Diagnose: dieselben primären Peaks durch Projektion, Stereo-Zuordnung, Eindeutigkeits- und Kontinuitätsprüfung verfolgen. Keine Lockerung der Schwellen.

## Primärpeak-Verfolgung im statischen RAW (240 Paare)

`stationary_precision_comparison` mit `CBR1_AB_DIR` vergleicht über `trace_joint` dieselben unmaskierten Peaks in Eingabereihenfolge der primären Kamera. Ein Ausgang je Peak, nicht je Ebenenkandidat. STAGE zählt je Modell und Linie der akzeptierenden Seite die Wechsel von akzeptiert zu abgelehnt und umgekehrt. SWITCH zählt Linienwechsel bei beidseitiger Annahme. Der Test prüft die Bilanz und die Zahl der akzeptierten Peaks gegen die Punktzahl. Die bisherigen FACT-Ausgaben blieben in allen drei Durchläufen bytegleich.

|Zusatzansicht|entfallen|neu|netto weniger|davon Residuum|Kontinuität|Mehrdeutigkeit|Mehrfachbelegung|
|---|---:|---:|---:|---:|---:|---:|---:|
|365,95 mm|3385|1504|1881|1298|593|−11|1|
|376,94 mm|3396|2111|1285|1019|224|33|9|
|beide|6027|2652|3375|2466|851|50|8|

Kein Linienwechsel unter beidseits akzeptierten Primärpeaks; das garantiert nicht identische Sekundärstützen. Mit beiden Zusatzansichten scheitern 4746 zuvor akzeptierte Peaks am Stereo-Abstand (>0,9 px), umgekehrt bestehen 2280 zuvor dort abgelehnte Peaks alle Prüfungen. Bei der Kontinuität sind es 1144 gegenüber 293. Linie 6 allein trägt netto 1166 bzw. 570 bei, Linie 0 weitere 871 bzw. 135. Die Kontinuitätsprüfung kann auf zuvor unterbrochene Reihen reagieren; die Stufen sind keine unabhängigen Ursachen. Keine USB-Verluste aus diesen Differenzen ableiten.

Keine Schwellenänderung oder Aktivierung der Erweiterung. Zur Bewertung der Richtigkeit signierte Projektionsabweichungen pro Laser, Bildregion und Tiefe an zurückgehaltenen Referenzansichten prüfen; reine Punktzahl belegt keine Maßhaltigkeit.

## Signierte Projektion auf zurückgehaltenen Tafelansichten

`private_cbr1_series` mit beiden Wiederholungen und `CBR1_PROJECTION_CSV` (neuer Dateipfad, kein Überschreiben). Jeweils die Prüfpose aus dem Fit entfernen; Slot 5 mit Wiederholungen nicht als Prüfpose werten. 13492 von 13505 Beobachtungen in den acht übrigen Ansichten gemeinsam auswertbar; fehlende Werte als NaN. `dx` = IR2-Spalte des Laserflächentreffers minus IR2-Spalte des Tafeltreffers auf demselben IR1-Strahl, jeweils im kalibrierten Koordinatensystem. Kein Vergleich zweier womöglich unterschiedlicher Scanlinien. Die Tafelpose stammt aus den Punkten derselben Ansicht; kein unabhängiger Maßnachweis.

|Laser|n|Mittel 9 / 11 (px)|RMS 9 / 11 (px)|
|---|---:|---:|---:|
|0|1896|+0,036 / +0,046|1,119 / 1,132|
|1|2132|+0,007 / +0,014|0,826 / 0,822|
|2|2131|−0,020 / −0,024|0,580 / 0,581|
|3|1942|+0,002 / −0,004|0,539 / 0,539|
|4|1739|−0,005 / −0,029|0,986 / 0,985|
|5|2086|+0,058 / +0,034|0,873 / 0,862|
|6|1566|−0,170 / −0,167|1,584 / 1,581|

Laser 6, Zeilen [0,400), [400,800), [800,1200): Mittel 9er −0,867 / +0,820 / −0,663 px, 11er −0,925 / +0,821 / −0,601 px. Vorzeichenfolge in beiden Varianten auch einzeln in Slots 1, 2, 7 und 9, nicht universell. Gruppiert nach Basistiefe <250 / 250 bis <330 / ≥330 mm: RMS 9er 2,885 / 0,944 / 0,402 px (346 / 1167 / 53 Werte); Entfernung, Neigung und Bildlage sind gekoppelt. Kein pauschaler Offset. `obs_board - dx` ergibt die beobachtete Sekundärspalte minus Laserprojektion; absolut über 0,9 px bei 2856 / 2908 Beobachtungen. Nicht mit Live-Ablehnungen gleichsetzen (andere Zuordnung und Zeileninterpolation). Vor einer Modelländerung die Abhängigkeit von der Tiefenextrapolation und der bestehenden Laserkrümmung getrennt prüfen.

## Krümmung pro Laser – Gegenprobe

`private_cbr1_series` wie oben zweimal mit verschiedenen neuen CSV-Zielen, zuerst ohne `CBR1_SHEET_TEST`, dann `CBR1_SHEET_TEST=curvature`. Nur im Offline-Validierungspfad wird die Regularisierung des normierten quadratischen Koeffizienten Richtung Werk von 1e8 auf 1e−2 reduziert. 8 Huber-Schritte, primäre Strahlen und alle sonstigen Parameter unverändert. Der Standardlauf reproduziert die vorherige CSV bytegenau. Eingangskoordinaten, Tafeltiefen und beobachtete Abstände zur Tafelprojektion stimmen auch zwischen den Varianten überein, einschließlich fehlender Einträge.

|Prüfung (13492 gemeinsame Beobachtungen)|9 Standard|9 schwach|11 Standard|11 schwach|
|---|---:|---:|---:|---:|
|dx RMS alle (px)|0,9556|0,9836|0,9549|1,0183|
|dx RMS ID 0 (px)|1,1190|1,2055|1,1324|1,2687|
|dx RMS ID 6 (px)|1,5839|1,4880|1,5806|1,5842|
|Z RMS (mm)|0,2399783|0,2453342|0,2386999|0,2396042|
|max. absoluter Z-Fehler (mm)|3,1572076|3,1581523|3,1799014|3,1798991|

Nur ID 6 im 9er-Versuch verbessert den dx-RMS. Mit beiden Zusatzansichten verschlechtern sich alle sieben Linien. Keine Freigabe für eine schwache Bindung oder selektive Änderung von ID 6. Dies widerlegt nicht jede mögliche Krümmungskorrektur; insbesondere unterscheiden sich die Testansichten in der Tiefenabdeckung. Nächste Kontrolle: innerhalb und außerhalb der je Laser durch Trainingsansichten abgedeckten Tiefe getrennt auswerten. Kein Norm- oder unabhängiger Bauteilnachweis.

## Tatsächlicher Z-Bereich je Laser und Prüfpose

`LengthFold.fitted_z_mm` übernimmt die Min/Max-Werte der im jeweiligen Fit verwendeten Glaspunkte, nicht die Sollentfernung der Tafel oder die Stereo-Näherung der Aufnahmeempfehlung. Keine aktualisierte Fläche → kein Bereich. `CBR1_PROJECTION_CSV` enthält zusätzlich die Grenzen und signierten Tiefenfehler für beide Varianten. Regression mit zurückgehaltener nächster und fernster Pose; alle bisherigen CSV-Felder im realen Kontrolllauf unverändert. Min/Max sagt nichts über innere Lücken oder gemeinsame Abdeckung in Y und Z aus.

|Z im Prüf-Fold|n|dx RMS 9 / 11 (px)|Z RMS 9 / 11 (mm)|
|---|---:|---:|---:|
|unter Minimum|1651|2,02145 / 2,01909|0,35136 / 0,35090|
|innerhalb|11841|0,68605 / 0,68598|0,22001 / 0,21853|
|über Maximum|0|–|–|

Beide Varianten klassifizieren alle 13492 vergleichbaren Werte gleich. Nur Slot 1 liegt unterhalb; 12,24 % der Beobachtungen liefern 54,76 % der dx-Fehlerquadratsumme im 9er-Lauf. Die Beobachtungen innerhalb einer Ansicht sind abhängig. Nahbereich, Pose und Extrapolation sind nicht trennbar. Dies ist kein Beleg für fehlende Nahabdeckung im vollständigen Profil. Slot 5 wegen Wiederholungen nicht als Prüfpose gewertet, daher keine Aussage zum Fernrand.

Größter Z-Fehler innerhalb des Bereichs: Slot 2, Index 358 (nullbasiert), Laser 4, Z 258,07 mm im Bereich 213,83–376,13 mm. Primärspalte 1257,37 → 1263,31 → 1256,84 bei Zeilen 266/270/272, Z-Fehler −0,056 / −3,157 / +0,056 mm. Lokalen Peak und Gegenkamera im Originalbild prüfen, kein automatisches Entfernen. Die beiden Zusatzansichten lösen diesen Sprung nicht.

## Originalprofile der elf größten Z-Abweichungen (>2 mm, 9er-Basis)

`private_cbr1_series` optional mit `CBR1_WINDOW_LOG` auf neuem Pfad. 13505 Einträge in ursprünglicher Reihenfolge der acht Prüfpositionen, pro Beobachtung kalibrierte Sekundärkoordinaten, 25 native DN je Kamera (JPEG 8 Bit, RLE 10 Bit, aufsteigende kalibrierte Spalte um gerundetes Zentrum) und adaptive Primärpeaks innerhalb ±12 px. Primärzentrum exakt reproduziert. 13492 geometrisch vergleichbar. Anders als beim dichten Replay sind die Indizes die des ursprünglichen Solvers.

Bei allen elf Fällen liegt der gewählte JPEG-Peak bei 42–60 DN. Im Abstand 4,12–6,82 px existiert ein 255-DN-Peak, nicht als gleicher akzeptierter Linienpunkt in derselben Zeile der Vergleichsmenge enthalten. Auf der tatsächlich gewählten Gegenzeile liegt das erste RLE-Maximum bei 1023 DN in gleicher Versatzrichtung. Slot 2 Index 358: 1263,308 (42 DN) statt des benachbarten 1257,099 (255 DN); Gegenkamera Zentrum 912,8 bei Zeile 237, Plateau 907–909. Das passt zum Verlauf der benachbarten Primärzeilen.

Das nachträglich gewählte Muster (JPEG-Auswahl ≤60, hellster Nachbar 255, erstes RLE-Maximum 1023 auf derselben Seite) trifft acht weitere Beobachtungen mit |dz| ≤2 mm. Keine validierte Entscheidungsregel, kein Beweis der korrekten Stereo-Zuordnung und kein Grund zum Löschen. Vor Übernahme müssen die vorhandenen Neuzuordnungsvarianten auf genau diesen ursprünglichen Indizes gegen konkurrierende Ansprüche, Tafelprojektion und zurückgehaltene Geometrie geprüft werden.

## Kreuzvergleich: Peakwahl oder geänderte Laserflächen?

`private_cbr1_lengths` mit `SCAN_CBR1_ARCHIVE`, `SCAN_CBR1_STRIPE_TEST=1`, `SCAN_CBR1_SATELLITE_CSV` und `SCAN_CBR1_CROSS_CSV` (zwei neue Dateipfade), ohne dichten Modus. Neun Durchläufe, jeweils acht Trainingsansichten und eine zurückgehaltene Ansicht mit unveränderten Tafelmarken. `LengthFold::frozen_depth_errors` trennt die geänderte Peakwahl im Prüfbild (`pick`) von der Neuanpassung auf den geänderten Trainingsbildern (`fit`). `both` kombiniert beide. Index, Primärzeile und Liniennummer bleiben erhalten. Optische Z-Abweichung am Primärstrahl in mm, nicht Normalabstand oder Joint-Tiefe.

Alle acht Varianten: 14794 Beobachtungen, dieselben 14781 in allen vier Fällen auswertbar, dieselben 13 nicht verfügbar (NaN). Für alle 13492 verfügbaren gemeinsamen Indizes des vorherigen Serienvergleichs stimmen Ausgangswert und Liniennummer exakt überein.

| Variante | geänderte Primärpeaks | davon kleineres Absolut-Z bei festem Modell | RMS pick | RMS fit | RMS both |
|---|---:|---:|---:|---:|---:|
| Ausgang | 0 | – | 0,2663833 | 0,2663833 | 0,2663833 |
| paired / same_sign / projected | 19 | 18 | 0,2568597 | 0,2664557 | 0,2569291 |
| within_one | 14 | 13 | 0,2609124 | 0,2664438 | 0,2609727 |
| unique / supported | 12 | 11 | 0,2606543 | 0,2664448 | 0,2607125 |
| weak3 | 20 | 19 | 0,2563687 | 0,2664516 | 0,2564348 |
| extended | 22 | 21 | 0,2551512 | 0,2664364 | 0,2552033 |

`extended` erfasst alle 19 zuvor markierten Beobachtungen, darunter alle elf über 2 mm (deren RMS 2,38816 → 0,40986 mm bei festem Modell). Slot 2 Index 358: −3,15721 → −0,02270 mm. Gesamtmaximum absolut 3,15721 → 1,88333 mm, jetzt Slot 5. Der einzige Rückschritt unter den 22 liegt bei Slot 1 Index 1550, Linie 0: −0,54712 → +0,73930 mm trotz Nachbarspur beiderseits und freiem Ziel. JPEG 54 → 250 DN, projizierte Gegenzeile 1087,228, gemessen 1087. Die Tiefe liegt vor dem Trainingsbereich dieser Linie. Das erklärt den Fehler nicht eindeutig.

Entscheidung: Vorteil aus lokaler Zuordnung, kein belegter Vorteil einer neuen Kalibrierung auf unveränderten Prüfpunkten. Keine nachträgliche Schwelle zur Entfernung des Gegenbeispiels. Das Archiv diente bereits zur Variantenentwicklung; vor Freigabe weitere unabhängige Ansichten und Bauteilreferenz prüfen. Keine Änderung der aktiven Kalibrierung.

## Transferkontrolle mit 13 weiteren Bildpaaren

Zwei nicht abgeschlossene Altserien A (Slots 1–7), B (2,3,4,6,7,8). Für jeden Test in einem eigenen temporären Verzeichnis den vollständigen Basissatz bis auf genau den Prüfslot kopieren, dort das ältere Paar einsetzen und ein neues current.json mit den neun Dateinamen schreiben. Kreuzvergleich wie oben; jeweils **nur den ersetzten Slot** auswerten. Keine Änderungen an Archiven oder Solver-Gates. Alle 13 Release-Läufe bestanden einschließlich Abgleich von Scanner, Tafel und Werkskalibrierung. SHA-256 der IR-Nutzlastpaare sowie geordnete Tafelpunktbeobachtungen unterscheiden 13 zusätzliche Aufnahmen von 11 bisherigen. Gleiches Gerät und gleiche Tafel, keine unabhängige Maßverkörperung.

`extended`, unverändert: 21206 Beobachtungen, 21173 in allen vier Fällen verfügbar, 33 in keinem. Z-RMS base/pick/fit/both 0,3654739 / 0,3598459 / 0,3655811 / 0,3599533 mm. Bei festem Modell alle 19 Änderungen besser (A1:12, A3:3, B2:4), Teilgruppen-RMS 2,1555704 → 0,3122376 mm. Gesamtzahl |Z-Fehler| >2 mm 71 → 62. Maximum bleibt 7,11497 mm. Kein Argument für Neufit allein.

61 der 62 verbleibenden Fälle stammen aus A5 (406,63 mm, 4,34°; 2332 Beobachtungen, 2322 auswertbar; keine Tiefenüberlappung laut Abdeckungsdiagnose). Linien 6/0/5: 37/23/1. Archivierte Tafelkoordinaten, solver_stride=1: außerhalb [0,180] × [0,150] mm 49 von 419 über 2 mm, innen 12 von 1903. Größter Fehler Index 2300, Linie 0, XY = (−7,952;154,050) mm, Joint nicht verfügbar. Die Extraktion lässt rundum 8 mm zusätzlich zu. Der Nennbereich der Punktanordnung ist **nicht** die nachgewiesene Glaskante; Rand, Laser-ID und Extrapolation sind gekoppelt. Keine Beschneidung. Nächster Gegenversuch: dieselbe ferne Ansicht unter zusätzlicher Tiefenstützung aus den beiden anderen Slot-5-Aufnahmen prüfen.

## Fernprüfung A5 mit sieben Kombinationen zusätzlicher Aufnahmen

`private_cbr1_series`: `CBR1_SESSION` = temporärer Basissatz mit A5 wie oben. `CBR1_EXTRA` = Teilmengen der drei vollständigen Archive P (376,94), Q (365,95), R (366,12 mm), getrennt durch Doppelpunkt. `CBR1_RETAKE_CSV` statt `CBR1_PROJECTION_CSV` auf jeweils neuem Pfad. Nur den wiederholten Slot exportieren; Trainingsmenge jeweils ohne A5, identische Kopien dedupliziert. Keine Vermischung mit der Statistik anderer Slots. Regulärer Projektions-CSV-Kontrolllauf bytegleich. Alle Ausgangsfehler gegen Transferkontrolle geprüft.

|Zusatz|Z-RMS mm|max. Betrag mm|über 2 mm|
|---|---:|---:|---:|
|–|0,778943|7,099547|59|
|P|0,781374|7,231630|59|
|Q|0,767288|7,135890|55|
|R|0,769129|7,106894|56|
|PQ|0,773555|7,248288|54|
|PR|0,774261|7,217323|56|
|QR|0,763102|7,134909|55|
|PQR|0,769423|7,233193|54|

Nur die 2320 in **allen** Varianten verfügbaren Originalindizes aus 2332. Bei PQR liegen sie mindestens 21,54 mm über dem jeweiligen maximalen Trainings-Z. Keine echte Abdeckung, nur kürzere Extrapolation. Das Maximum verschlechtert sich in allen Varianten. Keine Profilfreigabe.

Verfügbarkeit gesondert: Basis 2322, Q 2323, übrige Varianten 2321. Diagnose `RETAKE_CHANGE` für PQR: Index 125 wird verfügbar (Basis Abstand zum Punkt 0 knapp unter 7,5 mm). Indizes 2231 und 2300 wechseln durch die neu geschätzte Plattenlage am linken Fensterrand von X −7,99542 und −7,99862 auf −8,00480 und −8,00815 mm. Damit nicht mehr ausgewertet, **nicht** korrigiert (zuvor −4,63158 und −7,11497 mm). Keine Veränderung der Grenzen. A5 ist eine wiederholte Sollposition derselben Tafel, kein unabhängiger Prüfkörper.

## Teilabdeckung nach Laser-ID im Abschlussbericht

`restore/recommend.rs`: Bisher beendete der erste überlappende Treffer die Empfehlung für die gesamte Position. Jetzt zählt Überlappung nur für die betreffende Laser-ID (0–6). Bei mindestens einer gültigen Vergleichstiefe und keiner Überlappung auf derselben Linie: Median der absoluten Z-Abstände zur nächsten Beobachtung anderer Ansichten, dann Median über betroffene Linien je Position. Keine Schätzung für fehlende Vergleichsdaten. Originalpositionen und gemessene Plattenabstände bleiben erhalten. Die globale Warnung nennt separat vollständig unbestätigte Positionen. Ein überlappender Treffer belegt keine vollständige Abdeckung entlang einer Linie.

Regression mit teilgedeckter mittlerer Linie und ungestützten Außenlinien zuerst rot, danach grün. `review_and_retake_from_saved_set` zeigt im Basissatz neben 1, 5, 3 erstmals Position 6 (ca. 332 mm; IDs 3, 4, 5). A5-Vergleich: Priorität 5 (407 mm), 1, 6, 3. Keine geänderte Auswahl, Freigabe oder Speicherung. Hinweise zur Aufnahmeplanung, kein Genauigkeits- oder Normnachweis.

## Mehrfachaufnahmen: Prüfposition geschlossen zurückhalten

`validate_cbr1_grouped_lengths` prüft mit expliziter Gruppen-ID je Bildpaar (mindestens vier Gruppen), behält Eingabereihenfolge und Beobachtungsindizes bei. Alle Wiederholungen derselben Sollposition fehlen im Training des jeweiligen Prüfbildes. Synthetische Regression mit gezielt verschobenem Nachfolger: Tiefenfehler der ersten Ansicht bleiben exakt wie ohne Nachfolger. Keine automatische Gruppierung anhand von Abstand oder Dateiname.

`private_cbr1_series` wie Fernprüfung PQR, zusätzlich `CBR1_GROUP_HOLDOUT=1`. Vier verschiedene Bilder für Slot 5, acht weitere Positionen. Gleiche Originalindizes pro Zeile. Links wird jeweils nur das Prüfbild ausgelassen (11 Trainingsbilder), rechts der gesamte Slot (8 Trainingsbilder). Optische Z-Fehler in mm.

|Plattenabstand mm|gemeinsam|RMS einzeln / gruppiert|max. Betrag einzeln / gruppiert|
|---|---:|---:|---:|
|406,63|2320|0,7694235 / 0,7789434|7,2331929 / 7,0995466|
|376,94|1239|0,5982317 / 0,5960416|3,0048689 / 2,9548508|
|365,95|1364|0,4680389 / 0,4815353|1,9397966 / 2,0692470|
|366,12|1289|0,4553650 / 0,4592485|1,8802146 / 1,8833346|

Verfügbarkeit nur bei A5 unterschiedlich (zwei nur gruppiert, einer nur einzeln); beidseitig nicht verfügbar je Zeile 9/2/5/0. Alle übrigen Slots mit exakt identischen Tiefenfehlern beider Verfahren, reguläre PQR-Retake-CSV unverändert. Die Verfahren prüfen verschiedene Fragen: Vorhersage bei vorhandener ähnlicher Ansicht gegenüber Übertragung auf eine vollständig fehlende Sollposition. Die Gruppierung ist keine neue Kalibrierung, keine unabhängige Normprüfung und noch keine Umstellung der Aktivierung oder der neun Assistentenplätze.

### Explizite Zusatzansichten ohne Austausch der Basis

`cargo run --release --offline --locked -p scan-backend --example cbr1_review -- BASIS 5 ARCHIV_P 5 ARCHIV_Q` (Verzeichnisse vollständiger Sätze, Positionen ab 1). Ohne weitere Argumente nur BASIS. `calibration_worker::review_cbr1_views` prüft die Archive über den regulären Restore-Pfad, übernimmt nur die angeforderten Positionen und weist identische Punkt- und Lasermessungen als Fehler aus. Kein Schreiben, keine Aktivierung. CSV: Ansicht in Eingabereihenfolge, Sollposition, Längenpaare und RMS in mm sowie Laser-Z-RMS mit separaten Anzahlen für Werk und Training. Unterschiedliche Anzahlen nicht als gepaarten Z-Vergleich interpretieren.

Realer Test mit jüngstem vollständigem Satz (R), zusätzlich P und danach P+Q jeweils aus Position 5. Auswertung nur über die ursprünglichen 3331 Längenpaare, quadratisch nach Paarzahl gewichtet: Werk 0,0851093 mm; gruppiert R 0,0675957, R+P 0,0675648 und R+P+Q 0,0675880 mm. Basiszeile 5 bleibt in allen drei Läufen identisch. Duplikat an Position 1 und Position 10 jeweils mit Fehler beendet. Kein belastbarer Zusatznutzen dieser Wiederholungen für die Maßhaltigkeit; gezielt andere Tiefen prüfen. Keine Änderung der Live-Kalibrierung.

### Überlappung mit und ohne Wiederholungen

`cbr1_review` ergänzt `valid_z`, `overlap_any`, `overlap_other_position`. Bei fester Werkskalibrierung pro gültiger Stereotiefe prüfen, ob sie im Min–Max-Intervall derselben Laserlinie einer anderen Aufnahme liegt; die letzte Spalte schließt sämtliche Wiederholungen der eigenen Sollposition aus. Getrennte Aufnahmen bilden getrennte Intervalle, auch bei gleicher Sollposition. Interne Lücken bleiben möglich; diese Kennzahl beweist weder Korrespondenz noch Maßhaltigkeit.

Auf den ursprünglichen 14.794 gültigen Beobachtungen: R und R+P je 7.068/7.068, R+P+Q 8.358/7.069 (beliebige andere Ansicht / andere Sollposition). Bei R Position 5 sind alle 1.289 durch Wiederholung abgedeckt, keine durch eine andere Sollposition. Alle früheren CSV-Felder der drei Varianten blieben im Vergleich unverändert. Für die Planung neuer Ansichten beide Zahlen getrennt betrachten; keine Auswahl oder Entfernung von Messpunkten.

### Realisierbare Neigung bei der Aufnahmeführung

Die pauschale Empfehlung weiterer Neigungen war bei den größten Lücken nicht ausführbar. `restore/recommend.rs` vergleicht jetzt den gemessenen Plattenabstand mit den inklusiven Grenzen der anderen gerichteten `GUIDED_POSES`, nicht mit Kamera-Z oder dem Abstand zur nächsten Lasermessung. Auf Satz R liegen Position 1 (205 mm) und 5 (366 mm) außerhalb aller Neigungsfenster (235–335 mm). Für Position 3 (290 mm) kommen 6/7/8/9 infrage, für Position 6 (332 mm, Laser 3/4/5) nur 7/8/9. Die Optionen bezeichnen ausschließlich passende Distanzfenster, keine garantierte Sichtbarkeit oder Verbesserung. Die gespeicherten neun Positionen bleiben unverändert; zur Validierung neuer Randlagen sind separate Zusatzaufnahmen nötig.

### Separate Nah- und Fernansichten (experimentell, Backend)

`CalibrationWorker::capture_supplemental` kombiniert Position 1 oder 5 mit der Neigungsrichtung einer Position 6–9. Die neun regulären Aufnahmen bleiben erhalten. Nur eine erfolgreiche Zusatzaufnahme erhält ein eigenes `extra.json` mit Positions- und Dateibindung. Kein automatischer Solve oder Profilwechsel. Noch keine UI-Anbindung.

`cbr1_review BASIS 5 ZUSATZARCHIV` prüft neben Scanner, Platte und Werkskalibrierung die im RAW gespeicherte Richtung und misst die Lage erneut am Stereopaar. Es gelten die Zielgrenzen der Aufnahmeführung sowie CMM ≤ 0,14 mm und Stereo ≤ 0,45 px. Die Zusatzansicht bleibt bei der Kreuzvalidierung in der Gruppe ihrer Distanzposition. Ein unvollständiger Assistent ist kein Zusatzarchiv.

Kontrolle: Eine isolierte Kopie der normalen Position 5 mit Zusatzmanifest, aber ohne Richtungsangabe im RAW, wurde abgelehnt. Alle CSV-Felder der bisherigen Vergleiche mit 9, 10 und 11 Ansichten blieben gleich. Eine echte geneigte Randaufnahme und ein unabhängiger Prüfkörper stehen noch aus; keine Aussage zur Normkonformität oder Genauigkeitssteigerung.

### Stabilität vor automatischer Auslösung

Bisher wurde nur die Bewegung der gemeinsamen Plattenpunkte in IR1 geprüft. Jetzt wird für jede Kalibrierkamera separat der obere Median der Pixelverschiebungen gleicher Punkt-IDs berechnet (mindestens vier gemeinsame Punkte). Beide Werte müssen unter der bisherigen Grenze von 12 px liegen. Andernfalls startet die Stabilitätsprüfung erneut und zeigt beide Werte an. Das ist eine Auslösebedingung, keine Korrektur des Bildstroms oder nachträgliche Auswahl von Messpunkten.

Synthetischer Test: 16 px einseitiger Versatz in beiden Kamerareihenfolgen erkannt; ein einzelner Ausreißer bei 38 Punkten änderte den Median nicht. Die neun archivierten Einzelposen prüfen die Zielzuordnung, nicht die zeitliche Stabilität. Dafür ist eine fortlaufende Aufnahme der Platte erforderlich.

### Belichtungswechsel und Aufnahmebereitschaft

`AutoExpose` wartete bislang in einer eigenen Empfangsschleife, schlief nach jeder Anforderung 120 ms und leerte den Eingang ohne Paketgrenze. Fehler der Befehlsübergabe wurden ignoriert. Nun erfolgen maximal drei Schritte im normalen Worker-Takt, ohne eigene Warteschleife. Ein manueller Wert beendet die Automatik. Beide Bildzeitstempel müssen die spätere Grenze aus lokaler Wartezeit und Treiber-Einschwingzeit erreichen. Beim Start verfallen das alte Vorschaupaar für manuelle Übernahme und die Bewegungsreferenz. `requested_exposure_us` bleibt ein angeforderter Wert, kein Sensor-Readback.

Bei der Quantilberechnung gilt 0 DN nun als gültiger Median, nicht als Platzhalter. Synthetische Tests prüfen Nullmedian mit hellen Bildteilen, verzögerte zweite Kamera, Fehler der Steuerwarteschlange und Schrittbegrenzung. Die Archivtests für Pose und Wiederholung prüfen keine realen Belichtungswechsel oder Stopplatenzen.

### Stereoentscheidung bei expliziter Belichtungsautomatik

Je Auge separat im dekodierten Graubild (jedes 16. Pixel, keine radiometrische Kalibrierung): hell bei Median >85 DN oder >2 % ab 253 DN, sonst dunkel bei P99,5 <155 DN. Nur bei zwei dunklen Bildern erhöhen; bei einem hellen Bild ohne dunkles Gegenbild absenken. Hell/dunkel: Meldung statt widersprüchlicher Änderung. Sonst halten. Keine Änderung der manuellen Einstellung ohne Auto-Auftrag, keine neue Punktselektion.

Offline-Replay P/Q/R: acht gemeinsame Positionen jeweils beidseitig neutral. Alle drei unterschiedlichen Positionen 5 (Anforderung 2700 µs) waren Transport-IR1 dunkel, Transport-IR2 neutral; vorher wäre der erste Schritt 4050 µs, jetzt bleibt es bei 2700 µs. Clippingdiagnose an den Plattenpunkten in Kalibrierreihenfolge IR1/IR2 (`swap_cameras=true`, also Transport-IR2/IR1): 5,3/16,2 %, 0/2,6 %, 0/6,2 %. Das globale Histogramm schließt lokale Sättigung nicht aus. Die Aufnahmen belegen den Entscheidungsunterschied, nicht die tatsächliche Wirkung einer Belichtungsänderung. Keine unabhängigen Wiederholungen für die acht kopierten Positionen.

### Lokale Stereo-Sättigung und Kamerareihenfolge

`replay_archived_guidance` gibt jetzt Histogramme in Kalibrierreihenfolge und `local,slot,dot_index,clip_cal1,clip_cal2,cmm_error_3d_mm,ray_skew_mm` aus. Clipping: mehr als 25 % der Blobpixel ≥252 DN im dekodierten Bild, kein Beweis physischer Sensorsättigung. Vorschau markiert den gemeinsamen Punkt bereits bei Überschreitung auf einer Seite anhand der identischen Punkt-ID. Keine Änderung der Messung, Gewichtung oder Auslösung.

P/Q/R, acht identische Positionen nur einmal gezählt: 317 Stereo-Beobachtungen, 308 unauffällig, 7 nur auf Kalibrierkamera 2 und 2 beidseitig auffällig. Alle 9 Fälle bei Position 5. Nur dort verglichen: RMS des 3D-Residuums zur angepassten Plattenpose 0,102810 mm (96 unauffällige) bzw. 0,116321 mm (9 auffällige); RMS des Strahlabstands 0,020989 bzw. 0,052467 mm. Kleine, nicht unabhängige Gruppen; in R ist das 3D-Residuum der zwei auffälligen Punkte sogar geringer. Keine Kausalität, keine absolute Genauigkeit und kein Grund zum Verwerfen der Punkte.

### Gepaarte Längen statt unterschiedlicher Punktmengen

`CBR1_POSITION=5 CBR1_REPEATS=P:Q:R cargo test --release --offline --locked -p scan-backend --lib paired_clipping_replay -- --ignored --nocapture` (P/Q/R durch Archivverzeichnisse ersetzen). Pro Paar identischer Platten-IDs: euklidische 3D-Strecke aus Werkstriangulation minus Sollstrecke der Platte, ohne Einpassung oder Maßstabsänderung. Klasse auffällig, wenn mindestens ein Endpunkt in mindestens einer Kamera die lokale Clippinggrenze überschreitet. Nur für den Paarvergleich müssen beide Zustände beobachtet worden sein. Je Länge und Klasse erst quadratische Fehler mitteln, dann gleichgewichtet über die Längen mitteln und Wurzel ziehen. Keine Selektion im Solver.

| Wiederholungen | Längen | unauffällig RMS mm | auffällig RMS mm | auffällig größer |
|---|---:|---:|---:|---:|
| P/Q/R | 233 | 0,09761 | 0,12268 | 162 |
| P/Q | 130 | 0,11192 | 0,12752 | 85 |
| P/R | 172 | 0,09920 | 0,11936 | 126 |
| Q/R | 82 | 0,07351 | 0,12301 | 58 |

Die Teilvergleiche überlappen; zahlreiche Strecken teilen dieselben Punktmessungen. Die Richtung bleibt in allen drei Zweiervergleichen gleich, jedoch unterscheiden sich Ansichten und Reflexionen. Keine Kausalität, keine unabhängige Systemabnahme nach ISO 10360-13, keine daraus abgeleitete Gewichtung oder automatische Verwerfung.

## Nachvollziehbarkeit der Punktqualität

Neue CBR1-POSE-1-Aufnahmen ergänzen `dot_quality` Version 1. `cameras` enthält je Kalibrierkamera alle indexierten Plattenpunkte, auch einseitige Beobachtungen: ID, Kalibrierpixel, Fläche in Pixeln, Maximum und Anteil ab 252 DN im dekodierten 8-Bit-Bild. `transport_stream_for_cal_camera` nennt die zugehörigen Transportkanäle (1-basiert). `stereo` enthält je zugeordneter ID Strahlabstand in mm und beide Reprojektionsfehler in Pixeln. Das sind Diagnosen, keine kalibrierten Unsicherheiten. Fehlende Angaben in alten Archiven sind unbekannt. Keine geänderte Auswahl oder Gewichtung.

Manuelle und automatische Aufnahme verwenden die bereits für die Zielprüfung ausgewertete Stereopaarung; auch die Wiederherstellung zusätzlicher Ansichten benötigt keine zweite Punkterkennung. Offline: neun ältere RAW-Positionen neu ausgewertet, 243 Stereo-IDs und ihre Strahlabstände nach JSON-Rücklesen geprüft (86 154 Bytes reine Zusatzobjekte insgesamt). Separater synthetischer RAW-Schreib-/Lesetest. Die CSV-Ergebnisse von `cbr1_review` mit null, einer und zwei Zusatzansichten blieben jeweils gegenüber dem Vorzustand identisch. Kein Nachweis einer Genauigkeitssteigerung.

## Stereooptimierung: identische Beobachtungen pro Vergleich

`bundle_requires_both_projections_for_every_observation` reproduziert eine fehlerhafte Bewertung: synthetische gültige Ansicht mit Huber-Kosten 0,0177503, hinter beiden Kameras 0, hinter Kamera 2 allein 0,0094433. Die frühere Summe übersprang fehlende Projektionen. Solche Schritte erhalten nun unendliche Kosten; ungültige Initialisierung oder fehlende Projektionsableitungen führen zum expliziten Solverfehler statt zur Teilrechnung. Keine Änderung der Huber-Schwelle. Release: 85 scan-cal-Tests erfolgreich, gruppierter CBR1-RAW-Vergleich (`private_cbr1_series`) bytegleich zur bisherigen CSV. Kein Hinweis, dass dieser Grenzfall in den realen Ansichten auftrat.

## Laserprüfung ohne auswertbaren Vergleich

Ab fünf Posen prüft `solve_cbr1_calibration` für jede im Gesamtlauf angepasste Laserebene, ob sie auch ohne die zwei Prüfposen angepasst wurde und ob dort sowohl mit Werks- als auch Trainingskalibrierung endliche Tiefenfehler mit Messungen vorliegen. Vorher konnten fehlende Teststrahlen (NaN) oder die unveränderte Werksebene im Trainingslauf als bestandene Prüfung durchgehen. Ohne eine einzige vergleichbare angepasste Ebene scheitert die Freigabe. Teilabdeckung nennt die fehlenden nullbasierten Indizes in `warnings`; das ist keine vollständige Einzelabnahme. Die bisherigen RMS-Grenzen bleiben bestehen. Keine Änderung der Messdaten oder bereits gespeicherter Profile.

Regression `laser_holdout_needs_fitted_planes_and_test_measurements`: sechs synthetische Ansichten, Kontrolle, fehlende Prüfstrahlen, fehlende Trainingsstrahlen und isoliert fehlender Index 3. Reale Serien mit neun und zwölf Ansichten bestehen weiterhin, gruppierte Auswertung bytegleich. Die Prüfung belegt weder identische Einzelstrahlen noch unabhängige Referenzgeometrie oder Normkonformität.

## Ergänzung: identische Prüfstrahlen je Vergleich

Der zusätzliche Freigabetest vergleicht den Tiefen-RMS auf denselben Laserbeobachtungen der Prüfposen. Schlüssel ist der fortlaufende Originalindex über alle Prüfposen einschließlich übersprungener Ansichten. Nur im Gesamt- und Trainingslauf neu angepasste Ebenen zählen dafür. Fehlt auf einer Seite der Tiefenfehler, wird er nicht als Null ersetzt; einseitige Anzahlen erscheinen im Bericht. Die bisherige Gesamtprüfung bleibt zusätzlich aktiv, für den gepaarten Vergleich gilt ebenfalls maximal +0,025 mm gegenüber Werk. Keine Änderung der Anpassung oder RAW-Daten.

Offline `private_cbr1_series`: neun Ansichten 3686 beidseitig auswertbar, 1 nur Werk, 0 nur Kandidat; zwölf Ansichten 3610 beidseitig, 11 nur Werk, 0 nur Kandidat. Beide bestehen. Unterschiedliche Prüfposen je Seriengröße, deshalb keine Rangfolge aus diesen Anzahlen. Die einseitigen Fälle sind Unterschiede der geometrischen Auswertbarkeit, keine nachgewiesenen USB-Verluste. Gruppierte Vergleichs-CSV unverändert. Die Glasreferenz wird je Modell aus den Plattenpunkten geschätzt und ist kein unabhängiger Prüfkörper.

### Erstes fehlgeschlagenes Kriterium je einseitigem Prüfstrahl

`evaluate_with_misses` meldet die erste Ablehnung direkt aus derselben Projektion wie die Tiefenprüfung. Der Bericht nennt bis zu 16 Beispiele zusätzlich zu den vollständigen Zählern: `input` ist die 1-basierte Eingabereihenfolge, kein Assistenten-Slot; `sample` und `plane` sind 0-basiert. Ohne spezifischen Projektionsbefund bleibt der Grund `unclassified`.

Release-Replay `private_cbr1_series`: Bei neun Ansichten liegt Eingabe 4, Sample 84, Ebene 5 mit y = −8,01537 mm knapp außerhalb des Prüffensters. Bei zwölf Ansichten liegen sämtliche elf Fälle in Eingabe 5: acht an x und zwei an y um 2,04–34,73 µm jenseits der Grenze −8 mm. Sample 527 auf Ebene 6 liegt 7,47759 mm von Punkt 12 entfernt (Mindestabstand 7,5 mm). Die Abstände beschreiben die Lage zur Prüfgrenze, **keinen** gemessenen Tiefenfehler. Keine dieser Abweichungen scheitert zuerst an der Stereo-Prüfung. Keine Grenzänderung, kein Ersatzwert; beide Freigabeprüfungen bestanden, gruppierte CSV bytegleich zur Vorversion.

### Beide Kamerastrahlen und Joint nach Tiefenüberdeckung

`private_cbr1_series` mit `CBR1_GROUP_HOLDOUT=1`, zwölf Ansichten, Bewertung nur der neun Originalansichten. Alle Wiederholungen derselben Führungsposition bleiben beim jeweiligen Fit draußen. `overlap`: Die Stereo-Z-Koordinate unter Werk liegt im beobachteten Bereich derselben Linie an mindestens einer anderen Position. `outside` bedeutet keine solche Überdeckung, nicht zwingend Extrapolation aus dem Gesamtfit. Kein Nachweis lokaler Dichte. Alle sieben Ebenen neu angepasst.

RMS des vorzeichenbehafteten Abstands entlang der Plattennormalen in mm; nur identische Strahlen mit drei endlichen Ergebnissen, nach Anzahl gepoolt (aus auf sieben Stellen gerundeten Gruppen-RMS). Kein Ersatz fehlender Joint-Werte durch Primärwerte.

| Bereich | gemeinsam/gesamt | Primär | Sekundär | Joint |
|---|---:|---:|---:|---:|
| overlap | 6078/7069 | 0.15813 | 0.29819 | 0.13798 |
| outside | 7109/8768 | 0.28411 | 0.35438 | 0.17455 |
| all | 13187/15837 | 0.23461 | 0.32967 | 0.15874 |

Bei 2650 Beobachtungen fehlt mindestens ein Vergleichswert, kein Eingriff in die Messdaten. Außerhalb der Überdeckung verbessert Joint den Gruppen-RMS gegenüber Primär auf allen sieben Linien. Innerhalb verschlechtern sich die nullbasierten IDs 2 (0,13594 → 0,15070 mm) und 3 (0,10605 → 0,13367 mm). Kein automatischer Methodenwechsel anhand der Testdaten. Die Referenzpose stammt aus Plattenpunkten desselben Bildpaares, keine unabhängige Maßprüfung und kein Nachweis zur Meshqualität. Gruppierte Vergleichs-CSV bytegleich.

### Versatz und Streuung je Ansicht getrennt

Gleicher gruppierter Lauf, `VIEW` in `private_cbr1_series`: vorzeichenbehaftetes Mittel im Plattenkoordinatensystem und Populationsstreuung (Welford, Divisor n) pro Kombination aus Slot, Linie und Überdeckung. Alle 80 auswertbaren Gruppen haben positives Joint-Mittel; 79 zeigen weniger Streuung als Primär. Keine 80 unabhängigen Versuche. Die 14 Gruppen-RMS aus `NORMAL` lassen sich aus den Ansichten mit `sqrt(sum(n*(Mittel² + Streuung²))/sum(n))` auf 0,000001 mm reproduzieren.

Mit Überdeckung, in mm: Mittel strahlgewichtet, Streuung als Wurzel der strahlgewichteten Varianzen innerhalb der Ansichten. Reihenfolge Primär / Sekundär / Joint.

| ID | Mittel | Streuung innerhalb der Ansichten | Joint-RMS schlechter als Primär |
|---|---|---|---|
| 2 | −0,02345 / +0,30092 / +0,13202 | 0,13065 / 0,14392 / 0,07091 | 5 von 6 Ansichten |
| 3 | −0,01286 / +0,25185 / +0,11992 | 0,10254 / 0,09867 / 0,05794 | 5 von 5 Ansichten |

Die Verschlechterung ist nicht durch eine einzelne Ansicht erklärbar. Positives Vorzeichen bezieht sich auf die geschätzte Plattennormale, nicht direkt auf Scanner-Z. Keine konstante Korrektur aus Prüfdaten ableiten. Vor einer Gewichtung die Referenzebene und den gemeinsamen Versatz beider Strahl-/Flächenschnitte unabhängig prüfen. Die Streuung enthält auch räumliche Restfehler und ist keine kalibrierte Sensorvarianz.

### Gegenprobe ohne Laserebene und mit lokaler Plattenreferenz

`private_cbr1_series`, gleicher gruppierter Lauf, `CONTROL` je Slot, Linie und Überdeckung. J = Joint, S = Mittelpunkt der beiden Kamerastrahlen ohne Schnitt mit einer Laserebene, H = lokal aus den Stereopunkten der Platte interpolierte Höhe am XY von S. Alle Differenzen entlang der Plattennormalen in mm. Mittel strahlgewichtet, RMS aus Mittel und Populationsstreuung je Gruppe. Von 15837 Beobachtungen haben 13187 alle drei bisherigen Werte, davon 11077 auch die Kontrollwerte; 2110 zusätzlich ohne vollständigen Vergleich, keine Ersetzung. Vier der 80 Gruppen ohne Vergleich.

| ID und Bereich | gemeinsam | Mittel J−S | Mittel S−H | Mittel J−H | RMS J−S |
|---|---:|---:|---:|---:|---:|
| Gesamt | 11077 | -0.001578 | +0.115324 | +0.113746 | 0.020678 |
| 2 overlap | 917 | -0.008672 | +0.105103 | +0.096431 | 0.012059 |
| 2 outside | 956 | -0.003158 | +0.127966 | +0.124808 | 0.011637 |
| 3 overlap | 744 | -0.002800 | +0.108316 | +0.105516 | 0.005799 |
| 3 outside | 1117 | -0.000049 | +0.113695 | +0.113645 | 0.005561 |

In allen 76 auswertbaren Gruppen sind die Mittel S−H und J−H positiv. Der Versatz ist also schon ohne Laserflächenschnitt sichtbar und verschwindet mit lokaler statt globaler Plattenreferenz nicht. Die nahezu gleichen RMS gegen H (S: 0,155117 mm, J: 0,155156 mm) sprechen hier nicht für einen Vorteil gegenüber direktem Stereo. Kein unabhängiger Test: identische vorselektierte Korrespondenzen, gemeinsame Kameraparameter, Plattenpunkte und Pose; H ist nicht exakt am Joint-Treffer gemessen. Keine Aussage über die absolute Lage der reflektierenden Schicht. Als nächste Kontrolle Linienzentrierung und Stereozuordnung gegen Punktzentren sowie den optischen Aufbau der Platte getrennt prüfen. Kein pauschaler Tiefenabzug, kein Wechsel im Produktivpfad.

### Lokaler Höhenversatz gegen konstante Rohbildspaltenfehler

`private_cbr1_series` mit `CBR1_GROUP_HOLDOUT=1`, Ausgabe `BIAS`. Nur neun Originalansichten für die Hypothesen; die gruppierte Stereokalibrierung verwendet die erweiterte Serie ohne sämtliche Aufnahmen der jeweiligen Testposition. Alle Trainings- und Teststrahlen werden mit derselben Geometrie des betreffenden Folds neu ausgewertet. Ziel S−H wie oben, ohne Anforderung eines Joint-Treffers. 12646 von 15837 vergleichbar; für 3191 fehlt die gemeinsame lokale Auswertung. Identische Eingänge für alle vier Vergleiche.

Drei getrennte Einparameter-Regressionen durch den Ursprung, Gewicht je Trainingsposition gleich: Prädiktor 1 oder Ableitung der Normalenhöhe nach einer Rohbildspalte (mm/px, feste Zeilen und Zuordnung, lokaler Bezugspunkt nicht verschoben). Prüfung ausschließlich außerhalb des Trainings. RMS in mm:

| Modell | gepoolt | gleiches Gewicht je Position |
|---|---:|---:|
| unverändert | 0,154627 | 0,150497 |
| konstante Normalenhöhe | 0,103129 | 0,095315 |
| konstante IR1-Spaltenabweichung | 0,119454 | 0,111399 |
| konstante IR2-Spaltenabweichung | 0,119705 | 0,111497 |

Höhenparameter +0,11419 bis +0,12075 mm. Position 5 trägt 58,59 % der verbleibenden Fehlerquadratsumme des Höhenmodells (1879 Beobachtungen, RMS 0,204794 mm). Beide Spaltenmodelle verschlechtern diese Position gegenüber unverändert. Das Höhenmodell beschreibt diese Serie besser als ein konstanter Pixelversatz, beweist aber weder eine Schichtdicke noch eine bestimmte physische Ursache. Eine tiefenabhängige Disparitätsabweichung bleibt möglich. Keine Korrektur von Kalibrierung oder Messpunkten; vor Übertragung auf Bauteile unabhängige Referenz erforderlich.

## Fernposition 5: Streuung nach Laserlinie und Wiederholung

`private_cbr1_series` mit `CBR1_GROUP_HOLDOUT=1`, Ausgabe `TAIL`. Alle vier Ansichten der Position gemeinsam zurückgehalten; derselbe Höhenparameter aus acht anderen Positionen. Kontrolle gegen `local_bias_probe` mit jeweils ausgetauschter Testansicht: identische Koeffizienten, Fallzahlen und RMS-Abweichung < 1e-9 mm. Residuum = S − H − Höhenparameter. Nur bei vorhandenem S, H und beiden Spaltenableitungen auswertbar. Median und P95 der Beträge nach nächstem oberen Rang, letzte Spalte Anteil der größten aufgerundet 1 % an der Fehlerquadratsumme. Keine Kürzung für den RMS.

| Archivindex | auswertbar/gesamt | Mittel mm | RMS mm | Median mm | P95 mm | Anteil |
|---|---:|---:|---:|---:|---:|---:|
| 4 (Original) | 1879/2332 | −0,02186 | 0,20479 | 0,14135 | 0,39945 | 8,16 % |
| 9 | 1110/1241 | −0,00249 | 0,15690 | 0,10600 | 0,29944 | 9,08 % |
| 10 | 1249/1369 | −0,01677 | 0,15099 | 0,10470 | 0,29378 | 8,11 % |
| 11 | 1094/1289 | −0,02559 | 0,15969 | 0,10932 | 0,30468 | 9,00 % |

Original: RMS der auswertbaren Linien 1–6 jeweils 0,194–0,220 mm, bei jeder Wiederholung auf diesen Linien niedriger. Keine einzelne Linie trägt mehr als 21,8 % der ursprünglichen Fehlerquadratsumme. Ein zusätzlicher, auf das Testbild selbst angepasster konstanter Offset könnte dort nur 1,14 % erklären (Mittel²/RMS²). Der erhöhte Median spricht ebenfalls gegen wenige Extremwerte als Hauptursache. Die Bildbereiche, Entfernungen und verfügbaren Beobachtungen sind nicht identisch. Daher kein Nachweis einer verbesserten absoluten Genauigkeit, keine Auswahl einer bevorzugten Wiederholung und keine Änderung der aktiven Kalibrierung.

### Fernposition: optische Profile und geometrische Empfindlichkeit

`CBR1_OPTICAL_CSV=<neue Datei>` zusätzlich zur gruppierten Prüfung. Pro TAIL-Beobachtung sind Ansicht, Index, Linie, Kalibrierpixel (u,v = IR2, x,y = IR1 bei swap), Residuum, Strahlabstand, beide Normalenableitungen und beide Profileigenschaften verknüpft. 5332/5332 mit zwei auswertbaren Profilen. Native 25-Pixel-Fenster aus dem jeweiligen Archiv, Maximum im Zentrum ±1, Hintergrund Median der acht äußeren Werte (ganzzahlig abgerundet), Breite als zusammenhängende Anzahl Pixel mindestens auf halbem Kontrast. Fehlende Profile bleiben als Leerfelder erhalten. Keine Umdeutung des JPEG-Maximums als nachgewiesene Sensorsättigung.

| Ansicht | mittlerer Peak IR1/IR2 (10/8 Bit DN) | mittlere Breite IR1/IR2 px | Maximalcode IR1/IR2 (Anzahl) | RMS(g) mm/px | RMS(r/g) px |
|---|---:|---:|---:|---:|---:|
| 4 | 559,9/156,3 | 4,72/4,37 | 5/17 | 0,8780 | 0,2334 |
| 9 | 653,3/178,1 | 4,45/4,28 | 15/25 | 0,7559 | 0,2077 |
| 10 | 704,7/192,2 | 4,31/4,07 | 37/89 | 0,7142 | 0,2113 |
| 11 | 697,1/192,0 | 4,33/4,08 | 36/74 | 0,7152 | 0,2234 |

`g = hypot(ir1_mm_px, ir2_mm_px)` bei festen Zeilen und Korrespondenzen, `r = residual_mm`. `r/g` ist die im linearisierten Modell minimal nötige gemeinsame Spaltenverschiebung mit Vorzeichen des Residuums, keine gemessene Pixelunsicherheit. Der Abstand schrumpft nach Normierung; ein Rest bleibt. Innerhalb jeder Ansicht liegen die absoluten Pearson-Korrelationen von |r| mit Peak, Kontrast und Breite je Auge unter 0,06. Das schließt nichtlineare Effekte nicht aus. Unterschiede zwischen Ansichten erlauben keine kausale Zuordnung zu Abstand, Belichtung oder Codec. Die beobachteten Profile rechtfertigen keinen Helligkeitsfilter. Keine Änderung der Kalibrierung oder des Produktionspfads.

### Feste und freie 10-Bit-Zuordnung auf zurückgehaltenen Plattenbildern

`SCAN_CBR1_STRIPE_TEST=1 SCAN_CBR1_FIXED_REPLAY=1` zusätzlich zum obigen Archivtest, keine weiteren Varianten. Je Bild Training auf den übrigen acht Posen, Plattenlage aus Punkten der Prüfpose. CPU-Standardextraktion, ohne Masken, Tiefe 135–520 mm. Gemeinsame IR2-Primärpeaks über Zeile, Spalte und Intensität gepaart, gleiche Linie geprüft. Prüffläche: Sichtstrahl vom ersten Kalibrierkamerazentrum durch den rekonstruierten Punkt bis zur Plattenebene, XY dort in [0,180] × [0,150] mm und mindestens 7,5 mm Abstand von den Punktzentren. Für Paare beide Sichtstrahlen erforderlich. Keine Grenze auf den gemessenen Normalabstand. Erste Kontrollrechnung mit XY am rekonstruierten Punkt statt am Ebenenschnitt ergab 6419/34/40 gemeinsame/nur feste/nur freie Fälle; wegen Tiefenabhängigkeit nicht als Hauptauswertung verwendet.

| Gruppe | gesamt | Prüffläche | Betrag > 10 mm | P95 Betrag mm | RMS mm |
|---|---:|---:|---:|---:|---:|
| gemeinsam fest | 8878 | 6415 | 93 | 0,274 | 8,1581 |
| gemeinsam frei | 8878 | 6415 | 93 | 0,274 | 8,1583 |
| nur fest | 52 | 18 | 3 | 33,221 | 13,5484 |
| nur frei | 73 | 31 | 11 | 49,548 | 26,8873 |

Die Zusatzmengen sind klein und nicht gepaart. Keine Vereinigung, kein Ausreißerfilter. Auch gemeinsam akzeptierte Punkte liegen bis 253,115 mm neben der Ebene. Zu prüfen sind Linienidentität, beidseitige Sichtbarkeit und Fremdsignale; der Sichtstrahl allein beweist keine tatsächliche Plattenbeobachtung. Kein Nachweis absoluter Genauigkeit oder einer Normabnahme. Keine Profiländerung.

### Alternative Laserblätter für große Ebenenabweichungen

Derselbe Aufruf, Ausgabe `ALT`: Für |Normalabstand| > 10 mm (gemeinsame Punkte einmal in fester Variante) wird der ursprüngliche JPEG-Peak per Entzerrungs-LUT mit allen anderen Laserblättern im selben Tiefenbereich geschnitten. Aus den Treffern im Prüfbereich wird gezielt der betragskleinste Plattenabstand gewählt. Damit ist diese Auswahl eine Diagnose mit bekannter Ebene, kein im Scan verfügbarer Schätzer. Die sekundäre Kontrolle ist der kleinste horizontale Abstand zu einem verfeinerten RLE-Peak innerhalb ±2,5 Zeilen nach Rückprojektion und Flip, **nicht** das interpolierte Match-Residuum.

93 gemeinsame Fälle: 73 in Pose 1, 13 in Pose 2, 7 in Pose 9. Bei 82 ist ein anderes Blatt höchstens 1 mm von der Ebene entfernt (Median des Betrags 0,153 mm); 75 dieser JPEG-Peaks haben Code 255, kein Beweis für Sensorsättigung. Gewählt → alternative Linie (nullbasiert): 1→2: 30, 1→0: 15, 2→1: 15, 2→0: 9, 5→4: 7, 0→1: 6. Alle 82 haben sekundäre Peaks im Zeilenfenster, aber keiner innerhalb 0,9 px horizontal (Minimum 0,927, Median 1,521, Maximum 227,463 px). Zehn weitere Alternativen liegen weiter als 1 mm entfernt. Beim größten Fehler (Pose 2, Zeile 1172, JPEG 43, Linie 0, +253,115 mm) fehlt eine gültige Alternative. Nur fest: 3/3 mit ebennaher Alternative; nur frei: 5/11. Alle exklusiven Großabweichungen in Pose 1.

Keine automatische Umbenennung oder Schwellwertänderung. Projektionsversatz, verdeckte Stützen und konkurrierende Reflexe lassen sich so noch nicht trennen. Nächste Kontrolle: sekundäres Originalprofil und interpolierte Kandidaten gegen unauffällige Punkte derselben Pose und Linie vergleichen.

### Profil, Subpixelzeile und laserunabhängiger Plattenschnitt

`private_cbr1_lengths` mit `SCAN_CBR1_FIXED_REPLAY=1`, `SCAN_CBR1_STRIPE_TEST=1`, `SCAN_CBR1_ARCHIVE` und `SCAN_CBR1_FIXED_CSV` (neuer Pfad). 6464 Einträge. Nur `both`: Fehlergruppe |error| > 10 mm mit |dz| ≤ 1 mm einer nachträglich anhand der Platte gewählten Alternative. Kontrolle |error| ≤ 1 mm mit gewählter Linie derselben Pose/Linien-Kombination. Keine Kontrollpunkte für Pose 1/Linie 0 (24 Fehler); auch sonst keine Kontrollen innerhalb der jeweiligen Fehler-Zeilenspanne. Keine räumlich gepaarte oder unabhängig ausgewählte Kontrolle.

JPEG/RLE-Maximalcode: 75/82 und 73/82 gegenüber 169/178 und 178/178; mediane Halbwertsbreiten 3,228/3,153 gegenüber 3,267/3,350 px. Maximalcode beweist keine Sensorsättigung. Kein Intensitätsfilter.

`gap8`, `gap10`: interpolierte RLE-Spalte minus Projektion am Laserblattschnitt, Stützen beidseits der Subpixelzeile bis 6 Zeilen entfernt, horizontal höchstens 4 px auseinander. `board10`: gleicher Primärstrahl, Schnitt mit der aus Punkten der zurückgehaltenen Pose geschätzten Platte statt Laserblatt, erneut projiziert und Stützen gesucht. Fehlende Werte NaN. Median der Beträge in px:

| Gruppe | gepaart | gap8 | gap10 | board10 | ≤ 0,9 px gap10 → board10 |
|---|---:|---:|---:|---:|---:|
| Fehler | 79/82 | 1,5362 | 1,5363 | 0,6860 | 0 → 73 |
| Kontrolle | 177/178 | 0,2538 | 0,2539 | 0,6029 | 177 → 173 |

Die Zusatzbits ändern das Residuum der Fehlergruppe um median 0,00119 px, maximal 0,01375 px (aufgerundet). Ohne Laserblatt sinkt der Betrag in 79/79 Fehlerfällen, aber nur 19/177 Kontrollen. Fehlerfälle innerhalb 0,9 px nach Plattenschnitt je Pose/Linie: 1/0: 21/24, 1/1: 8/9, 1/2: 28/30, 2/1: 9/9, 9/4: 7/7. Verdacht auf örtlich unpassende Laserblattvorhersage; kein isolierter Nachweis gegen Stereo-, Posen- oder Profilfehler. Stützen können wechseln. Weder direkte Korrektur mittels bekannter Platte noch Freigabe einer neuen Kalibrierung. Drei Regressionen und privater Replay bestanden.

### Gegenprobe: identische Stützpunkte beider Projektionen

CSV-Zusatz `same_pair`: 1 bei identischen beiden Indizes im selben verfeinerten RLE-Peakvektor, 0 bei Wechsel, NaN bei fehlender Interpolation. Gleiche Residuen allein reichen nicht. Alle 6464 bisherigen Datensätze stimmen als Multimenge ohne Zusatzspalte mit dem vorigen Lauf überein.

Bei 78/79 auswertbaren Fehlerfällen bleiben beide Stützen gleich (Wechsel: Pose 1, alternative Linie 0, Zeile 1184). Auf diesen 78 sinkt der Median des Absolutresiduums von 1,5283 auf 0,6856 px; 0 → 72 innerhalb 0,9 px. Nach Pose/Linie: 1/0 20/23, 1/1 8/9, 1/2 28/30, 2/1 9/9, 9/4 7/7. In den 176/177 Kontrollen mit gleichen Stützen steigt der Median von 0,2540 auf 0,6031 px (176 → 172 innerhalb 0,9 px). Damit erklärt ein Stützenwechsel die Verbesserung nicht. Keine globale Korrektur ableiten: unterschiedliche räumliche Abdeckung und Vorauswahl durch Matching bleiben bestehen. Kein Nachweis absoluter Maßhaltigkeit. Vier gezielte Tests und Archiv-Replay erfolgreich.

### Räumliche Abdeckung durch andere Prüfposen

`primary_u` ist die JPEG-Rohbildspalte vor Flip, `board_z_mm` die optische Tiefe des Plattenschnitts im kalibrierten Primärsystem, nicht der euklidische Abstand. 6464 unveränderte Altzeilen, vier nicht auswertbare Plattenschnitte (NaN, Posen 5/6/7). `python3 tools/cbr1_support.py "$SCAN_CBR1_FIXED_CSV"`: wie oben, nur gemeinsame Punkte mit identischen Stützen. Pro Fehlerfall mindestens eine Kontrolle (aus 6311, |error| ≤ 1 mm) mit derselben alternativen Liniennummer in anderer Pose; Fenster gleichzeitig in Spalte, Zeile und Tiefe, Grenzen inklusive. Mehrfachtreffer zählen einmal pro Fall.

| Pose/Linie | Fälle | Spalte px | Zeile px | Z mm | Median dz mm | Treffer ±100 px je Achse und ±25 mm |
|---|---:|---|---|---|---:|---:|
| 1/0 | 23 | 1049–1075 | 852–1196 | 207,36–208,56 | −0,094 | 0 |
| 1/1 | 9 | 905–912 | 380–580 | 207,93–208,80 | −0,292 | 0 |
| 1/2 | 30 | 791–799 | 504–696 | 210,93–211,76 | −0,132 | 0 |
| 2/1 | 9 | 1027–1031 | 556–644 | 251,67–252,44 | −0,194 | 5 |
| 9/4 | 7 | 658–658 | 1084–1112 | 245,84–246,48 | −0,126 | 0 |

Fenster halbiert / nominal / verdoppelt: 2 / 5 / 75 von 78. Alle fünf nominalen Treffer haben Kontrollen aus Pose 9. Die 62 Fälle von Pose 1 liegen vor den Kontrollen aller anderen Posen (ab 239,66 mm). Diagnosefenster sind keine Freigabegrenzen. Das ist die Abdeckung der selektierten Replay-Kontrollen, nicht der Trainingsdaten. Keine lokale Korrektur aus diesen Daten ableiten. Für einen unabhängigen Vergleich Nahansichten mit überlappender Bildlage und Tiefe getrennt aufnehmen und zurückhalten. Keine Normabnahme.

### Isolierter A/B-Test: Werkslaserblätter statt neu angepasster Blätter

`private_cbr1_lengths` mit `SCAN_CBR1_FIXED_REPLAY=1`, `SCAN_CBR1_STRIPE_TEST=1`, `SCAN_CBR1_ARCHIVE` und `SCAN_CBR1_SHEETS_CSV` (neuer Pfad). Nur Laserblätter wechseln; Kameras, Plattenpose, Eingangspeaks und Grenzen bleiben gleich. Joint-Zuordnung je Variante neu mit 8 Bit, danach feste 10-Bit-Verfeinerung. Kein Vergleich vollständiger Profile. Prüfbereich über den ursprünglichen LUT-Strahl; `error` ist der Normalabstand des Joint-Punkts, NaN bei nicht auswertbarem Endpunkt. `fit_min/max` immer aus der Anpassung ohne Prüfpose für die jeweilige Linie, auch in Werkszeilen; keine Aussage über werksseitige Abdeckung. Paarung über Pose, Zeile, exakte u_bits (als Ganzzahl lesen), Peak.

| Werksblätter → angepasst | Werk | Angepasst |
|---|---:|---:|
| Primärstrahlen im Prüfbereich | 5825 | 6433 |
| Endpunkte auswertbar | 5822 | 6429 |
| Absolutfehler >10 mm | 65 | 96 |
| Nur Pose 1: >10 mm / auswertbar | 44/428 | 76/275 |
| 4398 beidseitig auswertbar: Median absolut mm | 0,13956 | 0,12737 |
| Dieselben: P95 absolut mm (nächster Rang) | 0,26786 | 0,25207 |
| Dieselben: RMS mm | 5,67697 | 5,67648 |
| Posen 2–9 gepaart (4243): RMS mm | 0,16173 | 0,14934 |

4401 gemeinsame Strahlen, davon drei ohne beidseitige Bewertung. Kein Linienwechsel unter den gemeinsamen Treffern; dieselben acht Grobfehler, alle Pose 1. Von den zuvor untersuchten 78 Fällen fehlen 71 mit Werksblättern im Prüfbereich, sieben bleiben grob falsch. Nicht als Reparatur zählen. Alle Treffer in Pose 1 liegen vor dem jeweiligen minimalen Z der tatsächlichen Anpassungsdaten (Linien 0–5: 237,18 bis 246,03 mm). Das gilt für diesen Auslassversuch, nicht automatisch für das aktive Neun-Posen-Profil. Der bessere gepaarte Median rechtfertigt keine Freigabe: Die Treffermengen unterscheiden sich und die Nahpose verschlechtert sich. Auch kein pauschaler Werksrückfall. Zusätzliche unabhängige Nahpose erforderlich; Plattenabstand ersetzt keine externe Maßprüfung.

### Neun Trainingspositionen gegen zwei getrennte RAW-Archive

`private_cbr1_lengths` mit `SCAN_CBR1_ARCHIVE` (1797981667558789577-219072), `SCAN_CBR1_HOLDOUT` (je Lauf 1797979672814617364-188586 oder 1797980002448013473-188586), `SCAN_CBR1_SHEETS_CSV` und optional `SCAN_CBR1_FIXED_CSV` (je neue Datei). Nur im Test dürfen Prüfarchive Lücken haben. Alle vorhandenen Positionen eines Prüfarchivs bilden eine gemeinsame ausgeschlossene Gruppe. Originalpositionen 1–7 bzw. 2,3,4,6,7,8 bleiben erhalten. Identische Bildnutzdaten auch nur einer Kamera zwischen Training und Prüfung führen zum Abbruch; Negativkontrolle 1797981641507443216-219072 scheitert wie erwartet an Position 1. Wiederholung des ersten Prüfarchivs: Blatt-CSV bytegleich.

Stereo-Punktabstände: In 12 von 13 Ansichten sinkt der Längen-RMS gegenüber Werk, in Nahposition 1 steigt er von 0,03851 auf 0,04088 mm. Getrennt davon beim ausschließlichen Austausch der Laserblätter, gleiche Kamerageometrie und Plattenpose, Zuordnung aus 8 Bit mit anschließender fester 10-Bit-Verfeinerung:

| Normalabstand zur nominalen Platte | Werk | angepasst |
|---|---:|---:|
| Strahlen im Prüfbereich / auswertbar | 7291 / 7287 | 8425 / 8422 |
| davon absolut >10 mm | 88 | 111 |
| Nahposition >10 mm / auswertbar | 66 / 99 | 76 / 217 |
| 6023 gemeinsam auswertbar: Median absolut mm | 0,15646 | 0,14777 |
| gemeinsam P95 absolut mm | 0,28295 | 0,27239 |
| gemeinsam RMS mm | 2,72788 | 2,72687 |

6026 gemeinsame Primärstrahlen, drei ohne beidseitige Bewertung. Alle 40 gemeinsamen Grobfehler liegen in der Nahposition auf Index 6, Zeilen 464–724, Spalten 231,24–241,18. Angepasst: −33,48 bis −33,35 mm. Der Sollschnitt bei Z 222,39–223,40 mm liegt innerhalb der Z-Spanne der Anpassung (219,00–382,58 mm); reine Nahbereichsextrapolation erklärt diese Fälle nicht. Auch die plattennächste andere Linie (5) liegt über 57 mm daneben. Am Sollschnitt gibt es in allen 40 Fällen interpolierbare Gegenpeaks innerhalb 1,31 px horizontal. Das beweist weder Linienidentität noch die Ursache des schwachen JPEG-Profils (46–54). Keine automatische Umzuordnung oder Intensitätsschwelle. Gemeinsame Strahlen garantieren keine identischen Gegenpeaks. Dieselbe Platte und räumlich korrelierte Messungen: kein unabhängiger Maßnachweis, keine Freigabe.

### Tatsächlich verwendete Gegenpeaks gegen Plattenprojektion

Gleicher Versuch mit `SCAN_CBR1_FIXED_CSV` für beide Prüfarchive. `chosen_u0/1` sind die beiden real ausgewählten Stützspalten der zweiten Kamera (eine Einzelstütze wird doppelt geführt). `board_u/v` ist der in diese Kamera projizierte Sollschnitt des primären Strahls mit der Platte. `board8` bezeichnet den vorzeichenbehafteten horizontalen Abstand des dort interpolierten 8-Bit-Peaks vom Soll. `chosen_is_board8` prüft beide Zeilen und die exakten Spaltenbits gegen diese Stützen. NaN bei fehlender Klammer oder freier 10-Bit-Auswahl. `same_pair` aus dem älteren Versuch vergleicht dagegen die alternative Laserhypothese mit der Platte, nicht die tatsächliche Wahl.

Auswertung: `kind` both/fixed, endlicher Sollschnitt, beide Archive zusammen. Für jeden Punkt beide Beträge `abs(chosen_uN - board_u)` in Pixeln; keine statistisch unabhängigen Wiederholungen. Die Blatt-CSVs blieben in beiden Läufen bytegleich.

| Gruppe nach absoluter Normalabweichung | Punkte | identische Stützen / anders / unbekannt | min / Median / max Spaltenversatz px |
|---|---:|---:|---:|
| >10 mm (91 + 20) | 111 | 0 / 111 / 0 | 226,385 / 253,377 / 706,767 |
| ≤10 mm | 8311 | 8285 / 20 / 6 | 0,00008 / 0,466 / 1,485 |
| Teilmenge: 40 gemeinsame Nahfehler | 40 | 0 / 40 / 0 | 253,030 / 253,645 / 254,225 |

Beispiel Zeile 464: Primärspalte 231,235; Sollspalte 751,676; gewählt 1005,442 und 1005,611. Der Fehler liegt bereits in der Zuordnung vor der 10-Bit-Verfeinerung. Für alle 111 Grobfehler gibt es an der Sollprojektion eine interpolierbare Klammer (|board8| bis 4,492 px), aber damit noch keinen Beweis für einen echten Laserreflex. Ein bloßer Stützenwechsel ist kein sicherer Fehlerindikator (20 Gegenbeispiele). Plattenpose und Höhenabweichung sind geometrisch gekoppelt: kein unabhängiger Genauigkeitsnachweis, kein übertragbarer Filter für beliebige Bauteile. Keine Messwerte geändert.

### Konkurrierende Streifenpfade (offline, nicht freigegeben)

`SCAN_CBR1_PATHS=1` zusätzlich zum festen Replay. `trace_joint_paths` variiert nur den Kontinuitätstest vor dem gemeinsamen Fit (8-Bit-Zuordnung und 8-Bit-Fit in beiden Armen). Bisher unterbricht ein zweiter Tiefenzweig derselben Linie die seriell sortierte Folge; drei nahe Punkte einer einzigen Zeile können hingegen als drei Zeilen zählen. Regression `competing_stripes_need_three_distinct_rows_per_path`: zwei getrennte Tiefen über drei Zeilen, drei gleichzeilige Treffer, Zeilenlücke und Linienwechsel. Variante: Vorwärts-/Rückwärtssuche nach Pfaden über drei verschiedene aufsteigende Zeilen derselben Linie mit weiterhin höchstens 12 Zeilen und 5 mm je Schritt. Keine Platteninformation bei der Auswahl. Vergleichsschlüssel Primärzeile, Spaltenbits und Peak; gemeinsame Ausgaben samt Sekundärstützen müssen exakt gleich bleiben.

| Prüfmenge | zusätzlich | entfällt | zusätzlich bewertbar | davon ≤1 mm absolut | davon >10 mm absolut |
|---|---:|---:|---:|---:|---:|
| Beide getrennten Prüfarchive (13 Ansichten) | 550 | 6 | 222 | 121 | 101 |
| Einzelpositionsauslassung (9 Ansichten) | 495 | 1 | 212 | 111 | 101 |

Bewertung wie im festen Replay per `height` am rekonstruierten Punkt, nicht mit dem zusätzlichen Strahltest der Blatt-CSV. Keine entfallene Messung war so bewertbar; deren Qualität ist unbekannt. Die neuen Pfade retten plausible Messungen, stabilisieren aber auch falsche Folgen. Alleinige Zeilenkontinuität genügt nicht. Kein Wechsel im regulären Workflow. Die Grenzen 1 und 10 mm dienen nur zur Beschreibung, nicht zur Selektion.

### Rückprojektion der gewählten Gegenstützen über alle Laserblätter

Beide getrennten Prüfarchive wie oben mit `SCAN_CBR1_FIXED_CSV`, nur `both`/`fixed` mit endlichem `board_u` (8422). Beide Stützpixel aus der ursprünglichen 8-Bit-Zuordnung werden über jedes Blatt einschließlich Krümmung zurück ins primäre JPEG-Bild projiziert (Z 135–520 mm). `reverse_chosen` und `reverse_rival` sind der größere der beiden absoluten horizontalen Interpolationsfehler in px für das gewählte Blatt bzw. das beste andere Blatt. Klammer je Seite bis 6 Zeilen, Spaltensprung maximal 4 px. Keine Klammer: nicht bewertbar. Die Rücksuche betrachtet alle extrahierten Primärpeaks, verlangt keine Identität mit dem Ausgangspeak. `single=1` kennzeichnet doppelt verwendete Einzelstützen, keine unabhängigen Messungen. `reverse_count` zählt bewertbare Blätter. Erst nach Rangfolge werden `rival_height0/1` am jeweiligen 3D-Blattschnitt gegen die nominale Platte geprüft, kein neuer Joint-Fit. Die beiden bisherigen Blatt-CSVs blieben bytegleich.

| Vorwärtsgruppe | N | gewähltes Blatt ≤0,9 px | anderes Blatt ≤0,9 px | davon beide Höhen prüfbar | davon max. Betrag ≤1 mm / >10 mm |
|---|---:|---:|---:|---:|---:|
| >10 mm | 111 | 96 | 79 | 67 | 34 / 33 |
| ≤10 mm | 8311 | 7949 | 1057 | 911 | 0 / 911 |
| Teilmenge: gemeinsame Nahfehler | 40 | 35 | 33 | 27 | 0 / 27 |

Noch strenger: Nur wenn das andere Blatt ≤0,9 px **und** besser als der endliche Rückfehler des gewählten Blatts ist, wären 13 Grobfehler betroffen (5 plattennah, 5 grob falsch, 3 offen), aber auch 433 zuvor unauffällige Punkte (396 grob falsche Alternativen, 37 offen). Die Alternative nutzt dieselben Sekundärstützen, nicht zwingend denselben Primärstrahl; eine plattennahe Alternative ist keine Wiederherstellung des ursprünglichen Punktes. Rückfehler allein weder als Umschalter noch als Ausschluss verwenden. Prüfgrenzen nur zur Auswertung. Keine Änderung der Live-Pipeline oder der aktiven Kalibrierung.

### T160 – Können andere Laserlinien falsche Tiefen erkennen?

Wie T159, dieselben 8422 Prüfpunkte. `fixed_replay.rs::cross_sheet_neighbors` sucht im ganzen festen Frame vor Plattenbeschnitt je anderem Laserblatt den räumlich nächsten Punkt innerhalb ±12 Primärzeilen. `axial_first` und `axial_second` sind |ΔZ|/3D-Abstand für die zwei nächsten unterschiedlichen Blätter, NaN bei fehlender Stütze. Erst nach Auswahl: `neighbor_height` des ersten Nachbarn relativ zur nominalen Platte. Alle alten CSV-Felder unverändert, beide Blatt-CSVs bytegleich. Explorative Schwelle 0,7, nicht als Filter aktiviert.

| Gruppe | N | erster verfügbar | beide verfügbar | erster >0,7 | beide >0,7 |
|---|---:|---:|---:|---:|---:|
| >10 mm | 111 | 82 | 37 | 31 | 24 |
| ≤10 mm | 8311 | 8235 | 8004 | 22 | 1 |
| gemeinsame Nahfehler | 40 | 27 | 3 | 3 | 3 |

Beide >0,7: im ersten Archiv 18/91 Grobfehler und 1/3514 Kontrollen, im zweiten 6/20 und 0/4797. Unter 51 Grobfehlern mit erstem Quotienten ≤0,7 liegen 46 nächste Nachbarn ebenfalls >10 mm daneben, vier nicht; zusätzlich ist eine Nachbarhöhe unbekannt. Bei den 40 Nahfehlern fehlen 13 Nachbarn, drei sind steil und außerhalb der Höhenprüfung, 24 scheinbar bestätigende Nachbarn liegen bei −32,288 bis −32,249 mm. Mehrere Linien können dieselbe falsche Oberfläche stützen. Keine unabhängigen Stichproben, keine Änderung der Kalibrierung, keine automatische Abwertung steiler oder isolierter Geometrie.

### T161 – Gegenprobe aus anderen Plattenstellungen auf demselben Primärstrahl

T156 je Prüfarchiv zusätzlich mit `SCAN_CBR1_VIEWS_CSV=<neue Datei>` ausführen. `LengthFold::replay_position` registriert jeden festen Joint-Punkt starr über die beobachteten Plattenmarken, ohne auf Z=0 zu projizieren. `view_distances` sucht im ganzen festen Bild jeder anderen Stellung desselben Archivs den nächsten 3D-Punkt. `d1_mm,d2_mm` sind die beiden kleinsten Abstände aus verschiedenen Slots, nicht zwingend unabhängigen Posen. Die eigene Stellung ist ausgeschlossen. Gruppierung pro Archiv nach `pose,row,u_bits`; `chosen==line` ist der unveränderte Joint-Punkt, alle anderen Zeilen sind alternative Blattschnitte desselben Primärstrahls bei Z 135–520 mm, noch keine neuen Joint-Fits. `gap10` ist der vorzeichenbehaftete horizontale Abstand zur interpolierten 10-Bit-Stütze in px (Klammer wie T159). Kein Sollhöhenvergleich für die Auswahl. Blatt-CSVs bytegleich zu T156.

Explorative Regel: Original d1 >10 mm und genau eine Alternative mit d1 ≤10 mm und |gap10| ≤1,5 px. Fehlende Stütze zählt nicht als Bestätigung. Erst danach `error` auswerten. 11564 Originale, 76 Vorschläge, 46 davon außerhalb der auswertbaren Plattenfläche und damit **ungeklärt**. Die T160-Teilmenge ergibt:

| Archiv | Grobfehler | Vorschläge darunter | Vorschläge bei Kontrollen |
|---|---:|---:|---:|
| erstes | 91 | 19 | 0/3514 |
| zweites | 20 | 11 | 0/4797 |

Bei diesen 30 Vorschlägen wechselt jeweils der Blattindex um eins. Median des absoluten Plattenabstands 46,7023 → 0,3445 mm, Maximum danach 0,6046 mm. Ohne 10-Bit-Bedingung würden auch 83 Kontrollen wechseln. Bei 0,9 statt 1,5 px bleiben nur vier Vorschläge innerhalb der Prüfmenge. Keine der 40 gemeinsamen Nahabweichungen gelöst. 318 Kontrollen haben selbst keinen Nachbarn bis 10 mm; fehlende Stütze ist kein Verwerfungsgrund. Dieselben Daten wurden bereits zur Hypothesenbildung verwendet. Keine unabhängige Abnahme, keine Aussage über reale Kanten, Kalibriernorm oder Mesh-Genauigkeit. Kein automatischer Wechsel und keine Löschung.

### T162 – Gemeinsamer Fit und isolierter 8-/10-Bit-Vergleich

T161 erneut, gleiche Auswahlregel, ursprüngliche 3D-Nachbarschaft eingefroren. In `SCAN_CBR1_VIEWS_CSV` für jede Alternative zusätzlich `gap8`, `joint10_mm/joint8_mm` (signierte Plattenabstände), `rms10_px/rms8_px` (Reprojektion), `back10_px/back8_px` (absolute horizontale Rückabweichung zum Ausgangspeak). Die gemessene Sekundärspalte wird in der projizierten Zeile interpoliert und nach Spiegelung mit der primären JPEG-Beobachtung in `JointModel::response` ausgewertet. Fehlender Fit oder fehlende lokale Ableitung bleibt NaN, kein Ersatz durch Primärwert. Alle T161-Spalten blieben identisch.

Korrektur zur Interpretation: Weglassen der Gegenprüfung ist kein 8-Bit-Vergleich. Mit `gap8` statt `gap10` entstehen innerhalb der 8422 Prüfpunkte dieselben 19+11 Vorschläge. Der ursprüngliche feste Joint-Pfad bleibt in beiden Varianten gleich; isoliert ist nur der Effekt der verfeinerten Sekundärspalten der Alternativen. Alle fünf fehlenden 10-Bit-Fits überschreiten schon in der Rückprojektion das 1,5-px-Limit von `joint::refine` (1,500089–1,679461 px). Bei 8 Bit scheitern vier; ein Grenzfall liegt bei 1,496736 statt 1,500089 px. Keine Lockerung des Schutzes.

| Identische 25 Alternativen (17+8) | Median absolut mm | RMS mm | Maximum absolut mm |
|---|---:|---:|---:|
| Primärstrahl auf alternativem Blatt | 0,316525 | 0,314615 | 0,604639 |
| Joint 8 Bit | 0,105080 | 0,107438 | 0,220299 |
| Joint 10 Bit | 0,104970 | 0,107313 | 0,219526 |

10 Bit liegt bei 20/25 näher an der nominalen Platte als der alternative Einzelstrahl, bei 14/25 näher als Joint 8 Bit. Kein belastbarer Zusatznutzen der Bittiefe aus dieser kleinen, vorselektierten Stichprobe ableitbar. Kein A/B-Nachweis für die gesamte Oberfläche. Die übrigen 46 unbewerteten Vorschläge aus T161 bleiben offen. Nur Offline-Diagnose.

### T163 – Zuordnung nach neuer Plattenpose und Mehransichtskontrolle

Der Solver hat zuvor sogar bei absichtlich vertauschtem Blattindex eine Lösung geliefert. Vor dem Fit wird der Primärschnitt mit der neu geschätzten Platte erneut gegen die Werksblätter geprüft. Dieselbe Regel wie bei der Erfassung (`unique_glass_sheet`: Betrag ≤5 mm, Vorsprung ≥4 mm). Eine eindeutige widersprechende ID bricht den Fit mit Pose und Sampleindex ab, ebenso ungültige IDs und nicht endliche Bildkoordinaten. Kein stiller Wechsel und keine Löschung. Mehrdeutigkeit allein ist kein Widerspruch. Die vier bisherigen Fixed-/Views-CSVs der beiden separaten Prüfarchive waren nach der Änderung bytegleich. Die Grobfehler im freien Szenenpfad sind kein Nachweis falsch gespeicherter Kalibrierungslabels.

Wie T161 je Prüfarchiv zusätzlich `SCAN_CBR1_ASSIGNMENT_CSV=<neue Datei>` und `SCAN_CBR1_VIEWS_CSV=<neue Datei>`. `python3 tools/cbr1_assignment.py VIEWS.csv ASSIGNMENT.csv`. Dritter Kontrolllauf ohne HOLDOUT mit `SCAN_CBR1_STRIPE_TEST=1 SCAN_CBR1_FIXED_REPLAY=1`. `1797980537186753776-201730` als weiteres Prüfarchiv wegen gemeinsamer Kameranutzdaten an Position 1 abgelehnt.

Tafelzweig: Werksblatt aus bekanntem Glastreffer, dann neu kalibriertes Blatt mit derselben gemessenen Sekundärklammer wie die Tafelprojektion, Abstände ≤2,6 bzw. ≤1,5 px und gültiger gemeinsamer Fit. Mehransichtszweig: T161 mit endlichem 10-Bit-Fit nach eindeutiger Auswahl, kein Plattenfehler als Eingang. Beide verwenden dieselben Bilder und die aus der Platte abgeleiteten Posen. Übereinstimmung ist keine unabhängige Maßprüfung.

| Prüfung | Grob >10 mm | Tafelvorschläge | Mehransicht | davon außerhalb Wertung | beide gleiche neue ID |
|---|---:|---:|---:|---:|---:|
| Archiv 1 | 91 | 17 | 50 | 33 | 17 |
| Archiv 2 | 20 | 8 | 13 | 5 | 8 |
| Neun Einzelansichten | 96 | 28 | 43 | 18 | 25 |

Die 25 bestätigten Fälle aus Archiv 1+2 sind dieselben wie T162, nicht weitere 25. RMS 83,028658 → 0,107313 mm nur für diese Teilmenge. Von 8312 Kontrollpunkten mit endlicher ursprünglicher Höhe stimmt bei 8311 die Werksblatt-ID, einmal fehlt der auswertbare Primärschnitt. 86 Grobfehler offen: 43 ohne eindeutiges Werksblatt (alle erste Pose, Index 6), 36 außerhalb der Pixelgrenzen, 5 ohne Fit, 2 abweichende Klammern. Weitere 38 Mehransichtsvorschläge ohne Wertung. Keine automatische Anwendung im Szenenpfad.

### T164 – Mehransicht nach dem 10-Bit-Joint-Fit

T163 mit `SCAN_CBR1_XYZ_CSV=<neue Datei>` zusätzlich zu `SCAN_CBR1_VIEWS_CSV`. `python3 -B tools/cbr1_multiview.py VIEWS.csv XYZ.csv --radius 10 --baseline 20 --decisions NEU.csv`. Je Archiv getrennt. Drei Release-Replays, VIEWS bytegleich zu T163. XYZ enthält registrierte Kamerazentren, Originale und erfolgreiche alternative Joint-Fits ohne Projektion auf die Sollfläche. Die Entscheidungsliste enthält auch ungestützte Vorschläge (leere Zeugenfelder). Keine Rückschreibung.

Für jeden T163-Vorschlag nach dem Fit den nächsten Originalpunkt je Fremdpose suchen. Die drei Kamerazentren müssen paarweise mindestens `baseline` mm auseinanderliegen, die drei Messpositionen paarweise höchstens `radius` mm. Nur eingefrorene Originale dürfen bestätigen. Die erste passende Kombination in Slotreihenfolge wird protokolliert. Keine Plattenhöhe zur Wahl; dieselben Posen wie bei der Vorauswahl, also keine unabhängige Bestätigung. Abstände sind Suchparameter, keine Messtoleranzen.

| Radius / Basis mm | gestützt von 25 prüfbaren Vorschlägen | gestützt von 38 außerhalb |
|---|---:|---:|
| 10 / 20 | 25 | 14 |
| 10 / 40 | 25 | 12 |
| 5 / 20 | 15 | 2 |

10/20: Archiv 1 17+9, Archiv 2 8+5. 24 außerhalb bleiben offen. Die 25 sind dieselben Fälle wie T163 und liegen in nur vier Archiv-Pose-Kombinationen; allein zehn Fälle 4→5 in Archiv 1 Pose 1. Keine zusätzlichen Korrekturen der 86 offenen Grobfehler. Separater Neun-Ansichten-Lauf: 25 prüfbare und 18 unbewertbare gestützt. Eine kleinere Suchweite kostet bekannte Treffer. Keine automatische Anwendung auf Bauteile; dort stehen weder Plattenpose noch Sollhöhe zur Verfügung.
