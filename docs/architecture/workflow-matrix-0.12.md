# Vom Messbild zum geprüften Netz · Workflow-Matrix 0.12

Clean-Room-Handreichung für `develop/0.12`, Arbeitsstand auf 72d2db3 inklusive lokaler Preset-Galerie. Keine Änderung der Produktionsparameter. Ergänzt [Fusionsvertrag](fusion-contract-0.12.md) und [Vergleichsprotokoll](fusion-validation-0.12.md). Alle Längen in mm, außer wo angegeben. Ziel: kleine Strukturen erhalten, ohne echte Öffnungen zu schließen oder fehlende Daten als Messung auszugeben.

## Wiederaufnahme des Forschungsziels · offene Aufgaben auf develop/0.12

- [x] [Aufnahme unter Last: REA-Befund und Abnahmetests](capture-pipeline-rea-0.12.md). Ziel 50 Hz, keine stillen Messverluste. Capture V2 mit Bytebudget und Offline-Replay umgesetzt. Hardwarevergleich und Nachweis der USB-Stabilität offen.

- [x] GREY-Versuch, Firmware 1.5.9, 1920×1200, 29.12.2026: 4499 Bilder je IR-Kamera, alle 8998 Kernelzeiten mit Kind 13 identisch. Für dieses Archiv fortlaufende Paare nach Zeit (IR2-Sequenz = IR1 + 14, maximal 59 µs Abstand, **kein** festes Mapping für andere Starts). 97 Paare beidseitig verkürzt, vier zusätzlich nur rechts. Davon vor Resume zwei beidseitige, danach 95 beidseitige und vier rechte. 92 der 97 gemeinsamen Fehler haben exakt gleiche Fehlmenge. 197 von 198 Fehlmengen sind Vielfache von 61 380 Byte (5 × 12 276), alle 198 mit V4L2-Fehlerbit und Reject-Eintrag. Keine Sequenzlücken. Das Muster besteht ohne RLE; gemeinsamer Übertragungsweg oder Quelle prüfen, kein Beweis für einen bestimmten Verursacher oder korrekte Belichtungssynchronität. Keine Nullauffüllung. GREY nicht als Lösung freigeben.
- [ ] Vernetzung: 255,2 s und 5331 Komponenten im Laufprotokoll. Komponenten sind keine Lochzählung. Abbruch über auftragsgebundenes Signal außerhalb der Befehlswarteschlange; Latenz am großen Modell noch messen.

- [x] **Fusionsmodell V2 (optional)**: registrierte Journalmessungen → einmalige, getrennt schaltbare Erkennung isolierter Punkte und lokaler Ausreißer → lokale Normalen, Blickrichtung separat → TSDF mit unabhängigem tangentialem Radius → direkte Vernetzung. Keine Übernahme der zeitabhängigen Live-Bereinigung; V1 bleibt als Vergleich. Regression `fusion_v2_does_not_inherit_live_noise_pruning`: schwach beobachtete Fläche bleibt nach 185 Folgeframes bei ausgeschalteten Filtern erhalten.
- [x] Eingebauter Vorschau- und Modellpfad mit dem [Parallelstück-Ausschnitt](parallelstueck-replay-0.12.md) nachgestellt: 49730 registrierte Messungen in 946 Zeitschritten, ohne Live-Bereinigung. V2 mit beiden Prüfungen: 73 isolierte + 53 weitere Ausreißer **inklusive Randpuffer**. Im Innenfenster 90 × 16 mm bei 0,20 mm Raster, 0,40 mm Band, Support 1 ohne Netzreparatur: V1 97,692 % Abdeckung / 37,35 µm Streuung, V2 (Radius 0,35) 100 % / 14,23 µm. Kein Genauigkeitsnachweis. Ausstehend: reale Bohrungen, dünne Wände, Spalte und gesamtes Bauteil.
- [x] Zeitprotokoll der vier Archive: 6281 von 6282 IR-Puffern mit zugehörigem Kind 13 (Stream, Sequenz und Kernelzeit identisch); am Ende von Archiv 4 fehlt IR1 Nr. 289 der Begleitdatensatz. Median IR1 jeweils 20005 µs. Archiv 3: nur drei der zehn letzten kurzen Puffer tragen das V4L2-Fehlerbit. Empfang nach DQBUF und V4L2-Zeit sind keine unabhängigen Gerätebelichtungszeiten. Der Integritätsbericht prüft jetzt auch Zuordnung, Header und Anzahl, ohne Altdaten ohne Kind 13 abzulehnen. Kein Grund, die Stereo-Zeiten pauschal zu verschieben.

- [x] Parallelstück, direkte Fusion #5 (946 Frames, 0,20 mm, Band 0,40 mm, Support 1, Filter aus) gegen #8: verdeckte Gewichts-/Frame-Schwelle aus Genauigkeitsziel und pauschale 24-Face-Grenze beim Vernetzen entfernt. `audit_smoothed_coverage` mit Projektkopie: 481940 → 779817 Dreiecke, 105842 → 96062 offene Kanten. Kein Nachweis von Maßhaltigkeit.
- [ ] Ebene separat prüfen: X −45…45, Z −18…−2 mm, |Y| < 0,6 mm. Dreiecksprojektion XZ, 0,05-mm-Zellmitten: #5 97,69 %, #8 alt 90,63 %, neu 98,15 %. Y-Streuung nach linearer Ebenenanpassung 37,3 / 30,8 / 37,3 µm. Keine Freigabe: Ausreißer bis 0,545 mm. Rohframes, Posen und Feld getrennt testen, explizite Einzelpunkt-Erkennung und qualitätsgewichtete lokale Interpolation mit Kennzeichnung prüfen. Nicht auf Referenzebene zwingen.
- [x] [Kontrollversuche Fusion #5](parallelstueck-replay-0.12.md): 26,17 µm Streuung selbst bei eingeebneten Kontrollpunkten mit Blickstrahl als Normale. Offline-Kandidat bei 0,20 mm: lokale Normalen, Radius 0,35 mm und 59 markierbare Kandidaten → 14,23 µm, 100 % im Testfenster. Nicht als Standard übernommen.

- [x] Parallelstück 24,91 mm mit Scanspray: IR1-Originaldaten in Reihenfolge der ersten drei Archive mit `rle_tokens::walk` (4032000 Byte) geprüft. 7/1019, 0/477 und 60/1366 verworfen. Alle 2795 längengültigen Bilder mit 1200 exakten Zeilenabschlüssen ohne zeilenübergreifende Tokens. Kein Beweis für fehlerfreie Bildinhalte. Bei Archiv 3 zehn letzte IR1-Puffer mit nur 12156–36646 Byte innerhalb 2,09 ms laut RAW-Zeitstempeln. Keine Gleichsetzung mit zehn verlorenen Belichtungen. Kein Auffüllen oder Zusammenkleben. Fehlerdetail in der Konsole nur bei neuem Decode-Fehler, Gesamtzähler bleibt erhalten.
- [x] Zeitabgleich Parallelstück: vier Archivstarts ≠ drei Projekt-Timelines. DERV v3 mit CRC; vor Resume 192/193/164 Bilder ohne Pose, danach 478/813, 280/281, 1137/1141 mit Pose. Archiv 4 endet schon in Bereitschaft nach 260 Bildern (5,64 s, kein Resume). Archiv 3 und 4 melden volle RAW-Queue. Nicht als Trackingausfall zählen. Keine Zuordnung allein nach Reihenfolge.
- [x] Timeline-Punkte mit Zeitstempel und transformierten Kamera-XYZ (<0,001 mm) abgeglichen. Chronologisch erste Timeline: 25192/25192 Treffer in Archiv 1. Archiv 2 ohne Zeitüberschneidung mit gespeicherten Timeline-Punkten. Zweite Timeline: 1147724/1962651 Treffer in Archiv 3. Dritte Timeline: erster Punkt 11,64 s nach Pause in Archiv 4, kein Überlapp. Projektmessungen und Kamerarohdaten sind getrennt.
- [x] Erste Timeline: 4003 Punkte mit optischem Z <300 mm, 4071 bei 300 bis <400 mm und 17118 ab 400 mm. 226 von 370 Bildern enthalten gleichzeitig die nahe und ferne Gruppe. IR2-Medianfehler 0,431 / 0,414 / 0,421 px. Kein Nachweis, welche Gruppe das Teil ist. Keine feste Tiefensperre.
- [ ] Parallelstück: Hintergrund gegen Fehlzuordnung der Laserlinien und falsche Pose abgrenzen. Fragmentserie und volle RAW-Queue getrennt untersuchen. Live-Rückmeldung für aktuelle Bildqualität, Integration und abgebrochenes Archiv statt alleiniger Gesamtzähler.

Bei Fortsetzung der Workflow-Forschung zuerst die reale Konturwelligkeit untersuchen. Ausgangsbefunde und Reproduktion im Kontrollfall unten. Diagnose vorhanden, Produktionskorrektur offen.

- [x] P0 Teilversuch: Höhenversatz und begrenzte Neigung pro Frame getrennt von Rastereffekten bis zum Netz geprüft. Kein Produktionsgewinn belegt.
- [x] P0 Teilversuch: relative 6-Achsen-Ausrichtung pro Bildpaar an separaten Markern und Laserhöhen geprüft. Kein gemeinsamer Vorteil.
- [x] P0 Teilversuch: IR1-Subpixelphase auf unabhängige Aufnahme übertragen. Dichteabhängiger kleiner Effekt, keine allgemeine Korrektur.
- [x] P0 Teilversuch: optische Tiefe vor Pose und Fusion direkt im Kamera-Cache geprüft. Keine dominante feste Stufung auf den zehn geprüften Schrittweiten.
- [ ] P0 offen: Vollständige Posenoptimierung mit unabhängigen Referenzen und Vergleich der Blickgruppen. Keine pauschale Höhenkorrektur.
- [x] P0 Teilversuch: Lokale Blickdichte bei gleicher Gewichtssumme und zwei Zulassungsschwellen getestet. Kein verlässlicher Vorteil; Winkelabstand allein belegt keine unabhängige Beobachtung.
- [x] P0 Teilversuch: Lokale Ebenenfits gegen Standard-TSDF an zurückgehaltenen Messungen verglichen. Kleiner Vorteil auf flachen Bereichen, keine Freigabe.
- [x] P0 Teilversuch: Stufe, H-Gravur und Spalt mit realer XZ-Abtastung und definierten Höhen geprüft. Globaler Ebenenfit verworfen.
- [x] P0 Teilversuch: Horizontale Surfels mit und ohne Höhentrennung gegen TSDF auf denselben Prüfkörpern. Mehr Gravurtiefe, aber empfindlich gegen Rauschen und zu viel Spaltüberdeckung.
- [x] P0 Teilversuch: Gleiche Zellweiten und zwei Rasterlagen für 240 Prüfeingaben. Einfache Scheiben bei 0,25 mm weiter prüfen, keine pauschale Höhentrennung.
- [x] P0 Teilversuch: Lokale Tangenten und Randstützung an Neigung, Rundung, Schrift und Spalt sowie realen Frame-Holdouts. Kein globaler Ersatz der TSDF.
- [x] P0 Teilversuch: Reale gemeinsame Positionen und Höhenrasterversatz verglichen. 5,37-mm-Anteil bleibt ohne Voxelraster; kein Nachweis einer einzelnen periodischen Ursache.
- [x] P0 Teilversuch: 5,37-mm-Komponente gegen Nachbarn und wechselnde Frameblöcke geprüft. Keine stabile Vorhersage, keine Frequenzkorrektur. Kleine Signale bleiben möglich.
- [x] P0 Teilversuch: Blickrichtung und Frameindex gegen Raumfrequenz auf zurückgehaltenen Messungen. Stärkerer Zusammenhang mit mittlerer Strahlrichtung außerhalb des Ausschnitts, keine Kausaldiagnose.
- [x] P0 Teilversuch: Richtungsmodell auf andere X-Hälfte und getrennte Frames übertragen. 19 Ausschnitte stets besser, 11 stets schlechter. Kein globaler Versatz.
- [x] P0 Teilversuch: Richtungsabhängige Translation und linearisierte Rotation räumlich und zeitlich getrennt geprüft. Keine stabile Übertragung, keine automatische Korrektur.
- [x] P0 Teilversuch: Kumulatives Replay und Gegenlauf ohne Bereinigung. Lokale Verluste trotz Gesamtzuwachs, nicht primär durch das Entfernen alter Voxel.
- [x] P0 offline: Verluste 210→240 nach TSDF-Vorzeichen, Extraktionsstützung und Höhenfenster getrennt, Gegenlauf punktweise zugeordnet.
- [x] P0 Vorschau, Teilversuch: 113 Projektionsverluste an festen 3D-Referenzstellen geprüft. Räumliche Nähe nicht mit bestätigter Oberfläche gleichsetzen.
- [x] P0 Vorschau: Gegenrichtung, Selbstkontrolle sowie synthetische Netze mit Spalt, dünner Wand und offener Bohrung geprüft. Am realen Scan keine bekannte Sollgeometrie.
- [x] P0 Studio: nichtdestruktiver Netzvergleich mit eindeutiger Referenz, Richtung und separater Unsicherheit integriert. UI-Tests und Mock-Smoke bestanden, keine visuelle Abnahme an der laufenden Nutzerinstanz. Keine Qualitätsgarantie aus Nähe. REA-Hinweise nicht als verifizierte Herstellereinstellungen behandeln.
- [x] P0 Teilversuch: historische Plattenaufnahmen mit Pose und sieben Linien im Stillstand und bei Bewegung auf gemeinsamen Höhenanteil geprüft. Kein konsistenter Gewinn nach Markerpose.
- [x] P0 Teilversuch: Übertragung zwischen bewegten Plattenaufnahmen nach Linie, Kamerawinkel und Distanz. Kein gemeinsamer Gewinn gegenüber Hilfsebene und zurückgehaltenen Messungen.
- [x] P0 Wiederholungen: TSDF-Stresstest auf 282 Frames und zeitliche Blickgruppen auf beiden Platten. Exakte Wiederholungen verändern Kontur und Topologie; kein Beleg für doppelte Aufnahme.
- [x] P0 Wiederholungen: keine identischen Frames in den geprüften Archiven; zeitliche Nähe getrennt geprüft. Keine automatische Löschung ruhiger Frames.
- [ ] P0 Referenz: unabhängige Posen bzw. vermessene Ebene und bestätigte Linien-IDs für die absolute Prüfung fehlen. Kein automatischer Scannerstart.
- [ ] Abnahme: periodische Konturabweichung, zurückgehaltene Messungen, Kanten, Abdeckung, offene Ränder und nicht-manifolde Kanten gemeinsam prüfen. Erst bei belastbarem Vorteil eine optionale, vergleichbare Studio-Vorschau umsetzen. Gleichmäßige Anzeige ist kein Geometrienachweis.

## Optische Tiefe vor der Fusion

`python tools/wave_depth.py /pfad/precision-research-20261222` liest das Z der akzeptierten Kamera-XYZ direkt aus dem geprüften Cache, ohne Pose, Ebenenmaske, Linienzuordnung oder Voxel. Nicht mit CAD-Z oder radialer Entfernung verwechseln. A: 1747765 Punkte in 1623 Frames, B: 988900 in 917. Pro Schrittweite 1 / 0,5 / 0,25 / 0,125 / 0,1 / 0,05 / 0,025 / 0,02 / 0,01 / 0,005 mm den Bruchteil von Z/Schritt in 100 Klassen teilen. Stärkstes benachbartes Klassenpaar einschließlich Übergang 99→0 suchen, damit der Nullpunkt nicht vorgegeben ist.

Bei gleichmäßiger Phase entfallen auf zwei feste Klassen 2 %, das Maximum erwartet man etwas höher. Beobachtet A 2,023–2,049 %, B 2,028–2,053 %. Auch bei separat gesuchter Lage pro Frame bleibt das 95. Perzentil der Maxima unter 3,6 %. Positivkontrolle: dieselben Tiefen im Speicher gerundet, um 0,231 Schritte verschoben und als f32 abgelegt, in jedem Lauf 100 %. Keine dominante feste Rundung auf diesen Rastern. Kein Ausschluss anderer Perioden, distanzabhängiger Fehler oder späterer Rastereffekte. Die Kamera-Caches gehören nicht zu „wird immer weniger“.

## Subpixelphase der Laserlinie vor der Fusion

`python tools/wave_pixel.py /pfad/precision-research-20261222`. Kamera-XYZ aus den V4-Plattenpunkten und inverser gespeicherter Pose, IR1-Rückprojektion mit ACTCAL01 einschließlich rationaler Brown-Verzeichnung. Kontrolle: P95 Abstand zur ganzzahligen Bildzeile unter 0,000023 Pixel in A und B. Die Spaltenbruchteile belegen alle zehn Klassen (A 119484–124926, B 64597–68521 Punkte). Kein Hinweis auf pauschale Rundung der Spalte auf ganze Pixel. Das ist kein direkter Test der Tiefenquantisierung.

Sinus und Kosinus mit einer Periode pro Bildspalte gegen Höhe, jeweils innerhalb Frame und rekonstruierter Laserlinie zentriert. Koeffizienten aus A unverändert auf B anwenden und umgekehrt. Zusatzkontrollen: lokal zentrieren, mindestens acht Punkte je Block, Vorzeichen umkehren, identische Auswahl bei wechselnder Zentrierung. RMS der zentrierten Höhen in µm, kein Maß der absoluten Genauigkeit:

|Auswahl / Zentrierung|A→B vorher → nachher|B→A vorher → nachher|
|---|---|---|
|alle / ganze Linie|304,625 → 304,660|320,322 → 320,379|
|64er / 64 Zeilen|239,328 → 239,340|255,920 → 255,951|
|32er / 32 Zeilen|225,425 → 225,367|247,076 → 247,027|
|32er / 64 Zeilen|229,749 → 229,673|250,802 → 250,751|
|32er / ganze Linie|272,954 → 272,886|293,551 → 293,523|

Auf der 32er-Auswahl (A 415440, B 267352) bleibt ein kleiner Effekt bei wechselnder Zentrierung, umgekehrtes Vorzeichen verschlechtert den RMS. P95 bei 32 Zeilen A→B trotzdem 439,82 → 440,15 µm. Andere Auswahl, anderer Befund. Höhe und rückprojizierte Phase stammen aus derselben Messung; der Zusammenhang beweist weder einen Fehler der Linienmitte noch die Ursache einer periodischen Kontur. Keine automatische Korrektur.

## Relative Ausrichtung über Marker

`python tools/wave_pose.py /pfad/precision-research-20261222` nutzt die unten definierten engen Paare. Pro gerichtetem Framepaar mindestens acht in beiden Richtungen eindeutige Markerzuordnungen unter 1 mm in der gespeicherten Lage. Jeder dritte Treffer ab Index 0 bleibt Kontrollpunkt. Starre Ausgleichung aller sechs Freiheitsgrade ohne Spiegelung über die übrigen Treffer. Keine Laserhöhen im Fit. Gleiche Messpaare vor und nach Ausgleichung, keine erneute Auswahl. P95 der seitlichen Bewegung 4,83–11,81 µm.

|Aufnahme / Abstand|Bildpaare|Kontrollmarker 3D RMS vorher → nachher µm|Laserhöhe RMS vorher → nachher µm|
|---|---:|---|---|
|A kurz|4535|15,80 → 16,89|46,08 → 45,91|
|A lang|42742|18,43 → 19,99|59,91 → 59,75|
|B kurz|2218|24,73 → 21,27|46,72 → 46,95|
|B lang|22097|19,01 → 18,44|54,70 → 54,86|

Bei B passen die Kontrollmarker besser, die Höhen aber schlechter; bei A umgekehrt. Keine Freigabe. Die Kontrollpunkte sind nur vom neuen Fit ausgeschlossen, nicht von der ursprünglichen Positionsbestimmung. Paarweise Transformationen sind keine global konsistente Trajektorie und keine externe Referenz.

## Identische Frames und zeitlicher Abstand

`audit_wave_replay` mit `SCAN_WAVE_IDENTITIES=1` auf der Projektkopie „wird immer weniger“: 282 unterschiedliche Zeitstempel und 282 unterschiedliche vollständige XYZ-Mengen (bitgenau sortiert, inklusive Vielfachheiten). Keine leeren Frames. Das prüft nicht die ursprünglichen IR-Bilder dieses Projekts.

`python tools/wave_duplicates.py /pfad/precision-research-20261222 --coupling` auf **separaten** Aufnahmen A (20931299862) und B (21008802033): je IR-Strom 1636/1636 bzw. 927/928 Bilder, 1623 bzw. 917 akzeptierte 3D-Frames vor Posentransformation. Keine doppelte Kennung, kein identischer Bildinhalt je Strom oder wiederholter vollständiger XYZ-Inhalt je Aufnahme. Alle akzeptierten Frames mit IR1-Zuordnung.

Pro Anker auf der V4-Hilfsebene zwei Nachbarn derselben rekonstruierten Laserlinie suchen: Abstand 1–3 bzw. ≥50 akzeptierte Frames, radial ≤0,15 mm, Blickdifferenz <5°. Erste gemeinsame Klasse (25 µm radial, dann 1°), jeweils nächster Punkt darin, keine Auswahl nach Höhe. Bei 497774 bzw. 212991 Ankern erscheint der lange Abstand im Median besser, hat aber mehr Kandidaten und kleinere radiale Abstände. Daher zusätzlich nur Paare mit weniger als 2 µm Unterschied der beiden Radien:

|Aufnahme|Anker|kurz: Median / P95 / RMS µm|lang: Median / P95 / RMS µm|
|---|---:|---|---|
|A|114568|6,75 / 105,51 / 46,08|7,04 / 112,53 / 59,91|
|B|49546|4,18 / 106,00 / 46,72|3,53 / 108,83 / 54,70|

Absolute Höhendifferenzen, keine Genauigkeit. Der Median zeigt keine gemeinsame Richtung, die großen Abweichungen fallen bei zeitlich entfernten Treffern stärker aus. Anker teilen Nachbarn; Pose, Bewegung und Messfehler bleiben vermischt. Weder unabhängige Stimmen noch eine Ursache der periodischen Kontur sind damit bewiesen. Keine Ausdünnung oder Änderung der Produktionsgewichte.

## Wiederholte Beobachtungen: künstlicher Stress und echte Zeitgruppen

`audit_wave_replay` wie Basislauf mit `SCAN_WAVE_REPEAT=1` in frischem privatem Verzeichnis R. In Basislauf A `python /pfad/zum/repo/tools/fusion_waviness.py --repeat /pfad/R`. Projekt mit 282 Frames, je 50er-Block nullbasiert Frames 0–4 (früh) oder 25–29 (spät) zehnmal direkt nacheinander statt einmal integrieren. Keine neue Geometrie, kein Jitter. In allen drei Läufen Altersbereinigung aus, da Wiederholung die Frameuhr verschiebt. Nullphase der Kontrolle bytegleich zum bisherigen Replay ohne Bereinigung. Höhenvergleich nur auf beidseitigen Treffern in den 30 festen Ausschnitten, kein nachträglicher Livefilter. Flächengrenzen und überbelegte Kanten auf dem gesamten extrahierten Netz vor Reparatur.

|Rasterversatz mm|Variante|neue / fehlende Projektionen|Änderung RMS / P95 absolut µm|Randlänge mm|Kanten mit >2 Flächen|
|---|---|---|---|---:|---:|
|0|einfach|–|–|22029,91|1665|
|0|früh|169 / 193|41,86 / 89,45|23189,30|2344|
|0|spät|161 / 241|51,21 / 111,30|23164,24|2514|
|0,25|einfach|–|–|22205,63|1890|
|0,25|früh|139 / 212|42,75 / 88,55|23322,53|2502|
|0,25|spät|164 / 200|52,47 / 111,96|23275,89|2506|

Das zeigt Empfindlichkeit gegen künstlich erhöhte Häufigkeit, nicht natürliche Duplikate, Messfehler oder eine bestimmte Wellenperiode. Fehlende Projektion ≠ Loch.

`python tools/wave_transfer.py /pfad/precision-research-20261222 --bursts`: vor TSDF pro Zelle, Blatt und 50er-Block Folgen mit höchstens drei Frames Abstand und maximal 2°, 5° oder 10° zum ersten Sehstrahl bilden. Gesamtgewicht pro Folge N, √N oder 1. Künstliche zehnfache Gewichtung der ersten fünf Frames eines Blocks verändert bei 0,5 mm und 5° die Zellmittel um RMS 58,71 / 36,42 / 14,38 µm in A bzw. 47,31 / 29,83 / 11,09 µm in B. Bei Wiederholung ganzer Folgen ist die letzte Variante konstruktionsbedingt invariant. **Ohne** künstliche Wiederholung steigt der RMS gegen zurückgehaltene Zeitblöcke aber auf 253,68 / 255,47 / 265,28 µm in A und 242,35 / 244,05 / 255,37 µm in B. Daher keine pauschale zeitliche Drosselung. Andere Eingaben und andere Messgröße als im TSDF-Test.

## Übertragung zwischen bewegten Plattenaufnahmen

`python tools/wave_transfer.py /pfad/precision-research-20261222`. Eingaben A/B und v4-Auswahl wie unten. Gruppen nach rekonstruiertem Blatt, Winkel der Kamerasicht zur Hilfsnormalen (5°), Entfernung zum Kameraursprung (10 mm), Winkel × Entfernung und allen drei gemeinsam. Kein gemessener Laser-Einfallswinkel. Nur aus der anderen Aufnahme: je Gruppe Frame-Mittel gleich gewichten, erst ab 20 Frames. Entweder vorzeichenbehafteten Mittelwert abziehen oder mit relativem inversen mittleren Fehlerquadrat gewichten (0,5–2); sonst unverändert. Kontrolllauf mit nur einer Gesamtstimme pro Frame und Zelle.

Diagnose **vor** TSDF: orthogonale Höhen in 0,5- und 1-mm-Zellen der Plattenebene mitteln. Alternierende 50-Frame-Blöcke als zwei Hälften, jeweils nur die Gegenhälfte zur Vorhersage. Spalten: RMS der Zellmittel zur Hilfsebene / RMS gegen unveränderte zurückgehaltene Punkte / dasselbe zusätzlich ohne das zu prüfende Blatt in der Vorhersage, jeweils µm. Letztere Prüfung mit eingeschränkter Abdeckung (0,5 mm: Ziel A 875274, Ziel B 428328 Punkte). Innerhalb einer Spalte und Aufnahme identische Auswahl für alle Methoden. Ebenen und Masken stammen aus den jeweiligen Gesamtdaten; kein absoluter Kalibriertest.

|0,5 mm|Ziel A, gelernt aus B|Ziel B, gelernt aus A|
|---|---:|---:|
|Gleichgewicht|297,365 / 253,681 / 352,010|284,898 / 242,346 / 344,074|
|Eine Stimme je Frame|297,362 / 253,680 / 352,006|284,899 / 242,346 / 344,075|
|Gewicht nach allen drei Merkmalen|295,424 / 254,771 / 353,078|284,291 / 243,144 / 344,895|
|Höhenabzug nach allen drei Merkmalen|261,911 / 280,360 / 359,917|259,937 / 278,056 / 348,097|

Auch bei 1 mm verringert der kombinierte Abzug die Abweichung zur Hilfsebene, erhöht aber den Fehler gegen andere Zeitblöcke und andere Blätter. Rohmessungen können selbst systematisch verzerrt sein. Die flachere Platte belegt daher weder echte Verbesserung noch Detailerhalt. Keine neue Gewichtung oder Korrektur im Produkt. Eine Stimme je Frame/Zelle testet nicht die Dominanz vieler ähnlicher **verschiedener** Frames.

## Plattenaufnahmen: gemeinsamer Höhenanteil der sieben Linien

`python tools/wave_stripes.py --still /pfad/drift1.bin /pfad/drift2.bin --moving /pfad/precision-research-20261222`. Andere Aufnahmen als der nachfolgende Kontrollfall. Stillstand: historische drift_hook-Blöcke nur während Aufnahme mit gültiger Markerpose; gespeicherte Linienindizes, Kamera-Koordinaten und separat Anwendung der zeilenweisen Markerrotation plus Translation. Pro Koordinatensystem robuste Hilfsebene aus jedem 17. Punkt, sechs Durchgänge. Bewegung: [P3](../p3-pattern.md), Cache und Raw gegengeprüft, rekonstruierte Blätter statt sicherer Emitter-IDs, v4-Plattenebene und Markerausschluss vor Zellfilter. Keine unabhängig vermessene Referenz.

Je Frame und Linie Median der Höhen innerhalb ±3 mm zur Ebene bei mindestens 20 Punkten. Linienoffset aus der jeweils anderen Zeithälfte. Für jede Ziellinie den Median von mindestens drei **anderen** Linien desselben Frames abziehen. RMS über die gleichen gültigen Frame-Linien-Paare in µm; kein Einzelpunktfehler, kein Genauigkeitswert. Zusatzkontrolle im Stillstand: je Linie und IR-Zeile zeitlichen Median vorab entfernen, nur eindeutige Zeilen mit mindestens 80 % Belegung, also andere Auswahl. Hier fehlt in drift1 die erste Linie wegen zu geringer Stützung. Die Hilfsebenen und Zeilenmediane nutzen die Gesamtaufnahme, kein blinder Kalibriertest.

|Aufnahme|Frames|Kamera vorher → nachher|Mit Markerpose vorher → nachher|
|---|---:|---:|---:|
|drift1|4958|36,86 → 36,44|35,21 → 36,65|
|drift2|4967|36,94 → 35,79|33,58 → 35,71|
|drift1 feste Zeilen|4958|13,68 → 10,38|10,00 → 10,16|
|drift2 feste Zeilen|4967|20,33 → 14,99|14,35 → 14,82|
|Bewegt A 20931299862|1623|–|126,07 → 119,58|
|Bewegt B 21008802033|917|–|93,06 → 106,72|

Der gemeinsame Anteil lässt sich bei festen Zeilen in Kamerakoordinaten teilweise vorhersagen. Nach Anwendung der Markerpose kein Zusatzgewinn im Stillstand. In Bewegung widersprechen sich A und B, auch innerhalb A verschlechtern sich einzelne Linien. Verschiedene Linien treffen verschiedene Orte; die Resultate identifizieren weder einen defekten Emitter noch eine reine Posenursache. Kein pauschaler zweiter Höhenabzug in der Fusion.

## Kontrollfall: Abdeckung nach erneuter Fusion (71 157 Punkte)

### Feste 3D-Referenz statt Projektionsverlust

`--loss` wie unten. Nur die 113 zuvor auffälligen Abfragen, kein repräsentativer Querschnitt. Alter Schnittpunkt bei 210 als 3D-Referenz, bei 240 exakter Abstand zu endlichen Dreiecken inklusive Kanten und beidseitiger Schnitt entlang der alten Flächennormale. Suchradius um Dreiecksreichweite erweitert. Gleichgerichtet bei Skalarprodukt ≥0,8. Mehrere Schnitte mit Abstand >0,000001 mm zuerst als unklar behandeln. Radien sind Prüfwerte, keine Genauigkeitsgrenzen.

|Befund|0,25 mm|0,50 mm|
|---|---:|---:|
|Eindeutiger kompatibler Normalschnitt|35|35|
|Ähnliche Orientierung in der Nähe, kein eindeutiger kompatibler Normalschnitt|63|74|
|Nur abweichende Orientierung|3|3|
|Mehrere Schnittlagen|1|1|
|Kein Dreieck im Radius|11|0|

Absoluter Normalabstand bei eindeutigen Treffern: Median 0,0458 mm, P95 0,1307 mm. Das ist eine Änderung zwischen Netzen, kein Maßfehler. Auch bei einer ganzen Voxelbreite gibt es nicht mehr eindeutige Treffer. Die 11 Fälle ohne nahes Dreieck bei halber Voxelbreite sind **nicht** die 11 Fälle mit unvollständiger Nachbarstützung: neun entfallen auf gleiche Vorzeichen, zwei auf unvollständige Stützung. Eine nahe Kante kann zu einer benachbarten Wand gehören. Nicht automatisch als abgedeckt zählen oder Löcher füllen.

### Studio-Rechenkern und Abgleich mit dem Offline-Werkzeug

Studio → Messen → Abweichung → Netzvergleich. A als Referenz, B als Variante wählen, gemeinsame Ausrichtung bestätigen und „Netze vergleichen“. Der Hintergrundauftrag liefert ein separates, dreh- und zoombares Stichprobenfenster. A → B prüft die alte Oberfläche gegen die Variante, B → A die Variante gegen die Referenz. „Nur Nähe“ und „Quelle unklar“ sind keine bestätigten Treffer. „Nichts im Radius“ belegt kein Loch. Bei geänderten Eingaben neu rechnen. Kein automatisches Ausrichten, Füllen oder Speichern eines neuen Netzes.

`scan_compute::mesh_compare::compare` prüft bereits ausgerichtete Dreiecks- und Quadnetze in Weltkoordinaten, ohne die Eingaben zu verändern. Räumlicher Suchbaum, je Richtung 2048 deterministisch geschichtete Flächenstichproben, pro Probe zuerst Selbsttest. Suchradius 0,05–2 mm; kein Toleranznachweis. Ein Treffer ist kein Beweis für identische Kontur. Dünne Wände können mehrere Treffer liefern. Sehr kleine Merkmale können zwischen Stichproben liegen.

Abgleich: `python tools/wave_loss.py /pfad/P --oracle` schreibt zwei private Referenzdateien exklusiv im Replay-Verzeichnis. `SCAN_COMPARE_DIR=/pfad/P cargo test --offline --locked -p scan-compute --lib replay_oracle -- --ignored --nocapture`. Die Rust-Klassifikation stimmte an allen 4096 vorgegebenen Positionen und Normalen mit der Python-Auswertung überein. Das prüft die Implementierung, nicht die Maßhaltigkeit. Die eigene Rust-Stichprobe nutzt andere Positionen; Zähler sind daher nicht exakt mit der Tabelle unten vergleichbar. Die öffentliche Vergleichsfunktion brauchte lokal im Testprofil ca. 0,30 s für beide Richtungen inklusive Indexaufbau (293484 und 307914 Dreiecke, ohne GUI und Datei-I/O).

### Vergleich beider Richtungen mit Selbstkontrolle

`python tools/wave_loss.py /pfad/P` auf dem vollständigen, unbeschnittenen Replay-Netz, nicht nur den 113 Auffälligkeiten. Je Ausgangsnetz 2048 gleichmäßig nach Dreiecksfläche gezogene Positionen (Seed 210240, Dirichlet 1/1/1 innerhalb der Dreiecke). 0,25 mm Suchradius, Kriterien wie unten. Identische Positionen gegen das Ausgangsnetz und gegen das andere Netz prüfen. Ist die Ausgangslage mehrdeutig, nie als Änderung zählen.

|Richtung|Quelle unklar|Normalschnitt|nur Nähe|andere Orientierung|mehrere Lagen|kein Dreieck im Radius|
|---|---:|---:|---:|---:|---:|---:|
|210 → 240|2|2014|17|2|1|12|
|240 → 210|5|1887|62|9|0|85|

Beide Selbstvergleiche ausschließlich eindeutige oder mehrfache Schnitte. Kein Subtrahieren der Stichproben: unterschiedliche Ausgangsflächen. Kein Nachweis richtiger Abmessungen oder geschlossener Netze. `tools/test_wave_features.py`: synthetischer 0,20-mm-Spalt liefert Nähe statt Treffer auf der Brücke; bei 0,10-mm-Wand beide Seiten im Suchfenster mehrdeutig, Rückseite allein nicht kompatibel. Eine offene 16-seitige Bohrung mit Innenwand verglichen mit demselben Netz plus Deckel zeigt den Deckel nur in Gegenrichtung. Kein physischer Prüfkörper.

### Warum Treffer zwischen Frame 210 und 240 wegfallen

P wie unten mit zusätzlichem `SCAN_WAVE_FIELDS=1` erzeugen (private TSDFRAW1-Dateien, nicht einchecken). Aus A `python /pfad/zum/repo/tools/fusion_waviness.py --loss /pfad/P /pfad/N`. Die Netze beider Zeitpunkte waren bytegleich zum Lauf ohne Feldexport. `wave_loss.py` prüft die alte Dreieckshöhe unabhängig über alle projizierten Begrenzungsrechtecke und sucht im neuen Netz ohne Höhenlimit. Die drei dualen Zellen liefern die gemeinsame Gitterkante; unklare Zellgrenzen nicht zuordnen. Zuvor müssen Vorzeichenwechsel und alle 18 Stützwerte der vier Zellen bestätigt sein (Gewicht ≥1, mindestens ein Frame). Bei fortbestehender Stützung auch beide Dreiecke nach Verschweißen prüfen.

|Zustand der alten Kante bei 240|kein XZ-Treffer|nur außerhalb ±0,60 mm|davon im Gegenlauf ohne Bereinigung wieder im Fenster (beide Spalten)|
|---|---:|---:|---:|
|Vorzeichenwechsel und beide Dreiecke erhalten|32|21|0|
|Beide Endpunkte jetzt gleiches Vorzeichen|45|4|1|
|Wechsel erhalten, Nachbarstützung unvollständig|11|0|10|
|Gesamt|88|25|11|

53 Abfragen betreffen 48 weiterhin vernetzte Kanten. Kein Fall mit fehlendem Endpunkt oder übersehenem Treffer innerhalb des Fensters. Ein entfernter Treffer kann zu einer anderen Wand gehören. Ein gewanderter Nulldurchgang ist keine gelöschte Messung. Die 113 Abfragen sind weder unabhängige Löcher noch eine Flächenmessung. Für Studio deshalb keine Verlustwarnung allein aus Punktzahl oder Projektion: mit festem Referenznetz lokale Abstände und Normalen prüfen, mehrere plausible Flächen als unklar ausweisen. Keine automatische Füllung oder geänderte Gewichtung aus diesem Befund.

### Verlauf der Abdeckung und Kontrolle ohne Voxelbereinigung

Wie Basislauf A mit `SCAN_WAVE_PROGRESS=1` in frischem privatem Verzeichnis P. Zweiter Lauf zusätzlich mit `SCAN_WAVE_NO_PRUNE=1` in N. Aus A `python /pfad/zum/repo/tools/fusion_waviness.py --progress /pfad/P /pfad/N`. Vergleich der Eingaben und bytegleicher Abschluss von P mit A. 0,50-mm-TSDF vor Bearbeitungsmaske und Reparatur. Je 30 Frames plus Ende vollständige Neuberechnung ab Frame 1. 69120 feste XZ-Abfragen in 30 anhand der Enddaten gewählten Ausschnitten; Treffer innerhalb ±0,6 mm der jeweiligen Bezugsebene, kein nachträglicher Live-Stützfilter. Keine Aussage über die gesamte Objektfläche oder Bildschirmdarstellung. Wechsel zwischen den Stichproben bleiben unsichtbar.

| Frames | Messungen | belegt | erstmals | verloren | zurück | Dreiecksfläche Gesamtnetz mm² |
|---|---:|---:|---:|---:|---:|---:|
|30|25086|6357|6357|0|0|2557,96|
|60|53206|27161|20833|29|0|9385,99|
|90|85518|36393|9362|140|10|14968,46|
|120|114674|42520|6163|100|64|18916,68|
|150|141418|46063|3583|100|60|22209,38|
|180|169094|49939|3927|95|44|24931,83|
|210|194578|51103|1174|63|53|26628,81|
|240|222643|52074|1025|113|59|28024,43|
|270|251397|52955|897|74|58|29153,58|
|282|263494|53123|166|17|19|29356,97|

364 von 53487 jemals belegten Stellen fehlen am Ende. 210→240 netto weniger in 7/30 Ausschnitten, ohne Bereinigung 6/30. Vor Frame 113 wurden 0, vor 229 wurden 6838 Voxel entfernt. Ohne Bereinigung bleiben 11 der 113 verlorenen Stellen erhalten. Am Ende ohne Bereinigung 26 zusätzliche Treffer, aber Randlänge 22029,91 statt 21921,33 mm und 1665 statt 1645 überbelegte Kanten. Kein Grund, die Bereinigung pauschal abzuschalten. Eine fehlende Projektion ist kein Beweis für ein Loch. UI: neue, wiedergewonnene und fehlende Stützung getrennt von der Messpunktzahl bewerten.

### Übertragung: Translation und Drehung

Aus A `python /pfad/zum/repo/tools/fusion_waviness.py --rigid-check /pfad/R`. Gleiche 282 Frames und externe mittlere Strahlrichtung wie unten. Trennung nach X wie zuvor (14/16), zusätzlich nach Median der Z-Zentren (15/15). Für die Zielgeometrie nur Trainingsframes zum Schätzen des quadratischen Ortstrends verwenden. Für eine Höhenfunktion mit Steigungen a,b ist die lineare Höhenantwort bei festem XZ das Skalarprodukt von n=(−a,1,−b) mit der Verschiebung. Für Rotation entsprechend Hebelarm zwischen jeweiliger Trendposition und mittlerem Ausschnittzentrum kreuz n. Jede Komponente linear abhängig von der zentrierten Frame-Richtung. Vergleich: nur Höhe, Translation XYZ, Höhe mit linearer XZ-Neigung, Translation plus linearisierte Rotation. Ridge wie unten. Dies ist keine gemessene Scannerpose und kein vollständiges Bundle Adjustment.

| Trennung | Block / Ausschluss | Höhe | XYZ | Höhe + Neigung | XYZ + Rotation |
|---|---|---:|---:|---:|---:|
|X|10 / 0|9,53|9,38|−76,94|−81,82|
|X|10 / 5|10,01|10,78|−86,66|−95,18|
|X|20 / 5|11,66|9,70|−90,44|−93,47|
|Z|10 / 0|12,72|11,22|−19,88|−18,22|
|Z|10 / 5|13,97|12,13|−25,03|−25,29|
|Z|20 / 5|15,17|13,45|−20,71|−21,52|

Median der prozentualen Reduktion der Fehlerquadratsumme gegenüber dem Ortstrend; negativ bedeutet schlechter. Bei X und 10/5 steigt der XYZ-Median leicht, aber nur 10/30 Ausschnitte schlagen den reinen Höhenversatz. Bei 10/5 verschlechtert selbst der Höhenversatz 11/30 (X) bzw. 9/30 (Z). Synthetische Kontrolle `test_tilt_transfers_across_sign_change` erkennt eine bekannte richtungsabhängige Neigung über den Vorzeichenwechsel hinweg. Die reale Extrapolation ist instabil; das schließt tatsächliche Trackingfehler nicht aus. Kein automatischer Eingriff in Messpunkte oder Netz.

### Räumliche Übertragung des Richtungsmodells

Aus A `python /pfad/zum/repo/tools/fusion_waviness.py --spatial-check /pfad/R` mit den unten beschriebenen Strahlen. Alle 282 Frames. Normierte mittlere Strahlrichtung je Frame nur außerhalb **aller** 30 XZ-Ausschnitte. Pro Trainingsgruppe Ortstrend je Ausschnitt aus Trainingsframes entfernen, wie unten. Nur den linearen Richtungskoeffizienten aus der anderen Hälfte übernehmen (Trennung X = −102 mm; 14 und 16 Ausschnitte, gepoolte Messungen). Die Referenzfläche und der Ortstrend des Prädiktors werden weiterhin aus anderen Frames des Zielausschnitts geschätzt. Keine Vorhersage eines unbekannten Bauteils. Zusätzlich für zwei Durchgänge Trainingsframes im Abstand ≤5 zu Testframes ausschließen. Kontrolle: pro Konfiguration 20 zufällige Zuordnungen ganzer Richtungsvektoren zu Frameindizes (Seed 2026).

| Block / Abstandsausschluss | Gewinn übertragen | lokal | Ziel links / rechts | beste Zufallszuordnung |
|---|---:|---:|---:|---:|
|1 / 0|10,18|23,70|21,10 / 2,75|0,25|
|5 / 0|10,10|20,55|21,36 / 2,38|0,18|
|10 / 0|9,53|21,67|20,76 / 4,66|0,22|
|20 / 0|10,54|23,12|21,70 / 6,94|0,43|
|10 / 5|10,01|20,74|19,90 / 4,60|0,25|
|20 / 5|11,66|23,07|21,54 / 8,09|0,23|

Median der prozentualen Reduktion der Fehlerquadratsumme gegenüber dem Ortstrend. Über alle sechs Varianten dieselben 19 Ausschnitte positiv und dieselben 11 negativ. Spannweite der je Ausschnitt über sechs Varianten gemittelten (Median) Gewinne −80,46 bis +44,07 %. Zufallszuordnung zerstört auch die zeitliche Korrelation und ist kein unabhängiger Kausaltest. Das Merkmal enthält Sichtbarkeitsinformation. Keine globale Höhenkorrektur anwenden.

### Aufnahmerichtung gegen Frameindex und feste Raumwelle

Wie Basislauf A mit `SCAN_WAVE_RAYS=1` und neuem privatem `SCAN_WAVE_DIR` R wiederholen. In A `python /pfad/zum/repo/tools/fusion_waviness.py --capture-check /pfad/R`. `tools/wave_capture.py` prüft Identität von Rohpunkten, Framegrößen und Live-Stützung. Der Journalindex ist keine Zeitmessung. Strahlrichtung im Projekt ist keine kalibrierte Scannerpose.

30 Ausschnitte, gleiche Vorauswahl wie beim Frequenztest. Fünffache Kreuzvalidierung mit `(Frameindex // Blockgröße) % 5`. Quadratischen Ortstrend für Höhen und Prädiktoren nur an Trainingsframes fitten. Verbleibende Prädiktoren nach Trainings-RMS skalieren, lineare Ridge-Regression (0,01 bezogen auf mittleren quadratischen Fehler). Gewinn gegenüber reinem Ortstrend in Prozent der Fehlerquadratsumme auf Testframes, Median der Ausschnitte. Anders als beim Zweigruppentest wird auch der Ortstrend auf Testframes übertragen.

| Block | Welle 5,37 mm | Index | Einzelstrahl | Index + Einzelstrahl | Frame-Richtung außerhalb | außerhalb positiv |
|---|---:|---:|---:|---:|---:|---:|
|1|−0,50|3,94|19,97|20,91|25,44|30/30|
|5|−0,34|2,53|18,31|18,96|22,11|29/30|
|10|−0,14|1,21|18,78|20,54|23,14|27/30|
|20|−0,67|0,43|15,26|13,18|24,50|25/30|

Kontrolle: normierte Summe der Einheitsstrahlen desselben Frames **außerhalb** des 12×12-mm-XZ-Ausschnitts, ohne die dortigen Testpunkte. Damit kein direkter Beitrag der Zielhöhe zum Richtungsmerkmal. Die Schätzkoeffizienten stammen nach wie vor von derselben Fläche in anderen Frames. Sichtbare Objektbereiche, Bewegung und Tracking können das Merkmal mitbestimmen. Weder Fehlerursache noch Gewinn an Maßhaltigkeit belegt. Keine automatische Geometriekorrektur.

### Übertragung einer Welle auf getrennte Frameblöcke

Im Basisordner A `python /pfad/zum/repo/tools/fusion_waviness.py --check-spectrum`. Dieselben 30 Ausschnitte und unregelmäßigen Messpositionen wie beim Phasenvergleich unten. Je Blockgröße in zwei alternierende Gruppen aufteilen. Pro Gruppe quadratischen Trend aus Höhen und Sinus-/Kosinus-Basis herausprojizieren. Wellenkoeffizienten nur aus der jeweils anderen Gruppe übernehmen. Gewinn = 100 × (1 − Summe der quadratischen Restfehler mit übertragener Welle / Summe ohne Welle), beide Richtungen zusammen. Positiv ist besser. Es geht um die zusätzliche Welle, nicht um eine unabhängige Vorhersage des Grundkörpers. 8 Richtungen ab (2,1) in 22,5°-Schritten × 17 Frequenzfaktoren von 12/16 bis 28/16. Rang nach Median, 1 ist am besten.

| Block Frames | Median Gewinn 5,37 mm | positiv von 30 | Rang von 136 | besser als beide direkten Frequenznachbarn von 30 | Median Gewinn mit zusätzlicher Welle 20 / 40 µm |
|---|---:|---:|---:|---:|---:|
|1|−0,44 %|10|122|3|+0,14 / +1,02 %|
|5|−0,17 %|15|119|1|+0,15 / +2,22 %|
|10|−0,27 %|12|123|3|+0,16 / +1,73 %|
|20|−1,19 %|6|127|2|−0,81 / +1,41 %|

Positive Kontrollen addieren eine bekannte Welle gleicher Phase in beiden Gruppen, mit unterschiedlicher Phase je Ausschnitt, ohne Änderung der Eingabedatei. Bei 20 µm nur 11–16 positive Ausschnitte; keine sichere Ausschlussgrenze. Die jeweils besten Alternativen liegen bei 6,61–7,16 mm und höchstens 0,56 % Gewinn; teils am Suchrand, nicht unabhängig bestätigt. Auswahl und Gruppen teilen denselben Scan, keine unabhängigen Wiederholungen. Keine Grundlage für einen Kerbfilter oder die Zuschreibung an einen bestimmten Laser.

### Reale Kontur: Rasterversatz und periodischer Anteil getrennt

Im Basisordner A `python /pfad/zum/repo/tools/fusion_waviness.py --compare-real /neuer/pfad/vergleich.png`. Keine eingesetzten Sollhöhen. 30 gemeinsame Ausschnitte, 51509 Positionen mit Werten für alle vier Methoden in beiden Lagen. Rohmessungen für Gauß und Scheiben wie im Holdout vorgefiltert, TSDF aus vollständigem Replay, Auswahl der Ausschnitte aus dem gemeinsamen Ausgangsdatensatz. Lokalen quadratischen Trend entfernen, Sinus und Kosinus bei (2,1) Perioden je 12 mm gegen denselben Trend bereinigen und gemeinsam fitten. Raster um eine halbe Zelle in Y versetzen und zurücktransformieren. Gauß: gleiche Translation wie TSDF ohne Voxelbildung als Negativkontrolle. Mediane über Ausschnitte in µm, keine Maßfehler.

| Verfahren | Rest-RMS | RMS der Rasterdifferenz | Amplitude 5,37 mm normal / versetzt | Betrag der Änderung des Koeffizientenvektors |
|---|---:|---:|---:|---:|
| TSDF 0,50 mm |67,59|18,17|18,80 / 19,07|2,38|
| Gauß |57,35|≈0|19,19 / 19,19|≈0|
| horizontal 0,25 mm |88,59|15,20|21,27 / 21,62|1,83|
| Tangente 0,25 mm |104,40|18,95|22,21 / 23,12|1,74|

Gauß reduziert den Rest-RMS in 28 von 30 Ausschnitten, den gewählten Frequenzanteil nur in 13. Rasterabhängigkeit der Kontur ist nachweisbar, erklärt aber nicht allein die Projektion auf diese Frequenz. Auf unregelmäßigen Messpositionen zweier alternierender Zehnerblöcke von Frames: Amplitudenmediane 24,99 und 27,29 µm; Phasenabstand unter 45° nur in 12/30 Ausschnitten. Die Frequenz wurde anhand derselben Szene gewählt. Weder ein eigenständiger Spektralpeak noch Tiefenrundung oder ein Hardwarefehler sind damit belegt. Keine globale Glättung oder Frequenzunterdrückung ableiten.

### Orientierte Scheiben und Randstützung

`tools/wave_tangent.py`: Zentren je 0,25-mm-Zelle, lokale gewichtete Höhenebene aus maximal 16 Zentren bis 0,85 mm. Steigung an Zentren anwenden, bei weniger als sechs Nachbarn, schlechter Kondition oder Steigungsbetrag über 1 horizontal bleiben. Höhenfeld, kein allgemeines 3D-Verfahren. Optional nur Abfragen strikt innerhalb der konvexen Hülle der lokalen XZ-Zentren werten. Keine neue Topologie. Aus Basisordner A `python /pfad/zum/repo/tools/fusion_waviness.py --tangent /pfad/D` mit den nachfolgend beschriebenen Prüfdaten. XZ aus der Stufenserie, deren Sollstufe abziehen und durch jeweilige Geometrie ersetzen. Simuliertes Rauschen bleibt erhalten.

Radius 0,45 mm, MAE horizontal → Tangente in µm ohne Hüllenprüfung auf jeweils gleichen Stellen:

| Geometrie | ohne Rauschen | σ=100 µm |
|---|---:|---:|
| Ebene mit Steigungen 0,4 und −0,2 |28,84 → 1,98|49,91 → 50,17|
| Kreisbogen Radius 6 mm |15,00 → 4,59|43,33 → 49,32|
| H-Gravur 0,6 mm |81,64 → 72,52|95,85 → 89,88|

1-mm-Spalt bei σ=100 µm. Radius 0,30 / 0,45 / 0,60 mm: Hüllenprüfung senkt falsche Vorhersagen im Spalt von 18,73 / 43,05 / 70,11 % auf 0 / 0 / 0,17 %. Auf vorhandenem Material sinkt aber die Abdeckung von 74,39 / 82,97 / 86,59 % auf 20,52 / 51,41 / 65,28 %. Nicht global einsetzen.

**Realitätskontrolle:** `--score-holdout` wie unten, 0,45 mm Radius, keine eingesetzten Sollhöhen. Auf 41163 gemeinsamen Stellen Median / P95 absolut in µm: TSDF 100,48 / 322,87, Gauß 99,18 / 320,29, horizontal 106,81 / 346,51, Tangente 110,46 / 358,25. Besserer Median als TSDF in 23 / 1 / 0 von 30 Ausschnitten für Gauß / horizontal / Tangente. Beide Scheibenmodelle in keiner der fünf Framegruppen besser als TSDF. Die Hüllenprüfung reduziert verfügbare Scheibenvorhersagen von 42729 auf 31183; auf 30889 gemeinsamen Stellen bleibt der Tangentenmedian mit 107,89 µm schlechter als TSDF mit 100,07 µm. TSDF hier 0,5 mm, Scheiben 0,25 mm; unterschiedliche Reichweiten und Vorfilter, kein isolierter Methodenvergleich. Keine absolute Referenz.

### Detailtest: gleiche Zellweite und versetztes Raster

Gleiche 240 Eingaben wie unten, 960 TSDF-Netze. Zellweiten 0,50 und 0,25 mm, je einmal unverändert und einmal alle drei Koordinaten einschließlich Abfragepunkte um eine halbe Zelle versetzt. TSDF-Band weiterhin zwei Zellen, Scheibenradius weiterhin 0,45 mm. Gleiche Zellweite bedeutet daher nicht gleiche räumliche Reichweite. Für Fehler und Tiefe nur Stellen mit Ergebnissen aller drei Methoden in beiden Rasterlagen bei beiden Zellweiten; Vorhersageanteile dagegen auf der vollen jeweiligen Maske, gemittelt über Rasterlagen. Rasterdifferenz = mittlere absolute Höhendifferenz der beiden Lagen, kein Nachweis einer periodischen Welle.

H-Gravur 0,6 mm breit und 300 µm tief, simuliertes Höhenrauschen σ=100 µm. 7665 gemeinsame Positionen. Spaltwerte aus dem separaten 1-mm-Spalttest bei gleichem Rauschen.

| mm | Methode | Gravurtiefe µm | MAE µm | Rasterdifferenz µm | Vorhersagen in Gravur | im Spalt (unerwünscht) | auf Material neben Spalt |
|---|---|---:|---:|---:|---:|---:|---:|
|0,50|TSDF|145,39|154,62|12,98|75,13 %|41,15 %|72,60 %|
|0,50|Scheiben|219,22|89,92|59,52|81,05 %|35,98 %|81,94 %|
|0,50|getrennt|248,92|93,43|94,60|81,05 %|35,98 %|81,94 %|
|0,25|TSDF|215,86|87,94|25,97|52,45 %|0,32 %|53,13 %|
|0,25|Scheiben|220,17|86,08|19,44|81,81 %|43,36 %|82,95 %|
|0,25|getrennt|253,69|95,98|31,59|81,81 %|43,36 %|82,95 %|

Ohne Rauschen bei 0,25 mm: MAE 84,17 / 80,89 / 46,16 µm (8510 gemeinsame Stellen). Mit Rauschen kehrt sich der Vorteil der Trennung um. Bei 1 mm Strichbreite mit Rauschen MAE 64,26 / 64,71 / 80,85 µm. Keine generelle Überlegenheit. Vorhersagen sind keine Netzabdeckung. Nächste Kontrolle: Scheibenradius und Randstützung getrennt von Zellweite variieren.

Reproduktion: Nach dem unten beschriebenen Basislauf in D `audit_feature_tsdf` jeweils zusätzlich mit `SCAN_FEATURE_GRID=250`, `250half`, `500half` ausführen (gleicher `SCAN_FEATURE_DIR`). Aus A `python /pfad/zum/repo/tools/fusion_waviness.py --grid-disks /pfad/D`. Nur zusammengehörige, unveränderte Eingaben und Netzordner verwenden.

### Detailtest: TSDF gegen horizontale Oberflächenscheiben

Dieselben 30 XZ-Verteilungen und Sollfunktionen wie unten, jeweils ohne und mit simuliertem unabhängigem Höhenrauschen σ=0,10 mm (Seed = Ausschnittindex, kein kalibriertes Sensormodell). 240 Eingaben. TSDF: echte Rust-Integration in Frame-Reihenfolge, 0,5 mm, Band 2, uniforme Gewichte, ein Frame, Dreiecke ohne Reparatur. Senkrechte Strahlen und Normalen. Vergleich: horizontale Scheiben um Schwerpunkte je 0,15-mm-Zelle, Radius 0,45 mm, Gauß σ=0,22 mm. Getrennt: nur Scheiben innerhalb ±0,15 mm zur Höhe des in XZ nächsten Schwerpunkts. Keine Sollhöhe zur Trennung. Noch kein orientiertes 3D-Surfelnetz. Unterschiedliche interne Auflösungen; kein isolierter Nachweis eines Verfahrensvorteils. Fehler und Tiefen nur auf gemeinsamer Stützung der drei Varianten.

| Messgröße ohne / mit Rauschen | TSDF | Scheiben | getrennt |
|---|---:|---:|---:|
| Stufenkante MAE µm |123 / 123|97 / 103|67 / 113|
| H 0,6 mm: Tiefe µm, Soll 300 |147 / 149|221 / 223|251 / 253|
| H 0,6 mm: MAE µm |153 / 151|79 / 91|49 / 104|
| H 1,0 mm: Tiefe µm, Soll 300 |194 / 196|249 / 251|270 / 271|
| Vorhersagen im Spalt % |48,67 / 48,67|44,24 / 44,35|44,24 / 44,35|
| Abdeckung Material neben Spalt % |72,75 / 72,75|83,00 / 83,02|83,00 / 83,02|

Höhentrennung erhält mittlere Tiefe, verstärkt aber bei Rauschen lokale Fehler gegenüber einfachen Scheiben. Vorhersagen im Spalt sind keine Aussage über eine durchgehende Netzbrücke. Keine Freigabe. Reproduktion aus A: `python /pfad/zum/repo/tools/fusion_waviness.py --prepare-disks /neuer/pfad/D`, im Repo `SCAN_FEATURE_DIR=/neuer/pfad/D cargo test --locked --offline -p scan-backend --lib audit_feature_tsdf -- --ignored --nocapture`, dann aus A `--score-disks /neuer/pfad/D` statt `--prepare-disks`. D privat halten. Eingaben werden beim Bewerten byteweise verglichen.

### Detailtest: bekannte Sollhöhen bei realer Abtastung

Im privaten Basisordner A `python /pfad/zum/repo/tools/fusion_waviness.py --score-features`. `tools/wave_features.py` übernimmt XZ-Positionen und Framezuordnung der 30 Ausschnitte, ersetzt die Höhe durch die Sollfunktion und entfernt Messungen im Spalt. Keine Messfehler, Seitenwände oder Abschattungen simuliert. Kein Test des fertigen Netzes oder der Scannerauflösung. 5 × 5 mm je Ausschnitt, Raster 0,1 mm. Gauß und robust wie im Vorhersagetest, dritte Variante Gauß σ=0,30 mm mit höchstens 0,30 mm zum nächsten Messpunkt. Fehler und Gravurtiefe auf gemeinsamen Vorhersagen; Abdeckung je Verfahren separat.

| Messgröße | Gauß | robust | schmal + Abstand |
|---|---:|---:|---:|
| 0,30-mm-Stufe: mittlerer absoluter Fehler innerhalb ±0,2 mm (µm) |125,56|125,63|109,81|
| H, 0,6 mm Strich: mittlere Tiefe bei Soll 300 µm |138,95|141,00|188,91|
| H, 1,0 mm Strich: mittlere Tiefe bei Soll 300 µm |187,11|201,19|226,90|
| 1-mm-Spalt: unerwünschte Vorhersagen im Spalt |83,39 %|83,39 %|19,85 %|
| 1-mm-Spalt: Abdeckung auf vorhandenem Material |86,82 %|86,82 %|74,66 %|

Kein globaler Ersatz der TSDF durch diese Fits. Das Abstandslimit und die kleinere Breite wurden zusammen geändert, daher deren Einzelwirkungen nicht aus dieser Tabelle ableiten. Nächste Kontrolle: getrennte Flächen an Sprüngen und fehlende Stützung an Öffnungen erkennen; bei unsicherer Zuordnung keine neue Oberfläche erzeugen. Gleiche Masken für TSDF und Surfel auswerten.

### Kontrollversuch: Vorhersage zurückgehaltener Messpunkte

Fünf Durchläufe, Frameindex ab null, je Durchlauf `(index // 10) % 5` als Testgruppe aus der Integration und den Fits ausschließen. Standard-TSDF bei 0,5 mm, Band 2, Originalraster, vor Schnitt und Reparatur. Vertikaler Schnitt durch das Dreiecksnetz am X/Z des Testpunkts; bei mehreren Treffern den nächsten zur gemeinsamen Bezugsebene wählen, nicht zur Testhöhe. Lokale Ebenen im Radius 1,2 mm, mindestens sechs Nachbarn aus drei Frames, Konditionszahl ≤10, Gaußgewicht σ=0,55 mm. Zusätze alternativ: Division durch lokale Dichte (0,45 mm), durch Treffer pro Frame oder Dichte plus drei robuste Iterationen (0,10 mm). Gemeinsame Gebietsauswahl und Vorfilter aus dem Gesamtscan: keine blinde Referenzmessung. Auswertung nur auf den 30 schwach geneigten Ausschnitten.

| Verfahren | Vorhersagen von 43436 | Median absolut µm | P90 µm | P95 µm | besserer Median in n von 30 |
|---|---:|---:|---:|---:|---:|
| TSDF-Netz |41481|100,50|263,70|322,71|–|
| Gauß |43233|99,19|260,00|319,97|24|
| Dichte |43233|99,50|260,96|320,95|22|
| Frame |43233|98,88|260,21|320,34|22|
| robust |43233|98,79|261,77|324,40|22|

Fehler nur an den 41450 gemeinsamen Stellen. Gauß hat in allen fünf Testgruppen den besseren Median als TSDF und hier den niedrigsten P95. Der robuste Fit verschlechtert P95 gegenüber TSDF trotz besserem Median. Eine lokale Höhenvorhersage ist kein geschlossenes Netz; zusätzliche Vorhersagen können unerwünscht über echte Spalten reichen. Vor einer Umsetzung Kantenprofil, Wellenamplitude und Topologie separat prüfen.

Reproduktion: Basislauf A wie unten. `audit_wave_replay` mit `SCAN_WAVE_HOLDOUT=1`, derselben Projektkopie und frischem `SCAN_WAVE_DIR` B ohne Blick- oder Posenoption wiederholen. In A `python /pfad/zum/repo/tools/fusion_waviness.py --score-holdout /absoluter/pfad/B` ausführen. Test `wave_holdout_blocks` prüft die exklusive Zuordnung der Frames.

### Kontrollversuch: Blickrichtung und Zulassung zur Oberfläche

Gleiche 263 494 Messungen aus 282 Frames, vor Schnittmaske und Reparatur. Pro Messung in einer festen 1-mm-Eingangszelle den Kehrwert der Anzahl ähnlicher Sehstrahlen verwenden, je Zelle auf die ursprüngliche Trefferzahl normieren. „Halb“ mischt das Ergebnis zu gleichen Teilen mit Einheitsgewicht. Die Nachbarschaft bleibt beim Verschieben des 0,5-mm-TSDF um 0,25 mm in Y fest. Die Gewichtssumme bleibt pro Eingangszelle erhalten, nicht pro TSDF-Voxel. Keine Posenkorrektur. Bei 20° blieben die Netze auf beiden Rastern bytegleich zur Kontrolle.

30 Ausschnitte, 50 282 gemeinsame Positionen. Abdeckung nur in diesen Ausschnitten im Originalraster; RMS nach Trendabzug, Rasterdifferenz und Amplitude bei 5,37 mm als Mediane in µm, keine Maßgenauigkeit. Randlänge und Kanten mit mehr als zwei Flächen am Gesamtnetz im Originalraster.

| Gewichtung | Mindestgewicht | Abdeckung | RMS | Rasterdifferenz RMS | Amplitude | Rand mm | überbelegte Kanten |
|---|---:|---:|---:|---:|---:|---:|---:|
| Einheit | beide |76,56 %|61,46|16,50|18,81|21921|1645|
| 5° | 1 |74,95 %|63,67|19,12|18,14|23174|1597|
| 10° | 1 |75,97 %|61,50|16,88|19,11|22282|1609|
| 10° halb | 1 |75,96 %|61,48|16,53|18,78|22280|1601|
| 5° | positiv |76,48 %|63,67|18,47|18,14|22085|1736|
| 10° | positiv |76,56 %|61,50|16,88|19,11|21928|1655|
| 10° halb | positiv |76,56 %|61,48|16,53|18,78|21919|1649|

`scan-slam/src/tsdf/metric_noise.rs` prüft Gewicht und Framezahl. Bei mindestens einem beobachteten Frame kann ein herabgewichteter Einzelbeitrag unter die Gewichtsschwelle 1 fallen. `f32::MIN_POSITIVE` statt 1 gewinnt bei 5° fast die gesamte verlorene Abdeckung zurück, erhöht aber die Zahl überbelegter Kanten gegenüber der Kontrolle. Bei Einheitsgewicht kein Unterschied: kein Beleg für die Ursache der ursprünglichen Löcher. Bei 5° sinkt die Amplitude nur in 15 von 30 Ausschnitten, die Rasterdifferenz in keinem. Keine Freigabe als Preset. Bei weiteren Versuchen Messstützung getrennt von Schätzgewichten bewerten.

Reproduktion: Nach Basislauf A wie unten den ignorierten Test `audit_wave_replay` mit derselben Projektkopie und `SCAN_WAVE_VIEWS=1` ohne `SCAN_WAVE_POSES` zweimal starten, jeweils mit neuem absolutem `SCAN_WAVE_DIR` B bzw. C. Nur für C zusätzlich `SCAN_WAVE_POSITIVE=1`. Aus A `python /pfad/zum/repo/tools/fusion_waviness.py --score-views /pfad/B /pfad/C` ausführen.

### Kontrollversuch: Frame-Korrektur bis zum Netz

Auf dem unten beschriebenen Zweig mit 282 Frames je zwei räumliche Teilungen: Parameter aus alternierenden 12-mm-X-Streifen schätzen und nur in den jeweils anderen Streifen werten. Pro Frame sind die Alternativen unverändert, halber robuster lokaler Y-Versatz (max. 0,1 mm), oder halber gedämpfter Fit mit Rotation um X und Z (je max. 0,002 rad, Sehstrahlen mitdrehen). Keine vollständige 6-DoF-Optimierung. Die Auswahl der Ausschnitte erfolgt am gemeinsamen Ausgangsdatensatz, keine externe Referenz. Vor Schnittmaske und Reparatur. Für beide Rasterlagen und alle Varianten gemeinsam 51 284 Stellen auf 30 Ausschnitten, daher geringfügig andere Basis als unten.

| Variante | RMS normal / versetzt (µm) | Rasterdifferenz RMS (µm) | Amplitude bei 5,37 mm (µm) | weniger RMS / kleinere Amplitude in n von 30 |
|---|---:|---:|---:|---:|
| unverändert |64,15 / 64,29|17,10|18,71|–|
| Versatz |64,71 / 65,64|15,90|17,51|22 / 16|
| Versatz und Neigung |65,18 / 65,89|16,16|16,62|21 / 15|

Tabellenwerte sind Mediane über Flächen. Median der **gepaarten** RMS-Änderungen −1,44 bzw. −1,23 µm; für die Amplitude −0,74 bzw. −0,01 µm. Rangwechsel erklären die Abweichung zur Differenz der Mediane. Frequenz aus dem vorigen Versuch gewählt, keine unabhängige Bestätigung. Gesamtnetz im Originalraster: Randlänge 21 921 mm und 1645 überbelegte Kanten ohne Korrektur, 21 943–22 068 mm und 1646–1692 mit Korrektur. Keine Empfehlung für eine produktive Korrektur.

Reproduktion: Nach erstem `audit_wave_replay` wie unten im privaten Ausgabeordner A `python /pfad/zum/repo/tools/fusion_waviness.py --prepare-poses` einmal ausführen. Test mit identischer Projektkopie, `SCAN_WAVE_POSES` = absoluter Pfad A und `SCAN_WAVE_DIR` = neuer absoluter Pfad B wiederholen. In A mit `--score-poses /absoluter/pfad/B` auswerten. Abbruch bei ungleichen Eingangsdaten oder ungleichen Kontrollnetzen. Binäre Korrekturen bleiben privat und werden ausschließlich im ignorierten Diagnosetest verarbeitet.

### Kontur und Gewichtung: gepaarter Versuch auf demselben Messzweig

Reproduktion (privat, kein Scanner): `SCAN_AUDIT_PROJECT` auf isolierte Kopie, `SCAN_WAVE_DIR` auf neuen Ordner außerhalb des Repos setzen, Konfiguration und State isolieren. `cargo test --locked --offline -p scan-backend --lib audit_wave_replay -- --ignored --nocapture`. Im Ausgabeordner `python /pfad/zum/repo/tools/fusion_waviness.py` (NumPy, SciPy, Matplotlib) starten. Enthält private Messdaten; nicht veröffentlichen. Feste Koordinatengrenzen nur für diesen Fall. Keine Produktionsänderung.

282 Frames, Raster 0,50 mm, Band 2 Zellen. Voller Zweig vor Edit-Maske, Originalpose, keine Reparatur. Je Modus Eingabe um 0 bzw. 0,25 mm in lokalem Y verschieben, nach Extraktion zurückschieben. Messbereich durch Nähe zum bearbeiteten Scan und lokale Ebenenanpassung festgelegt. 64 Kandidaten à 12 × 12 mm; 30 mit >65 % gemeinsamer Abdeckung. Auswertung an 51 429 gemeinsamen XZ-Stellen (0,25 mm Raster), baryzentrischer Schnitt der tatsächlichen Dreiecke, nächster Treffer zur lokalen Ebene innerhalb ±0,6 mm. Quadratischen Trend pro Ausschnitt abziehen. Median der RMS-Höhenreste und RMS-Differenzen in µm; **keine Sollabweichung**. Offene Bereiche, senkrechte Wände, dünne Gegenflächen und Kanten nicht hiermit bewerten.

| Modus | Rest unverschoben | Differenz bei Rasterversatz |
|---|---:|---:|
| Strahl |64,37|17,10|
| Nächster Treffer je Voxel und Frame |66,05|20,25|
| Huber 0,25 mm |65,34|19,65|
| Lokale Normalen |74,42|16,62|
| Lokale Normalen + nächster Treffer |73,13|18,08|

Auf gemeinsamer Teilmenge mit dem gespeicherten Netz: beide Höhenreste 63,62 µm, mediane RMS-Differenz <0,001 µm. Die Rasterverschiebung löscht die langwelligen Anteile nicht. Explorative 2D-Projektion auf Perioden 1–6 mm, stärkster Median der Standardvariante bei 5,37 mm, 18,14 vs. 18,32 µm. Kurzes Fenster und ungleichmäßige Abdeckung: keine eindeutige Wellenlänge ableiten.

Lokaler linearer Fit (Radius 1,2 mm), je fünften Zehnerblock zurückhalten, gleiche Nachbarn und Filter, 43 233 auswertbare von 43 436 Testpunkten. Absolute Y-Abweichung Median/P90 in µm: Gauß 99,77/263,01; zusätzlich inverse Nachbardichte 100,21/264,11; pro Frame durch Trefferzahl teilen 99,73/263,20; Dichte + robust 99,56/265,00. ROI und Grobebene nutzen den gesamten Scan: keine blinde Validierung. Nicht direkt mit Netz-RMS vergleichen.

Pro 1-mm-Zelle Median je Frame gegen Median der anderen Frames, mindestens fünf Frames. Höhenversatz auf alternierenden 12-mm-Streifen pro Frame korreliert entlang X mit r=0,747 bzw. entlang Z mit r=0,700. 30 500 Frame/Zellen. Halbe Korrektur aus jeweils anderen Streifen reduziert Median absolut von 97,34 auf 92,81 bzw. 92,34 µm. Nur Residuenexperiment, keine geänderte Pose oder nachgewiesene Netzverbesserung. Nächster Kontrollversuch: bekannte Ebene, Bewegung und Stillstand, Pose und Linien-ID speichern, gleiches Gewicht pro unabhängiger Blickgruppe gegen Referenz testen. Keine pauschale Korrektur von Höhen.

REA-Abgleich: siehe Revo-Befund unten und `ultra-detail-fusion-0.12.md`. Erneute statische Exportprüfung Creality: getrennte Detailbereich-, Super-Detail-, Voxel- und Glättungsschnittstellen; keine daraus ableitbare Gewichtungsformel. Revo-Fit motiviert örtliche Anpassung; obige Verfahren sind eigene Tests, keine Herstellerreplik.

**Kontrolle der Schräglage:** `audit_grid_phase` rekonstruiert bei fehlender Laserpose pro Frame das Kamerazentrum aus den Sichtstrahlen (kleinste Quadrate). Alle 282 Frames nutzbar, 263 494 integrierte Messungen, keine optischen Achsen gespeichert. Bei ±0,001 mm liegen 1074 radiale Distanzen nahe einem Vielfachen von 0,5 mm (0,408 %, bei gleichverteilter Phase 0,4 %). Keine dominante radiale Rundung auf den getesteten Schritten 1/0,5/0,25/0,1/0,05/0,01 mm. Keine Aussage über optisches Z oder Rohpixel. Vor Integration treffen nur vier Messpunkte die Kombination X und Z auf Raster, Y nicht. Im bearbeiteten Ergebnis null identische Paare, 1239 Paare bis 0,1 mm. Unterschiedliche Grundgesamtheiten, kein punktweiser Vergleich.

`cargo test --offline --locked -p scan-slam --lib audit_tilted_cell_rows -- --ignored --nocapture`: Exakte synthetische Ebene ohne Messrauschen durch den Live-Zellextraktor, 100 Zellen à 0,5 mm. Bei Steigungen 0/5/10/20 % entstehen 100/105/110/120 Zeilen. Enge Abstände (<0,3 mm in X) gruppieren sich bei den geneigten Ebenen alle 10/5/2,5 mm; maximaler Höhenfehler <0,000001 mm. Somit periodische Dichte ohne Höhentreppe möglich. Kein Nachweis, dass alle Nahpaare im Projekt so entstehen.

**Rasterdiagnose (`audit_grid_phase`, gleiche Testumgebung wie unten):** Für jede Achse Abstand zum nächsten Vielfachen von 0,50 mm ≤ 0,001 mm prüfen. In lokalen Volumenkoordinaten treffen X/Y/Z bei 34 536 / 2 786 / 37 382 von 71 157 bearbeiteten Live-Punkten. Nur X und Z treffen gemeinsam, Y nicht: 29 479 (41,43 %); beim gespeicherten Replay 28 615 von 73 174 (39,11 %). In der manuell ausgerichteten Szene trifft diese Kombination beim Scan nur einmal. Die Transformation dreht das Muster mit, sie beseitigt es nicht. Der Befund passt zur Gitterbindung der Oberflächenabtastung, nicht zu einer ausschließlichen Quantisierung der Höhe. Keine Aussage über die Rohmessungen oder den Höhenfehler. Für Z-oben rechtshändig wäre die Abbildung (X, −Z, Y) geeignet; keine bloße Vertauschung zweier Beschriftungen.

Offline auf einer isolierten Projektkopie: 0,50 mm Live-Raster, Cursor 282, Bodenschnitt, Ausrichtung und manuelle Löschungen. Referenz ist der **bearbeitete** Scan, keine unabhängige Sollgeometrie. Gespeicherte Fusion: 73 174 Punkte, Stützung 1, kein Filter, kein Ausgaberaster, keine Optimierung, Robustheit oder Balance. Jede Variante beginnt beim selben Scan. Surface Nets, Dreiecke, keine Vereinfachung. Band hier in mm, nicht Zellen.

| Weg | Voxel / Band | Abstand > 0,5 mm | Dreiecksfläche mm² | offene Randlänge mm | Kanten mit >2 Flächen |
|---|---|---:|---:|---:|---:|
| Direkt, fertig | 0,50 / – | 564 | 11694,63 | 8183,96 | 333 |
| Gespeichert, fertig | 0,50 / 1,00 | 2049 | 12026,51 | 7925,86 | 393 |
| Replay vor Reparatur | 0,50 / 1,00 | 2049 | 12019,50 | 7981,32 | 393 |
| Replay vor Reparatur | 0,50 / 1,50 | 2066 | 12227,43 | 7244,85 | 324 |
| Lokale Normalen vor Reparatur | 0,50 / 1,00 | 2181 | 12253,60 | 7764,54 | 338 |
| Replay vor Reparatur | 0,25 / 0,50 | 5924 | 8579,33 | 17760,85 | 3326 |
| Lokale Normalen vor Reparatur (W3g) | 0,25 / 0,50 | 6105 | 8525,33 | 17000,94 | 2427 |
| Replay vor Reparatur | 0,25 / 1,00 | 4274 | 9663,40 | 16000,40 | 3361 |
| Lokale Normalen vor Reparatur | 0,25 / 1,00 | 4650 | 9070,50 | 17641,73 | 2574 |

Kontrolle: Distanz jedes Referenzpunkts zum nächsten Dreieck. Ohne Einschränkung auf erhaltene Fusionspunkte liegen beim gespeicherten Raster bereits 2040 Punkte außerhalb; die Maske erhöht die Zahl um 9. Unmaskierte Geometrie enthält absichtlich Gelöschtes und ist kein Ausgabeweg. Die fertige Version hat gegenüber der Extraktion identische Vertexpositionen und netto 78 zusätzliche Dreiecke, aber keine Verbesserung der Abdeckung bei 0,5 mm. Direktextraktion und Replay verwenden unterschiedliche Stützungsregeln; kein isolierter Beweis für einen einzelnen Integrationsfehler.

Weder Flächensumme (Überlagerung, Rauschen) noch Abstand (Ausreißer, gegenüberliegende Wände) belegen Maßhaltigkeit. Auch Außenkonturen zählen zur Randlänge. W3g nicht pauschal vorwählen. Als nächster Test: Abweichungen lokal kartieren, zusammenhängende Verluste an echten Kanten gegen isolierte Ausreißer und neue unbelegte Flächen prüfen. Erst danach automatische Profilwahl erwägen.

Reproduktion: `SCAN_AUDIT_PROJECT` auf private Kopie mit obigem Rezept setzen, Konfiguration und State isolieren, `cargo test --locked --offline -p scan-backend --lib audit_saved_surface_loss -- --ignored --nocapture`. Der Diagnosetest nutzt das erste nichtdirekte Netz mit Fusionsrezept und schreibt kein Projekt zurück. Keine privaten Daten einchecken.

## 1. Was Creality tatsächlich dokumentiert

**Einzellage:** Scannen → ggf. störende Daten entfernen → Punktwolkenfusion → Dreiecksnetz → ggf. Farbprojektion → Export. Die Fusion lässt sich mit anderen Parametern wiederholen. Bei Blau sind Live-Auflösung und Fusion getrennt, bei Infrarot wird laut Hersteller nur die Fusionsauflösung gewählt. Für Qualitätsvergleiche die Schritte einzeln ausführen, nicht One-Click [2][4].

**Umgedrehtes Teil:** neue Lage mit Überlappung aufnehmen. Vor Alignment müssen mindestens zwei Projekte bereits punktwolkenfusioniert sein. Feste und bewegliche Wolke auswählen, über Merkmale, Marker oder manuell über mindestens drei Korrespondenzpaare registrieren, zusammenführen, dann vernetzen [1][4]. Das belegt keine erneute gemeinsame Rohbildfusion nach Alignment.

| Auswahl im Original | Wann und wozu | Grenze der Aussage |
|---|---|---|
| Standard | Blaulaser, während Punktwolkenfusion; laut Hersteller eher vollständig [2] | Vergleichsbasis, kein Beweis für geschlossene Netze |
| Fast | Alternative an derselben Stelle; schneller und laut Hersteller bessere Kanten [2] | Nicht nach Standard schalten. Kein Nachweis, dass es Dual Contouring ist |
| Ultra-Detail | Option der Blaulaserfusion, kein nachgelagerter Schärfefilter. Kleineren Abstand zulassen [3] | Keine belegte interne Rechenfolge. Kombination mit Fast nicht als verfügbar voraussetzen |
| Entrauschen / Marker entfernen | Optionen der Fusion. Weniger Entrauschung erhält mehr Daten; Markerentfernung schließt auch deren Lücken [2] | Reihenfolge innerhalb der Fusion unbekannt; ergänzte Flächen nicht für Messvergleich verwenden |
| Lokales Detail | Übersicht und gezielt dichter aufgenommene Region unterscheiden [2] | Nur kleineres Raster liefert keine neuen Beobachtungen |
| Mesh | Dreieckszahl, Glättung, Füllen und Schließen getrennt bewerten [4] | Reihenfolge interner Filter nicht aus Bedienreihenfolge ableiten |

Ultra: größere der beiden Untergrenzen aus verfügbarem RAM und ursprünglicher Ausdehnung vor Beschnitt. Herstellerbeispiele bei 32 GB: längste Seite 80 → 0,02; 180 → 0,06; 400 → 0,10. Genau 16 GB wird in Regel und Beispielen widersprüchlich behandelt. Kein lineares Gesetz ableiten [3]. Beispiel Raptor: Spiegelverkleidung 220 × 130 × 25, Blau ohne Farbe, 4.000 Bilder, Auflösung 0,10. Autotür mit Kreuzlinien auf derselben Seite betrifft RaptorX, nicht unseren Raptor [5].

**Referenzgrenze:** Der alte Windows-Export ASC/STL ist kein Projekt vor der Fusion. Keine gepaarte Ausführung von Standard, Fast und Ultra auf identischen Originalframes. Herstellerangaben sind keine Messwerte des installierten Builds. Keine proprietären Implementierungsdetails erforderlich.

### Revo Scan als weitere Workflow-Referenz und Diagnose der Live-Muster

[Learn Everything About Design: Karosserieteil in Revo Scan und Fusion 360](https://www.youtube.com/watch?v=DYTWWo1Pfaw), anhand des englischen Transkripts. Anwenderbeispiel mit IR-Streifenlicht, kein Nachweis zur internen Implementierung oder zu Raptor-Laserdaten. Ab [1:28](https://www.youtube.com/watch?v=DYTWWo1Pfaw&t=88s) Punktabstände und Fusion; ab [4:18](https://www.youtube.com/watch?v=DYTWWo1Pfaw&t=258s) isolierte Bereiche und [5:22](https://www.youtube.com/watch?v=DYTWWo1Pfaw&t=322s) Überlappungen separat prüfen. [6:12](https://www.youtube.com/watch?v=DYTWWo1Pfaw&t=372s) Glättung mit Kantenkontrolle, [7:15](https://www.youtube.com/watch?v=DYTWWo1Pfaw&t=435s) Vereinfachung hier zurückgenommen, [8:06](https://www.youtube.com/watch?v=DYTWWo1Pfaw&t=486s) Vernetzung. Für Studio: Überlappungsprüfung als reversiblen Auswahlvorschlag anbieten, nicht mit dem für Registrierung nötigen Überlappungsbereich verwechseln. Keine pauschale Löschung enger Punktpaare an dünnen Wänden.

**Live-Diagnose:** `scan-backend/src/surface.rs` ruft für geänderte Blöcke `extract_chunks_surface` auf, `scan-slam/src/tsdf.rs` setzt pro vollständig gestützter Zelle mit Vorzeichenwechsel einen Punkt im Mittel der Schnittpunkte. Keine gleichmäßige Oberflächenabtastung. Zusätzlich zeichnet `scan-compute/src/shaders.wgsl` im Wire-Modus bewusst hohle Punktringe (r² < 0,42 verworfen); Solid füllt die Scheiben nur optisch. Im separaten gespeicherten Testprojekt, 0,50-mm-Gitter, ±0,001 mm auf mindestens zwei Achsen: 0,006 % der 954.615 zeitlich gesammelten Messpunkte im Abstand < 0,50 mm zur bearbeiteten Wolke, aber 27,228 % der 156.206 Punkte der bearbeiteten Live-Wolke. Rasterbindung ist kein Höhenfehler und beweist keine Dubletten. Kein Beleg für die exakte Szene im älteren Screenshot. Eine alternative Anzeige darf weder Geometrie, Masken noch Export verändern. Oberflächenabweichung und Löcher unabhängig prüfen.

### Revo Scan 6 – Gegenprobe am mitgelieferten Projekt

Windows-Paket 6.4.9.1301 laut Dateiname, SHA-256 `e8a8778220ce1af66e61332729b1203fd1edc6201aa55db367f969fb8a4312b7`. Offline, nicht ausgeführt. Nur Bedienhinweise und Beispieldaten ausgewertet; keine Herstellerdateien im Repository.

* **Bedienhinweise, nicht Laufzeitbeobachtung:** Die schnelle Fusion eignet sich laut englischer Hilfe für eine verrauschtere Vorschau. Die Qualitätsalternative investiert mehr Rechenzeit in die Flächenanpassung. Das sind Alternativen, keine belegte Kette und kein Beweis für den Algorithmus während der Aufnahme. Eine separat benannte, rückgängig zu machende Optimierung zielt auf geometrische Details. Keine Gleichsetzung mit Ultra. Der Ein-Klick-Ablauf nennt Fusion → Netz → Textur; die genaue Reihenfolge der optionalen Filter bleibt offen.
* **Vorlage, nicht Ausführungsprotokoll:** Die normalen und schnellen Nachbearbeitungsblöcke in `Scan Example.revox` sind nach JSON-Parsing identisch. Nur Entfernen isolierter Punkte ist aktiviert. Überlappungsbereinigung, Glättung und Reduktion beider Datentypen sowie automatischer Lochschluss sind aus. Der gespeicherte Punktabstand 0,2 ist nicht als explizit gesetzt markiert. Nicht als Geräte-Standard übernehmen. Aufnahme-Zielabstand, Abstand beim Ausdünnen, Feldraster und Netzkantenlänge getrennt behandeln.
* **Geometrieprüfung:** Beispiel-ZIP CRC-geprüft. Keine registrierte Punktwolke, Rohvorschau leer, keine konkreten Fusions-/Netzparameter am Ergebnis. Das Projekt nennt 858.701 Vertices und 1.717.398 Faces, die tatsächliche PLY hat 257.603 referenzierte Vertices und 515.202 Dreiecke. Alle Indizes gültig. Die drei sortierten Indexpaare je Dreieck ohne Verschweißen gruppiert: alle 772.803 verschiedenen Kanten genau zweimal belegt. Keine offenen Kanten; keine Aussage über Selbstschnitte, Maßhaltigkeit oder Reparaturschritte. Für einen A/B-Test der Fusion fehlen die Ausgangsmessungen.
* **Abnahme für Studio:** Nach erneutem Öffnen Dateizählung und Metadaten abgleichen, Abweichungen melden. Vorlagenwerte, tatsächlich aufgelöste Parameter und durchgeführte Schritte je Ergebnis getrennt speichern. Schnell und Qualität auf denselben Eingaben verzweigen; Detailoptimierung als abschaltbaren Schritt testen. Vor und nach jedem Filter offene Kanten, überbelegte Kanten, Abdeckung und Erhalt echter Schlitze protokollieren. Kein Erfolg allein durch Lochfüllung.

### Revo Scan 6 – REA-Befund für die Rekonstruktion

Paket wie oben, REA 7.2.0, statisch. Import- und Exporttabellen von 28 ausgewählten PE-Dateien paarweise am gleichen Dateihash geprüft. `postprocess` → `RPAGlobalFusion` 17/17, → `RPAPointCloudProc` 10/10, → `RPAMeshRecon` 5/5, → `RPAMeshProc` 26/26, `RPAGlobalFusion` → `RPAPointCloudFuse` 52/52 importierte Namen im Ziel vorhanden. Das belegt Schnittstellen, **keine Aufrufreihenfolge oder voreingestellten Parameter**. Diagnosehinweise können auch ungenutzte Pfade betreffen. Nur Befunde, keine Herstellerimplementierung übernehmen.

**Was getrennt werden muss:**

1. Aufnahme hat Schnittstellen für eine aktualisierbare Vorschau, Undo/Redo, Frame-Attribute und Rückübertragung ungültiger Voxel auf Bildpunkte. Die Nachbearbeitung kann Projekt, Einzelbilder und Landmarken entgegennehmen. Die fertige Vorschau ist also nicht der einzig mögliche Ausgangspunkt. Ein nachträglicher Ausschluss muss auch beim Neuaufbau gelten; in Open3DScan Masken statt destruktiver Löschung verwenden.
2. Die globale Fusion kennt Posenoptimierung und Ausschluss ungeeigneter Frames. Für Linienlaser gibt es Hinweise auf gruppenweise Normalenbestimmung und Überspringen unbrauchbarer Daten. Keine Evidenz, dass jede Aufnahme die Posenoptimierung durchläuft. Pro Schritt Eingangs-, Ausschluss- und Ausgangszahlen sichern.
3. **TSDF:** volumetrischer Pfad mit Gewichten, optionaler Normalenrichtung und CPU-Ausweichpfad. **Fit:** eigener Punkt-Distanzfeld-Pfad mit Hinweisen auf robuste lokale Normalenschätzung, zylindrischen oder kugelförmigen Einflussbereich mit Richtungstest, Gewichtung, Begrenzung der Reichweite und optionaler räumlicher Abtastung. **Surfel:** oberflächenorientierter Pfad mit RGBD-Verarbeitung und eigenem Dünnwandparameter, von der Nachbearbeitung erreichbar. Nicht von RGBD auf Raptor-Laser schließen. Diese drei Familien sind keine nachgewiesene Dreierfolge. Auch Fit verwendet ein Raster; die Existenz eines Abtastschalters beweist keine gleichmäßige Ausgabe.
4. Separat: Ausrichtung und Zusammenführung von Punktwolken, Erkennung versus Ausführung/Abbruch der Überlappungsbereinigung, Isolation, lokale Flächenanpassung und Ausdünnung. Krümmungsabhängige Ausdünnung wird von der globalen Fusion importiert. Eine Detailverstärkung ist auch für **Netzgeometrie** eingebunden; das ist kein Nachweis zur UI-Funktion Fusionsoptimierung.
5. Schnellverarbeitung hat Einstiegspunkte bei Scan, Wolke und Netz. Bei deaktivierter Textur kann sie am Netz enden. Qualitätsvernetzung wird in einer Diagnose ausdrücklich mit Poisson verbunden. Daneben existiert lokale Triangulation mit Nachbarschaft, Orientierung und Kantenlängenfilter. Schnellvernetzung nennt eine Optimierungsstufe; die exakte Zuordnung zur lokalen Triangulation bleibt offen. Entartete und doppelte Flächen, ungültige Kanten, kleine Komponenten und Löcher haben eigene Prüf-/Reparaturschnittstellen. Kein Beleg für obligatorische Reparatur.

**Versuchsplan für Open3DScan, keine behaupteten Revo-Defaults:**

- A: Unveränderte Vorschau gegen B: Neuaufbau aus denselben zugelassenen Frames. Posen, Masken und Raster zuerst festhalten. Dann nur Posenoptimierung variieren. Nach Wenden jeweils eigene Bodenmaske und Werkstückregistrierung; Drehtellermarker nicht als gemeinsame Werkstückkorrespondenzen behandeln.
- C: Bei gleicher Eingabe Stützung längs des Sehstrahls gegen lokal normalengerichtete Stützung testen. Für Laserlinien keine Ebene aus einer einzelnen geraden Linie ableiten: nicht kollineare Nachbarn aus weiteren Ansichten fordern, instabile Schätzungen markieren. Gegenflächen getrennt prüfen. Dünnwandtest mit zwei echten Seiten sowie Einzelblech aus schrägen Ansichten; fehlende und doppelte Schichten zählen.
- D: Erst danach auf unveränderter Fläche die reine Vorschauabtastung variieren. Bei gleicher Punktzahl Rasterbindung, Nachbarabstände und Detailabdeckung messen. Das Produktionsnetz und Masken müssen dabei identisch bleiben. Eine reine Anzeigeänderung darf nicht als Geometrieverbesserung zählen.
- E: Aus identischer orientierter Wolke lokale Triangulation und Poisson vergleichen, zunächst ohne Reparatur. Pro Stufe Durchbrüche, unerwünschte Brücken, offene und überbelegte Kanten, Abdeckung sowie Abweichung zurückgehaltener Messungen prüfen. Erst danach selektiver Lochschluss. Null Randkanten allein genügen nicht.
- Revo-A/B weiter blockiert: natives Projekt mit Frames nötig. Auf Kopien Schnell/Qualität × dünnwandig an/aus soweit verfügbar; tatsächliche Diagnosen, Laufzeit, Punktwolke vor/nach Optimierung und beide Netzmodi getrennt erfassen. Gleiche UI-Bezeichnung ist kein Beweis für gleiche interne Verfahren.

## 2. Welche Kachel bei uns was setzt

`crates/scan-app/src/panels/presets.rs:64–149`, `scan-api/src/types.rs:365`. Werte sind angeforderte Einstellungen, keine garantierte Geometrie. Die vier Material-/Basiskacheln behalten den Aufnahmemodus. Die zwei Bauteilkacheln verwenden ein Blaulaserrezept. Alle sechs starten mit Classic.

| Kachel | Belichtung | Live / Netzwunsch | Vorschlag für den ersten Vergleich, nicht automatisch ausgeführt |
|---|---|---|---|
| Standard | Auto | 0,50 / 0,50 | 0,50 gegen 0,25 auf derselben Zeitfolge |
| Scanspray matt/weiß | 1.400 µs | 0,30 / 0,30 | Erst Sättigung prüfen, dann 0,30 gegen 0,15 |
| Dunkel/schwarz | 2.800 µs | 0,50 / 0,50 | Fehlende Linien von dünner Datenlage unterscheiden; 0,50 als Kontrolle |
| Glänzend/metallisch | 1.200 µs | 0,40 / 0,40 | Mehrfachreflexe in unabhängigen Blickrichtungen prüfen, 0,40 gegen 0,20 |
| Großes Autoteil | Auto | 1,00 / 0,50 | Gesamtteil 0,50, dichter erfasste Kanten separat 0,25 prüfen |
| Präzisionsteil · Drehteller | Auto | 0,20 / 0,10 | Je Lage 0,15 gegen 0,10, erst bei stabiler Deckung zusätzlich 0,075 und 0,05 |

**Die Lücke:** `panels/scan.rs:365` setzt eine Netzpräferenz. `panels/edit/fusion.rs:25,295` hat einen eigenen Wert (initial 0,25; Band zwei Zellen; Mindeststützung eins). Die Kachel 0,10 bewirkt nicht automatisch 0,10 in der Offline-Fusion. `scan-backend/src/ops/mesh.rs:615–718` kann ein vorhandenes Feld direkt lesen; nachträgliches Ändern der Netzpräferenz macht dessen Raster nicht feiner. `FuseAndMesh` aus orientierten Punkten ist ein anderer Pfad als Zeitfolgen-Replay. Bei importierten Wolken auch den normalen Mindestwert 0,20 im entsprechenden Fallback beachten.

### Tatsächliche Datenwege (Pfade relativ zu crates/scan-backend/src)

1. Live-Feld zur Orientierung; für die endgültige Einzellage Zeitfolge und Datenstand sichern. Archivierte Weltpunkte und Strahlen sind nicht automatisch Stereo-Rohbilder. Ist nur das Feld vorhanden, dieses direkt nutzen und fehlendes Replay melden.
2. `ops/fusion.rs:144–355`: einzelne Zeitfolge prüfen, ggf. Posen optimieren, Messungen mit Strahlen integrieren, Oberfläche nach Unterstützung extrahieren, Bearbeitungen übertragen. Optimierung nur für geeignete Laserfolgen mit Posen und 2–64 Schritten, nicht für den hier geprüften langen Scan. `live/history.rs:453`: Zuordnung zur alten Geometrie kann gelöschte Bereiche ausschließen. Vollständige Stützung vor optionaler Ausdünnung der Ausgabe bewahren. Weniger sichtbare Punkte bedeuten nicht automatisch weniger Detail im Netz.
3. `ops/align.rs:326–531`, `ops/sources.rs:174–251`, `scan-slam/src/tsdf/composite.rs`: transformierte Quellen mit Masken und Identitäten erhalten. Mehrere Felder auf gemeinsamem Raster auswerten, Abstände in mm gewichten. Kleinste Quellzellweite ist nicht die Messgenauigkeit aller Quellen. Keine Addition fertiger Dreiecksschalen, keine gemeinsame Wiederholung aller Frames.
4. `ops/fusion.rs:591`, `ops/mesh.rs:698–718`: beim gespeicherten Einzel-Fusionspfad Surface Nets und vollständige Dreiecksstützung beachten. Eine fehlende Ecke kann mehrere Dreiecke entfernen. Gewünschte und effektive Methode getrennt melden. Nur-Hauptfläche verwirft Komponenten bereits vor Reparatur.
5. `ops/mesh_safety.rs:117–252`: adaptive Reparatur mit Rücknahme, ggf. Lückenfüllung, dann Reduktion, Normalen und Abweichung. Solid ist separater Abschluss. Für die Messbasis Füllen explizit aus, nicht Profilstandard; keine Reduktion, kein Solid. Netz-Ziele Metrologie, Balanced, Organic und Preview sind nicht die Fusionsmodi. Automatisches Schärfen im PartMesh-Rezept nicht voraussetzen.

## 3. Versuche und Entscheidung

### Kontrolliertes Relief – wie klein darf das Raster werden?

`scan-slam/examples/fusion_probe.rs`, orientierte Einzelwolke, Band drei Zellen, ideale Normalen. z = 0,05 sin(πx) + 0,007, Feld ±3, drei Verschiebungen gegenüber dem Raster. Im Inneren ±2 Sollpunkte alle 0,025 zum nächsten Dreieck messen. **Deckung** = Anteil mit Abstand ≤20 µm, keine Aussage über Wasserdichtheit. 108 Kombinationen einschließlich beider Extraktoren. Tabelle: Median der drei Lagen für Surface Nets in Prozent.

| Punktabstand | Raster 0,25 | 0,15 | 0,10 | 0,075 | 0,05 | 0,02 |
|---|---:|---:|---:|---:|---:|---:|
| 0,05 | 100 | 100 | 100 | 100 | 100 | 100 |
| 0,10 | 100 | 100 | 100 | 100 | 100 | 0 |
| 0,20 | 100 | 100 | 100 | 100 | 47,205 | 0 |

Bei 0,20 Eingang und 0,05 Raster ergeben **beide** Extraktoren je nach Verschiebung 42,236–48,1463 %. Wechsel des Extraktors allein behebt das nicht. Bei 0,10 Raster und 0,20 Eingang beträgt die mediane geschätzte Amplitude 50,285 µm (Sinus-/Kosinusfit der nächsten Oberflächenpunkte), Soll 50 µm. Keine Übertragung auf reale Scannergenauigkeit: weder Rauschen noch Drift, kein Strahl-Replay. Kein universeller Faktor zwischen Voxel und Punktabstand.

### Reales Projekt: eine bearbeitete Lage, 3.854 Aufnahmen

`connectivity_tests.rs:39–242`, getrennte Ausgaben, Original nur gelesen. 156.206 bearbeitete Punkte. Komponenten über gemeinsame Kanten, nicht bloß gemeinsame Ecken. Anteil nach Dreieckszahl, nicht Fläche. Gespeicherte Bestände und neuer Replay haben nicht zwingend dieselbe Maske; kein kausaler Versionsvergleich.

| Zustand vor Reparatur | Dreiecke | Komponenten | größte | Anteil |
|---|---:|---:|---:|---:|
| gespeichertes Feld 0,25 mit Maske | 354.892 | 38.553 | 8.906 | 2,51 % |
| gespeichertes Feld 0,50 mit Maske | 304.778 | 350 | 295.819 | 97,06 % |
| neu aus Zeitfolge 0,25 mit Bearbeitungsübertrag | 1.225.226 | 6.446 | 1.145.559 | 93,50 % |

Ohne Maskierung zählt das gespeicherte 0,25-Feld 5.901.096 Dreiecke, darunter 5.268.240 in der größten Komponente. Das enthält auch Fremdflächen. Die große Änderung beim Maskieren macht den Bearbeitungsübertrag zum eigenen Prüfpunkt; sie beweist nicht, dass alle entfernten Flächen zum Objekt gehören. Den alten feinen Bestand einfach auf „größte Fläche“ zu reduzieren würde fast alles verwerfen.

### W2 – kontrollierter Maskenvergleich am selben gespeicherten Feld

Keine erneute Integration und keine Reparatur: Quelle 1 (0,50) und Fusionsfeld 2 (0,25). Erst die gespeicherte Stützpunktmenge verwenden, dann nur diese durch den aktuellen Bearbeitungsübertrag von Quelle 1 ersetzen. Dasselbe Feld, dieselbe Pose und dasselbe Extraktionsrezept. Produktionsdaten bleiben unverändert. Im Gegensatz zum Replay oben wird auch die alte räumliche Vorselektion des Feldes nicht neu berechnet.

| Stützung | Dreiecke | Komponenten | größte | offene Randlänge mm | überbelegte Kanten |
|---|---:|---:|---:|---:|---:|
| gespeichert | 354.892 | 38.553 | 8.906 | 67.390,31 | 3.447 |
| neu aus Quelle übertragen | 1.225.230 | 6.446 | 1.145.563 | 46.584,14 | 17.787 |

Allein der Austausch der Stützung reicht aus, um die Fragmentierung stark zu reduzieren. Das beweist weder den historischen Auslöser noch die Richtigkeit sämtlicher wieder sichtbarer Flächen. Überbelegung steigt sogar relativ von 9,71 auf 14,52 Kanten je tausend Dreiecke. Den neuen Stand nicht ungeprüft über einen alten Zuschnitt speichern.

Für die neu übertragene Maske auf identischen Kanten-IDs **vor** dem Verschweißen: Von 222.766 verbleibenden offenen Kanten hatten 196.032 (88,0 %) schon vor der Maskierung genau ein Dreieck. 26.734 (12,0 %) hatten mindestens zwei und danach eines. Auch Schnitte am gewünschten Außenrand zählen dazu. Das sind Anteile an Kanten, nicht an Löchern oder Randlängen. Vor und nach Verschweißen wurden jeweils 17.787 überbelegte Kanten gezählt. Der nächste Vergleich muss deshalb bereits am unbeschnittenen Extrakt ansetzen: gleiche Innenregion, gleiche Zeitfolge, Bandbreite und Mindeststützung einzeln variieren, Abdeckung und überbelegte Kanten gemeinsam messen. Nicht aus dem besser verbundenen Ergebnis auf geschlossene Geometrie schließen.

Reproduktion mit derselben privaten Projektkopie und `SCAN_CONNECTIVITY_PROJECT`: `cargo test --offline --locked -p scan-backend --lib compare_saved_edit_transfer -- --ignored --nocapture`. Bestanden; der Test prüft Hauptflächenanteil und Randlängenverbesserung, nicht Druckfähigkeit.

**Unabhängige Topologieprüfung der bereits gespeicherten Endnetze** nach exaktem Zusammenlegen identischer XYZ-Positionen, ohne Toleranzschweißen. Offene Kante = ein angrenzendes Dreieck, überbelegt = mehr als zwei. Randzyklen sind zusammenhängende Randgruppen nur mit Grad zwei; sie umfassen auch Außenränder und Inseln, sind keine Lochzählung.

| gespeichertes Netz | Fläche mm² | offene Kanten | Randlänge mm | überbelegt | Randzyklen |
|---|---:|---:|---:|---:|---:|
| 0,25 | 6.491,33 | 316.913 | 67.250,04 | 3.447 | 10.756 |
| 0,50 nur Hauptfläche | 25.426,55 | 16.496 | 6.827,78 | 1.165 | 876 |

Das zweite Netz ist **eine** Komponente und trotzdem offen und nicht überall mannigfaltig. Ein grüner Konnektivitätstest ist kein Freigabekriterium für Druck oder Maßhaltigkeit.

**Registrierung vor dem Schnitt:** Frühere lokale Vergleichsreihe Forschung 04, derselbe Scan, nicht unabhängige Replikation: Marker plus Auflage statt unveränderter Zeitfolge reduziert bei Zehnerblöcken die mediane Abweichung von 0,1352 auf 0,0794 und p95 von 0,5641 auf 0,2533. Frontnahe Bereiche profitieren stärker als schräge. Neu vermessene Vergleichs-OBJs bei unverändertem altem Zuschnitt: offene Randlänge 8.977,08 → 9.241,98. Bessere interne Registrierung garantiert keine besseren Ränder. Auflage und Marker als Referenz behalten, nicht als Bauteil vernetzen; nach Korrektur Zuschnitt neu prüfen.

### W3 – Bandbreite und Zahl der Beobachtungen vor dem Schnitt

Realer Einzel-Scan wie W2. Drei feste Kugeln um Punkte der bearbeiteten Wolke, im unveränderten Fusionsraum. Radius für die Integration 14 mm, für die Messung 8 mm. Keine Löschmaske, Glättung oder Füllung. Gespeicherte Weltpunkte und Strahlen, zeitliche Reihenfolge und Ausdünnungszeitpunkte beibehalten, gleichförmige Gewichtung, Classic, Surface Nets. Fünf Durchläufe: jeden fünften Zehnerblock ab wechselndem Start zurückhalten, Uhr über leere Frames weiterführen. Posen nicht neu geschätzt. Pro Einstellung 24.257 zurückgehaltene Messpunkte insgesamt. Das prüft interne Konsistenz, keine unabhängige Maßhaltigkeit. Auch Fremdflächen innerhalb der Kugeln sind möglich.

Vollständiges Raster: Zellweiten 0,15 / 0,25 / 0,50 mm × Band 2 / 3 / 4 Zellen × mindestens 1 / 2 / 3 beobachtende Frames, keine garantierten unabhängigen Blickrichtungen. 27 Einstellungen, 135 Extraktionen, 405 regionale Auswertungen. R100/R250 = Anteil zurückgehaltener Punkte mit Abstand zum nächsten Dreieck bis 0,10/0,25 mm, nach Punktzahl gewichtet. Die letzte Spalte der CSV (P500) prüft in Gegenrichtung den flächengewichteten Anteil der Dreiecksschwerpunkte mit Messung innerhalb 0,5 mm. Kein symmetrischer F-Score. Kanten nach Mittelpunkt im Innenbereich auswählen, Inzidenz am vollständigen Extrakt zählen, keine künstliche Schnittkante. Änderungen relativ zur ersten Zeile über alle 15 Region-Durchlauf-Paare summiert, keine Aussage über das ganze Objekt.

| Zelle mm / Band / Minimum | R100 | R250 | Randlänge | Überbelegte Kanten |
|---|---:|---:|---:|---:|
| 0,25 / 2 / 1 | 49,55 % | 85,97 % | Basis | Basis |
| 0,25 / 3 / 1 | 51,15 % | 86,00 % | −63,5 % | −44,3 % |
| 0,25 / 4 / 1 | 51,59 % | 85,51 % | −85,1 % | −65,6 % |
| 0,25 / 4 / 2 | 50,89 % | 85,10 % | −76,9 % | −69,8 % |
| 0,50 / 3 / 2 | 46,21 % | 81,71 % | −93,4 % | −96,0 % |

Bei 0,25 / 3 / 1 gingen in allen 15 Paaren Randlänge und Überbelegung zurück. Dennoch verbesserte sich R100 nur in 9 Paaren. In Region 3 sank der Median von 47,205 auf 44,845 %. Bei 0,15 / 2 sinkt der Median von R250 über die 15 Paare von 83,167 % bei einer auf 43,089 % bei drei Beobachtungen. Ein härterer Filter kann nutzbare Fläche entfernen. Die fünf Teilungen überlappen im Training; keine unabhängigen Wiederholungen.

**Gegenprobe dünne Wände und Schlitze:** `cargo run --release --offline --locked -p scan-slam --example band_guard`. 126 synthetische Fälle: zwei gegenüberliegende Flächen mit entgegengesetzten Richtungen oder Ebene mit ausgespartem Streifen, Punktabstand 0,10, Voxel 0,25, drei Rasterlagen, sieben Breiten und drei Bänder. Maximaler innerer Vertexabstand zur näheren Soll-Ebene über die drei Lagen (mm), kein Wanddickenfehler:

| Wand mm | Band 2 | Band 3 | Band 4 |
|---|---:|---:|---:|
| 0,50 | 0,1044 | 0,3086 | 0,5363 |
| 0,75 | <0,0001 | 0,1372 | 0,3423 |
| 1,00 | <0,0001 | <0,0001 | 0,1451 |

Beim nominalen 0,50-Schlitz überquerten in jeder Lage und bei jedem Band Dreiecke die Mittellinie. Bei 0,75 in einer von drei Lagen je Band, ab 1,00 in keiner. Tatsächlicher Abstand der letzten Messreihen ist durch die Abtastung gerastert. Keine Aussage über beliebige reale Schlitze oder vollständige Erhaltung ihrer Breite.

**Entscheidung:** 0,25 / 3 / 1 als Vergleichskandidat für zusammenhängende Flächen dieses Scans, nicht als globaler Standard. Für bekannte dünne Wände schmaleres Band gegenprüfen, bei kritischen Schlitzen zusätzlich feineres Raster mit ausreichenden Beobachtungen testen. Nur bei bestandener Profil- und Öffnungsprüfung übernehmen. Keine automatische Schließung aufgrund kürzerer Randlänge. Der Versuch ist keine Herstellerparität.

Reproduktion: `SCAN_CONNECTIVITY_PROJECT` wie bei W2, `SCAN_ROI_OUTPUT` auf einen **noch nicht existierenden**, privaten Ordner setzen. `cargo test --offline --locked -p scan-backend --lib private_roi_sweep -- --ignored --nocapture`, dann `python tools/roi_metrics.py "$SCAN_ROI_OUTPUT" > metrics.csv`. Rohdateien bleiben privat. Auswertung mit ebenen Kontrollquadraten und 0,20-mm-Versatz geprüft; wiederholte Auswertung derselben Extrakte und erneuter synthetischer Lauf ergaben bytegleiche CSV-Dateien.

### W3b – gegenüberliegende Ansichten trennen oder zusammenhalten?

`cargo run --offline --locked --release -p scan-slam --example direction_guard` erzeugt 360 CSV-Zeilen. Zwei dichte synthetische Ansichten (0,10 mm Abstand, pro Sicht ±20 µm Versatz und sinusförmige Störung mit 10 µm Amplitude), Band 3, Stützung 1. Je vier Neigungen 0°, 30°, 50°, 65°, drei Rasterlagen, 121 senkrechte Innenproben. Erfolgreich nur bei richtiger Anzahl von Schnittpunkten **und** höchstens 50 µm Höhenfehler je Seite. Getrennte Felder separat schneiden, auch deckungsgleiche Doppelungen zählen. Kein Kantenschluss, keine Nahtprüfung.

| Geometrie, 0,25-mm-Zellen | gemeinsam | nur Winkel >120° trennt | geschätzte Ebenen entscheiden |
|---|---:|---:|---:|
| Einzelfläche, zwei Ansichten | 100 % | 75 % | 100 % |
| 0,50 mm, antiparallele Strahlen | 8,33 % | 100 % | 100 % |
| 0,75 mm, antiparallele Strahlen | 50 % | 100 % | 100 % |
| 1,00 mm, antiparallele Strahlen | 100 % | 100 % | 100 % |
| 0,50 mm, gleicher seitlicher Strahlanteil | 8,33 % | 58,33 % | 100 % |

Bei 0,125-mm-Zellen bestand bereits das gemeinsame Feld alle 7.260 Innenproben. Das ist eine Kontrolle an dichter, ebener Geometrie, kein Beleg für ein feineres globales Raster im realen Projekt. Die reine Winkelregel erzeugte bei beiden Zellweiten in allen 363 Einzelwandproben bei 65° Doppelungen. Verwerfen.

Versuchsregel: pro Ansicht lokale Ebene mit `fit_planar_patch` (Varianzverhältnis 0,01) schätzen. Nur bei annähernd parallelen Ebenen (Betrag des Skalarprodukts der Normalen >0,98), auf beiden Normalen entgegengesetzten Vorzeichen der Sichtprojektionen, deren Beträgen >0,3 und projiziertem Schwerpunktsabstand größer als eine Zelle trennen. Sonst gemeinsame Vergleichsvariante. Sicherheitsanforderung vor produktivem Einsatz: echte Überlappung in der Tangentialebene, unabhängige Bestätigung, Registrierungsunsicherheit unterhalb der Schichttrennung und Nahtprüfung. Nicht auf eine einzelne Laserlinie oder ungeprüfte Ecken anwenden.

**Anwendbarkeit im selben Einzel-Scan:** Bei allen 3.670.342 gespeicherten Strahlen betrug der maximale Winkel zur normierten mittleren Richtung 52,519°. Daraus folgt eine obere Schranke von 105,04° für jeden Paarwinkel, nicht dessen gemessenes Maximum. Die 120°-Regel könnte hier nie auslösen. Schräg stehende Wände können trotzdem von beiden Seiten sichtbar sein. Lokales Screening um 2.478 Anker, je ein bearbeiteter Quellpunkt am nächsten zum Zentrum jeder belegten 4-mm-Zelle. Pro Zeitblock mindestens zwölf Punkte aus drei Frames, mittlere Strahllänge nach Mittelung ≥0,95, mittlere PCA-Eigenvarianz ≥0,04 mm². Obige Ebenenregel, zusätzlich maximal 1,25 mm projizierter Abstand. Keine Einheitenzählung von Bauteilen: benachbarte Prüfbereiche überlappen.

| Radius / Block | mindestens zwei Fits | entgegengesetzte Projektionen bei parallelen Fits | davon dünne Kandidaten |
|---|---:|---:|---:|
| 3 mm / 20 Bilder | 2.328 | 0 | 0 |
| 3 mm / 50 Bilder | 2.263 | 0 | 0 |
| 4 mm / 20 Bilder | 2.390 | 71 | 1 |

Kein Kandidat ist über die Radien stabil. Die Schichttrennung ist daher **keine nachgewiesene Lösung der Löcher dieses Scans**. Für diesen Bestand zuerst ein gemeinsames Feld prüfen. Bei mehreren Lagen nach Bauteilregistrierung die Strahlen mitdrehen, dann lokal prüfen, bevor Felder miteinander verrechnet werden. Ohne Bestätigung keine zweite Wand erzeugen. Das Screening kann schmale, gekrümmte oder schlecht beobachtete Flächen übersehen.

Privat reproduzieren: `SCAN_CONNECTIVITY_PROJECT` wie W2, `SCAN_DIRECTION_OUTPUT` auf eine neue private Datei setzen, `cargo test --offline --locked -p scan-backend --lib private_direction_samples -- --ignored --nocapture`. Im Messpaket `python screen.py "$SCAN_DIRECTION_OUTPUT" anchors.npy` mit den 156.206 XYZ-Positionen von Quellknoten 1 als unverändertes float32-N×3-Array in Fusionskoordinaten. `check_screen.py` kontrolliert Einzel- und Doppelwand. Private Inputs nicht verteilen.

### W3c – Gewichte vor dem Schnitt isolieren

Gleiche Lage und Prüfregionen wie W3. Die fünf Dateien mit zurückgehaltenen Messungen stimmen byteweise überein. Bei 0,25 mm alle vier Kombinationen von Dichtebegrenzung und robuster Gewichtung (Huber, δ = 0,5 × Zellweite) mit Band 2/3/4 und Minimum 1/2/3 vergleichen. 540 eindeutige regionale Ergebnisse einschließlich der W3-Kontrolle. Keine Maskenübertragung, kein Schließen, keine erneute Registrierung, keine unabhängige CAD-Referenz.

Band 3, Minimum 1, je 24.257 Messpunkte. p95 ist das gemeinsame Abstandsquantil, kein Mittel regionaler Quantile. Kanten und Randlängen summiert über 15 Ausschnitte inkl. Wiederholungen, **nicht** Umfang oder Lochzahl am gesamten Teil.

| Gewichtung | R100 | R250 | p95 mm | Rand mm | Überbelegt |
|---|---:|---:|---:|---:|---:|
| Gleichmäßig | 51,15 % | 86,00 % | 0,3764 | 2812 | 1330 |
| Nur Dichte begrenzt | 50,26 % | 85,69 % | 0,3764 | 2925 | 1440 |
| Nur robust | 44,34 % | 81,82 % | 0,4076 | 5168 | 2110 |
| Beides | 44,00 % | 81,25 % | 0,4196 | 5279 | 2246 |

Über alle neun Band/Minimum-Kombinationen sank R100 bei nur robuster Gewichtung in 135/135 Paaren gegenüber gleichmäßig (Median −8,345 Prozentpunkte), bei beiden Optionen ebenfalls in 135/135. Dichtebegrenzung allein: 128 schlechter, 4 gleich, 3 besser. Bei Band 3 / Minimum 1 verlängert nur robust die offenen Ränder in Summe um 83,8 % und erhöht die Zahl überbelegter Kanten um 58,6 %. Kein Nachweis, dass einzelne Ausreißer besser oder schlechter erkannt werden. Die Nahabdeckung kann auch bei unerwünschten Doppelflächen steigen; W2 und W3b bleiben Pflicht.

Entscheidung für diese Lage: als Ausgangspunkt 0,25 mm / Band 3 / Minimum 1 ohne beide Optionen. Bei anhaltenden Rändern Band 4 als getrennte Variante gegen dieselben dünnen Wände prüfen, nicht automatisch übernehmen. Erst danach den Schnitt übertragen und die Ränder erneut messen. Für andere Objekte und Ultra keine allgemeingültige Voreinstellung ableiten.

Reproduktion: W3 mit nicht gesetztem `SCAN_ROI_WEIGHTING` und nochmals mit `SCAN_ROI_WEIGHTING=1` in einem anderen neuen `SCAN_ROI_OUTPUT` ausführen (`private_roi_sweep`, nur Kopie der passenden Eingabe). Im Workspace `PYTHONPATH=tools python vergleich.py BASIS GEWICHTET AUSGABE` aus dem Messpaket, Ausgabeordner vorher anlegen. Modusbits in w3c.csv: zuerst Dichtebegrenzung, dann robust. Die Kurve ist ausschließlich Messpunkt → Dreieck gegen zurückgehaltene Daten, keine Herstellerparität.

### W3d – Entstehen die offenen Ränder beim Zuschnitt?

W3, 0,25 mm, Minimum 1, gleichmäßig, Band 2/3/4. Auf den unveränderten W3-Vertices die Produktionsfunktion `transfer_edits` mit der vollständigen Originaloberfläche (0,50 mm) und der aktuellen Stützung der Quelle 1 aufrufen. Nur Dreiecke mit drei erhaltenen Vertices behalten. Auf identischen Indexpaaren **vor** Verschweißen auswerten. Kein neuer Integrationsausschnitt, keine nachträgliche Glättung. Innenbereiche wie W3, fünf Teilungen, je Band 15 Paare. Dies isoliert die heutige Übertragungsregel, rekonstruiert weder die alte Maske noch den gesamten Produktionslauf.

| Band | Rand vorher mm | davon noch offen mm | neu offen mm | Rand danach mm | überbelegt danach | R100 danach | R250 danach |
|---|---:|---:|---:|---:|---:|---:|---:|
| 2 | 7714,55 | 7558,52 | 66,06 | 7624,58 | 2364 | 51,17 % | 88,50 % |
| 3 | 2812,08 | 2678,26 | 28,03 | 2706,28 | 1311 | 52,88 % | 88,81 % |
| 4 | 1151,03 | 1018,07 | 29,20 | 1047,27 | 811 | 53,33 % | 88,30 % |

Summen über die wiederholten Ausschnitte; keine Lochzahlen. Eine offene Kante hat genau eine inzidente Fläche, eine neu offene zuvor mindestens zwei. Bei Band 3 waren 98,96 % der verbleibenden Randlänge bereits vor dem Übertrag offen. Alle neu offenen Kanten hier entstanden durch fehlende Zuordnung des dritten Vertex innerhalb 0,50 mm, nicht durch einen als gelöscht erkannten nächsten Besitzer. **Diese Innenbereiche testen gerade keine absichtliche Schnittgrenze.** Die globale W2-Beobachtung und der historische Verlust bleiben davon unberührt.

Für diesen Vorher-Nachher-Vergleich wurden auch die zurückgehaltenen Punkte mit derselben Regel klassifiziert: 23.452 mit erhaltenem Besitzer, 805 ohne Besitzer, null mit gelöschtem Besitzer. Nur die 23.452 jeweils vor und nach dem Schnitt vergleichen, nicht mit W3c gleichsetzen. Die Besitzer wurden aus der gesamten Ursprungsaufnahme bestimmt, daher keine unabhängige Validierung. Bei Band 3 lagen vorher 12.403 und hinterher 12.402 innerhalb 0,10 mm; bei 0,25 mm beide Male 20.828. Bei Band 4 gegenüber 3 sank in Region 3 R250 von 84,26 auf 83,19 %, in Region 2 stieg die Überbelegung von 29 auf 56. Band 4 deshalb nur als Vergleichsvariante, nicht blind als Standard.

Kontrolle nach der Maske: Komponenten über gemeinsame Kanten im gesamten lokalen Extrakt bilden. Bei Band 3 senkt Verwerfen von Gruppen unter 12 Dreiecken die Randlänge auf 2630,36 mm, lässt alle 1311 Überbelegungen bestehen und senkt R250 auf 88,74 %. Behält man je Kugel allein die Komponente mit den meisten Dreiecksschwerpunkten darin, sinkt der Rand auf 1632,35 mm, aber R250 auf 73,00 %. Das ist ein absichtlicher Stresstest, **nicht** der Studio-Hauptflächenbefehl (global, 80-%-Schranke) und nicht der Insel-Filter vor der Maske. Verbindungen außerhalb des Integrationsausschnitts sind unbekannt. Die beiden Auswertungen stimmen in allen 45 unbereinigten Fällen bei R100/R250, Randlänge und Überbelegung überein.

Reproduktion: `SCAN_CONNECTIVITY_PROJECT` und `SCAN_ROI_OUTPUT` wie W3 (vorhandene unveränderte Standardausgabe), `SCAN_MASK_OUTPUT` auf neuen privaten Unterordner setzen. `cargo test --offline --locked -p scan-backend --lib private_mask_attribution -- --ignored --nocapture`. Im Messpaket je `PYTHONPATH=tools python mask.py "$SCAN_ROI_OUTPUT" "$SCAN_MASK_OUTPUT"` und entsprechend `parts.py`, CSV auf stdout. Masken und Geometrie privat halten. Nächste Trennung: fehlende gültige Nachbarzellen gegenüber mehrdeutigen Vorzeichenwechseln vor der Flächenbildung; gegen dünne Wände und Durchgänge absichern.

### W3e – Lücken im Feld oder falsche Verbindung?

W3, 0,25 mm, gleichmäßig, Minimum 1, ohne Maske, Verschweißen, Komponentenauswahl oder Reparatur. Band 2/3/4, fünf Teilungen, drei Innenbereiche. Zweiter Durchgang ohne periodische Entfernung alter schwach gestützter Voxel, alle anderen Einstellungen gleich. Die 45 Standardextrakte (inkl. Minimum 2/3) und fünf Referenzdateien sind bytegleich mit W3. Die folgenden Werte gelten nur für Minimum 1. In allen 30 Volumenvergleichen ergaben Surface Nets und Dual Contouring andere Vertexpositionen, aber exakt gleiche Dreiecksindizes. Ein Wechsel kann Kantenlagen und Randlängen verändern, aber allein keine offenen Indexkanten beseitigen. Das ist ein Test beider Extraktoren in `scan-slam`, keine zusätzliche UI-Option für Fusionsmodelle.

**Prüfprinzip.** `crates/scan-slam/src/tsdf.rs`: `extract_chunk_dual_cells` verlangt alle acht Ecken gestützt und beide Vorzeichen. `extract_mesh_opts` erzeugt zu einem Vorzeichenwechsel eine Fläche, wenn alle vier anliegenden Zellen Vertices liefern. Zwei benachbarte Dualzellen teilen ein Gitterquadrat. Normalerweise gibt es auf dessen Umfang zwei Wechsel, bei alternierenden Vorzeichen vier. Für jeden Wechsel prüft `topology.py` die sechs zusätzlich benötigten Gitterwerte. Es zählt daraus die erwarteten inzidenten Flächen und prüft Gleichheit mit den tatsächlichen Dreiecken; Triangulationsdiagonalen separat auf Grad zwei prüfen. Es werden nur vorhandene Kanten geprüft, keine vollständig fehlenden Flächen erkannt. Über beide Läufe 1.048.053 geprüfte Achskanten in den Innenregionen einschließlich Wiederholungen. Offene Länge und Überbelegungen in allen 45 Standardregionen mit W3 abgeglichen.

| Band | Offene Kanten | davon zwei Wechsel | dabei genau ein fehlender Wert | vier Wechsel und Grad 3 | vier Wechsel und Grad 4 |
|---|---:|---:|---:|---:|---:|
| 2 | 36.606 | 36.509 | 16.973 | 1.247 | 1.140 |
| 3 | 14.058 | 14.039 | 7.412 | 336 | 994 |
| 4 | 5.790 | 5.781 | 3.124 | 79 | 743 |

Bei Band 3 fehlen für 14.039 der 14.058 offenen Kanten ein oder mehrere Werte mit positivem Gewicht im Anschlussbereich; kein Fall dieser Gruppe scheitert ausschließlich an zu schwachen vorhandenen Werten. Die restlichen 19 sind mehrdeutige Quadrate mit nur einem ausgegebenen Anschluss. Alle 1.330 überbelegten Kanten liegen an Quadraten mit vier Wechseln. Es handelt sich nicht um 1.330 Löcher. Keine Abweichung zwischen rechnerisch erwarteter und erzeugter Inzidenz. Das belegt die Wirkung der aktuellen Verbindungsregel, nicht die physische Ursache der Vorzeichen oder das Fehlen realer Messstrahlen.

**Gegenprobe ohne Ausdünnen alter schwacher Voxel.** Band 3: Randlänge 2812,08 → 2747,31 mm (−2,30 %), Überbelegungen 1330 → 1357 (+2,03 %). Die 7.412 Fälle mit genau einem fehlenden Wert betreffen 2.035 Gitterstellen (pro Teilung und Region dedupliziert). Ohne Bereinigung sind nur 277 davon gestützt, zugeordnet zu 1.042 der 7.412 Kanten. Das sind keine nachgewiesenen Schließungen. Im Standardlauf haben nur 17 der 2.035 Stellen sechs gestützte direkte Nachbarn. Keine pauschale Interpolation: eine einzelne fehlende Probe pro Anschluss ist meist kein isoliertes Loch im Feld.

**Entscheidung:** Bereinigung vorerst beibehalten, nicht einfach den Extraktor wechseln. Zwei getrennte Versuche: (1) messungsgestützte Erweiterung quer zum Strahl bei unverändert schmalem Tiefenband, Sollspalte und Doppelwände als Negativkontrollen; (2) mehrdeutige Quadrate konsistent in getrennte Oberflächen auflösen, dabei auch nichtmannigfaltige Vertex-Fächer, neue Öffnungen und Selbstschnitte prüfen. Keine Verbesserung aus dem bloßen Zerschneiden einer Kante ableiten.

Reproduktion auf privater Kopie mit `SCAN_CONNECTIVITY_PROJECT` wie W3, `SCAN_ROI_WEIGHTING` und `SCAN_ROI_KEEP_STALE` zunächst nicht gesetzt. `SCAN_ROI_TOPOLOGY=1 SCAN_ROI_OUTPUT="$A" cargo test --offline --locked -p scan-backend --lib private_roi_sweep -- --ignored --nocapture`. Mit zusätzlichem `SCAN_ROI_KEEP_STALE=1` und neuem Ausgabeordner `$B` wiederholen. A und B vorher nicht anlegen. Im Paket `PYTHONPATH=tools python topology.py "$A"`, ebenso B, anschließend `PYTHONPATH=tools python paired.py "$A" "$B"`. CSV auf stdout, Python-Assertions eingeschaltet lassen. Snapshots und Geometrie privat halten.

### W3f – Breiterer Einflussbereich ist kein allgemeiner Lochfilter

Gleiche W3-Teilungen, 0,25 mm, 1 Beobachtung, unveränderte Sehstrahlen. 7 Varianten × 3 Bänder × 5 Teilungen × 3 Regionen. Bei Band 3 senkt eine Verbreiterung quer zum Strahl von 1,25 auf 2 Zellen die Randlängensumme von 2747 auf 2252 mm, aber R100 fällt von 51,07 auf 45,87 %, überbelegte Kanten steigen von 1357 auf 2441. Erweiterte Varianten vergrößern auch den Suchbereich. Mit zusätzlichem Nachweis eines Nachbarn in passender Richtung im selben Frame: 2675 mm, 50,89 %, 1313. In 21 synthetischen Schlitzfällen je Band überbrücken Basis, breit und nachbargeprüft bei Band 3 in 4, 9 bzw. 6 Fällen den Spalt. Keine pauschale Verbreiterung.

### W3g – Lokale Normalen, Vernetzung und Darstellung separat geprüft

Eigene Offline-Verfahren, kein Revo-Lauf. 3854 Frames, 79.237 Messpunkte in drei Kugeln Radius 14 mm. Je fünften Zehnerblock zurückhalten, fünf Teilungen. 24.257 Testpunkte im Innenradius 8 mm. Keine Masken oder neue Registrierung. 15 Strahl-Extrakte bytegleich zu W3. R100/R250: Prozent Testpunkte mit Dreiecksabstand ≤0,10/0,25 mm. P500: flächengewichteter Anteil der Dreiecksschwerpunkte mit Testmessung ≤0,50 mm. Randlänge, überbelegte Kanten und Fläche über 15 Innenbereiche summiert, nicht am Gesamtmodell. Die Trainingsmengen überlappen; Messnähe ist keine Maßhaltigkeit.

| Verfahren | R100 % | R250 % | P500 % | Rand mm | >2 | mm² |
|---|---:|---:|---:|---:|---:|---:|
| Strahl 2 | 49.89 | 86.54 | 91.60 | 7641.5 | 2632 | 3291.6 |
| Strahl 3 | 51.07 | 86.06 | 91.29 | 2747.3 | 1357 | 3635.0 |
| Strahl 4 | 51.50 | 85.44 | 91.13 | 1187.7 | 820 | 3694.5 |
| Normalen 2 | 53.33 | 88.21 | 91.53 | 3129.5 | 1332 | 3574.7 |
| Normalen 3 | 50.19 | 85.97 | 90.85 | 2579.9 | 1315 | 3686.6 |
| Normalen 4 | 48.78 | 84.90 | 89.83 | 2540.3 | 1331 | 3785.3 |
| Poisson 7 | 57.83 | 88.32 | 70.74 | 0.0 | 0 | 5017.2 |
| Poisson 9 | 62.09 | 91.71 | 72.89 | 0.0 | 0 | 5065.7 |
| Ball Pivoting | 77.96 | 97.23 | 91.83 | 26409.7 | 0 | 7069.3 |
| Poisson 9 / 0,25 | 61.57 | 91.52 | 91.14 | 5126.1 | 0 | 3747.6 |
| Poisson 9 / 0,50 | 62.06 | 91.64 | 87.95 | 855.5 | 0 | 4165.9 |
| Poisson 9 / 0,75 | 62.09 | 91.69 | 84.69 | 707.3 | 0 | 4346.8 |
| Poisson 9 / 1,00 | 62.09 | 91.70 | 82.00 | 565.5 | 0 | 4499.0 |

- Strahl vs. Normalen: identische Feldintegration, Raster 0,25 mm, Band in Zellen, gleiche zeitliche Bereinigung. Robuste lokale PCA aus bis zu 32 Nachbarn der Trainingsmenge, nach Sehstrahl orientiert, bei instabiler Schätzung Rückfall auf Strahl. 78,12 % mit PCA. Bei Band 2 steigt R100 in 14/15 Paaren gegenüber Strahl 2; 59,05 % weniger Randlänge und 49,39 % weniger überbelegte Kanten. Nicht auf Band 4 übertragbar. Bei Band 2 steigt die Rasterbindung von 13,65 auf 22,93 %. Kein Dünnwandnachweis.
- Alternative Netzpfade direkt auf denselben orientierten Trainingspunkten je Kugel, **nicht** nach der TSDF: Screened Poisson Tiefe 7/9 und Ball Pivoting Radius 0,45 mm. Letzteres passt gut zu Punkten, hat aber extrem viel Rand und Fläche. Poisson 9 im zweiten Bereich nur 33,9 % P500; geschlossene Flächen können durch den lokalen Ausschnitt entstehen. Abschneiden nach Schwerpunktabstand zur nächsten Trainingsmessung (mm nach Schrägstrich) erhöht dort P500 bei 0,50 auf 70,42 %, bei 0,25 auf 86,48 %, öffnet jedoch Ränder. Schwellen explorativ am selben Objekt gewählt. Keine automatische Maßfreigabe.
- Getrennter Anzeigetest auf Strahl 3: flächengewichtete Zufallspunkte auf Dreiecken, Mindestabstand, Seed 42. Je Methode 91.011 Punkte über 15 Fälle bei paarweise gleicher Anzahl. Anteil auf mindestens zwei Rasterachsen (±0,001 mm) 22,826 → 0,010 %, Nachbarn unter 0,025 mm 3,947 → 0 %. Median der fallweisen 95%-Abstände unabhängiger Flächenproben zur Anzeige 0,146 → 0,137 mm. Alle neuen Punkte unter 0,000001 mm Dreiecksabstand. Kein Verschieben der Messungen, keine Netzreparatur. Euklidischer Mindestabstand kann dünne Gegenseiten verdrängen; zeitliche Stabilität, Klickzuordnung und Echtzeitbudget vor Integration prüfen.

Entscheidung: Anzeige separat testen, Normalen/Band 2 als Qualitätskandidat weiterführen. Poisson nur als Vergleich mit markierter ungestützter Fläche. Noch offen: getrennte Flächenschichten, echte Schlitze, unabhängiges zweites Bauteil, kompletter Mehrseitenlauf.

#### Integration: lokale Normalen im Offline-Replay

`FusionRequest.local_normals` schaltet nur beim Neuaufbau aus mindestens zwei Journalframes die Richtung der Distanzmessung um. Der ursprüngliche Sehstrahl bleibt für die Blickrichtungsstatistik erhalten. Der räumliche Index verwendet nur den aktiven Pfad nach Posekorrektur und nach der groben Bereichsauswahl. Der exakte Zuschnitt wird wie bisher nach der Extraktion übertragen: Messungen im Randbereich können die Schätzung noch beeinflussen. Bei unzureichender Stützung, nur einer Aufnahme oder linienförmiger Nachbarschaft bleibt pro Punkt der Sehstrahl erhalten. Der Index darf höchstens ein Fünftel des ermittelten Speicherbudgets an Samples aufnehmen; bei Überschreitung bricht die Vorschau ab, ohne das Raster zu vergröbern. Vor der Extraktion wird der Index freigegeben.

Gegenprüfung des Rust-Kerns auf W3g: je fünf Teilungen bei drei Bandbreiten, 15/15 binäre Geometrieextrakte identisch mit der PCA-Referenz des Versuchs. Das prüft Integration und Extraktion auf den Testausschnitten, nicht die Qualität eines kompletten Modells. Die Poisson- und Ball-Pivoting-Läufe sind weiterhin Laborvergleiche, keine Bestandteile dieses Profils.

## 4. Empfohlener Ablauf für ein gewendetes Präzisionsteil

1. Pro starrer Lage eigene Zeitfolge, Referenzkarte und unveränderte Messungen sichern. Live nur für Tracking und Sichtkontrolle. Kritische Kanten möglichst frontal und aus zusätzlichen Richtungen beobachten. Nicht mehrere Drehungen derselben schwachen Ansicht mit unabhängiger Abdeckung verwechseln.
2. Drift innerhalb der Lage an zurückgehaltenen Messungen prüfen. Falls korrigiert, Punkte und Strahlen konsistent transformieren. Tisch/Auflage zunächst nur maskieren, Korrektur nicht mit dem Sollteil erzwingen. Keine irreversible Bereinigung der einzigen Quelle.
3. Je Lage zunächst ein vergleichsweise vollständiges Feld berechnen. Dieselbe Zeitfolge unabhängig feiner wiederholen, nicht die Vorschau umrastern. Vor und nach Übertragung der Maske dieselben Detailfelder prüfen. Kein pauschales Entfernen kleiner Inseln. Bei Ausfall auf gröbere Stufe zurückgehen oder weitere Sicht erfassen.
4. Lage B relativ zu A am **Teil** ausrichten. Dreh­tellermarker verfolgen den Teller, nach dem Wenden nicht die neue Pose des Teils. Nur unverändert am Bauteil sitzende Marker als gemeinsame Korrespondenzen verwenden. Sonst asymmetrische Merkmale, mindestens drei verteilte nicht kollineare Paare und unabhängige Kontrollstellen. Symmetrische Fehlstellung und doppelte Wand in Schnitten ausschließen.
5. Transformierte Felder mit eindeutigen Quellen zusammenführen, gemeinsame Oberfläche einmal extrahieren. Keine zwei fertigen Hüllen verkleben. Ein gemeinsames Replay aller korrigierten Messungen ist ein separater Versuch gegen diese Basis, nicht bereits nachgewiesen besser.
6. Messnetz ohne Füllung und Reduktion ausgeben. Gegen unabhängige Beobachtungen, Sollöffnungen und Schnitte prüfen. Druckkopie separat reparieren, Ergänzungen markieren, danach ggf. reduzieren und erneut prüfen. Farbe zuletzt. Ein fehlender Abschnitt ist kein Beweis für eine zu schließende Öffnung.

## 5. Abnahme und reproduzierbare Folgeversuche

- **W1 Quellen:** Kachel → Live → Fusion → Mesh → erneut öffnen. Je Stufe gewünschten und wirksamen Wert, Methode, Quellen-ID, Revision, Pose, Maske, Filter, Band, Unterstützung und Fallback protokollieren. Kein stilles 0,25 statt gewählter 0,10. Ausdünnen der Anzeige darf das vollständige Messnetz nicht ändern.
- **W2 Reihenfolge:** identische Frames, feste Kontrollregionen. Paare: alter vs. neu projizierter Schnitt nach Posekorrektur; ausgewertete Oberfläche vor/nach Maske; alle vs. größte Komponente. Je Paar nur einen Faktor ändern. Fläche, Deckung, Abweichung, Randlänge und Zahl überbelegter Kanten gemeinsam ausweisen.
- **W3 Detail:** definierte Nut, Bohrung, parallele dünne Wände und Relief je in drei Rasterlagen. Positivkontrolle dichte Messung, Negativkontrolle absichtlich unterabgetastet. Stege dürfen nicht verschwinden, Spalte nicht überbrückt werden. Pro Bereich gegen zurückgehaltene Daten F(τ) in beide Richtungen gemäß Vergleichsprotokoll, zusätzlich Profilhöhe und Kantenlage gegen Soll. Keine Optimierung nur auf Punktzahl.
- **W4 Umlegen:** zwei echte Lagen mit gemeinsamer Detailregion erforderlich. Nur überlappende Felder vs. gemeinsames Replay vergleichen; zusätzliche identische Quell-ID darf Gewicht nicht verdoppeln. Unabhängige Prüfpunkte, Nahtquerschnitt und getrennte Referenzrollen zwingend. Für dieses Einzelprojekt real nicht geprüft.
- **W5 Freigabe:** zuerst korrekte Topologie der Sollmerkmale und ausreichende Deckung je Region, dann kleinste Profilfehler; bei Gleichstand gröberes und günstigeres Raster. Toleranzen vorab aus Bauteilanforderung, nicht nach Bestresultat wählen. Druckkopie nur bei null offenen und überbelegten Kanten, konsistenter Orientierung, gültigen Vertex-Nachbarschaften, ohne Selbstschnitt und mit erhaltenen Durchgängen freigeben. Messnetz darf bewusst offen bleiben.
- **W6 Original:** dasselbe Vorfusionsprojekt je Version mehrfach frisch öffnen; Standard/Fast bei identischem Abstand, dann Ultra bei gleichem und kleinerem Abstand, Markerentfernung und Rauschen einzeln variieren. Erst Einzellagen, dann Alignment, dann Netz ohne Schließen, dann Reparaturkopie. Fehlende Exporte oder gesperrte Modi separat erfassen. Derzeit blockiert, keine Prozentzahl für Herstellerparität.

### Reproduktion

Backend-Kontrolle: `cargo test --offline --locked -p scan-backend --lib -- source_workflow_tests connectivity_tests fusion_tests --test-threads=2` → 61 bestanden, 5 ignoriert, 266 ausgefiltert. Private Läufe separat mit `SCAN_CONNECTIVITY_PROJECT` auf einer Kopie des passenden Projekts und `SCAN_CONNECTIVITY_OUTPUT` in einem neuen leeren Ordner: `cargo test --offline --locked -p scan-backend --lib connectivity_tests::private -- --ignored --nocapture --test-threads=1`. Einstellungen: Band 2 × Zellweite, Stützung 1, Filter, Ausdünnung, Optimierung, Robust und Balance aus; Surface Nets, Dreiecke, Balanced mit Kante 0,8, keine Vereinfachung, nur Hauptfläche, keine Lückenfüllung, kein Solid. Der Test misst Nähe zu Vertices, nicht Wasserdichtheit.

Messpaket: `cargo build --release -p scan-slam --example fusion_probe`, aus dem Workspace `python /pfad/relief.py` (CSV auf stdout) und `python /pfad/audit.py datei.obj`. Benötigt `tools/fusion_curve.py`, NumPy 2.5.5, SciPy 1.18.1, libigl 2.6.3 in der geprüften Umgebung. Keine privaten Geometriedaten im Paket.

## Sources

[1] https://wiki.creality.com/en/3d-scanner/crealityscan/alignment
[2] https://wiki.creality.com/en/3d-scanner/crealityscan/pointcloud-fusion
[3] https://wiki.creality.com/en/3d-scanner/crealityscan/ultra-detail
[4] https://wiki.creality.com/en/3d-scanner/cr-scan-raptor/tutorial
[5] https://wiki.creality.com/en/3d-scanner/crealityscan/raptor-series-scan-cases
