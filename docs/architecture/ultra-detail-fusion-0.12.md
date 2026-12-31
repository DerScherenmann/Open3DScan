# 0.12 – Blaulaser: Standard, Schnellfusion und Ultra-Detail getrennt bewerten

**PR-Entwurf · Recherche und Messprotokoll, keine Änderung der Scanpipeline.**
Analystennotiz, nicht als Implementierungsvorlage weitergeben. Separate Übergabe:
[Clean-Room-Vertrag](fusion-contract-0.12.md) und [beidseitige Kurven und Testmatrix](fusion-validation-0.12.md).
Studio-Basis `72d2db3b3e1a1bcdfc5cb02c26703080bc17c410`. Keine Geräteaktivierung.

## Entscheidung

Die Wahl des Fusionsverfahrens, die zulässige Rasterweite, das lokale Nachscannen und die
Platzierung der Netzpunkte sind vier verschiedene Entscheidungen. Ein kleineres Raster kann
bei gleicher Eingabe sogar fast die ganze Fläche verlieren. Weder ein neuer Schieberegler noch
ein Wechsel des Vernetzers allein ist ein Detailmodus.

## Was die Referenz belegt

- **Herstellerangabe:** Bei Blaulaser getrennte Live- und Fusionsauflösung. Standard priorisiert
  Vollständigkeit; Fast soll schneller sein und Kanten präziser abbilden. Bei lokalem Detail wird
  ein ausgewählter Bereich erneut gemessen. Feinere Fusion kann fehlende Beobachtungen nicht ersetzen.[1]
- **Herstellerangabe:** Ultra-Detail senkt die auswählbare Untergrenze für Blaulaser. Es gilt
  die strengere Grenze aus verfügbarem RAM und maximaler Seitenlänge der ursprünglichen
  Aufnahme, nicht des nachträglich beschnittenen Objekts. Beispiel des Herstellers: 180 mm,
  32 GB, Minimum 0,06 mm. 0,02 mm ist ein möglicher Einstellwert, keine Genauigkeitszusage.[4]
- **Lokale statische Prüfung, CrealityScan 4.3.3:** REA 7.2.0, IL2CPP-Metadaten und native
  Exporttabelle, ergänzend Diagnosebegriffe der Scanbibliothek. Getrennte Schnittstellen für
  Echtzeitnetz, Auswahl eines Detailbereichs, Super Detail, Optimierung zum Netz und spätere
  Vernetzung. Der Blaulaser-Dialog führt schnelle Fusion, Super-Detail-Synchronisation und
  Voxelgrenzen zusammen. Eine native Diagnose lehnt Super Detail bei schneller Optimierung ab.
  Das spricht für eine Einschränkung, ist aber kein beobachteter UI-Ablauf. Der exakte Grenzwert
  für Fast und die Zuordnung aller UI-Begriffe sind nicht zur Laufzeit verifiziert.
- **Keine Zuordnung behaupten:** Hinweise auf TSDF, Marching Cubes, inkrementelles Poisson,
  gewichtete Normalen und lokale Netzkorrekturen belegen keine konkrete Zuordnung zu Standard,
  Fast, NIR oder dem älteren Windows-Export. Keine proprietären Implementierungen übernommen.

## Kontrollversuch mit einer exportierten Oberfläche

Private Windows-Referenz mit älterer Firmware, kein Rohscan. Die ASC enthält 1.191.598
Positionen mit Normalen. Alle liegen innerhalb von 0,000702 mm zum jeweils nächsten eindeutigen
STL-Eckpunkt. Keine Bijektion behauptet: 1.191.584 unterschiedliche Treffer. Der Test misst
**erneute Rekonstruktion einer bereits verarbeiteten Oberfläche**, nicht die Genauigkeit des
Scanners, keinen A/B-Test der Herstellerverfahren und keine Produktions-Laserfusion.

Reproduktion: ASC-Reihenfolge beibehalten, nullbasierte Zeilen 0, 397199, 794398 als Zentren.
Jeweils alle Punkte bis Radius 6 mm in Dateireihenfolge, Originalkoordinaten, keine Rotation.
Pro Rasterweite ein frisches `TsdfVolume`, `integrate_oriented_cloud` einmal mit ASC-Normalen,
ohne Farbe, Band 3 Voxel. `extract_mesh_opts` mit Standardwerten und je einer `SurfaceMethod`.
Keine Reparatur, keine Glättung. Innenbereich: Dreiecksschwerpunkte mit Abstand <4 mm zum
Zentrum. Für 10.227 Referenzdreiecke Minimalabstand vom Schwerpunkt zum jeweiligen gesamten
Testnetz per libigl, gewichtet mit der Referenzdreiecksfläche. Fehlendes Netz zählt als verfehlt.
Anteil mit Abstand ≤0,05 mm über alle drei Ausschnitte; keine exakte Flächendeckung und keine
beidseitige Abweichung. Zusätzliche falsche Flächen können diesen Test bestehen.

| Raster mm | Surface Nets | Dual Contouring | Dreiecke innen SN / DC | offene Kanten SN | Randlänge SN (mm) | Zyklen / entfernt SN |
|---:|---:|---:|---:|---:|---:|---:|
| 0.250 | 98.225% | 98.171% | 6215 / 6211 | 109 | 23.04 | 0 / 0 |
| 0.150 | 99.528% | 99.471% | 17172 / 17172 | 223 | 27.42 | 2 / 1 |
| 0.100 | 99.290% | 99.290% | 38964 / 38948 | 422 | 34.81 | 4 / 3 |
| 0.075 | 89.469% | 89.653% | 59709 / 59702 | 1778 | 110.01 | 19 / 17 |
| 0.050 | 83.331% | 83.349% | 123011 / 122993 | 2775 | 115.45 | 30 / 26 |
| 0.020 | 0.000% | 0.000% | 6 / 6 | 12 | 0.15 | 3 / 3 |

### Warum das kein geschlossenes Netz ist

Kanten mit genau einem anliegenden Dreieck nach exakter Positionszusammenführung zählen,
beide Endpunkte innerhalb von 4 mm; Inzidenz vor Ausschnittbegrenzung bestimmen. Original:
117 offene Kanten, 21,53 mm Randlänge. Zyklen sind vollständig innen liegende zusammenhängende
Randgruppen mit Grad zwei an jedem Randpunkt; „entfernt“ bedeutet jeder Randpunkt über 0,5 mm
von den lokalen STL-Randsegmenten entfernt (Umgebung 5 mm). Das Original hat hier keinen
solchen vollständigen Zyklus; Dual Contouring hat dieselben Zykluszahlen wie Surface Nets.
Zyklen können Löcher **oder** Inselränder sein. Null Zyklen beweisen keine Geschlossenheit.
Bei 0,02 mm ist die Randlänge nur kurz, weil kaum Geometrie übrig bleibt. Bei 0,10 mm zeigen
beide Methoden trotz hoher Trefferquote zusätzliche offene Ränder. Keine Variante als wasserdicht
oder maßhaltig abnehmen. Die Referenz selbst ist kein zertifizierter Volumenkörper.

### Eingrenzung im eigenen Code

`crates/scan-slam/src/tsdf/cloud_support.rs:21–90` sucht für orientierte Importe höchstens vier
Voxel weit. Bei 0,02 mm sind das 0,08 mm; 93,30 % des gesamten ASC haben nicht einmal einen
anderen Punkt in diesem Radius. Ohne drei geeignete Nachbarn bleibt der kleine Grundradius.
Die Schutzregel verhindert unbelegte Brücken zwischen Flächen. Nicht global aufweiten.
`crates/scan-slam/src/tsdf.rs:964–988` unterscheidet orientierte Punkte von Strahlen. Diese
Diagnose darf nicht auf den Live-Laser übertragen werden. Der frühere Projektvergleich mit
unterschiedlichen Hauptkörperfiltern isoliert die Rasterweite ebenfalls nicht.

## Vorgeschlagener Umfang der nächsten Implementierung

1. **Standard:** Referenzpfad mit gespeicherten Beobachtungen. Vorab lokale Stützung in zwei
   Richtungen, unterschiedliche Frames, Qualität und Speicherbedarf für die gewünschte Auflösung
   prüfen. Unzureichende Bereiche markieren, gröbere Alternative anbieten, nie still wechseln.
2. **Schnell:** Vergleich mit direkter Extraktion aus dem vorhandenen Volumen bei gleichem Raster.
   Als eigenen Ansatz messen, nicht als Kopie eines Herstellerverfahrens bezeichnen. Ohne zusätzliche
   Messungen keine höhere Auflösung versprechen. Keine Ultra-Option für einen reinen Extraktionspfad.
3. **Ultra-Detail:** Option der erneuten Berechnung, nicht nachträgliches Unterteilen des Meshes.
   Lokal nur bei ausreichender Dichte verfeinern. Übergang zum groben Raster auf offene Kanten prüfen.
   Bei geeigneten Laseraufzeichnungen `UniformRay`, `UniformSurface` und robuste Gewichtung mit
   validiertem Messmodell getrennt vergleichen (`crates/scan-backend/src/ops/derived_fusion/laser.rs:205`).
   Keine Messunsicherheit erfinden. Lokales Nachscannen separat halten.
4. **Abnahme:** Geschlossene Referenzkörper mit bekannten Nuten, Bohrungen und dünnen Wänden;
   zusätzlich offene Flächen und reale Wiederholungen. Gleiche Frames, Filter und Ausschnitte,
   mehrere Rasterursprünge. Vor jeder Reparatur Randlängen, Zyklen, Inseln, Nichtmannigfaltigkeit,
   Selbstschnitte, beidseitige Abstände und Merkmalsmaße erfassen. Bei geschlossenem Sollkörper
   keine freien Kanten, keine unerwünschten Brücken, konsistente Orientierung und gültiges Volumen.
   Im offenen Scan fehlende Messungen benennen. Ergänzte Flächen getrennt ausweisen, nie als
   gemessen bewerten. Weder Dreieckszahl noch einseitige Nähe zum Soll reichen zur Freigabe.

## Nicht enthalten

Keine neuen Aufnahmefunktionen, keine Änderung der Standardwerte, keine automatische Lochfüllung,
keine Freigabe eines neuen Builds. Keine privaten Geometriedaten, Binärdateien oder Rohprotokolle.

## Nachtrag: reproduzierbarer Detailbenchmark für 0.12

REA 7.2.0 erneut offline: `inspect-il2cpp-metadata` findet `IsSuperDetailSupported`,
`SyncSuperDetailForCurrentFusionMode` und `EnsureVoxelMinMax`. `inspect-native-exports`
trennt `obscan_scan_config_super_detail` von der Detailbereichsauswahl. Native Diagnosen
schließen Speckle und schnelle Optimierung aus. Keine Laufzeitspur, keine Bestätigung der
internen Mathematik oder eines besonderen 10-Bit-Aufnahmemodus. Der folgende Test misst
ausschließlich unsere eigene V2-Fusion, keine Herstellerleistung.

`cargo run --release --locked --offline -p scan-slam --example detail_benchmark`
liefert CSV auf stdout. Synthetische horizontale Flächen mit 0,12 mm tiefer Nut, ohne
Seitenwandmessungen, ideale Normalen, ein Blick von oben. Pro Breite und Abtastung gleiche
Eingabe; nur das X-Raster relativ zum Objekt verschoben (0, ¼, ½, ¾ Zelle). SDF-Band
0,12 mm konstant. 1000 vertikale Prüfstrahlen je Lauf, oberster Treffer, fehlende Treffer
zählen als Fehlschlag. RMS nur über Treffer. Zeit einschließlich Volumenaufbau und
Extraktion, ohne Auswertung. Kein Glätten, keine Reparatur, keine Änderung der Defaults.

Auszug: 0,16 mm breite Nut, 0,04 mm Punktabstand. Summen über vier Phasen, Medianzeit.

| Raster / Radius mm | Treffer / 4000 | innerhalb ±0,02 mm | davon Nutboden / 320 | ms |
|---|---:|---:|---:|---:|
| 0,10 / 0,12 | 4000 | 3360 | 0 | 3,12 |
| 0,05 / 0,06 | 3980 | 3724 | 198 | 8,12 |
| 0,05 / 0,08 | 4000 | 3672 | 160 | 8,96 |
| 0,02 / 0,06 | 4000 | 3720 | 180 | 92,36 |
| 0,02 / 0,12 | 4000 | 3420 | 0 | 237,04 |

Der tangentiale Radius bestimmt, welche Nachbarbeobachtungen ein Voxel gemeinsam beeinflussen.
Breite Stützung kann den Nutboden verfälschen; zu enge lässt bei grober Abtastung Lücken.
Bei 0,12 mm Abtastung ergeben beide Nutbreiten dieselben Eingangshöhen: Punkte bei ±0,06 mm
liegen innen, bei ±0,18 mm außen. Selbst ein perfekter Bodentreffer identifiziert dann nicht
die Breite. Keine automatische Presetwahl daraus ableiten. Vor Freigabe mit gehaltenen
Bauteilansichten, gemessenen Kantenpositionen und unabhängiger Referenz wiederholen.

## Experimenteller Offline-Replay auf einer stationären Messung

`cargo run --release --locked --offline -p scan-cli --example ultra_detail -- --ultra INPUT.raptor-derv --roi-mm -51.5 -41.5 -65.5 4 --voxel-um 80 --radius-mm 0.20 --budget-mib 512 NEW.obj`

Nur für die hier getestete Aufnahme `capture-267353-13183172936` passende Weltkoordinaten.
253242 registrierte Punkte, 221,277 mm längste Seite vor ROI. Die eigene konservative
T13-Regel ergibt 80 µm Minimum, nicht die bestätigte Herstellergrenze. 4712 Beobachtungen
in 589 Frames, 4617 Normalen gleich der Blickrichtung. V2, Band 0,24 mm, Surface Nets.
Keine neue RAW-Auswertung, kein Multi-View-Nachweis. Ohne Glättung oder Randreparatur.

| Radius mm | Dreiecke | Komponenten über gemeinsame OBJ-Indizes | freie Kanten inkl. ROI |
|---:|---:|---:|---:|
| 0,12 | 78 | 8 | 96 |
| 0,16 | 238 | 8 | 148 |
| 0,20 | 392 | 8 | 182 |
| 0,24 | 526 | 9 | 220 |

Wiederholte Beobachtung der gleichen Streifen ist keine flächige Abtastung. Kein Radius
lieferte hier eine einzige zusammenhängende Fläche. Keine automatische Radiuswahl.

## Analystennachtrag: Wo der Ultra-Schalter wirkt (4.3.3, Raptor Gen 1)

Statisch, nicht am laufenden Herstellerprogramm. REA 7.2.0 mit passender GameAssembly
und IL2CPP-Metadaten sowie nativer Exporttabelle; separat PE-Importauflösung, RTTI und
Aufrufstellen geprüft. Keine fremden Implementierungen, Adresslisten oder Projektinhalte
als Bestandteil des Produkts. Diese Befunde dienen zur Auswahl von Gegenproben, nicht als
Implementierungsvertrag.

* **Dialog:** Die Synchronisierung im Blaulaser-Ein-Klick-Dialog verwendet in einem
  unterstützten Zweig den Gegenwert der Fast-Auswahl. Bei Änderung geht sie über den
  Scancontroller und das Zielobjekt an den nativen Super-Detail-Einstieg, aktualisiert
  anschließend Scandaten und Standardkonfiguration. Der manuelle Optimierungsdialog hat
  einen separaten Schaltweg. Der Regler übernimmt ein gültiges positives Intervall aus
  den Scandaten; der untersuchte Ersatzbereich ist 0,10–2,00. Kein Nachweis, dass beide
  Dialoge unter allen Umständen dieselben Werte anzeigen.
* **Profil:** Geräteeintrag 2bc5:06a8 gehört zum kleinsten der drei gefundenen
  Laser-Rasterprofile (0,02 gegenüber 0,05 und 0,10). Der Laserzweig übernimmt den
  Schalter, berechnet Grenzen und Vorgabewerte neu und versucht die externe Konfiguration
  zu speichern. Der Specklezweig lehnt die Operation ab. Kein direkter Kamera-,
  Belichtungs- oder Subpixelwechsel im untersuchten Schaltpfad.
* **Speicher:** Der native Helfer liefert freien UND gesamten physischen Speicher.
  Für die hier betrachtete Verzweigung wird der Gesamtwert in GiB mit 15 verglichen;
  unterhalb davon bleibt bei kleinen Objekten die Grenze 0,10. Das ist nicht die
  öffentliche Angabe zum verfügbaren Speicher. Weitere UI-, Speicher- und Betriebsartprüfungen
  können strenger sein. Die eigene Sicherheitsprüfung des verfügbaren Arbeitsspeichers
  bleibt unabhängig davon notwendig.
* **Größe:** Der größte von drei Achsenabständen geht in die Berechnung ein. In den
  dynamischen Abschnitten wird über den aufgelösten `floor`-Import in 0,01er-Stufen
  abgerundet. Sondermodi und eine zusätzliche optionale Untergrenze können danach die
  Auswahl einschränken. Der vorausgewählte Wert wird getrennt begrenzt. Deshalb nicht
  Mindestwert, Vorgabe und tatsächlich angewendeten Wert gleichsetzen.
* **Start der Optimierung:** Separater nativer Einstieg prüft Fast-Kompatibilität,
  Rasterintervall, Vertrauensparameter und Ausgabeformat vor der Arbeitsübergabe.
  Fast mit aktivem Super Detail oder unter 0,10 wird dort abgewiesen. Die Kontrolle
  prüft außerdem mindestens 100 Einträge einer als Scanpunkte diagnostizierten Sammlung
  sowie je nach Modus mindestens 20 oder 60 Frames. Das ist **kein Markerlimit**.
  Kein Nachweis einer besonderen TSDF-Gewichtung, eines zweiten Vernetzers oder
  unveränderter Geometrie bei gleicher Weite: das Flag wird auch in Konfigurationsblöcken
  weitergereicht. Ein einzelner direkter Getter-Aufrufer schließt weitere Nutzer nicht aus.

### Gegenproben statt Gleichheitsbehauptung

Rechnerische Prognosen für den allgemeinen nativen Zweig ohne Zusatzgrenzen, ausreichender
Gesamtspeicher, angenommene Umrechnung der Box von Metern in mm. Keine abgelesenen UI-Werte.

| Seite mm | Standard mm | Ultra mm |
|---:|---:|---:|
| 80 | 0,10 | 0,02 |
| 160 | 0,10 | 0,04 |
| 180 | 0,10 | 0,05 |
| 240 | 0,10 | 0,07 |
| 400 | 0,10 | 0,10 |
| 630 | 0,16 | 0,14 |
| 760 | 0,22 | 0,18 |

Insbesondere 180 mm widerspricht dem veröffentlichten Beispiel 0,06 und dem eigenen
T13-Entwurf. Nicht auf Verdacht ändern. Prüfen: exakte Box vor Beschnitt, UI-Schritt,
RAM frei/gesamt, Sonderprofil, Grenzwerte knapp links/rechts der Stufen. Zuerst zweimal
Standard zur Messung der Eigenstreuung, dann Ultra bei gleichem Raster, erst danach ein
feineres Raster. Für alle Vergleiche gleiche Posen, Einstellungen und Messungen.

**Lokale Referenzlücke:** Im geprüften Projektordner zwei OBP-Projekte und eine
Scan-Datenbank. Auf temporären Kopien inklusive WAL ergab die SQLite-Konsistenzprüfung
keinen Fehler, aber nur zehn Konfigurations-/Metadateneinträge im Scan, keine Framefolge.
Damit kein A/B-Export aus der Originalanwendung möglich. Weder ein STL noch ein
Open3DScan-Replay ersetzt diese Referenz. Siehe `fusion-validation-0.12.md`, Abschnitt D.

## Fusionspfad und Rundlauf (30.12.2026)

Statische Beobachtung der lokalen 4.3.3, keine Laufzeitbestätigung: Die
Geschwindigkeitsauswahl verzweigt bei Vorbereitung und Netzerzeugung zwischen
Standard und Schnell, mit gemeinsamem Zwischenschritt. Im Markerpfad existiert
eine bedingte globale Posenoptimierung mit Prüfung auf 60 Frames, gültige Posen
und Überspringen der Optimierung. Im Standardpfad sind Dichte, Raster, eine
Füllroutine mit Punkt- und Normalenlisten, Netzbeschnitt und Inselverarbeitung
nachvollziehbar. Der kopierte Super-Detail-Konfigurationsblock allein beweist
weder einen dritten Algorithmus noch eine bestimmte Gewichtung. Aufrufbedingungen
in tieferen Routinen, Normalenschätzung, Gewichte und Detailtreue bleiben offen.
Keine Herstellerroutine oder Binärdaten in der Implementierung.

Raptor Gen 1, Stativ, manuelle Drehung, Direkttransport PROFILE, 1920×1200:
3001 Paare, je 49,986 Hz Hostrate ohne IR-Sequenzverlust, 5976 HID/IMU-Sätze.
RGB fehlt: Gesamtintegrität **FAIL / INCOMPLETE**. 2995 Derived-Sätze, sechs
Sequenzlücken (fehlende IDs 3 und 16–20), sieben ohne Pose. 2988 registrierte
Frames mit 1415428 Beobachtungen. Größter Zeitabstand der Posen 140077 µs.
Die auf die dominante Achse projizierte, entfaltete relative Rotation beträgt
rund 530°; kein Drehgeber und kein Nachweis vollständiger Bauteilabdeckung.

Reproduktion: `cargo run --release --locked -p scan-cli --example ultra_detail -- --ultra INPUT.raptor-derv --whole --voxel-um 100 --radius-mm 0.25 --budget-mib 35000 NEW.obj --omit-zero-area`.
Gleiches Archiv, feste Posen, keine ROI, 406,854 mm größte Achsausdehnung,
740252 Richtungen gleich Sichtstrahl. Die Speicherprüfung trennt Blockspeicher
und Vernetzung; bei knapper Schätzung zählt sie vor der Vernetzung die echten
Vorzeichenwechselzellen mit einem Blockpuffer. Bei 100 µm stimmen die 6706717
gezählten Zellen mit der Vertexanzahl überein, Spitzen-RSS 7567048704 Bytes.
Ohne explizite Exportoption führen flächenlose Dreiecke zum Abbruch. Mit Option
bleiben sämtliche Vertices und alle Dreiecke positiver Fläche erhalten.

| Raster µm | Radius mm | Nullflächen ausgelassen | exportierte Dreiecke | Komponenten | offene Kanten | Kanten mit >2 Flächen |
|---:|---:|---:|---:|---:|---:|---:|
|100|0,25|58|10401516|95460|2536978|115706|
|150|0,25|21|3353365|51882|852069|25507|
|200|0,25|5|1629661|13440|329465|11581|
|500|0,25|0|192238|1026|40643|2201|
|200|0,50|12|4843804|37692|1180864|76474|

Komponenten über gemeinsame Vertexindizes ohne isolierte Einzelvertices;
Kanten ungerichtet. Den Radius zu verdoppeln liefert mehr Fläche, aber auch
mehr nichtmannigfaltige Kanten. Kein automatischer Wechsel. Die Szene ist
fragmentiert; weder Wasserdichtigkeit noch Übereinstimmung mit einem Original-
Ultra-Export oder einer unabhängigen Maßreferenz ist nachgewiesen.

## Studio und unabhängige Exportkontrolle

Studio → Fusion → Ultra Detail ist ein auswählbares V2-Rezept für mehrere
Laser+-Messframes, auch bei Bearbeitung und Neuaufbau. Kein NIR oder Import.
Backend-Budgetregel 2 prüft bei Gesamtfusion die Vernetzung separat, bei Bedarf
mit abbrechbarer Zellzählung unter denselben Extraktionsoptionen. Der CLI-Test
ist kein GUI-End-to-End-Test: Er liest Derived statt Projektjournal und fordert
Gewicht ≥1, Studio bei Ultra positives Gewicht und die gewählte Frame-Stützung.

`tools/ultra_reference.py` und `tools/ultra_reference.rs` vergleichen drei
Ausschnitte eines älteren Rascal-ASC/STL-Exports auf Basis der gespeicherten
Normalen ohne erfundene Kameraposen. Flächengewichtete Dreiecksschwerpunkte,
Toleranz 0,05 mm, Richtung STL → V2 / V2 → STL. Bei 0,02 mm Raster und 0,16 mm
Radius: 98,472 / 98,886 %, P95 0,0320 / 0,0155 mm. 226,04 mm freie Randlänge
statt 21,53 mm im Referenzausschnitt. Der gröbere Importpfad bei 0,10 mm erreicht
99,290 / 99,289 %. Das feinere Raster ist kein genereller Qualitätsgewinn.
Die historischen Ausschnitte sind weder der aktuelle Rundlauf noch ein Vergleich
zweier Ultra-Modi auf identischen Rohdaten.

## Scanspray 328277: Tischneigung vor der Fusion

`python -B tools/scanspray_level.py REGISTRATION.json INPUT.raptor-derv NEW.json --trial-dir NEW_DIR`
verwendet die feste Registrierung von `scanspray_compare.py`. Pro Frame Ebene
aus |Z| < 0,45 mm im Radius 115 mm, drei Anpassungen mit Residuenfenster
0,15 mm, abschließender Fit. Mindestens 40 Punkte und kleinere horizontale
Hauptvarianz >225 mm². Für jeden Ziel-Frame nur Nachbarn der anderen
Sequenzparität ±1,3,5,7,9, Median der Ebenenkoeffizienten, mindestens drei
Nachbarn. 2.968 von 2.988 Ebenen gültig, fünf Zielposen unverändert.
Keine Sollmaße für die Korrektur. Keine unabhängigen Zeitserien.

Wie oben bei 100 µm mit zusätzlichem `--table-trial=NEW_DIR/level-0.5.txt`
bzw. `level-1.0.txt` nach `--omit-zero-area`. Nur vollständiger CLI-Replay.
Die Datei bindet kleine starre Weltkorrekturen an Aufnahmehash und jede
registrierte Sequenz. Strahlen und Punkte werden gemeinsam transformiert,
ursprüngliche Ausdehnung bleibt für die Rastergrenze maßgeblich. Kein
nachträgliches Richten einzelner Flächen. OBJ enthält den Hash der Korrekturen.

| Anteil | Breite Median mm | Spannweite mm | Trend mm/100 mm | UltraFine → Balken ≤0,1 mm | zurück |
|---|---:|---:|---:|---:|---:|
| 0 |24,810|0,193|−0,110|68,97 %|79,77 %|
| 0,5 |24,815|0,147|−0,067|68,43 %|79,73 %|
| 1 |24,776|0,178|−0,020|58,47 %|65,28 %|

Zwölf Abschnitte im Netz, keine ISO-Parallelitätsmessung. Vor Fusion nur elf
beidseits gestützte Abschnitte. P95 zur jeweils angepassten Oberseite vor
Fusion 0,193 / 0,136 / 0,144 mm, umgekehrte Korrektur 0,389 mm. Der geringere
Breitentrend ist kein Beweis für einen Trackingfehler. Auch Tischform, Kalibrierung
und Blickwinkel können die geschätzte Neigung verändern. Referenz ist eine
andere Aufnahme, keine Maßverkörperung. Keine Standardaktivierung.

## Scanspray: Bohrungsprofil in CrealityScan 4.3.5

Die zehn Windows-Exporte gegen dieselben zwei lokalen Bezugsebenen aus
`model.ply` schneiden (Ring 3–6 mm, Z 50–51,2 mm, `fit` wie in
`scanspray_features.py`). Dreiecke mit Vorzeichenwechsel bei der jeweiligen
Tiefe schneiden, Segmentmitten mit Schritt ≤0,005 mm, Radius <2,8 mm,
`ring` mit mindestens 24/36 Sektoren. Keine Durchmesservorgabe. Abstände
hier in XY, kein Zylinderachsenfit. Fehlende Fits nicht als Null zählen.

| Tiefe mm | Standard1 links/rechts mm | UltraFine links/rechts mm | UltraFine Abstand mm |
|---|---|---|---:|
|0,10|4,78 / 4,56|4,72 / 4,47|142,012|
|0,40|3,99 / 3,83|3,99 / 3,84|141,918|
|0,75|3,67 / –|3,82 / 3,48|141,835|
|1,00|3,57 / –|3,77 / –|–|

Maximale absolute Differenz der gemeinsam auswertbaren Durchmesser zu
Standard1: Wiederholung 0,000755 mm, UltraSame 0,000791 mm, UltraFine
0,202961 mm. Die Nachkommastellen beschreiben numerische Unterschiede,
nicht Messgenauigkeit. Keep, Keep30, Zero und Remove30 bleiben jeweils
unter 0,001 mm Differenz, Max und KeepMax ohne auswertbaren Schnitt.
Rechts bei 0,75 mm liefert UltraFine 25 statt 16 Sektoren. Ein größerer
auswertbarer Tiefenbereich ist keine Bestätigung der Zylinderform. Diese
Referenz trennt Raster- von Schalterwirkung, nicht Messung von Fusion.

## Scanspray: Durchmesser vor und nach regionaler Fusion

Sechs registrierte Aufnahmen, je zwei getrennte 10-mm-Kugeln um die
zurücktransformierten Positionen (−50,3; 2,4; 50) und (91,6; −2,4; 50).
`ultra_detail --ultra INPUT --roi-mm X Y Z 10 --voxel-um 160 --radius-mm R --budget-mib 2048 NEW.obj --omit-zero-area`.
Kein zweiter Durchgang. Originalausdehnung bleibt maßgeblich. Feste lokale
Oberseite je Bohrung aus den ursprünglichen registrierten Punkten, nicht je
Netz neu bestimmt. `scanspray_features.py` Kreisfit in denselben Tiefenbändern
auf Messpunkten bzw. Netzvertices, keine Vorgabe des Sollradius.

0,50–0,80 mm Tiefe: 1484718-89077301087, 1540681-91907639119,
1951663-121506169873, 2141426-128847859360 und 2212369-132750071593.
328277-15849066524 getrennt: rechts zu wenig Ausgangssektoren.

| R mm | kleiner als vor Fusion | Median ΔØ mm | mittlerer absoluter Unterschied mm |
|---|---:|---:|---:|
|0,16|9/10|−0,041|0,066|
|0,20|10/10|−0,061|0,072|
|0,25|10/10|−0,066|0,088|
|0,32|10/10|−0,118|0,148|

Das ist ein Unterschied zwischen zwei Abtastungen, keine isolierte TSDF-
Fehlergröße. Keine pauschale Durchmesserkorrektur ableiten.

### Bohrungseintritt im selben Einzelbild vor Fusion

`python -B tools/scanspray_pairs.py Scanvergleich.json CAPTURE_DIR 34 35 41 46 49`
liest registrierte Derived-v3-Punkte. Je Bohrung gemeinsames freies Zentrum
aus 0,5–0,8 mm Tiefe. Differenz der Radien Eintritt (0,1–0,2 mm) minus
Wand (0,5–0,8 mm), nur im selben Frame und nahe im Umfangswinkel.
Median aller zulässigen Paare je Frame und Bohrung, danach gepoolter Median.

| Winkellimit | Eintritt weiter außen / auswertbar | Δr mm |
|---|---:|---:|
| 5° |43/43|0,301|
| 10° |98/99|0,274|
| 20° |215/224|0,261|
| 10°, lokale Höhe |100/101|0,250|

Lokale Höhe zieht je Frame den medianen Höhenversatz von mindestens fünf
Deckflächenpunkten im Ring 3–6 mm ab. Dadurch andere Paarmenge. Bei 10°
links in Archiv 46 keine Paare. Weder unabhängige Stichproben noch
identifizierte Laserlinien. Pose, gemeinsames Zentrum und Tiefenfenster
beeinflussen die Auswahl. Der Effekt braucht keine Fusion; Δr ist kein
Verrundungsradius. Ohne optische Gegenprobe keine eindeutige Ursache.

### Kontrolle mit Dreiecksschnitten statt Vertex-Fit

R = 0,25 mm, Raster 0,16 mm. Schnitte parallel zur lokalen Oberseite bei
0,55 / 0,65 / 0,75 mm, Segmentmitten mit maximal 0,005 mm Schritt, Kreisfit
wie oben. Je Öffnung Median aller drei gültigen Durchmesser gegen den Fit
der Punkte im Tiefenband. Mittlerer Betrag der Differenz, keine absolute
Genauigkeit. Sektoren zählen belegte Winkelintervalle aller 30 Schnitte,
auch bei fehlgeschlagenem Fit; keine Aussage über geschlossene Konturen.

| CLI-Option nach --omit-zero-area | gültige Öffnungen | mittlere absolute Differenz mm | Sektoren / 1080 |
|---|---:|---:|---:|
| Standard, 3 Voxel |10|0,0872|989|
| --dual-contouring |10|0,0853|988|
| --diverse-normals |10|0,0806|988|
| --stripe-fallback |10|0,0858|989|
| --band-voxels=1.5 |9|0,0317|963|
| --band-voxels=2 |10|0,0537|980|
| --band-voxels=4 |10|0,1178|999|

Explizit 3 Voxel und Standard: alle 12 OBJ-Dateien inklusive 328277
bytegleich. Der Bandversuch ändert die Reichweite in Normalenrichtung,
nicht den Tangentialradius. Zwei Voxel verbessern hier die Maßübertragung
bei geringerer Winkelabdeckung; keine automatische Änderung der Studio-Rezepte.

### Radiale Gewichtung im vollständigen Band

`--radial-half-voxels=1` verwendet den euklidischen Abstand vom Voxelzentrum
zum Messpunkt in der unten beschriebenen Gewichtsfunktion, nicht den Abstand
zur Tangentialebene. Die vorzeichenbehaftete Distanz bleibt die Projektion
auf die Normale. Unveränderte Stützregion, B=3. Kein Sollmaß im Algorithmus.
Gleiche fünf Archive und zehn Öffnungen wie oben, Eintritt zusätzlich bei
0,15 mm, Wand als Median der drei tieferen Schnitte. Maße in mm.

| Methode | mittleres absolutes ΔØ zu Punkten | zu Ø4 | Ø Eintritt minus Wand | Wandsektoren |
|---|---:|---:|---:|---:|
| Uniform |0,08722|0,26029|0,43986|989|
| Normal H=1 |0,05732|0,23039|0,41207|994|
| Radial H=1 |0,05368|0,22674|0,40617|996|
| Uniform B=2 |0,05366|0,22648|0,39608|980|

Radial gegenüber Uniform B=3: zehnmal näher am Punktfit und Soll, aber
nur siebenmal kleinere Eintrittsdifferenz. Zusatzkontrolle 328277 rechts
weiterhin ohne gültige Wandkreise. Keine Aussage über die Gesamtfläche,
keine Änderung gespeicherter Studio-Rezepte oder Herstellerparität.

### Positive Gewichtung im vollständigen Band

CLI-Versuch `--soft-half-voxels=H`: Gewicht `1/(1+(d/(H*h))^4)` bei
Normalabstand d und Raster h. Fester Radius, ein Durchlauf, 0,5 ≤ H ≤ B.
Im Band B bleibt jedes Gewicht positiv; Extraktion ab kleinstem positiven
normalen f32 und einem Frame. Keine Korrektur anhand des Sollmaßes.
Gleiche Dreiecksschnitte wie oben, B=3. Zwölf Kontroll-OBJ byteidentisch.

| H | gültige Öffnungen | mittleres absolutes ΔØ zu Punkten mm | mittlerer Betrag zum Soll Ø4 mm | Sektoren / 1080 |
|---|---:|---:|---:|---:|
| uniform |10|0,0872|0,2603|989|
| 1 |10|0,0573|0,2304|994|
| 1,5 |10|0,0674|0,2405|993|
| 2 |10|0,0746|0,2476|991|

H=1 reduziert das mittlere ΔØ zu den Punkten um 34,28 %, aber alle zehn
Öffnungen bleiben kleiner. Rechts bei 328277 weiterhin kein gültiger Fit.
Gesamtversuch 328277 mit 0,10 mm Raster und R=0,25 mm: H=1 liefert
24,814 mm Medianbreite, 0,194 mm Spannweite, Trend −0,113 mm/100 mm.
Fasenwinkel 45,16° / 48,17°, Profilwölbung 0,102 / 0,101 mm statt
0,103 / 0,097 mm. Bei 0,1 mm Toleranz steigt UltraFine → Balken von
68,97 auf 70,33 %, die Gegenrichtung fällt von 79,77 auf 74,46 %.
Darum nicht als Standard übernehmen. Andere Aufnahme, kein RAW-A/B.

### Radial H=1 am vollständigen Archiv 328277

`--whole --voxel-um 100 --radius-mm 0.25 --budget-mib 35000 NEU.obj
--omit-zero-area --radial-half-voxels=1`. 2.988 registrierte Frames,
1.415.428 Beobachtungen, sieben Frames ohne Pose, sechs Sequenzlücken.
11.292.473 exportierte Dreiecke nach 33 Nullflächen. Keine neue Aufnahme.
Feste Registrierung, identische UltraFine-Referenz und Stichprobenregel
wie unten. Breite 24,813 mm, Spannweite 0,194 mm, Trend −0,113 mm/100 mm.
Fasen 45,04° / 48,20°, Wölbung 0,106 / 0,101 mm. Balken bei 0,10 mm:
UltraFine → radial 68,73 %, radial → UltraFine 75,89 %; beide schlechter
als uniform. Rechte Wand bei 0,55/0,65/0,75 mm nur 23/19/17 Sektoren;
kein gültiger Kreis. Die breiteren Vertex-Tiefenbänder verdecken diese Lücke.

Ungerichtete Indexkanten im vollständigen OBJ vor Regionswahl zählen.
Mehr als zwei Dreiecke: uniform 115.706, radial 57.334. Nur ein Dreieck:
2.536.978 bzw. 2.589.254. Freie Randlänge mit Mittelpunkt z>35 und |y|<20
von 31.710 auf 31.964 mm. Das umfasst auch gewollte Ränder, keine Lochzahl.
Kein Standardwechsel: Die bessere Übertragung einzelner Bohrungsmaße
bei 0,16 mm belegt keine allgemeine Verbesserung bei 0,10 mm.

### Adaptive Gewichtung nach lokaler Ebenenstützung

CLI `--supported-half-voxels=1` statt `--radial-half-voxels=1` in den
beiden obigen Versuchen. Eigenständige Hypothese, kein adaptives Raster.
Mit dem verbleibenden relativen Spielraum s zum Dickengrenzwert der
lokalen Ebene (`ReplayNormals::estimate_supported`) wird das Gewicht
s + (1−s)/(1+(d/(Hh))⁴). d ist der volle räumliche Abstand. Strahlersatz
hat s=0 und behält positives Gewicht. Ungültige Stützwerte oder falsche
Anzahl vor Integration ablehnen. Keine Änderung der Studio-Vorgaben.

Zehn Öffnungen bei 0,16 mm: 989/1080 Wandsektoren wie uniform, mittleres
absolutes ΔØ zum Punktfit 0,05605 mm, zum Soll 0,22963 mm (je 9/10 besser).
Eintritt minus Wand im Mittel 0,39586 statt 0,43986 mm (10/10 kleiner).

Gesamtarchiv 328277 bei 0,10 mm: unverändert 34.417.660 beobachtete Voxel,
10.141.062 exportierte Dreiecke, 46 Nullflächen ausgelassen. Balken bei
0,10 mm Toleranz 69,40 / 81,15 % (UltraFine → Netz / zurück), Rippen
42,67 / 68,74 % statt 42,81 / 69,21 %. Freie Randlänge in Bauteilregion
30.206 mm, insgesamt 2.488.274 offene und 74.730 überbelegte Kanten.
Breite 24,807 mm, Spannweite 0,192 mm, Trend −0,111 mm/100 mm. Fasen
44,89° / 48,15°, Wölbung 0,098 / 0,095 mm. Rechts weiter nur 23/19/17
Wandsektoren. Explorativ; keine allgemeine Verbesserung oder Parität.

## Zweistufige Fusion aus registrierten Messframes

`ultra_detail --two-level-frames=N` (nur ROI): Ab N verschiedenen Frames mit
Messpunkt in einer 2h-Zelle wird sie in acht h-Zellen unterteilt. Der Stützbereich
bleibt auch außerhalb der verfeinerten Zellen erhalten. Ein gemeinsames Feld,
je Abtastort und Frame der tangential nächste gültige Beitrag, gleiches Gewicht,
Tetraederextraktion ohne Füllung. Speicherplanung zusätzlich 192 KiB je Blatt
als Versuchslimit, kein OS-Limit. Kein abgeleiteter Hersteller-Schwellenwert.

Fünf Aufnahmen (1484718, 1540681, 1951663, 2141426-128847859360, 2212369-132750071593),
je zwei Kugeln R=4 mm, h=0,16 mm, Radius 0,25 mm, Band 3h, `--omit-zero-area`.
Median der Ø aus Netzschnitten 0,55/0,65/0,75 mm unter der lokalen Messebene;
MAE gegen Messpunkte vor Fusion bzw. 4 mm. Randlänge summiert für Kantenmitten
innerhalb R=3 mm; überbelegte Kanten im gesamten Ausschnitt. Angaben in mm.

| Versuch | MAE Punkte | MAE Soll | Sektoren /1080 | Rand | Kanten >2 Flächen |
|---|---:|---:|---:|---:|---:|
| V2 uniform | 0,0872 | 0,2603 | 989 | 557,3 | 427 |
| V2 supported-half-voxels=1 | 0,0561 | 0,2296 | 989 | 519,0 | 281 |
| Tetraeder N=999999 (nur grob) | 0,1113 | 0,2844 | 1033 | 805,8 | 0 |
| Tetraeder N=2 | 0,1068 | 0,2799 | 1034 | 802,5 | 0 |

Nur die letzten zwei Zeilen isolieren die Verfeinerung. Fast der gesamte
Zugewinn an Winkelabdeckung besteht bereits ohne sie. Keine Freigabe: mehr
freie Ränder trotz fehlender überbelegter Kanten, schwache rechte Bohrung
der separaten Kontrolle 328277 weiterhin nicht verlässlich. Kein RAW-A/B.

## Scanspray 328277: Einflussradius und Winkelabdeckung

Gleiches Archiv, feste Registrierung, 0,10 mm Raster, 0,30 mm Band, ein
Durchgang. Vergleich `--radius-mm 0.25`, `--radius-mm 0.15` sowie
`--radius-mm 0.25` mit `--ray-radius-mm=0.15` nur bei Strahlnormale.
Je Netz 180.000 flächengewichtete Stichproben vor Regionsauswahl, Seed 42.

| Radius mm | UltraFine → Balken ≤0,10 mm | zurück | UltraFine → Rippen ≤0,10 mm | Breite Median mm |
|---|---:|---:|---:|---:|
| 0,25 |68,97 %|79,77 %|42,81 %|24,810|
| 0,15 |44,13 %|84,77 %|18,08 %|24,821|
| 0,25 / 0,15 |65,57 %|83,87 %|39,54 %|24,810|

Separater Belegungstest ohne erneute Kreisanpassung: Zentrum rechts
(91,6; −2,4) mm, r < 2,8 mm, gemeinsame Oberseite aus registrierten
Beobachtungen wie `scanspray_features.holes`, 36 Sektoren ab +X.
Bei 0,10–0,20 mm Tiefe 46 Messpunkte in 14 Sektoren, nur drei mit ≥3 Frames.
Netzvertices belegen 30 / 23 / 29 Sektoren, davon 16 / 10 / 15 ohne direkten
Treffer im selben Tiefen- und Winkelintervall. Benachbarte Messungen können
die Interpolation tragen. Nicht mit dem selbstzentrierenden Kreisfit verwechseln.
Bei 0,20–0,35 mm entfallen 253 von 297 Messpunkten auf 210–220°;
bei 0,50–0,80 mm 682 von 837. Framezahl ersetzt keine Umfangsabdeckung.
Kein Wechsel des Standardradius; Öffnungsmaße nicht als Zylindermaße ausgeben.

## Scanspray 328277: zweiter Durchgang mit fester Referenz

CLI wie oben, 100 µm, Radius 0,25 mm, keine Tischkorrektur, zusätzlich
`--second-huber-mm=0.05` nach `--omit-zero-area`. Eigenständiger Versuch,
keine belegte Herstellerformel. Erste TSDF unverändert halten, zweite aus
denselben 1.415.428 Beobachtungen in 2.988 Frames neu aufbauen. Pro Voxel
bis 0,05 mm absoluter SDF-Differenz Gewicht 1, darüber 0,05 / Differenz in mm.
Keine Übernahme der ersten Gewichte. Extraktion mit positivem Gewicht und
mindestens einem Frame; Zählung und Extraktion mit gleicher Schwelle.
Beide Durchgänge belegen 34.417.660 Voxel. Gewichtssättigung und die erste
Schätzung können weiterhin von der Reihenfolge abhängen.

| Kennzahl | Ein Durchgang | Zwei Durchgänge |
|---|---:|---:|
| UltraFine → Balken ≤0,1 mm |68,97 %|68,82 %|
| Balken → UltraFine ≤0,1 mm |79,77 %|79,83 %|
| Breite Median / Spannweite mm |24,810 / 0,193|24,808 / 0,192|
| Ø links / rechts 0,1–0,2 mm unter Oberfläche (mm) |4,307 / 4,674|4,301 / 4,698|
| Mittenabstand dort (mm) |141,946|141,909|
| Fasenwinkel (°) |44,85 / 48,07|44,93 / 48,05|
| Profilwölbung (mm) |0,103 / 0,097|0,104 / 0,099|

Gleiche starre Ausrichtung, separate Aufnahmen. Kein klarer Gewinn an den
Kanten, kein Nachweis der Parallelität. Nicht als Standard aktivieren.

## Zurückgehaltene Teilumdrehung (Rundlauf 328277)

Erste Überschreitung von 360° bei Sequenz 1361. `ultra_detail` mit `--whole`,
`--omit-zero-area --holdout-from=1361` und optional `--diverse-normals`.
Nur Sequenzen <1361 liefern Normalen und TSDF (1347 registrierte Frames,
684019 Messpunkte). Das Originalmaß für die Rastergrenze bleibt unverändert.
`python tools/ultra_holdout.py INPUT.raptor-derv 1361 1900 MESH.obj ...`
prüft Archivhash, Trennung, Gesamtbereich und CRC. Ohne ICP, Skalierung oder
Ausreißergrenze: kürzester Abstand jedes registrierten Prüfpunkts zu Dreiecken.
731409 Prüfpunkte, davon 278708 vor Sequenz 1900 (näherungsweise Bewegungsphase).

| Raster / Radius mm | Median alle mm | ≤0,1 mm alle | Median Bewegung mm | ≤0,1 mm Bewegung | P95 Bewegung mm |
|---|---:|---:|---:|---:|---:|
|0,20 / 0,25|0,15048|34,677 %|0,10657|47,728 %|36,260|
|0,20 / 0,25 divers|0,15088|34,561 %|0,10641|47,794 %|36,260|
|0,10 / 0,25|0,11630|43,970 %|0,08109|58,204 %|20,425|
|0,20 / 0,50|0,11437|44,665 %|0,08228|57,538 %|20,351|

Die optionale zweite Normalenschätzung prüft bei Sichtstrahl-Rückfall bis zu
96 Nachbarn innerhalb 0,85 mm mit höchstens sechs pro Frame für den Ebenenfit.
Sie reduziert strahlgleiche Richtungen von 243837 auf 240218, verbessert aber
nicht konsistent die Distanzen. Kein Standardwechsel. Die gesamte Szene enthält
auch nicht zugeordnete Umgebung, keine Bauteilmaske. Kleine Punkt-Netz-Abstände
allein können überzählige Flächen nicht bestrafen. Die Posen sind korreliert;
dieser Test ersetzt keinen gepaarten Herstellervergleich.

Weitere statische Beobachtung: Die untersuchte Füllroutine referenziert in ihren
späten Schritten mehrfach Vertexdichte. Eine konkrete Gewichtungsformel oder
Aktivierung ausschließlich durch Ultra ist damit nicht belegt.

## Kontrollversuch zur Gewichtsschwelle und Dichte

`tools/ultra_reference.py` vergleicht jetzt zusätzlich `Studio-support` mit
`V2-3h`: identische orientierte Eingabe, Raster, Tangentialradien und Bänder,
aber kleinster positiver normalisierter f32-Wert statt 1 als Mindestgewicht.
Drei Rascal-Ausschnitte, sechs Paarungen und 13 Toleranzen: Nach Entfernen der
Methodenbezeichnung unterscheiden sich 0/78 aggregierte und 0/234 lokale
Ergebniszeilen. Das widerlegt die Schwelle als Erklärung für die beobachteten
Randunterschiede dieses Uniform-Versuchs, nicht für beliebige Gewichtungen.
Kein GUI-Test, kein Nachweis geometrischer Identität aller Meshkoordinaten.

Statische Analyse der Füllroutine: In einem späten Zweig wird über eine
Indexgruppe das Maximum eines Dichteattributs bestimmt. Ein zweiter Durchgang
über dieselbe Gruppe schreibt dieses Maximum für positive Attributwerte zurück.
Das ist eine Änderung eines Vertexattributs, kein Nachweis von interpolierten
Koordinaten oder einer Gewichtung bei der Messintegration. Die Bedeutung der
Indexgruppen und die Aktivierung im konkreten Ultra-Lauf bleiben unbestätigt.
Keine Übernahme in die Produktfusion aufgrund dieser Beobachtung.

## Glättung im Füllpfad: statischer Befund und Gegenprobe

In 4.3.3 identifizieren native Typinformationen und der verfolgte virtuelle
Aufruf einen Jacobi-Laplace-Glätter im untersuchten Füllpfad. Vor der
Dichtemaximum-Rückübertragung wird ein Statusbit allgemein gesetzt und für
Elemente der Indexgruppen gelöscht. Die 10 als Argument wird bis zum
Iterationszähler mit Rücksprung verfolgt. Nicht belegt sind die genaue
geometrische Auswahl, Gewichte und Ausführung bei einer konkreten Ultra-Aufnahme.
Insbesondere sind dies keine zehn nachgewiesenen TSDF-Integrationsdurchgänge.

Unabhängige Kontrolle: `tools/ultra_reference.py ASC STL PROBE NEUER_ORDNER
--jacobi-control`. Drei Rascal-Ausschnitte; Radius 0,16 mm, Band 3h; nur für
Vergleich: gleichgewichtete direkte Nachbarn, halber Schritt, zehn synchrone
Iterationen; Endpunkte von Kanten mit ungleich zwei Inzidenzen bleiben fest.
Keine neue Konnektivität, keine Rückschlüsse auf eine exakte Herstellerformel.

| Raster mm | P95 Netz → STL vorher/nachher mm | P95 STL → Netz vorher/nachher mm | freie Kanten jeweils |
|---:|---:|---:|---:|
|0,10|0,008000 / 0,014906|0,130078 / 0,130078|1648|
|0,05|0,012635 / 0,007474|0,065297 / 0,065297|5081|
|0,02|0,015492 / 0,013844|0,031989 / 0,031682|13753|

Der Gewinn ist rasterabhängig, bei 0,10 mm sogar negativ. Durch die feste
Topologie schließt diese Gegenprobe keine Lücken. Keine Aktivierung im Studio.

## Auswahl und lokal gestützte Ergänzung

Nachverfolgung im statischen Füllzweig: Der durch die Initialisierung gewählte
Gewichtspfad akkumuliert Einsen an beiden Enden einer Kante und normalisiert
über die Kehrwerte der Summen. Der aktive Jacobi-Zweig verwendet den Faktor
0,5 für den Positionsunterschied. Das zuvor gesetzte und gruppenweise gelöschte
Statusbit wirkt als Sperre bei der Erzeugung der Aktivmaske; diese wird vor
der Positionsberechnung geprüft. Weitere Rand- und Statusbedingungen existieren.
Dies stützt den uniformen Halbschritt der Gegenprobe, nicht deren konkrete
Punktmaske. Die Herkunft der Gruppen und die Laufzeitroute bleiben offen.

`tools/ultra_reference.py ASC STL PROBE NEUER_ORDNER --patch-control-mm 0.32`
vergleicht separat zwei selbst entwickelte Varianten ohne Glättung. Bestehende
Vertices bleiben fest. Nur eindeutig orientierte geschlossene Randzüge mit
3–64 Kanten, höchstens 0,32 mm Durchmesser und konsistenten Nachbarflächen
werden untersucht. Ein direkt nutzbarer innerer ASC-Punkt änderte in den drei
Auswertungsbereichen nichts. Die zweite Variante verbindet die Randkanten mit
einem **interpolierten** Randmittelpunkt; nur bei umlaufender, normalenkonsistenter
ASC-Stützung innerhalb von 0,02 mm Ebenenabstand. Kein neuer Messpunkt.

| Raster mm | offene Kanten vorher → nachher | entfernte Randzyklen vorher → nachher | Kanten >2 Flächen vorher → nachher |
|---|---:|---:|---:|
|0,10|1648 → 1642|32 → 31|0 → 0|
|0,05|5081 → 5031|23 → 20|11 → 11|
|0,02|13753 → 13451|90 → 75|371 → 371|

Bei 0,02 mm sinkt die freie Randlänge von 226,037 auf 221,046 mm. Die
Referenzabdeckung innerhalb 0,05 mm bleibt bei 98,4716 %. Weniger Ränder
beweisen keine bessere Maßhaltigkeit. Keine allgemeine Schnittprüfung oder
Absicherung echter Bohrungen; nur Benchmark, keine automatische Studio-Reparatur.

## Windows-Projektvergleich: Netzcache und Ergebnis getrennt prüfen

Nach Übernahme der Windows-Projekte ist die frühere lokale Referenzlücke teilweise
geschlossen. `python -B tools/obscan_mesh.py SESSION/resources.obscan` liest das
einzelne Netzpaar `mesh_vn_0.bat` / `mesh_t_0.bat` und vergleicht es direkt mit
`result/Fused.ply`. Kein ICP. Layout der geprüften Paare: 32 Byte Container,
20 Byte Kopf einschließlich Anzahl, dann sieben Big-Endian-f32 je Vertex
(XYZ × 1000 in f32 für mm, vierter Wert unbekannt, drei weitere Werte) bzw.
drei Big-Endian-u32 je Dreieck. Keine Interpretation als Kamerabilder oder Posen.

Bei `test_scanspray` 1.351.619 Cache-Vertices, 2.668.366 Dreiecke, 171 Komponenten;
PLY 1.338.051 Vertices, 2.641.085 Dreiecke, drei Komponenten. 1.293.555 PLY-Vertices
haben exakte XYZ-Treffer. 2.551.946 unterschiedliche Dreiecke stimmen unabhängig
von der Orientierung über beidseitig eindeutige XYZ überein. 44.496 PLY-Vertices
haben kein exaktes Gegenstück; die größte Entfernung zum nächsten Cache-Vertex
ist 0,908 mm (kein Flächenfehler). Somit ist die PLY kein bloßer Teilbestand
unveränderter Cache-Vertices. Keine Aussage über die Reihenfolge der Speicherung.

In sechs Sitzungen (Scanspray, Rascal, je zweimal Mugen und VW Schlüssel) findet
sich unter 171.542 Cache-Vertices in Komponenten bis 250 Vertices kein beidseitig
eindeutiger exakter Treffer in der jeweiligen PLY. 250 ist eine Diagnosegrenze,
kein belegter Herstellerparameter. Keine automatische Löschung ableiten.
Der Vergleich beschreibt zwei Netzzustände, nicht die Ursache ihrer Unterschiede.
## Gegenprobe in CrealityScan 4.3.5 unter Wine (30.12.2026)

4.3.3 meldete `OB_SCAN_ERROR_IMPORT_HIGH_VERSION_PROJ`. 4.3.5 öffnete eine
private Kopie von test_scanspray ohne Scanner (1.330 Frames). Vier sequentielle
Fusionen auf derselben Sitzung; SHA-256 über die 28 geordneten bfi/bfp-Namen
und Inhalte nach jedem Durchlauf identisch zum Original. Andere interne Zustände
wie der Optimierungscache sind damit nicht kontrolliert. Standard, Noise Removal
30 %, Remove Markers an. Ultra-Detail ist ein separater Schalter. Auflösung
laut Anwendungslog, nicht gerundeter Anzeige (0,11 mm). Jeweils nach Abschluss
die neu erzeugte result/Fused.ply gesichert und separat eingelesen.

| Lauf | Ultra | Raster mm | Vertices | Dreiecke |
|---|---|---:|---:|---:|
| Standard1 | aus | 0,1123198 | 1337938 | 2640810 |
| Standard2 | aus | 0,1123198 | 1338017 | 2640979 |
| UltraSame | an | 0,1123198 | 1338165 | 2641365 |
| UltraFine | an | 0,05 | 7319333 | 14572426 |

Gleiche feste Transformation in das Bauteilkoordinatensystem, kein paarweises
ICP. Flächenstichproben und Abstand zum vollständigen Zielnetz gemäß
`tools/scanspray_compare.py` (`sample`, `measure`). P95 in mm Balken / Rippen:
Standard1 → Standard2 0,00040 / 0,00061; Standard1 → UltraSame 0,00040 / 0,00070.
UltraSame → UltraFine 0,03582 / 0,06374; rückwärts 0,05137 / 0,24277.
Auf dieser Aufnahme ist der Effekt des Schalters bei gleichem Raster klein
gegenüber dem Rasterwechsel. Keine Aussage über die Richtung des Maßfehlers,
über eine identische Implementierung oder über andere Geräteprofile.

## Rauschunterdrückung und Markerentfernung (4.3.5)

Weitere sechs abgeschlossene Läufe auf einer frischen Projektkopie, Ultra an,
Standard, 0,1123198 mm, dieselben 28 bfi/bfp-Blöcke nach jedem Lauf verifiziert.
Jeweils bei leerem WAL Datenbank und Export gesichert. Auswertung pro Paar:
`python -B tools/obscan_mesh.py snapshot.db --export saved.ply`.

| Rauschen % | Marker entfernen | Cache-Vertices | PLY-Dreiecke | Summe Dreiecksflächen mm² |
|---:|:---:|---:|---:|---:|
| 0 | aus | 1351578 | 2662030 | 35029,46 |
| 0 | an | 1351552 | 2662353 | 35148,89 |
| 30 | aus | 1351679 | 2628040 | 32184,97 |
| 30 | an | 1351622 | 2641132 | 33130,99 |
| 100 | aus | 1351519 | 1224 | 3,46 |
| 100 | an | 1351715 | 7728 | 84,80 |

Die UI setzt `CredibleRatio` auf 0, 0,3 bzw. 1. Die Cachegröße ist fast gleich,
die Ausgabe nicht. Die minimale vierte Cachekomponente bei eindeutig exakten
XYZ-Treffern ohne Markerentfernung steigt von −0,0831 über 0,2286 auf 0,9164.
Bei 100 % gibt es zugleich nicht eindeutig getroffene Werte bis 0,9856.
Das ist keine validierte Schwellenformel. Verschiebungen und Duplikate sind
keine Löschungen. Bei 30 % liegen zwischen den Exporten mit → ohne Entfernung
an den Rippen P95 0,08436 mm, umgekehrt 0,00351 mm; Wiederholung mit Entfernung
0,00064–0,00065 mm. Der Schalter verhält sich nicht wie reines Entfernen von
Dreiecken. Flächensumme beweist weder korrekte Abdeckung noch Maßhaltigkeit.
Keine automatische Änderung der Messpunkte oder Filter in Open3DScan.

## Räumliche Gegenprobe zum Markerschalter

`python tools/obscan_patches.py Zero.ply Keep.ply Remove30.ply Keep30.ply UltraSame.ply report.csv`
misst ohne Registrierung von „entfernen“ zu „behalten“ bei 0 und 30 % Rauschen.
Kontrolle: zwei Fusionen mit Entfernung bei 30 %. Vertex zum nächsten Dreieck
über 0,03 mm: 22.215 / 23.852 / 513. Am 0-%-Lauf gebildete Zusammenhangsgruppen
(Abstand ≤0,6 mm, mindestens 50 Vertices) enthalten 20.959 Vertices in 32 Gruppen.
Davon liegen 20.195 innerhalb 0,6 mm eines 30-%-Treffers, nur acht nahe einem
Kontrolltreffer. Keine Bijektion, keine Flächengewichtung oder Markerzählung.
Zentren sind Mittelwerte der geänderten Positionen, keine erkannten Markerposen.

Separate Kontrolle: PLY-Vertex zum nächsten Vertex seines eigenen Datenbanknetzes
in mm (Cache-XYZ × 1000 in f32). Bei 30 % haben innerhalb 5 mm um die obigen
Zentren mit Entfernung 22.643/43.920 und ohne Entfernung 2.826/39.679 Vertices
über 0,03 mm Abstand; ab 10 mm nur 2.872/1.134.542 bzw. 2.876/1.134.614.
Das spricht für lokale Bearbeitung. Weder der genaue Interpolationskern noch
der Abstand zur wirklichen Bauteiloberfläche sind hieraus bestimmbar.

### Marker support regression (4.3.5, Scanspray)

`tools/ultra_marker_compare.py Markerregionen.csv Keep30.ply Remove30.ply before after`
uses two builds of `tools/ultra_reference.rs` linked against the old and new
scan-slam libraries. First eight change clusters from the zero-noise pair,
not confirmed sticker centers. Local PCA on Keep30 within 9 mm, assumed 6 mm
reflective dot masked in the tangent plane, 0.05 mm pitch, 0.20 mm radius,
0.15 mm band. Count Remove30 vertices within 3 mm of each center at most
0.05 mm from reconstructed triangles. No registration or target normals in fit.

The original ring could accept returns solely inside the assumed sticker.
Starting at the outer sticker radius and preserving positive-weight measurements
instead of replacing weak ones increased hits from 906 to 1152 of 2519.
All additional hits came from region 5. Regions 0 and 3 still had no fill;
region 4 P95 regressed from 0.02258 to 0.03636 mm. This tests the shared
TSDF marker helper, not automatic Studio marker removal, raw replay, absolute
accuracy or equivalence. No automatic marking of mesh features as stickers.

## Rauschregler ab Mesh-Cache: überprüfbares Teilmodell (4.3.5)

`cargo build --release --locked --offline -p scan-slam --example credibility`
und `python tools/obscan_credibility.py Keep30.db Keep30.ply --level 0.3 --passes 5 --min-fraction 0.001`.
Der Vergleich benutzt direkt die zum Export gehörige Datenbank, nicht die
Ergebnisse des PLY als Eingabe für den Rust-Kern. Kein ICP. Die Parameter
wurden auf diesen Läufen bestimmt, keine unabhängige Validierung.

Fünf synchrone Schritte auf Spalte vier: pro Vertex einmal der eigene Wert
plus je inzidentem Dreieck die beiden anderen Werte, geteilt durch die
Anzahl der Summanden. Keine Änderung der XYZ-Koordinaten. Danach linearer
Schnitt am Schwellwert entlang gemeinsamer Kanten. Für den Vergleich explizit
nur kantenverbundene Komponenten ab 0,1 % der Dreieckszahl der größten
Komponente. Dieser Anteil ist nicht eindeutig identifiziert; ohne Parameter
werden alle Komponenten behalten. Kein impliziter Filter im Studio.

| Marker behalten, Regler | Schwelle | Vertices in beiden | Dreiecke in beiden | Max. nächster Vertex beidseitig mm |
|---|---:|---:|---:|---:|
| 0 % | 0 | 1347289 | 2662030 | 0,00006152 |
| 30 % | 0,3 | 1333103 | 2628040 | 0,00023839 |
| 100 % | 0,95 | 1064 | 1224 | 0,00006123 |

Maxima aufgerundet. Die erste Fächerdreiteilung ab Polygonindex null traf bei
100 % nur 994 von 1224 Dreiecken. Bei einem geschnittenen Viereck beginnt der
Fächer jetzt am Schnittpunkt, der in Umlaufrichtung in den erhaltenen Bereich
führt. Damit bleibt die Diagonale bei zyklischer Permutation erhalten.
Das Prüfwerkzeug trennt exakt ortsgleiche Modellvertices über die inzidenten
Nachbarindizes, lehnt Mehrdeutigkeiten ab und prüft nach bijektiver Zuordnung
die Dreiecke inklusive Häufigkeit und Umlaufrichtung. Alle 5.291.294 Dreiecke
der drei Läufe ohne Markerentfernung stimmen so überein. Kein Beleg für
bitgleiche Koordinaten. Mit Markerentfernung weichen bereits die Punktzahlen
ab; beim 30-%-Lauf maximal 6,329 mm Referenz → Modell.

Archiv-Gegenprobe mit unveränderten Parametern 0,3 / 5 / 0,001, unbekannten
Bearbeitungen und nicht verifizierten ursprünglichen Reglerstellungen:
Ein Halter stimmt in allen 1.199.536 Positionen und 2.386.090 orientierten
Dreiecken überein. Zwei weitere Sitzungen haben 38.636 bzw. 16.806 zusätzliche
Modellvertices, eine vierte weicht in beiden Richtungen um mehrere mm ab.
Eine weitere Sitzung wurde nach Zeitüberschreitung nicht gewertet. Offen:
Entstehung des Skalarfeldes vor dem Cache, genaue Inselregel, Markerrekonstruktion
und Übertragung auf andere Reglerwerte. Keine allgemeine Gleichheit der Fusion.

### Inselregel: Intervall und feste Vorhersage getrennt prüfen

`tools/obscan_credibility.py DB EXPORT --level 0.3 --passes 5 --infer-islands`
ermittelt aus der Exportgröße alle kompatiblen Mindestgrößen für zusammenhängende
Komponenten nach dem Schnitt. Gleich große Komponenten bleiben unteilbar.
`raw_faces` zählt hier Dreiecke **nach** dem Schnitt, keine Rohmessungen.
Erst eine bijektive Zuordnung mit höchstens 0,001 mm Abstand und gleichen
orientierten Dreiecken inklusive Vielfachheiten bestätigt den Kandidaten.
Bei fehlender Bijektion die inverse Suchrichtung prüfen, nicht bei abweichenden
Dreiecken. In einem Archiv kollidierte ein Punktepaar nur in einer Richtung.

Getrennte Vorhersage mit `--min-fraction 0.001` statt `--infer-islands`:
Die drei 4.3.5-Kontrollen ohne Markerentfernung (0 / 0,3 / 0,95) und fünf von
elf Archiv-Sitzungen (0,3 angenommen, Fused.ply unter 120 MB) stimmen ab Cache
überein: 5.291.294 + 14.814.065 orientierte Dreiecke, maximal 0,000239 mm
Positionsdifferenz. Sechs Archivfälle weichen schon in der Dreieckzahl ab;
bei einem nach 140 s nur die Zahlen nachgeprüft, keine Distanzstatistik.
Bei Remove30 enthält der Export schon vor Inselentfernung 9.459 Dreiecke mehr
als der Schnitt erzeugt. Eine reine Löschregel kann das nicht erklären.

Keine einheitliche absolute Grenze: 2 Dreiecke bleiben einmal erhalten,
2.231 entfallen anderswo. Für die acht Treffer ist der gemeinsame Anteil
an der größten Komponente (0,061309 %, 0,124188 %] gerundet; auch ein Anteil
an allen Dreiecken (0,061097 %, 0,122937 %] passt. 0,1 % ist damit kompatibel,
nicht eindeutig identifiziert. Keine automatische Entfernung in Studio und
kein Nachweis für die Erzeugung des Cache aus Einzelbildern.

## Gegenprobe mit nativem Qualitätsfeld statt Hersteller-Cache

`ultra_detail --ultra INPUT.raptor-derv --whole --voxel-um 100 --radius-mm 0.25 --budget-mib 16384 NEW.obj --omit-zero-area --holdout-from=1361`,
Prüfung mit `ultra_holdout.py` wie oben. Für Radius 0,40 mm Budget 28672 MiB.
Der optionale Schnitt arbeitet auf einer separaten OBJ-Ableitung mit dem
Open3DScan-Feld `geometric_quality` (Framezahl, Gewicht, SDF-Residuum).
Keine Kalibrierung auf den vierten Herstellerwert. Keine Inselentfernung.

| Radius / Zusatzoption | Median alle mm | ≤0,1 mm alle | ≤0,1 mm Bewegung |
|---|---:|---:|---:|
|0,25 ohne Schnitt|0,116300|43,970 %|58,204 %|
|0,25 `--native-cut=0.3,5`|1,004279|15,886 %|21,802 %|
|0,25 `--native-cut=0.03,5`|0,117617|43,574 %|57,662 %|
|0,25 `--native-cut=0.03,0`|0,118703|43,221 %|57,395 %|
|0,40 `--ray-radius-mm=0.25`|0,113794|45,010 %|58,792 %|
|0,40 ohne Schnitt|0,104180|48,379 %|59,675 %|

`--ray-radius-mm` begrenzt nur Punkte mit Normale exakt gleich Sichtstrahl.
Der größere einheitliche Radius hilft hier beim einseitigen Abstand, erzeugt
aber 17.543.803 statt 8.476.445 Dreiecke und könnte Spalte überbrücken.
P95 in Bewegung bleibt 20,319 mm. Keine Standardänderung: dieselbe Messserie,
keine unabhängige Maßreferenz, kein Beleg für höhere Detailtreue. Den Wert
0,3 direkt auf das native Feld anzuwenden verschlechtert die Abdeckung deutlich.

## Sichtbare Oberfläche statt nächster Fläche (Scanspray, Offlineversuch)

`ultra_detail --ultra <DERV> --whole --voxel-um 100 --radius-mm 0.4 --budget-mib 28672 <OBJ> --omit-zero-area --holdout-from=1361 --plane-radius-mm=0.25`
integriert 684.019 Beobachtungen aus 1.347 registrierten Frames. Der neue
CLI-Schalter variiert den tangentialen Radius linear von 0,25 bis 0,40 mm.
Gewicht dafür: `clamp(1-c/(0.35*b),0,1)` bei gültiger lokaler Ebene, sonst
null; b und c sind mittlerer und kleinster Eigenwert der Kovarianz. Der
Messpunkt selbst bleibt erhalten. Auch eine frontale Ebene kann volle Stützung
haben. Kein Herstellerparameter, keine Änderung des Studio-Standards.

`python tools/ultra_holdout.py --first-hit <DERV> 1361 1900 <OBJ>`
prüft die erste sichtbare Fläche entlang des normierten Messstrahls ab
Kameraposition. Fehler = Entfernung zum ersten Schnitt minus Messentfernung.
731.409 zurückgehaltene Strahlen aus 1.641 Frames, davon 278.708 im
Bewegungsfenster [1361,1900). Die Tabelle zeigt nur dieses Fenster, damit
der anschließende Stillstand das Ergebnis nicht dominiert. Fehlende Schnitte
bleiben im Nenner. Die mittleren Fehlerbereiche sind nicht separat aufgeführt.

| Radius mm | ±0,1 mm | kein Schnitt | >0,5 mm davor | >0,5 mm dahinter |
|---|---:|---:|---:|---:|
| fest 0,25 |100767|59869|4785|6825|
| fest 0,40 |114527|24624|9182|3531|
| binär nach Strahlgleichheit |114130|35684|5287|3207|
| kontinuierlich nach Ebenenstützung |114199|36136|5068|3292|

Paarweise am selben Strahl: Von 59.869 Fehlstrahlen bei 0,25 mm treffen
mit Ebenenstützung 9.661 innerhalb ±0,1 mm, aber 671 mehr als 0,5 mm zu früh.
Von 9.182 zu frühen Treffern bei 0,40 mm werden nur 687 auf ±0,1 mm genau,
1.735 verlieren jeden Schnitt. Weniger frühe Treffer allein sind deshalb
kein Beleg für bessere Geometrie. Posenfehler und korrelierte Wiederholungen
bleiben möglich; kein unabhängiges Maßnormal und kein Hersteller-A/B-Test.

### Einbild-Linienrichtung bei fehlender Ebenenstützung

Gleiche Aufnahme 328277 und CLI wie oben, zusätzlich `--stripe-fallback`.
Der vierte Nachbar im selben Bild liegt im Median 2,396 mm entfernt; nur
14/684019 Beobachtungen haben vier Nachbarn innerhalb 0,85 mm. Deshalb
im KD-Baum vor der Nachbarauswahl auf die Frame-ID einschränken und bis
zu sieben Treffer einschließlich Abfragepunkt unter 3 mm untersuchen.
Nur bei fehlender Ebene und mindestens vier Nichtnullabständen: Streumatrix
um den Messpunkt, größte Eigenrichtung als Tangente, Summe der beiden
kleineren Eigenwerte <5 % des größten (>0,01 mm²). Blickstrahl senkrecht
zur Tangente projizieren und bei Länge >0,5 normieren. Keine Linien-ID
belegt; die zweite Neigung bleibt unbekannt. Ebenenstützung bleibt null,
Messpunkte, Strahlen und Posen unverändert. Kein Eingriff in Studio.

Erste sichtbare Fläche, 278708 zurückgehaltene Strahlen in Bewegung:

| Radius mm | Linie | ±0,05 | ±0,1 | kein Schnitt | >0,5 davor | >0,5 dahinter |
|---|---|---:|---:|---:|---:|---:|
|0,25–0,40|aus|61473|114199|36136|5068|3292|
|0,25–0,40|an|61743|114330|36700|5049|3308|
|0,28–0,40|aus|61747|114643|32892|5759|3213|
|0,28–0,40|an|62159|115075|33457|5660|3197|

Mehr enge Treffer, aber in beiden Paaren mehr fehlende Schnitte. Kein
Standardwechsel und kein Beleg für die Formel des Herstellers.

### Projektionsfläche der Einbild-Stützung – zweite Aufnahme als Gegenprobe

`--stripe-fallback --stripe-area --plane-radius-mm=0.25` bei 0,10 mm Raster
und maximal 0,40 mm Radius. Nur bei fehlender Ebenenstützung und abweichender
Liniennormale wird der Radius durch die Wurzel des absoluten Kosinus zwischen
Normale und Sehstrahl geteilt (Kosinus mindestens 0,5, Radius höchstens 0,40).
Das kompensiert näherungsweise die projizierte Fläche, nicht die Form der
Ellipse. Die Vorprüfung behält den maximalen Radius. Keine neue Beobachtung.

Differenz gegenüber der Ebenenvariante ohne beide Schalter, erster Schnitt
je zurückgehaltenem Strahl. Negative Fehlzahlen bedeuten weniger Fehler.

| Archiv / Sequenzen | Minimum mm | Strahlen | Δ ±0,05 | Δ ±0,1 | Δ fehlt | Δ >0,5 davor | Δ >0,5 dahinter |
|---|---:|---:|---:|---:|---:|---:|---:|
|328277 [1361,1900)|0,25|278708|+637|+836|−919|−18|−114|
|328277 [1361,1900)|0,28|278708|+707|+988|−773|−78|−117|
|999262-73170246019 [2200,2600)|0,25|413793|−103|−169|−298|+270|+423|

Zweite Aufnahme: `--holdout-from=2200`, 2.228.253 Beobachtungen aus 2.047
Frames zur Fusion; Auswertung `ultra_holdout.py --first-hit INPUT 2200 2600 NEW.obj`.
Auch über sämtliche 1.097.086 zurückgehaltenen Strahlen dort 185 weniger Treffer
innerhalb 0,1 mm trotz 738 weniger Fehlstrahlen. Bei 328277 mit 0,28 mm
über alle 731.409 Strahlen 979 zusätzliche späte Treffer über 0,5 mm.
Kein allgemeiner Gewinn, keine Änderung des Studio-Standards. Die Archive
enthalten registrierte Messpunkte, keine unabhängigen Referenzmaße.

### Richtungsabhängige Stützung der Einbildnormalen

`--stripe-fallback --stripe-ellipse --plane-radius-mm=0.25` statt
`--stripe-area`, sonst dieselben beiden Archive, Zeitfenster und Einstellungen.
Die kurze Halbachse bleibt bei 0,25 mm, die lange folgt der tangentialen
Komponente des Sichtstrahls: 0,25 mm geteilt durch den absoluten Kosinus,
begrenzt auf 0,40 mm. Damit ist die Fläche bei aktiver Begrenzung nicht
mehr zwingend gleich der Kreisvariante. Bei Ebenenstützung unveränderter
Kreis. Keine Änderung der Messpunkte, des SDF-Bands oder des Framezählers.
Der bisherige Kreisexport 328277 bei 0,25 mm war im neuen Build bytegleich.

Differenz gegenüber dem Ebenenmodell ohne Linienkorrektur, nicht gegenüber
CrealityScan. Gesamt umfasst jeweils auch das separat gezeigte Zeitfenster.

| Archiv / Umfang | Δ ±0,05 | Δ ±0,1 | Δ fehlt | Δ >0,5 davor | Δ >0,5 dahinter |
|---|---:|---:|---:|---:|---:|
|328277 Fenster|+617|+801|−939|−20|−133|
|328277 gesamt|+1487|+2892|−2578|−73|+138|
|999262 Fenster|−48|+25|−352|−40|+334|
|999262 gesamt|+182|+200|−923|−83|+175|

Weniger fehlende Schnitte in beiden Archiven, aber mehr späte Schnitte
über 0,5 mm im Gesamttest. Die zweite Aufnahme verliert im Fenster enge
Treffer. Nur CLI-Versuch, kein allgemeiner Ersatz für das Studio-Rezept.

## Rasterkanten und vierte Cachekomponente (4.3.5)

`python tools/obscan_grid.py 0.1123198 Keep30.db` prüft die geloggte
Schrittweite h ohne Rotation oder Skalierung. Pro Achse wird eine gemeinsame
Phase geschätzt, auf gröberen Stufen jeweils die häufigere der beiden
verschachtelten Gitterlagen gewählt. Toleranz konstant 0,005 h. Ein Dreieck
zählt einmal auf der feinsten passenden Stufe, wenn seine drei Eckpunkte auf
Kanten (inklusive Ecken) desselben Würfels liegen. Keine Forderung, dass
die Kanten verschieden sind. Skalarstatistik: je Dreieck arithmetisches
Mittel seiner drei ursprünglichen Werte, vor Diffusion, keine Flächengewichtung.

| Stufe | Dreiecke Keep30 | P10 | Median | P90 |
|---|---:|---:|---:|---:|
| h |743261|0,5584|0,6148|0,7410|
| 2h |691408|0,3703|0,4527|0,5256|
| 4h |40543|0,1233|0,2765|0,3346|
| 8h |2001|−0,1625|−0,0767|0,0031|

98,100 % der Keep30-Vertices liegen auf einer h-Kante, doch nur 55,358 %
der Dreiecke passen in obige Klassen. Falsches h=0,10 mm: kein passendes
Dreieck. Alle sechs Cacheläufe zeigen dieselbe Medianreihenfolge. Das
belegt einen Zusammenhang, weder eine Kausalrichtung noch die Skalarformel.
Übergänge zwischen Stufen sind nicht modelliert. Standard1/2 und UltraSame
als PLY: 53,127 / 53,123 / 53,127 %. UltraFine bei 0,05 mm dagegen nur
0,012 %; Cache-Gegenprobe siehe unten. Open3DScan `plane.obj` aus anderem
Replay bei 0,10 mm: 9,952 %, alle
auf h. Die Anteile messen Rasterstruktur, nicht geometrische Qualität.

### Vorhersage des vierten Skalars aus model.ply

`python tools/obscan_support.py model.ply FineKeep.db weitere/result/model.ply ...`
nutzt pro Cache 50.000 zufällige Vertices ohne Zurücklegen (Seed 73).
Lineare Ausgleichsrechnung nur links vom X-Median einschließlich Median
auf FineKeep, Test rechts. Eingaben: negativer Logarithmus zur Basis 2
des Abstands zum 32. Nachbarn bzw. der Standardabweichung der signierten
Abstände zu den 32 lokalen Tangentialebenen (mm, Untergrenze 1e-6).
Keine Intensitätsinterpretation, keine Begrenzung der Vorhersage, keine
Neuanpassung an fremde Projekte. Separater Lauf mit Remove30 als Training.

| Mittlerer absoluter Fehler (Skalar, nicht mm) | konstant | Dichte | Streuung | beide |
|---|---:|---:|---:|---:|
| FineKeep rechts |0,1150|0,0954|0,0774|0,0781|
| Remove30 rechts |0,1023|0,0843|0,0692|0,0711|
| FineKeep → 15 fremde Sitzungen |0,1495|0,1979|0,1851|0,2011|

750.000 externe Stichproben aus acht Projektordnern. Weitere 14 Sitzungen
ohne vom Leser unterstütztes einzelnes Cachepaar nicht gewertet. Keine
Garantie gleicher Raster, Modi oder passender Registrierung; Abstands-P95
zum nächsten Modellpunkt separat im Bericht. Die kombinierte Schätzung
schlägt den konstanten Trainingsmittelwert nur in vier fremden Sitzungen.
Auf FineKeep rechts verfehlt sie 150 von 599 Werten unter 0,3 und meldet
268 zusätzliche. Das ist vor Dreiecksmittel und Diffusion, keine Prognose
entfernter Dreiecke. Kein Ersatz für das Qualitätsfeld im Produkt.

### Lokale Dreiecksgröße: Rangfolge und feste Entscheidung

`tools/obscan_scale.py model.ply FineKeep.db --pitch 0.05 --train` liefert
JSON für `--apply DATEI` (Remove30 mit `--pitch 0.1123198`). Ohne beide
Schalter: ROC-AUC für die Faktoren 1,25 / 1,5 / 1,75. Je Netz 50.000
Dreiecke ohne Zurücklegen, Seed 83. Fein bedeutet hier größte axiale
Spannweite unter 1,5 h, keine bekannte Baumstufe. Bei den 15 weiteren
Sitzungen dient P20 der Spannweiten nur als relativer Maßstab h.

Bei Faktor 1,5 externe Median-AUC 0,765 für Dichte, 0,789 für
Tangentialebenen-Übereinstimmung, 0,713 für Nähe und 0,979 für den
mittleren vierten Cachewert. Der letzte Wert ist eine Kontrolle aus dem
Ergebnisnetz, keine Eingabe für die Rekonstruktion.

Schwellen nur an 25.000 FineKeep-Schwerpunkten links vom X-Median auf
maximale mittlere Trefferquote beider Klassen angepasst, gleiche Scores
gemeinsam. Rechts und auf allen anderen Netzen unverändert ausgewertet:

| Auswertung (%) | Dichte | Ebenen | Nähe | Cachekontrolle | relativ |
|---|---:|---:|---:|---:|---:|
| FineKeep rechts |64,75|68,64|58,33|92,10|69,84|
| Remove30 |72,96|73,43|62,05|68,05|75,47|
| Median 15 weitere Sitzungen |50,00|62,97|59,23|89,91|70,25|

Relativ: Summe der beiden negativen Logarithmen (Abstand zum 32. Nachbarn
und Streuung der Tangentialebenenabstände), zentriert am Median aller
Stichproben des jeweiligen Netzes, einschließlich der Testpositionen, ohne
deren Klassen. Explorative Variante nach Sichtung der Einzelmerkmale;
13/15 besser als Ebenen allein, aber 6.041 feine Dreiecke rechts verfehlt.
Die Abfrageorte stammen selbst aus dem Netz. Keine unabhängige Vorhersage
aus RAW und keine Freigabe zur automatischen Vergröberung an Kanten.

### Übertragung des vierten Skalars zwischen zwei Rasterweiten

`python -B tools/obscan_transfer.py Remove30.db UltraFine.db` und umgekehrt,
Kontrolle Remove30 → Zero bei 0,1123198 mm. Pro Richtung 100.000 zufällige
Quellvertices ohne Zurücklegen (Seed 42), kein ICP. Skalar am nächsten Punkt
auf einem Zieldreieck baryzentrisch interpoliert, vor Diffusion. Abstände
≤0,005 / 0,02 / 0,05 mm separat, keine Gleichsetzung mit Messgenauigkeit.
Bei 0,02 mm sind 99.944 in der Kontrolle, 79.575 grob → fein, 76.549 zurück
auswertbar. Anpassung y = ax + b nur auf einer Hälfte (Teilung am X-Median)
mit Quellwerten [0,2; 0,7), Auswertung auf der jeweils anderen Hälfte.

| Grob → fein, 0,02 mm | n mittig | a | b | MAE Identität | MAE angepasst |
|---|---:|---:|---:|---:|---:|
| rechts geprüft |35482|1,1357|−0,0237|0,051105|0,009077|
| links geprüft |36043|1,1520|−0,0312|0,054713|0,010281|

MAE in Skalareinheiten, nicht mm. Kontrolle ohne Anpassung: 0,000019 bzw.
0,000021. Kein universeller Umrechner: links bei 0,05 mm und x ≥0,7 steigt
der Fehler von 0,100448 auf 0,105506. Räumliche Nähe garantiert insbesondere
an Kanten keine korrespondierende Fläche. Keine Bestimmung des Entstehungs-
algorithmus und keine Schwellenänderung im Studio.

### Vorgelagertes Volumen aus temp/mainLOMCache.obmc

`python tools/obscan_lom.py SESSION/temp/mainLOMCache.obmc --model SESSION/result/model.ply --output NEU.ply`
liest die geschlossene Datei ohne Herstellerprogramm. Nur die Auswertung
verwendet `--model`; ohne Modell entsteht dieselbe XYZ-Wolke. Kein Mesh,
keine Scannerposen und kein Ersatz für die ursprünglichen Stereoaufnahmen.

Beobachtetes Layout: 18 ASCII-Bytes `OBScanLOFBigEndian`, danach 01 00 FF AF.
Trotz Textkennung folgende Zahlen little endian: ab 22 f32 Schrittweite in m,
ab 26 u32 Blockzahl. Je 6156 Bytes: drei vorzeichenbehaftete i32 Blockindizes,
512 f32 vorzeichenbehaftete Feldwerte, 512 f32 gewichtsähnliche Werte,
512 u32 Tags. Tag-Maximum 1329 bei Scanspray ist mit 1330 Frames vereinbar,
aber kein Beleg für eine Framezuordnung. Unbekannt: 999 bei Gewicht 0.
Lokaler Index x+8y+64z, Zentren bei (8·Block + lokal + 0,5)·h. Je positiver
Achse einschließlich Blockgrenzen an beobachteten Vorzeichenwechseln
linear interpolieren (t=a/(a−b), Null nichtnegativ). Feste Abbildung ins
Modell: (−Y,X,Z) in mm, kein ICP, kein nachträglicher Auswahlfilter.

| Sitzung | h mm | Blöcke | beobachtet | Nullstellen | Modell → Volumen ≤0,0001 mm | umgekehrt |
|---|---:|---:|---:|---:|---:|---:|
| test_scanspray |0,2|33193|4604433|1334295|1014631/1015163|1014688/1334295|
| schumacher_rascal sLHTLXx… |0,3|63438|7828101|1744542|1092132/1092505|1092178/1744542|

Nächster Punkt je Richtung, keine Bijektion. Vergleich misst Dateikonsistenz,
nicht Messgenauigkeit. Viele zusätzliche Nullstellen, bei Scanspray bis
124,88 mm vom Modell. Vollständige Nachbarwürfel allein erklären die Auswahl
nicht. Dieses 0,2-mm-Volumen ist nicht der nachgewiesene Eingang der feinen
0,05-mm-Fusion. Die Zuordnung zu `model.ply` ist vom Mesh-Cache zu trennen.

### Orientierte Nullstellen: Gegenprobe mit 16 Sitzungen

`python tools/obscan_lom_model.py SESSION/temp/mainLOMCache.obmc --min-weight 2 --model SESSION/result/model.ply --output NEU.ply`

Das Modell dient nur der Auswertung. Der Leser behandelt 999 und 99999 nur mit
Gewicht null als unbeobachtet. Neun Sitzungen benötigten den zweiten Code.
An jeder in positiver Achsenrichtung durchlaufenen Kante bleibt die Position
linear interpoliert. Am Ende mit kleinerer Gitterkoordinate, unabhängig vom
Vorzeichen, werden Gewicht, Tag und sechs axiale Nachbarn ausgewertet.
Normale = normierter zentraler Differenzenvektor, ebenfalls nach (−Y,X,Z)
gedreht. Fehlende Nachbarn und Nullgradienten werden separat gezählt. Der Tag
steht versuchsweise in `intensity`, nicht als Nachweis optischer Helligkeit.

Bei Scanspray bleiben von 1334295 Nullstellen ohne Gewichtsschwelle 1097466
orientierbare Punkte, mit Schwelle 2 noch 1040030. Beide treffen 1014631 von
1015163 Referenzpunkten bei 0,0001 mm. Mit Schwelle 2 bleiben 25398 zusätzliche
Punkte ohne Treffer. Von 1014531 gegenseitig nächsten Paaren stimmen 1014519
Tags und 1010815 Kombinationen aus Tag und Normale (L2 ≤ 1e−6). Rascal:
1090408 kombinierte Treffer bei 1092092 Paaren.

**Gegenbeispiel:** In den übrigen 14 Sitzungen erreicht keine der 1651553
gegenseitig zugeordneten Normalen diese Toleranz. Beide Rasterweiten 0,2 und
0,3 mm treten auch dort auf. Keine universelle Exportregel. Weder einen
automatischen Moduswechsel noch einen Filter aus diesen Ergebnissen ableiten.

Scanspray, identische starre Registrierung, Kandidat / Windows-Modell:
Eintritt bei 0,10–0,20 mm Tiefe Ø links 4,551 / 4,551, rechts 4,638 / 4,629,
Abstand 141,902 / 141,897 mm. Bei 0,50–0,80 mm links 3,787 / 3,815 mm,
rechts nicht hinreichend abgedeckt. Medianbreite jeweils 24,812 mm.
Keine Prüfung der Rohdatenintegration oder des 0,05-mm-Endnetzes.

### Zweite Modellfamilie: Reihenfolge der Marching-Cubes-Dreiecke

`python tools/obscan_first_face.py SESSION/temp/mainLOMCache.obmc SESSION/result/model.ply`
prüft pro Sitzung die ersten 4000 Blöcke, nur vollständige blockinterne Würfel
in lokaler Reihenfolge x schnellste Achse. Bei den 14 Gegenbeispielen haben
399023 von 993969 Kandidaten einen Modellnachbarn innerhalb 0,0001 mm. Für
diese Kandidaten reproduziert die orientierte Normale des **ersten** inzidenten
libigl-Dreiecks 390216 Richtungen (L2 ≤ 0,001), das letzte 17550, das Mittel
der Einheitsnormalen 17601. Bei L2 ≤ 1e−6 verbessert f32 in Metern vor dem
Kreuzprodukt die erste Variante von 2437 auf 137321 Treffer. Bei Scanspray
und Rascal dagegen nur 90/295775 für die erste Variante bei L2 ≤ 0,001.
Kein Rückschluss auf die Reihenfolge der Rohframeintegration.

Separater Vollvolumentest mit `--min-weight 2 --tag-source block-cube` in
`obscan_lom_model.py`: quer zur Kante beide lokalen Koordinaten um eins
reduzieren, mindestens null. Nur die Tagquelle wechselt. Bei den 14 Sitzungen
1629587 statt 554608 exakte Tags unter 1651553 gegenseitigen Paaren. Bei
Scanspray/Rascal schlechter; `lower` bleibt Standard. Die Modellfamilien
sind empirisch, weder Versions- noch Moduszuordnung nachgewiesen.

#### Vollvolumen und Blockgrenzen

`tools/obscan_first_face.py CACHE MODELL --all-blocks --halo` lädt die
positiven Nachbarflächen, -kanten und -ecken in ein lokales 9³-Gitter.
Fehlende Nachbarn bleiben unbekannt. Die Kante gehört zum Block ihres
unteren Endpunkts. Positionsvergleich in f64 (nächster Punkt unter 0,0001 mm),
Normalen aus f32-Meterkoordinaten: Blockursprung plus lokales Zellzentrum,
dann interpolierter Kantenversatz. Tag aus der unteren Würfelecke des ersten
inzidenten Dreiecks. Kein Zugriff auf das Modell zur Erzeugung der Kandidaten.

Über alle 364460 Blöcke der 14 Sitzungen erreicht der Versuch ohne `--halo`
1511070, mit `--halo` 1728527 verschiedene Referenzpunkte von 1731184.
Umgekehrt treffen nur 1728623 von 5440660 Kandidaten. Davon 1728376 gleiche
Tags, mit zusätzlicher Normalenprüfung 1702150 bei L2 ≤ 0,001 bzw. 857813
bei L2 ≤ 1e−6. 39 undefinierte Kandidatennormalen. Die erhebliche Überzahl
ist nicht durch Referenzabgleich zu entfernen. Die Auswahlregel ist offen.
Kontrolle Scanspray und Rascal: nur 117 gemeinsame Tag-/Normalentreffer
(0,001) unter 2092301 räumlichen Treffern. Nicht als Standard aktivieren.

#### Räumliche Abgrenzung und Gewichtshypothese

`--all-blocks --halo --cube-peak K` prüft vor der Triangulation, ob mindestens
eine der acht Würfelecken Gewicht ≥ K hat (0: aus). Die Modellgrenzen und
Abstände dienen nur der Auswertung. Unter 3712037 zusätzlichen Kandidaten der
14 Sitzungen liegen 3310004 außerhalb der achsparallelen Modellbox mit
0,0001 mm Zugabe und 3453189 ohne Nachbarn unter 5 mm. Die Gruppen überlappen.
13 dieser Sitzungen enthalten `editMdata`-Einträge. Das belegt keine konkrete
Schnittmaske. Die Überzahl ist nicht pauschal als Fusionsrauschen anzusehen.

| K | zusätzliche Kandidaten | verschiedene Modelltreffer | davon unabhängig: Extras ≥5 mm |
|---:|---:|---:|---:|
|0|3712037|1728527|3453189|
|4|3566855|1728527|3318907|
|5|3419569|1727795|3186048|

Bei Scanspray liegen nur 7048 von 238329 Extras ≥5 mm entfernt. K=4 kostet
hier 17744 verschiedene Modelltreffer. Keine globale Schwelle ableiten;
der Versuch verändert weder den Studio-Standard noch die Quellprojekte.

### Netznormalen: unabhängige Reproduktion aus Koordinaten und Indizes

`scan_slam::tsdf::equal_face_normals` normalisiert jedes orientierte
Kreuzprodukt einzeln, summiert je Vertex in Dreiecksreihenfolge und normiert
erneut. Rechenweg f64, Ein-/Ausgabe f32, Null bleibt Null. Keine Flächen-
oder Winkelgewichtung. Die Referenznormalen werden erst nach der Berechnung
zum Vergleich eingelesen. Reproduktion aus dem Projektstamm:

```sh
cargo build --release --offline --locked -p scan-slam --lib
rustc --edition 2024 -O tools/obscan_normals.rs -L dependency=target/release/deps \
  --extern scan_slam=target/release/libscan_slam.rlib -o "$TMPDIR/normal_probe"
python tools/obscan_normals.py "$TMPDIR/normal_probe" Keep30.db Remove30.db FineKeep.db
```

Bitgleich in allen drei Scanspray-Caches (10.102.489 Vektoren). Weitere
15 Sitzungen: 47.749.326 von 47.749.327 bitgleich. Ein X-Wert bei Rascal
ist 0 statt −3,49e−18. Inklusive 11.706 Nullvektoren insgesamt. Die Kontrolle
`--millimetres` rundet XYZ vorher auf f32-mm: nur 2.783 von 7.399.188
FineKeep-Vektoren bleiben bitgleich. Die Gleichheit betrifft ausschließlich
Netznormalen bei gegebenem Netz, nicht Normalen der Eingangsmessungen.
Die gespeicherten Richtungen sind damit keine unabhängige Beobachtung einer
Verschiebung im Fusionsschritt. Keine Änderung der Punktpositionen.

### Exportnormalen sind nicht die Cache-Normalen

`cargo build --release --locked --offline -p scan-slam --example credibility`
und `python tools/obscan_export_normals.py "$TMPDIR/normal_probe" Keep30.db FineKeep.db --level .3`
(Keep.db separat mit `--level 0`). Gleichnamige PLY daneben; Normalenprobe
wie oben neu bauen. Fünf Durchgänge, Inselanteil 0,001, Marker behalten.
Erst nach bijektiver Zuordnung mit vollständiger Übereinstimmung der
orientierten Dreiecke werden die Referenznormalen verglichen. Rechnen auf
geschnittenen Cache-Koordinaten in Metern, keine Rückrechnung aus PLY.

| Lauf | Vertices | XYZ gleich, zuerst mm | XYZ gleich, zuerst m | Normalen bitgleich, gleiche Stimmen | Normalen bitgleich, Fläche |
|---|---:|---:|---:|---:|---:|
| Keep |1347289|1346653|1346824|270|1346032|
| Keep30 |1333103|1325782|1327231|216|1319220|
| FineKeep |7289729|7268774|7273195|122|7250941|

`area_face_normals` summiert unnormierte Kreuzprodukte und normalisiert
erst am Ende. Die drei Ergebnisse stützen dieses Modell nur für den Export.
FineKeep: maximale euklidische Vektordifferenz 1,99994, also teilweise fast
entgegengesetzte Richtungen. Ursache noch nicht isoliert; die Geometrie
weicht bereits vor der Normalenbildung ab. Kein automatischer Austausch der
Fusionsnormalen, keine Änderung der gemessenen Kanten oder Durchmesser.

### Geschlossene Nachbarringe im Cache (4.3.5)

`tools/obscan_fans.py PITCH CACHE ...` prüft einen einzigen orientierten
Nachbarzyklus pro Zentrum. Bedingung: vierter Skalar gleich arithmetischem
Nachbarmittel bis 1e-6. Davon XYZ am Schwerpunkt bis 0,005 Rasterweiten:
Keep30 und Remove30 (0,1123198 mm) 3580/3915 bzw. 3614/3947,
FineKeep (0,05 mm) 29/23584. Bei zyklisch um 1333 versetztem Skalar
keine gemeinsamen Treffer. Von 23555 abweichenden FineKeep-Zentren
liegen nur 168 auf der Normalengeraden durch den Schwerpunkt innerhalb
derselben Toleranz (versetzte Normalen: 101). Eine reine Verschiebung des
Zentrums entlang seiner gespeicherten Normalen bei unveränderten Nachbarn
erklärt die Differenz nicht. Weder identische Ringe zwischen Läufen noch
eine bestimmte Reihenfolge der Interpolation und Punktbewegung sind belegt.

## UltraFine: Gegenprobe mit dem zugehörigen Cache

Der letzte Stand der privaten Arbeitskopie `Standard` enthält UltraFine:
SHA-256 von `result/Fused.ply` und Einzelarchiv identisch
(`45793431216a8e142e2e157574c0fd328afdd14c7003d6cd8eff57fa2bc0352c`).
Cache: 7.399.066 Vertices, 14.734.315 Dreiecke, 0,05 mm. Der geringe
Rasterkantenanteil besteht schon vor dem PLY-Export.

`python tools/obscan_normal_grid.py resources.obscan .05 .646453857421875 .02911376953125 .396484375`
nutzt die Phase aus `obscan_grid.py`. Euklidischer Abstand zur nächsten
Rasterkante ≤0,005 h (anders als die vorherige achsweise Toleranz): 3,269 %.
Bei freier Verschiebung bis ±0,5 h entlang der gespeicherten Normalen sind
44,968 % erreichbar; mit der Normale des vorigen Datensatzes 34,746 %, bei
zyklischem Versatz um 1.333 Einträge 19,799 %. Bei Remove30 im groben Raster
sind es schon ohne Verschiebung 98,100 %. Kein Rückschluss auf die tatsächliche
Verschiebung oder deren Richtung. Keine Geometrie wurde verändert.

Größte achsweise Dreiecksausdehnung innerhalb ±10 % von 1/2/4/8 h:
82,275 % aller UltraFine-Cache-Dreiecke. Median des mittleren Skalars je
Dreieck 0,6977 / 0,5173 / 0,3209 / 0,0898. Diese gröbere Einteilung ist
phasenunabhängig, kein Nachweis einer konkreten Baumstruktur.

`obscan_credibility.py` ab diesem Cache gegen 14.572.426 Exportdreiecke,
Markerentfernung im Herstellerlauf an, Schwelle 0,3. Abstände jeweils vom
Exportvertex zum nächsten Modellvertex ohne Registrierung, keine Bijektion.

| Schritte | Inselanteil | Modell-Dreiecke | P99 mm | Maximum mm |
|---:|---:|---:|---:|---:|
|5|0,001|14507354|0,073973|12,604877|
|5|0|14531991|0,073918|8,103990|
|0|0,001|14517055|0,085740|12,325281|

Auch ohne Inselentfernung fehlen netto 40.435 Dreiecke. Die Inselregel allein
erklärt die Differenz nicht.

### FineKeep: unabhängige Vorhersage ab feinem Cache ohne Markerentfernung

4.3.5, Arbeitskopie Ultra, 1330 Frames, Ultra an, NORMAL, VoxelSize 0,05 mm,
CredibleRatio 0,3, RemoveMarkers False, fusion_completed. Alle 28 geordneten
bfi/bfp-Blöcke mit Namen und Inhalt wie im Original. SHA-256 FineKeep.ply:
`04b07a638b17c83f2953e0349e459ea6b7d2199deee3078f3d02e3cd092ee746`.

`python tools/obscan_credibility.py FineKeep.db FineKeep.ply --level 0.3 --passes 5 --min-fraction .001`
mit vorab festgelegten Parametern ohne Anpassung an die Ergebnisgröße:
24.637 Dreiecke durch Inselregel entfernt. Bijektive Zuordnung, 7.289.729
Vertices, 14.507.645 von 14.507.645 Dreiecken inklusive Orientierung gleich.
In beiden Richtungen 7.289.728 Vertices innerhalb 0,0001 mm, Maximum
0,000126577 mm. Keine Bitidentität, keine Prüfung der Entstehung des Caches.

Direktvergleich der zwei Herstellerexporte ohne ICP: UltraFine hat netto
64.781 Dreiecke mehr. Abstand zum nächsten **Dreieck** >0,03 mm, feste
Zonen wie unten: FineKeep → UltraFine 76.359 Vertices, davon 2.208 ab
10 mm; umgekehrt 104.688, davon 1.833 ab 10 mm. Nicht mit dem nachfolgenden
Vertexabstand ab demselben Cache verwechseln. Die unabhängigen Läufe haben
verschiedene Caches; nicht jede Differenz ist der Markerentfernung zurechenbar.

### Richtungsprobe am UltraFine-Cache

`PYTHONPATH=tools python Rasterrichtung.py UltraFine.db model.ply SEED`
(lokales Messpaket, nur für diese Phase und dieses Projekt). Je Seed 120000
zufällige Cachevertices ohne Zurücklegen, mögliche Überschneidung zwischen
Stichproben. Wie in `obscan_normal_grid.edge_distance`: Treffer bei Abstand
≤0,005 h zur nächsten Gitterkante irgendwo auf dem Richtungssegment, nicht
notwendig am gemessenen Punkt. Nachbarrichtung = normiertes Mittel der
Normalen der im Dreieck jeweils folgenden Vertices, je Inzidenz eine Stimme.
Die Verschiebekontrolle rotiert die zufällig gezogene Normalenliste um 222.

| Richtung | ±0,5 h Seed 42 / 73 in % | ±4,5 h Seed 42 / 73 in % |
|---|---:|---:|
| ohne |3,20 / 3,30|3,20 / 3,30|
| Cache |45,19 / 44,77|53,67 / 53,14|
| Nachbarn |46,70 / 46,27|54,78 / 54,38|
| Verschiebekontrolle |19,48 / 19,06|32,11 / 31,99|
| nächster model.ply-Punkt |32,58 / 32,34|43,05 / 42,73|
| Mittel der 12 nächsten |37,28 / 37,03|46,16 / 45,78|

Die längere Suche erhöht die Zufallstreffer stärker als die Treffer entlang
der Cache-Normalen. Kein Beleg für große Verschiebungen. Das lokale Mittel
erklärt mehr Rasterbezug als Einzelpunktnormalen, aber auch im kurzen
Suchbereich weniger als die Hälfte. Weder der Normalenschätzer noch die
tatsächlichen Ausgangspositionen sind dadurch identifiziert. Kein Snapping.

### Räumliche Trennung von Markerzonen und Inselregel

`python tools/obscan_credibility.py resources.obscan UltraFine.ply --level 0.3 --passes 5 --min-fraction 0.001 --patches Markerregionen.csv`
nutzt die 32 vorab am groben 0-%-Paar bestimmten Änderungszentren aus
`obscan_patches.py`, nicht aus UltraFine ermittelte Markerpositionen.
Kein ICP, keine Maskierung. Abweichung: Abstand zum nächsten Vertex der
Gegenseite >0,03 mm. Pro Richtung wird im Quellnetz nur über Kanten zwischen
abweichenden Vertices verbunden. Die Radien beschreiben Auswertungszonen,
keine geschätzten Stickergrößen.

| Richtung | ≤5 mm | >5 bis <10 mm | ≥10 mm |
|---|---:|---:|---:|
| UltraFine → Modell |91576/214440|43159/832828|18/6272065|
| Modell → UltraFine |66567/190157|36225/827381|0/6272047|

Alle 18 äußeren Abweichungen sind über abweichende Kanten mit dem Bereich
unter 10 mm verbunden. Bei deaktivierter Inselregel bleiben diese 18 bestehen,
in Gegenrichtung treten dagegen 8.398 entfernte Vertices in 491 getrennten
Abweichungsgruppen hinzu. Grobe Kontrolle Keep30: keine Abweichung über der
Schwelle; Remove30: keine ab 10 mm. Das trennt zwei räumliche Fehlerbilder,
beweist aber weder eine bestimmte Markerinterpolation noch die Identität
der Dreiecke oder der Fusion vor dem Cache. Keine Änderung von Studio-Filtern.

### Bedingter Höhentest an Markerregionen

Nach `cargo build --release --locked --offline -p scan-slam --lib --example credibility`:
`rustc --edition 2024 -O tools/patch_height.rs -L dependency=target/release/deps --extern scan_slam=target/release/libscan_slam.rlib -o "$TMPDIR/probe-height"`,
`python tools/obscan_patch_height.py CACHE EXPORT "$TMPDIR/probe-height"`.
Der Test übernimmt die Triangulierung des Exports und dessen Rand. Als
unbekannt gelten Exportvertices >0,001 mm vom nächsten Modellvertex nach
Cache-Replay 0,3/5/0,001. Nur zusammenhängende Gruppen mit über 100 Vertices
und nicht kollinearem Rand werden bewertet. Die lokale Ebene entsteht nur aus
dem Rand. `patch_heights` erhält ausschließlich Randhöhen und Dreiecksindizes,
keine inneren Höhen. Es löst die harmonische Interpolation mit einheitlichen
Kantengewichten und festem Rand. Unverankerte Komponenten sind Fehler.

| Lauf | bewertet/geändert | ≤0,03 mm Ebene → harmonisch | P95 mm Ebene → harmonisch | Gruppen mit kleinerem P95 |
|---|---:|---:|---:|---:|
|Remove30|39863/39987|30949 → 33060|0,19800 → 0,16796|21/26|
|UltraFine|195214/195242|162320 → 154625|0,19488 → 0,18214|18/25|

Damit scheidet der pauschale Ersatz der Ebene durch diese Interpolation aus.
Die Teilaufgabe prüft Höhen, nicht die Erkennung, die Erzeugung der Topologie
oder die physische Form unter einem Aufkleber. Kein automatischer Studio-Eingriff.

### Eigenständige Dreiecke aus einem äußeren Ring

`python tools/obscan_disc.py Markerregionen.csv Keep30.ply "$TMPDIR/probe-height" NEW_DIR --radius 6 --reference UltraFine.ply`
nutzt die 32 Änderungszentren der separaten 0-%-Vergleichsläufe, keine automatische
Markererkennung. Die einzige Geometriequelle für den Aufbau ist Keep30, keine
Rohaufnahme. Vor dem Lesen des Ziels werden separate, synthetische OBJ-Flächen
geschrieben. Lokale Ebene aus der Kugelschale 6 bis 7,5 mm, mindestens 24 Punkte,
kleinster Singulärwert unter 10 % des mittleren, Höhenspanne maximal 0,5 mm.
Medianhöhe je Winkelsektor im projizierten Ring, 24 Randpunkte, Dreiecksgitter
0,15 mm, Delaunay und `patch_heights`. Kein Vernähen mit der Messfläche.

Gegenprobe: Abstand der Zielvertices in der 3-mm-Kugel zum nächsten Dreieck.
Ebene und Interpolation nutzen denselben Grundriss und dieselben Dreiecke.
Summen über Regionen, kein Anspruch auf disjunkte Flächen oder Maßhaltigkeit.

| Ziel | Bereiche | geprüft / insgesamt | ≤0,03 mm Ebene → interpoliert | ≤0,05 mm Ebene → interpoliert |
|---|---:|---:|---:|---:|
| Remove30 |9/32|2988/12260|2509 → 2476|2688 → 2692|
| UltraFine |9/32|13277/58413|10296 → 10347|12351 → 12327|
| Remove30, `--max-gap 2` |10/32|3258/12260|2595 → 2515|2915 → 2864|
| UltraFine, `--max-gap 2` |10/32|14325/58413|10296 → 10347|13127 → 12552|

Ohne Lückenergänzung scheitern 15 Regionen an Randabdeckung, fünf an der
Höhenspanne, zwei an der Ebenenprüfung und eine an der Punktzahl. Die optionale
zyklische Interpolation von bis zu zwei fehlenden Sektoren bei ≥75 % Belegung
erschließt Region 17, verschlechtert dort aber den P95. Die OBJ-Ausgaben sind
je Variante für beide Ziele bytegleich. Keine Freigabe als automatische Reparatur.

## Nahtprobe an CrealityScan 4.3.5 (test_scanspray)

`python tools/obscan_stitch.py Keep30.ply` listet allein aus dem Ausgangsnetz
neun annähernd kreisförmige Innenränder. Auch echte Bohrungen sind möglich.
Nur explizit ausgewählte einfache Ränder schließen; 8837 kreuzt sich in der
Projektion. Beispiel mit dem kompilierten `tools/patch_height.rs` als Solver:

```sh
python tools/obscan_stitch.py Keep30.ply --solver "$solver" --out Nahtprobe-Ring \
  --ids 1933 117147 147447 150425 151806 152394 153712 193755 --outer-gap 1.5
```

Ohne `--outer-gap` werden die Höhen harmonisch vom Rand fortgesetzt. Mit Option
stützt eine Ebene aus Sektormedianen außerhalb des Randes die Fläche, mit
0,75 mm Übergang. Beide Varianten verwenden dieselben Dreiecke. 22.101 neue
Punkte, 45.969 neue Dreiecke, 1.783 verbundene Randkanten. Original-XYZ und
Dreiecksindizes nach Rücklesen identisch. Neue Kanten in beiden Richtungen
genau einmal belegt. Reine Geometriekopie, kein Nachweis der Selbstschnittfreiheit;
39.425 offene Kanten verbleiben im Gesamtnetz.

Abstand der neuen Dreiecksschwerpunkte zum Referenznetz, nach 3D-Fläche
gewichtet. Naht = mindestens ein ursprünglicher Eckpunkt (3.466 Dreiecke).
Jeweils harmonisch → Außenring, ohne nachträgliche Ausrichtung:

| Referenz | Gesamtanteil ≤0,05 mm | P95 mm | Nahtanteil ≤0,05 mm |
|---|---:|---:|---:|
| Remove30 | 41,295 → 85,221 % | 0,21881 → 0,11454 | 29,407 → 31,962 % |
| UltraFine | 43,291 → 87,178 % | 0,21655 → 0,09720 | 30,046 → 32,349 % |

Gegenrichtung nur im Kern (Kugel mit 70 % des jeweiligen Radius): Mit Außenring
liegen 860/863 bzw. 3.664/3.675 Referenzpunkte innerhalb 0,05 mm vom Netz.
Das überschätzt die Übereinstimmung an der Naht. Beide Referenzen stammen vom
selben Projekt. Der Versuch prüft die Interpolation an einem fertigen Netz,
nicht die Fusion aus Rohframes, die Maßhaltigkeit oder die gesamte Markerentfernung.

### Kontrollversuch: Rand des Aufklebers in einer separaten Kopie

Nur 30,29 % der 1.783 unveränderten Randpunkte liegen höchstens 0,05 mm
vom UltraFine-Netz entfernt. Die vorherige Interpolation fixierte damit
gerade die Punkte, die vom Referenzergebnis abweichen. Die Projektion auf
die Außenringebene ist eine Hypothese für flache Untergründe, keine Messung.

`python tools/obscan_substrate.py Keep30.ply Nahtprobe-Ring Substrat-15 --width 1.5`
ändert ausschließlich eine neue Geometriekopie. Innerhalb des angepassten
Radius auf die Ebene projizieren, danach über 1,5 mm kubisch ausblenden.
Nur lokal mit dem Rand verbundene Punkte innerhalb 0,6 mm Ebenenabstand;
bei umklappenden Dreiecken lokal zurücknehmen. 11.113 alte und 18.730
ergänzte Vertices verändert. Keine Umkehrung, keine geänderten Indizes.
Rücksetzen mit `changes.npz` (Zeilen `ids` durch `before` ersetzen) stellt
die XYZ der Nahtprobe exakt wieder her. Kein automatischer Studio-Filter.

Flächengewichtete Schwerpunkte wie oben, Schwelle 0,05 mm, gleiche
Dreiecksindizes vor/nach der Änderung, jeweilige 3D-Flächen als Gewichte:

| Bereich | Dreiecke | Remove30 vorher → nachher | UltraFine vorher → nachher |
|---|---:|---:|---:|
| Ergänzung einschließlich Naht |45969|85,221 → 98,331 %|87,178 → 99,968 %|
| davon Naht |3466|31,962 → 99,451 %|32,349 → 99,524 %|
| geänderte Umgebung |22006|64,773 → 91,972 %|64,885 → 91,230 %|
| zusammen |67975|74,511 → 95,012 %|75,502 → 95,408 %|

P95 zusammen gegen UltraFine 0,14351 → 0,04828 mm. Auswertung einseitig;
kein unabhängiger Test, keine Freigabe für gekrümmte Bauteile, Bohrungen
oder Schrift. Dieselben Daten wurden zur Wahl der Übergangsbreite untersucht.

### FineKeep: Transfer auf 0,05 mm und Gegenrichtung

`obscan_stitch.py FineKeep.ply --solver "$solver" --out ring --ids 53655 508481 550569 597483 597486 785344 --outer-gap 1.5`
und `obscan_substrate.py FineKeep.ply ring projected --width 1.5`.
Unveränderte Parameter, Schritt 0,15 mm. Alle sechs einfachen Kandidaten
liegen nahe den groben Änderungszentren. Nur 508481 und 785344 liegen am
Bauteil; die übrigen vier nahe Z=0. Keine der beiden Prüfbohrungen gewählt.
2343 Randkanten verbunden, 34543 neue Dreiecke, 35143 alte und 13989 neue
Vertices in der Kopie verschoben. Rücksetzen per changes.npz exakt geprüft.

Feste, disjunkte Kugeln um die FineKeep-Randzentren, Radius jeweils
Fit-Radius + 1,5 mm. Flächengewichtete Dreiecksschwerpunkte innerhalb der
Kugeln zum nächsten Dreieck des jeweils vollständigen Gegennetzes ohne ICP.
Anteil ≤0,05 mm: Variante → UltraFine / UltraFine → Variante.

| Bereich | FineKeep | Ring | Projektion | P95 Projektion mm |
|---|---:|---:|---:|---:|
| Bauteil |49,779 / 23,763 %|69,549 / 70,621 %|93,704 / 93,957 %|0,0549 / 0,0542|
| Tisch |67,209 / 37,333 %|75,421 / 76,543 %|97,473 / 97,588 %|0,0366 / 0,0359|

Transfer auf anderes Ausgangsnetz, kein unabhängiges Bauteil. Nur sechs
Regionen, keine vollständige Markererkennung. Herstellerexport ist keine
Maßreferenz. Die Ergänzungen sind geschätzt, keine Messpunkte.

## Sources

[1] https://wiki.creality.com/en/3d-scanner/crealityscan/pointcloud-fusion
[4] https://wiki.creality.com/en/3d-scanner/crealityscan/ultra-detail
