# Fusion 0.12 | Prüfanweisung und Messbericht

Gegenstück zum [Implementierungsvertrag](fusion-contract-0.12.md). Drei getrennte Fragen: Was erlaubt die Bedienoberfläche? Wie ähnlich sind zwei Oberflächen? Bleiben die richtigen Strukturen geschlossen bzw. offen? Keine dieser Fragen lässt sich mit einer einzigen Prozentzahl beantworten.

## A. Tatsächlich ausgeführte Referenzversuche

Referenzprogramm CrealityScan 4.3.3 unter Proton/Wine, privates Xvfb und Software-Vulkan, isolierter Prozess ohne USB, Kameras oder Netzwerk. Nur entbehrliche Kopien in eigener Umgebung; keine wertvollen Originalprojekte zur Konvertierung öffnen. Über „Projekt oder Modell öffnen“ jeweils eine Kopie laden. Historischer Windows-Export Rascal mit älterer Firmware laut Nutzer; damalige Programmversion, Auflösung und Modus unbekannt. Die aktuelle Installation hat diese Exporte **nicht** erzeugt.

| ID | Eingabe/Aktion | Beobachtung | Schluss |
|---|---|---|---|
| B01 | ASC öffnen | 1.191.598 Punkte angezeigt | Anzeige bestätigt |
| B02 | Mit ASC Modell bearbeiten | abgelehnt, Hinweis auf OBJ/PLY/STL | kein wiederholbarer Weg zu neuer Fusion aus dieser ASC |
| B03 | binäre STL öffnen | 2.347.635 Dreiecke angezeigt | Vergleichsnetz lesbar, nicht als fehlerfrei qualifiziert |
| B04 | vorhandene Projektkopie öffnen | als ungültig abgelehnt, Löschung abgelehnt | Ursache ungeklärt; keine erfolgreiche Vor-Fusions-Sitzung |
| B05 | Standard, Schnell, Ultra und ROI mit identischen Frames berechnen | BLOCKED durch fehlenden nutzbaren Vor-Fusions-Stand | keine Moduskurve, kein Nullwert |

Die ASC liegt geometrisch praktisch auf den Eckpunkten der STL (maximaler Abstand zum nächsten STL-Vertex unter 0,000702 mm). Keine unabhängige Messung, kein Beweis der Herstellungsreihenfolge. Der folgende Test misst, **was unser Importpfad beim erneuten Rekonstruieren einer bekannten Oberfläche erhält oder verliert**. Er testet weder Live-Tracking noch die physische Genauigkeit oder die Produktionsfusion von Laserframes. Eine 0,02-mm-Zeile ist keine Ausführung von Creality Ultra.

## B. Wiederholung ohne Scanner

Im Open3DScan-Checkout auf Basis `72d2db3` mit den Dateien aus der Übergabe. Nur selbst gebaute Probe ausführen. Rust-Toolchain und Cargo-Abhängigkeiten des Projekts vorausgesetzt. Python 3.14; in privater Arbeitsumgebung `ASC` und `STL` auf lokale Dateipfade des zusammengehörigen Exportpaars setzen, `OUT` auf ein neues Verzeichnis außerhalb des Repos. Keine Daten ins Repository legen.

```bash
set -eu
: "${ASC:?}" "${STL:?}" "${OUT:?}" "${TMPDIR:?}"
V=$(mktemp -d "$TMPDIR/fusion012.XXXXXXXX")
uv venv --python 3.14 "$V/py"
P="$V/py/bin/python"
uv pip install --python "$P" numpy==2.5.5 scipy==1.18.1 libigl==2.6.3 matplotlib==3.11.2
cargo build --locked --release -p scan-slam --example fusion_probe
cargo test --locked --release -p scan-slam --lib
"$P" -B -m unittest discover -s tools -p test_fusion_curve.py -v
PROBE="${CARGO_TARGET_DIR:-target}/release/examples/fusion_probe"
"$P" -B tools/fusion_curve.py "$ASC" "$STL" "$PROBE" "$OUT"
"$P" -B tools/fusion_curve.py "$ASC" "$STL" "$PROBE" "$OUT/holdout" --rows \
  399610 431192 157899 1035887 32886 2875 1080355 980996 55869 291427 443761 523878 \
  477790 510320 1051718 764027 676335 523173 688766 1037025 904203 849099 294376 753083
```

Im ZIP zusätzlich `plot_holdout.py` für genau dieses zweite Design: `"$P" plot_holdout.py "$OUT/holdout"`. Die CSV enthält Anteile von 0 bis 1, die Tabellen unten Prozent. `report.json` enthält die SHA-256-Werte beider Eingaben, der gebauten Probe und des Messskripts sowie Einzelergebnisse. Binärhash kann je nach Build abweichen. Bei fremdem Modell neue Zentren wählen; die Zeilennummern sind nur für dieses ASC in unveränderter Reihenfolge gültig. Für andere Registrierungen **nicht** die Paarprüfung umgehen: eigenes Protokoll mit unabhängig bekannten Passpunkten verwenden.

### Messdefinition oriented-export-v1

- ASC: sechs endliche Spalten XYZ und Einheitsnormale, mm; binäre STL mit konsistenter Länge. Jeder ASC-Punkt muss einen STL-Eckpunkt innerhalb 0,002 mm haben. Keine nachträgliche Ausrichtung, Skalierung oder ICP. Eingaben vor/nach Lauf vergleichen. Neue Ausgabeordner, kein Überschreiben.
- Pilot: nullbasierte ASC-Zeilen 0, 397199, 794398. Zweite Serie: NumPy `default_rng(12012).permutation` über Zeilen; erste 24 mit Abstand >12 mm zu bisherigen Zentren inklusive Pilot. Maßgeblich ist die feste Liste oben. Räumlich getrennt, aber **ein Objekt**, keine unabhängigen Scans oder gezielte Stichprobe feiner Gravuren.
- Je Zentrum alle Punkte im Radius ≤6 mm, höchstens 100.000, Originalkoordinaten. Pro Raster frisches `TsdfVolume`, einmal `integrate_oriented_cloud`, Band 3 Voxel, keine Farbe. `extract_mesh_opts` mit Standardwerten und je Surface Nets (SN) und Dual Contouring (DC). Keine Glättung, Füllung oder Dezimierung. Die Probe testet die Core-Funktionen, nicht die gesamte GUI.
- Für jede Richtung alle Dreiecksschwerpunkte innerhalb <4 mm; Gewicht ist die jeweilige Dreiecksfläche. Abstand zum nächsten Punkt **auf einem Dreieck** des Gegenstücks, nicht zum nächsten Eckpunkt. Ziel ist das lokale Netz bzw. alle STL-Dreiecke, deren Box den ±6-mm-Würfel schneidet. Ein Schwerpunkt pro Fläche ist eine Näherung. Für sehr lange Dreiecke zusätzlich unterteilen, als neue Protokollversion ausweisen.
- Toleranz τ in µm: 1, 2, 5, 10, 20, 30, 50, 75, 100, 150, 200, 300, 500. `R(τ)` = Anteil der Referenzfläche mit Abstand ≤ τ zum Kandidaten; `P(τ)` umgekehrt. Je Richtung erst Flächen über alle Regionen summieren, dann teilen. `F = 2PR/(P+R)`; bei Nenner null oder leerem Ergebnis F=0. Fehlende Regionen nicht weglassen. P allein kann bei fast vollständig verschwundener Oberfläche 100 % erreichen.
- Topologie unabhängig: geometrisch exakt gleiche Positionen zusammenführen, ungerichtete Kanten mit beiden Enden im Innenradius zählen, dabei **alle** inzidenten Dreiecke berücksichtigen. Inzidenz eins = offen; >2 = überbelegt. Länge der offenen Kanten summieren. Kein Zerschneiden des Netzes am Messradius. Weder Randlänge noch Zahl offener Kanten ist eine Lochzahl. Keine Aussage über globale Dichtheit. Ähnliche Randlängen können an völlig anderen Stellen liegen.

### Ergebnis bei 50 µm zulässigem Abstand

Je Serie 6 Raster × 2 Extraktoren × 13 Toleranzen = 156 CSV-Zeilen. Proben: 36 bzw. 288 regionale Netzauswertungen. Gleiche Eingabe- und Werkzeughashes in beiden Läufen. Fläche und Topologie separat lesen.

| h mm | F Pilot SN % | F weitere 24 SN % | F weitere 24 DC % | R / P weitere 24 SN % | Rand mm SN (24) | offen / überbelegt SN (24) |
|---:|---:|---:|---:|---:|---:|---:|
| 0,250 | 98,189 | 99,054 | 98,894 | 99,179 / 98,930 | 114,20 | 529 / 6 |
| 0,150 | 99,455 | 99,689 | 99,677 | 99,778 / 99,600 | 129,20 | 1.006 / 9 |
| 0,100 | 99,289 | 99,752 | 99,749 | 99,804 / 99,699 | 157,81 | 1.857 / 17 |
| 0,075 | 94,263 | 98,758 | 98,769 | 97,753 / 99,784 | 212,92 | 3.354 / 12 |
| 0,050 | 90,795 | 98,391 | 98,393 | 96,948 / 99,878 | 367,10 | 8.672 / 42 |
| 0,020 | 0,000 | 0,015 | 0,015 | 0,008 / 100,000 | 3,98 | 274 / 0 |

STL selbst: Pilot 21,53 mm, weitere 24 Bereiche 116,16 mm bei 621 offenen und null überbelegten Kanten. Bei 0,02 mm im Pilot nur sechs innere Dreiecke je Verfahren, in der zweiten Serie 236 und sieben völlig leere Innenbereiche je Verfahren. Bei 0,05 mm in der zweiten Serie 1.066.987 innere SN-Dreiecke, bei 0,10 mm 279.971. Mehr Dreiecke lösen das Randproblem nicht. Die beiden Stichproben verhalten sich bei kleinen Rasterweiten sichtbar unterschiedlich; deshalb Einzelergebnisse behalten. Keine dieser Varianten ist als dichter Körper abgenommen.

**Prüfbare Erklärung, keine alleinige Ursachenfeststellung:** `cloud_support.rs` sucht für den orientierten Import kompatible Nachbarn bis 4h und fällt ohne dritten Nachbarn auf Radius 1,25h zurück. Bei h=0,02 mm sind das 0,08 bzw. 0,025 mm. Eine feinere Einstellung kann so den Zusammenhalt verlieren. Im Folgeversuch bei unveränderten Posen und identischem Extraktor nur diese Unterstützung ändern; Anteil Rückfälle, Zellen mit gestütztem Vorzeichenwechsel, F und Randlage mitschreiben. Gegenprobe mit zwei eng benachbarten Wänden. Beide Extraktoren verlieren hier ähnlich viel Fläche; daraus folgt keine Diagnose für einen anderen Live-Scan oder für das Bildschirmmuster.

## C. Abnahmetests für die neue Implementierung (spezifiziert, nicht als bestanden zählen)

**Gemeinsame Vorrichtung:** analytische Flächen in mm, Basisraster h=0,10 und Feinraster 0,05; Test bei 0,02 separat nur mit ausreichender Dichte. Abtastung Schritt h/2 auf jeder Fläche, exakte Normalen; im Frame-Test neun orthografische Ansichten je sichtbarer Seite mit Winkeln −20°, 0°, +20° um beide Tangentialachsen, nur erster Treffer je Strahl. Gitterphasen 0, 0,25h und 0,5h je Achse als gemeinsame Translation, Rotationen 0°, 17°, 45° um Y. Zuerst ohne Rauschen, dann Normalversatz mit Seed 12012, σ=0,1h und 1 % Ausreißern mit +5h. Keine zufällige Neuregistrierung. Alle Gates je Fall, nicht nur im Mittel. Diese Werte sind eigene Startziele, keine Herstellertoleranzen.

| ID | Gegeben / Aktion | Erwartung, Freigabekriterium |
|---|---|---|
| T01 | Identische Aufnahme, zwei Vorschauweiten, Vorschau einmal aus; gleicher eingefrorener Offline-Stand | Gleiches kanonisch sortiertes Feld und Netz im CPU-Referenzlauf; keine neue Integration bei reinem Extraktorwechsel. Fehlende Frames melden. |
| T02 | Einen Frame 100-mal mit derselben ID einreichen; dann drei echte verschiedene IDs | Im ersten Fall Gewicht und unabhängige Anzahl wie einmal; drei IDs getrennt zählen. Identische Blickrichtung allein gibt keine Detailfreigabe. |
| T03 | cursor 0 mit ASC, danach Replay ohne Archiv, NaN, Nullnormale, ungültige Pose, nicht passendes Sigma-Modell | ASC explizit als Import. Alle unzulässigen Anfragen vor Übernahme abweisen. Kein automatischer Wechsel vom Replay zum Import. |
| T04 | Ebene 12 × 12, nur mittlere 8 × 8 auswerten, alle Phasen und Winkel | Ohne Rauschen keine inneren offenen Kanten, F(h/2) ≥99 %, p95 Normalabstand ≤0,25h. Zusätzlich Abstandsverteilung in Tangentialebene und nach Rasterrichtung aufschlüsseln; Renderdarstellung nicht als Geometrie werten. |
| T05 | Geschlossene Kugel Radius 5 sowie Würfel Kante 10 vollständig beobachtet | Nichtleer, eine Komponente, null offene/überbelegte Kanten, keine ungültigen Vertex-Fächer, Selbstschnitte oder Nullflächen; Orientierung nach außen; Volumenfehler ≤2 %. Wiederholen nach STL-Rückimport. |
| T06 | Platte 12 × 12 × 2 mit mittiger Durchgangsbohrung Ø2, alle Innenwände beobachtet | Geschlossene orientierte Schale, Durchgang frei, Achsstrahl ohne Treffer, Durchmesserfehler ≤2h in drei Querschnitten. Eine Kappe gilt als Fehler trotz Dichtheit. |
| T07 | Zwei gegenüberliegende Wände mit Abstand 4h und 8h; daneben absichtlich unbeobachtete quadratische Zone 10h × 10h | Keine Verbindungsdreiecke zwischen Wänden; Zentrum der Zone unbekannt, keine gemessene Deckfläche. Explizite Reparatur bleibt getrennt und markiert. |
| T08 | Auf Platte getrennte Nuten und Rippen Breite 0,08 / 0,12 / 0,20 / 0,40 / 0,80, Höhe bzw. Tiefe 0,20, Länge 5, Abstand 1 | Pro Merkmal 21 gleichmäßig verteilte Querprofile im mittleren 3-mm-Abschnitt. Bei Breite ≥4h in mindestens 19 Profilen richtiges Vorzeichen, Amplitudenfehler ≤20 %, Breitenfehler auf halber Höhe ≤h. Fehlende Profile zählen als Fehlschlag. Kleinere Merkmale separat als Auflösungsgrenze berichten. |
| T09 | Dieselbe Ebene, Linienabstand 0,20 und entlang der Linie 0,01, dann zweite orthogonale Serie; h=0,02 | Einzelrichtung nicht als dichte Fläche zertifizieren. Querabstände, gültige Stütze und Rückstufung protokollieren; nach zweiter Serie erneut prüfen, nicht automatisch freigeben. |
| T10 | Saubere Ebene und Ausreißervariante, identische Posen; Standard gegen Schnell | Standard senkt p95 gegenüber unrobuster Baseline oder bleibt innerhalb 0,05h, R(h) höchstens 1 Prozentpunkt schlechter. Schnell erst bei niedrigerer Medianlaufzeit als schneller bewerben; Kantentreue über T08 messen. |
| T11 | Lokale Detailbox schneidet Kugel, Würfelkante und Blockgrenze; dasselbe auf einheitlichem Feingitter | Null neue Randkanten, T-Verbindungen oder Doppelflächen an der Naht. p95 im Übergang ≤ h_grob gegen Feingitter. Außerhalb ROI + Halo unverändert. Wiederholte Anwendung mit denselben Messungs-IDs idempotent. |
| T12 | Zwei Lagen eines Teils, gleiche Tellermarker, Objekt gedreht; einen Objektmarker ausschließen, speichern, erneut laden und fusionieren | Kein Teller im Objekt, keine wiedererstandenen gelöschten Punkte, beide Lagen in korrekten Objektkoordinaten, keine künstliche Füllung. |
| T13 | RAM 8, 8,01, 15,99, 16, 16,01, 32 GB; L jeweils knapp unter, auf und über 100/300/500/800 mm, zusätzlich 80/180/400 | Eigene Tabelle und Rundung exakt prüfen. Bei 32 GB Ultra für 80/180/400: 0,02/0,06/0,10. Bei 16 GB und 80: konservativ 0,10. Zuschneiden 400→80 ändert Grenze nicht. NIR sowie Fast+Ultra gesperrt. |
| T14 | Budget vor Start überschritten, Überlauf der Blockzahl, Abbruch in jeder Phase, Revision während Vorschau ändern | Kein partieller Knoten, Altstand und Archiv unverändert, Speicher freigegeben, Fehlergrund sichtbar. Kein automatischer Rasterwechsel. |
| T15 | `--mock`: Scan scharf/pausiert/aktiv, danach Studio und Export im Leerlauf | Kein Wechsel während aktiver Sitzung, keine physische Aufnahme außerhalb Scan, keine Geräteaktivierung durch Offline-Auftrag. |
| T16 | Leeres Netz, fehlendes Dreieck, doppelte Fläche, nur an einem Vertex verbundene Schalen, Selbstschnitt, invertierte Schale | Jeder Fehler separat erkannt, kein positiver Körperstatus. Unverfügbare Prüfung ausdrücklich unbekannt. |

Bereits automatisiert sind **nur die Kontrollen des Messwerkzeugs** in `tools/test_fusion_curve.py`: verlorene Teilfläche, leere Ausgabe, Distanzschwelle und Rückrichtung, Fläche statt Patch-Anzahl, Zuschnitt ohne Scheinrand, Topologie unabhängig von Nähe, falsche Paarung, abgeschnittene STL und vollständige Rasterausgabe auch bei leerem Netz. Die vorhandenen Rust-Tests prüfen Bestand, nicht die künftigen Modi.

## D. Vergleich mit dem Original nach Freigabe eines geeigneten Projekts

1. Voraussetzung: legal nutzbare, vollständig wiederöffnbare Projektkopie **vor** der Fusion. Für paarweise Algorithmusvergleiche zusätzlich dieselben Messungen mit bekannten Posen, Einheiten und Masken für beide Programme. Andernfalls nur Bedienverhalten oder Endergebnisse verschiedener Pipelines vergleichen und entsprechend kennzeichnen. Keine Aufnahmen nötig, wenn ein solches Archiv existiert.
2. Pro Fall frische Kopie, Version/Firmware soweit bekannt, angezeigter freier RAM, Anfangsbox, Modalität, Posenstatus, Eingabehash, Optionen, tatsächliche Rasterweite, Zeit bis exportierbar, Spitzen-RAM und Exporthash protokollieren. Erst Standard/Schnell bei gleicher zulässiger Weite, danach Ultra aus/ein im gemeinsamen Bereich, dann feinere Stufen bis zur echten Grenze. Fast + Ultra in beiden Schaltreihenfolgen prüfen. Begrenzung vor/nach Schnitt vergleichen. Keine Prüfwerte durch Manipulation eines Projekts erzwingen.
3. Rauschfilter und Markerentfernung zunächst aus; je Folgelauf nur eine Option ändern. Lokale Detailaufnahme nur mit verfügbaren zusätzlichen Frames. Je Zustand mindestens drei Wiederholungen in wechselnder Reihenfolge, Laufzeitmedian und Spannweite sowie Hersteller-gegen-Hersteller-Streuung angeben. Unterschiedliche Rechner nicht für Geschwindigkeit gegeneinander werten.
4. Fallprotokoll: `case_id, build, input_id, repeat, mode, ultra, requested_mm, allowed_min_mm, effective_mm, status, reason, export_id, elapsed_s, peak_bytes`. Status PASS/FAIL nur bei vergleichbarer Beobachtung, sonst BLOCKED, NOT_RUN oder INVALID mit Grund. Ein reguläres leeres Resultat ist ein Qualitätsfehler, kein fehlender Versuch. Bedienübereinstimmung = gleiche beobachtete Entscheidungen / auswertbare gepaarte Entscheidungen, zusätzlich Nenner relativ zu allen geplanten Fällen. Bei Nenner null „nicht messbar“.
5. Für echte Netzpaare eigenes Messprotokoll ohne ASC-Vertex-Prüfung: dieselben festgelegten Objektkoordinaten, kein freies Best-Fit, beide Netze direkt vergleichen. Pro Modus und Raster F(τ), R, P mit denselben Schwellen wie oben. Einzelregionen, Median und Spannweite über Wiederholungen, Randlage und T08-Erkennung gegen Merkmalsbreite separat zeichnen. Bei verfügbaren CAD-Solldaten beide Systeme auch gegen CAD prüfen. **Keine** Mittelung von Bedienquote, Topologie und Flächennähe. Kein Paritätsurteil ohne erfolgreich gepaarte Fälle und bestandene Negativtests.
