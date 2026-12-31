# Open3DScan 0.12 | Implementierungsvertrag für Blaulaser-Fusion

**Ziel:** Feine Strukturen reproduzieren, ohne die gemessene Fläche zu zerlegen, reale Öffnungen zuzuschmieren oder mehr Punkte mit mehr Information zu verwechseln. Ausgangsstand `72d2db3`, kein bereits freigegebener Produktmodus. Abnahme und reproduzierbare Daten: [Prüfprotokoll](fusion-validation-0.12.md).

## 1. Trennung von Befund und Entwurf

Für die Implementierung nur diesen Vertrag, das Prüfprotokoll, die öffentlichen Quellen unten und eigenen Projektcode benutzen. Keine Herstellerprogramme, extrahierten Symbole, Speicherabbilder, Projektfragmente oder privaten Scans als Quellmaterial einchecken. Eine getrennte Testrolle darf die reguläre Anwendung bedienen und anonymisierte Ein-/Ausgabemessungen liefern. Abweichungen protokollieren, nicht durch Übernahme fremder Implementierung beheben.

**Öffentlich beschrieben:** Blaulaser unterscheidet Echtzeit- und Fusionsauflösung. Standard soll vollständiger sein, Fast schneller und kantentreuer. Rauschunterdrückung verändert Datenerhalt. Markerentfernung kann Lücken ergänzen. Lokales Nachscannen liefert zusätzliche Beobachtungen. [1] Ultra-Detail erweitert den zulässigen Einstellbereich für Blaulaser abhängig von Größe und verfügbarem RAM. [4]

**Nicht bekannt:** interner Feldtyp des Herstellers, Gewichtung, Filter, Nachbarschaften, tatsächliche Laufzeit, Gleichheit seiner Punktdistanz mit unserer Voxelweite, Bedingungen für Fast + Ultra und exakte dynamische Grenzfunktion. Die folgenden Algorithmen und Schwellen sind **eigene, überprüfbare Startentscheidungen**, nicht aus der Originalsoftware gewonnener Code. Auch eine gleiche Kurve würde keine identischen Algorithmen beweisen.

## 2. Einmal messen, wahlweise neu rechnen

1. Aufnahme bleibt unverändert. Rohbilder, soweit vorhanden, sind etwas anderes als abgeleitete 3D-Messungen. Für jedes Replay die tatsächlich verfügbare Stufe ausweisen. Live darf für kurze Latenz Frames überspringen, grob integrieren und die Darstellung ausdünnen. Dafür Messdaten im Archiv nicht verwerfen; fehlende Frames explizit zählen.
2. Offline einen unveränderlichen Stand der akzeptierten Messungen laden. Bei Bedarf Posen auf einer Kopie optimieren. Immer aus genau diesem Stand neu integrieren, **nicht** das Live-Netz, seine Eckpunkte oder eine bereits ausgedünnte Vorschau erneut als Frames werten. Bei identischer Quelle, Parametern, Posen und vollständigem passendem Feld ist Wiederverwendung zulässig. Keine zweite Pflichtfusion.
3. Aus dem finalen Feld einmal die Nullfläche vernetzen. Ein anderer Extraktor braucht keine neue Integration. Nur bei geändertem Feldschlüssel neu rechnen. Export schreibt das ausgewählte überprüfte Netz, nicht eine dritte implizite Rekonstruktion. Reparatur ist eine getrennte, reversible Variante.
4. Fehlen Frames, bleibt der explizite Import einer orientierten Punktwolke möglich. Er ist eine **neue Oberflächenschätzung**, kein Rohdaten-Replay. Fehlende Normalen: gesonderten Schätzschritt verlangen oder ablehnen. Kein künstlicher Kamerastandpunkt. Ein STL darf direkt geprüft/exportiert werden.

## 3. Anschluss an den Bestand

| Stelle relativ zu `crates/` | Verantwortung und Begrenzung |
|---|---|
| `scan-api/src/types.rs:1218` | `FusionRequest`: source/epoch/cursor/revision binden die Eingabe; cursor 0 bedeutet orientierter Import. voxel, band, support, filter, raster, optimize, robust, balance nicht als eine einzige Qualitätsstufe überladen. raster 0 heißt keine Ausdünnung. |
| `scan-backend/src/ops/fusion.rs:125` | Replay/Preview: neue Moduswahl in versionierte Optionen überführen, bestehende Anfragen unverändert interpretieren. Preview ist keine neue Scanquelle. |
| `scan-backend/src/ops/derived_fusion/laser.rs:192` | Bestehende Strahl-, Oberflächen- und robuste Varianten auf zulässige Provenienz prüfen. Keine relative Qualität in mm umdeuten. |
| `scan-slam/src/tsdf.rs:919`, `tsdf/cloud_support.rs:21` | Feld und räumliche Unterstützung; Strahlrichtung und Normale strikt unterscheiden. |
| `scan-slam/src/tsdf/adaptive_topology.rs:753`, `tsdf/live_adaptive_tests.rs:59` | Übergänge vor Wiederverwendung gegen Einheitsgitter testen. Existenz von Tests ist kein Nachweis der Freigabe. |
| `scan-backend/src/ops/mesh.rs:595`, `scan-geom/src/solid.rs:350` | Quellwahl, Extraktion und unabhängige Körperprüfung. Fehlende Prüfungen ergänzen, nicht aus Erfolg der Extraktion ableiten. |

Alle neuen Felder unten sind **logische Anforderungen**, keine Behauptung über vorhandene APIs. Rust hält den Echtzeitpfad; GPU nur Vulkan. Keine FFI/IPC im Scan. Python und libigl in diesem Paket sind ausschließlich unabhängige Offline-Prüfmittel. Vor UI-Arbeit Architektur- und Testvorgaben aus AGENTS.md lesen. Nur Scan darf aufnehmen; kein automatischer Gerätezugriff, kein Workspace-Wechsel bei scharfgeschalteter, pausierter oder laufender Aufnahme.

### Eingabestand und Lebenszyklus

- Geometrie in mm, Flächen in mm². Lokales rechtshändiges Rekonstruktionssystem fixieren, Sensorachsen bei der Aufnahmeadaptergrenze einmal konvertieren. Für Pose `(R,t)` gilt `p_w = R p_c + t`; Richtungen nur drehen und normieren. Endliche Werte, orthogonale Rotation mit positiver Determinante, bekannte Skala und konsistente Normalausrichtung fordern. Falsche Einheiten nicht automatisch passend skalieren.
- Pro Scan: stabile ID, Kalibrierungskennung, Modalität, unveränderte Anfangsbox vor Schnitt, Gitterursprung, Posenrevision und Zuordnung zum Objekt. Pro Frame: ID innerhalb des Scans, Zeit, gültige Pose und Annahmestatus. Pro Messung: ID, Ort, je nach Typ Blickstrahl oder orientierte Normale, optionale Farbe, validierte Unsicherheit mit Modellkennung, Maskengrund. Im Import sind Framezahl und Blickdiversität **unbekannt**.
- Drehteller- und Objektmarker getrennt führen. In jeder Lage zuerst in Objektkoordinaten ausrichten. Eine wiederverwendete Tellermarke ist keine zweite Beobachtung der Objektoberfläche. Ausgeschlossene Marker und gelöschte Messungen dürfen nach Replay nicht wieder auftauchen. Masken an Messungs-IDs oder versionierte räumliche Auswahl mit Transform binden. Durch Maskierung unbekannte Zellen nicht als freien Raum werten.
- Auftrag: Entwurf → Eingabe eingefroren → Vorprüfung → optional Posen → Integration → Prüfung → Vorschau → explizite Übernahme. Abbruch, Speicherlimit, veraltete Revision oder Eingabefehler führen zum Verwerfen temporärer Ergebnisse. Vor Übernahme Source, Epoch, Cursor, Revision, Masken, Kalibrierung, Posen und Parameter nochmals vergleichen. Fortschritt und Abbruch mindestens pro Frame bzw. Kachel. Keine halbfertigen Projektknoten.
- Feldschlüssel enthält Eingabestand, Transform, Gitterursprung, effektive Weiten, Band, Gewichtung, Filter, Modus, Detailmaske, Algorithmusversion. Extraktor und Reparatur bilden eigene nachgelagerte Schlüssel; reine Punktgröße, Wire-Ansicht und Ausgabe-Raster ändern das Feld nicht. Altes Projekt ohne neue Felder im bisherigen Verhalten öffnen. Fehlt die Originalbox, Ultra nicht über eine nachträglich beschnittene Box entsperren.

## 4. Moduswahl und Ressourcen

| Auswahl | Eigene Umsetzung | Nicht zulässig |
|---|---|---|
| Standard | Alle gültigen Frames, zweiter robuster Durchlauf, richtungsabhängige Unterstützung, Abdeckung vor Geschwindigkeit | Freiflächen heimlich schließen |
| Schnell | Dieselben Daten, ein stabiler Durchlauf, begrenzte Unterstützung, kein zweiter Residuenpass | Nur Vorschau umbenennen, ohne Messung bessere Kanten versprechen |
| Ultra | Zusätzliche Freigabe feiner Raster bei Standard, danach lokale Evidenz prüfen | Global 0,02 mm erzwingen oder Details erfinden |
| Lokal nachscannen | ROI und neue registrierte Messungen, außerhalb unverändert | Hochskalieren alter Punkte als neue Aufnahme zählen |
| Orientierter Import | Eigenes Profil für XYZ + Normalen, Rasterreihe zu Diagnosezwecken | Hersteller-Modus oder unabhängige Mehrfachsicht behaupten |

Fast + Ultra vorerst mit Erklärung ablehnen, nicht still umschalten. Getrennt im Original testen. NIR behält seinen bestehenden Pfad. Die folgenden Herstellergrenzen betreffen nur die **wählbare Auflösung**, nicht erreichbare Genauigkeit. Für Raptor laut [4]:

| Längste ursprüngliche Seite L in mm | Normal, Minimum mm | Ultra, Minimum mm |
|---|---:|---:|
| 0 < L ≤ 100 | 0,10 | 0,02 |
| 100 < L ≤ 300 | 0,10 | 0,02 bis 0,10 |
| 300 < L ≤ 500 | 0,10 | 0,10 |
| 500 < L ≤ 800 | 0,10 bis 0,25 | 0,10 bis 0,20 |
| L > 800 | 0,25 | 0,20 |

Hersteller: über 8 GB verfügbar, unter 16 GB Ultra-Untergrenze 0,10 mm; Tabelle ab 16 GB 0,02 mm, Beispiel bei genau 16 GB aber 0,10 mm. Es zählt die strengere Grenze. Die Intervalle beschreiben einen dynamischen Mindestwert, keinen frei wählbaren Bereich. [4]

**Eigene Richtlinie v1:** RAM als verfügbare Bytes und Dezimal-GB protokollieren; unklar, wie der Hersteller rundet. Bis einschließlich 8 GB Ultra sperren, bis einschließlich 16 GB 0,10 mm, darüber 0,02 mm. Für Ultra zwischen 100 und 300 mm stückweise linear durch (100;0,02), (180;0,06), (300;0,10); für beide Profile zwischen 500 und 800 linear zwischen den jeweiligen Tabellenendpunkten. In ganzzahligen µm rechnen und zur nächsten 10-µm-Stufe aufrunden, exakte Stufen unverändert lassen. Normales Profil ohne erfundene RAM-Tabelle. Mehrere Lagen: Vereinigungsbox der unbeschnittenen Daten in fixiertem Objektsystem, zusätzlich keine kleinere Grenze als die strengste Einzelaufnahme. Bei fehlender gültiger Größe keine automatische Feinfreigabe.

Vor Start belegte Blöcke einschließlich Band und Übergängen über trockenen Indexlauf abschätzen. Obergrenze aus Blockanzahl × realer Blockgröße plus Index, Frames, Zwischenpuffer, Mesh, Undo und gleichzeitig residentem Altstand; geprüfte Integeroperationen. Aggregate gegen Prozesslimit und verfügbaren Speicher prüfen, bei Unified Memory GPU-Anteil nicht als zweiten freien Pool verbuchen. V1 höchstens 70 % des verfügbaren Restbudgets neu reservieren. Bei Überschreitung gröberes Raster/kleinere ROI anbieten, nicht heimlich anwenden. Während der Arbeit tatsächlich belegte Bytes überwachen. Gewünscht, zulässig, tatsächlich verwendet und Gründe separat anzeigen.

## 5. Eigener Referenzalgorithmus für die Umsetzung

**Erst einheitliches Gitter, dann lokal verfeinern.** Für einen fairen Vergleich dieselben Posen, denselben Ursprung und dieselben Masken fixieren. Jede Stufe muss auch einzeln im Offline-Test laufen.

1. Pro Kachel lokale Stützabstände unabhängig von der gewünschten Feinweite bestimmen. Startwert: 12 nächste kompatible Nachbarn in höchstens 1 mm, getrennt nach Flächenseite. Bei Normalen Skalarprodukt ≥0,9 und normaler Versatz zu beiden Tangentialebenen ≤25 % der Verbindungslänge. Keine Nachbarschaft über Sichtbarkeitssprung, gesperrte Maske oder nachgewiesenen Freiraum. Für Strahldaten erst aus registrierten Nachbarpunkten eine lokale Ebene mit mindestens drei nicht kollinearen Punkten schätzen; bei instabiler Ebene nur Strahlpfad, keine fingierte Flächennormale.
2. Tangentialprojektion in zwei Hauptachsen zerlegen. Für jede Achse je Seite den nächsten Nachbarn innerhalb 30° zur Achse suchen, längeren der zwei Abstände als Pitch nehmen. Fehlt eine Seite, Detail dort unbestätigt; am Rand einseitige Stütze begrenzen. Pro fester 2-mm-Kachel den 90. Perzentilwert der größeren Abstände protokollieren, zusätzlich Anteil überhaupt auswertbarer Punkte. Eine einzelne dichte Linie genügt nicht. Erste Freigaberegel für feine Innenbereiche: ≥80 % auswertbar, Pitch-P90 ≤ 2h, mindestens drei verschiedene akzeptierte Frames mit zusammen ≥10° Blickspreizung; für Import nur Diagnose ohne Mehrsichtfreigabe. Ist die Regel verletzt, lokale Rückstufung auf nächstgröbere geprüfte Stufe vorschlagen oder Gebiet als unterabgetastet markieren. Schwellen mit den Profiltests prüfen, nicht an Rascal nachoptimieren.
3. Für Zellzentrum x, Messung p und nach außen orientierte Einheitsnormale n: `d = dot(n,x-p)`. Für Strahl u von Kamera zur Messung: `d = dot(u,p-x)`. Positiv vor der sichtbaren Fläche. Strahl- und Normalenabstände nicht ungeprüft vermischen. Nur innerhalb Band `|d| ≤ 3h` integrieren, `d/(3h)` begrenzen. Ohne Messung kein Vorzeichen. Quer zum Strahl kalibrierten Messfußabdruck nutzen; fehlt dieser, bestehenden uniformen Strahlpfad als Baseline nutzen und das im Bericht markieren.
4. Bei orientierten Daten elliptischen Fußabdruck entlang der beiden Stützachsen testen. Start-Halbachsen Standard `max(1,25h; 0,8 × Pitch)` mit Deckel `2,5h`, Schnell `1,25h`. Innerhalb der Ellipse mit normiertem Radius ρ Gewicht `max(0,1−ρ²)`; außerhalb null. Bei widersprüchlichen Seiten nicht verbreitern. Keine global vergrößerte Scheibe gegen Löcher einsetzen. Fehlende Unterstützung als Grund zählen.
5. Pro Zelle und `(Scan,Frame)` Beiträge zu einem gewichteten Mittel reduzieren, Gesamtgewicht pro Frame auf eins deckeln, verschiedene Frames einmal zählen. Im Import räumliche Unterstützung separat führen. Einheitliche Gewichte als Basis; inverse Varianz nur mit passendem validiertem Messmodell, Distanzrichtung und Einheiten. Keine aus Farbhelligkeit abgeleiteten Sigmawerte. Standard bildet zuerst ein vorläufiges Feld, dann neu aus den Originalbeobachtungen ein zweites mit Huber-Faktor `min(1,h/|Residual in mm|)` für nichtnull Residuen, sonst eins. Ohne gestützte Vorhersage Basisgewicht behalten. Vorlauf nicht nochmals addieren. Schnell bleibt beim ersten Pass.
6. In stabiler Reihenfolge nach Block, Zelle, Scan, Frame, Messung reduzieren; feste Summenreihenfolge und f64-Referenz für Tests. Je Zelle Gewicht, gewichteten Abstand, unabhängige Unterstützung, Residuenstreuung und Ablehnungsgründe führen. Ein fehlender Wert ist kein Nullabstand. Erst durch tatsächlich gestützte Vorzeichenwechsel eine Oberfläche ziehen. Ausgabeausdünnung nur nach diesem Schritt, nicht als Quelle für das Netz.
7. Einheitliches Feld mit Surface Nets und Dual Contouring vergleichen. Für scharfe Kanten Ebene-Schnittpunkt nur bei gut konditionierter Lösung innerhalb der Zelle, sonst Mittel der gestützten Schnittpunkte. Keine Quad-Fläche durch unbekannte Zellen. Identische Kanten global indizieren; Grenzfälle d=0 durch einheitliche Vorzeichenregel, keine zellenweise Zufallswahl. Ungültige und degenerierte Dreiecke zählen und als Fehler melden, nicht nur unsichtbar machen.
8. Lokale Stufen nur im Verhältnis 2:1, bei größeren Sprüngen Zwischenstufen. ROI in Objektkoordinaten fixieren. Halo mindestens Band plus maximaler Stützradius plus eine grobe Zelle. Betroffene Kacheln einschließlich Halo aus allen zulässigen alten und neuen Messungen neu rechnen. Pro Übergangsfläche ein eindeutiger Eigentümer über globale Zellschlüssel; gemeinsame Schnittpunkte aus derselben Feldprobe. Keine überlagerten groben und feinen Schalen. Falls Nahttest fehlschlägt, keine adaptive Veröffentlichung; einheitliches Vergleichsgitter separat anbieten.

## 6. Was als Netz gelten darf

Offene Messoberfläche, reparierte Oberfläche und geprüfter Volumenkörper getrennt benennen. Vor und nach jeder Reparatur Anzahl und Länge offener Kanten, geschlossene Randzüge, offene Ketten, Kanten mit mehr als zwei Flächen, nichtmannigfaltige Vertex-Fächer, Orientierung, Selbstschnitt, Degeneration, Komponenten und Fläche prüfen. Bei mehreren Schalen auch Verschachtelung prüfen. Leeres Ergebnis ist Fehler. Geschlossen nur bei vollständiger Prüfung und ohne Defekte. Durchgangsbohrung mit umlaufender Wand ist kein zu stopfendes Loch. Ohne Evidenz keine automatische Kappe. Marker ausschließen und entstehende Lücke füllen sind zwei Optionen. Ergänzte Flächen mit Herkunft und Fläche speichern; für Messungen standardmäßig ausschließen. Nach STL-Rückimport erneut prüfen, da gemeinsame Indizes verlorengehen. Fehlt ein Prüfverfahren, Status „nicht geprüft“ statt grün.

**Reihenfolge für einen Folge-PR:** Baselines und Negativfälle einfrieren → Herkunft und Speicherplaner → getrennte Standard/Schnell-Pfade → Detailfreigabe → Übergänge → UI und Export. Jede Stufe gegen das [Prüfprotokoll](fusion-validation-0.12.md) abnehmen. Kein Modus gilt allein durch sichtbare Regler oder hohe Punktzahl als fertig.

## Sources

[1] https://wiki.creality.com/en/3d-scanner/crealityscan/pointcloud-fusion
[4] https://wiki.creality.com/en/3d-scanner/crealityscan/ultra-detail
