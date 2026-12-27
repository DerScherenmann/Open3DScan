# Arbeitsauftrag: Geometrie erkennen, prüfen und lokal glätten

**Projekt:** Open3DScan · **Status:** Umsetzungsvorschlag · **Einsatz:** Offline-Nachbearbeitung technischer Bauteile

## Ziel und Abgrenzung

Implementiere im bestehenden 3D-Viewport einen nicht destruktiven Arbeitsablauf: **Analysieren → farbig prüfen → lokal korrigieren → Ergebnis vergleichen → als Variante übernehmen**. Auf einer verrauschten Planfläche soll die Rauheit sinken, ohne eine angrenzende schmale Fase zu beseitigen. Die erste Version muss ohne trainiertes Modell funktionieren. Keine Änderungen an Aufnahme, Tracking oder Scannersteuerung.

**Leitfall:** An einem gefrästen Block erkennt die Software eine Fase fälschlich als Kante. Der Anwender markiert die Fase, korrigiert die Klasse und sperrt sie gegen Glättung und Reduzierung. Er glättet die angrenzende Fläche, prüft den Querschnitt und speichert die Variante. Nach erneutem Öffnen bleiben Zuordnung, Sperre und Rezept editierbar.

## AP 0 – Verbindliche Rust-Neuimplementierung der ScanRuler-Funktionen

**Umfang:** Alle für diesen Auftrag ausgewählten Verfahren aus ScanRuler fachlich auswerten und in Open3DScan eigenständig in Rust implementieren. Kein Port der gesamten ScanRuler-Anwendung. Keine TypeScript-/JavaScript-Laufzeit, kein Node-Dienst und keine neue C++-Brücke für Detektion, Ausgleich oder Filterwahl. Die vorhandene Offline-CAD-Schnittstelle für Volumenoperationen und STEP ist davon getrennt. Auch ein optionales ML-Modell darf für den geometrischen Rust-Pfad nicht erforderlich sein.

1. **Referenzmatrix vor der Umsetzung:** Für jedes Verfahren aus AP 1 und AP 1b Referenzversion, fachliches Verhalten, Eingaben, Ergebnisse, Fehlerfälle, vorgesehenes Rust-Modul und eigenen Abnahmetest dokumentieren. ScanRuler dient als Funktionsreferenz. Mathematische Verfahren unabhängig spezifizieren und implementieren; keine zeilenweise Übersetzung, kopierten Tests oder übernommenen Datenbestände. Lizenzprüfung vor jeder etwaigen Wiederverwendung; ein Sprachwechsel hebt Lizenzpflichten nicht auf.
2. **Modulgrenzen gemäß `AGENTS.md`:** Reine Rust-Geometrie in `scan-geom` für Nachbarschaften, Segmentierung, robuste Startschätzung, Gauß-Elemente, Residuen, Querschnitte und lokale Bearbeitungsregeln. `scan-api` für Befehle und Ergebnisdaten, `scan-backend` für abbrechbare Berechnung und Quellzuordnung, `scan-io` für versionierte Speicherung, `scan-app` und `scan-compute` für Auswahl und farbige Vorschau. Bestehende Funktionen vor Neuentwicklung prüfen. Keine Abhängigkeit des Rechenkerns von UI oder Scannerhardware.
3. **Numerik und Nachvollziehbarkeit:** Fits mit lokal zentrierten Koordinaten und `f64` berechnen, Einheiten explizit führen. Zufallsbasierte Schätzungen mit reproduzierbarem Startwert testen. Ungenügende Stützung, Mehrdeutigkeit und fehlende Konvergenz als unterscheidbare Ergebnisse zurückgeben. Automatik, Klick und Pinsel müssen bei identischer Punktmenge und gleichen Parametern denselben Rechenkern verwenden.
4. **Lieferreihenfolge:** Zuerst eine durchgängige Rust-Funktion vom Klick auf eine Bohrungswand über Regionserweiterung, freien Zylinderfit, farbige Residuen und manuelle Korrektur bis zum gespeicherten Messobjekt. Danach automatische Suche im ganzen Scan, weitere Elementtypen, lokale Glättung und CAD-Konstruktion. Die lokale Glättung darf nur die abgeleitete Geometrie in Richtung eines bestätigten Fits verschieben; Messbasis und freier Fit bleiben erhalten.
5. **Abnahme:** Eigene synthetische Referenzkörper mit bekannten Sollwerten und unabhängige reale Scans verwenden. Fehler in Lage, Richtung und Maß sowie Laufzeit und Speicher dokumentieren. Soweit verfügbar, Ergebnisse bei identischer Auswahl und vergleichbaren Fit-Einstellungen mit ScanRuler vergleichen; Unterschiede begründen. Referenzvergleich und Sollwertprüfung getrennt ausweisen. Tests und Betrieb müssen ohne installiertes ScanRuler funktionieren.

## AP 1 – Referenzen und geometrischer Detektor

1. Zuerst Referenzfälle mit bekannten Sollflächen und Klassen anlegen: Ebene mit Rauschen, scharfe Kante, Dreiflächen-Ecke, echte Fase, kleiner Radius, Bohrung, dünner Steg, Nut und Gewinde. Dichte, Rauschen, Ausfälle, Lage und Blickrichtungen variieren. Gleiche Geometrie einmal mit Fase und einmal ohne testen. Unterhalb der auflösbaren Breite ausdrücklich „unsicher“ zulassen.
2. Pro Punkt lokalen Abstand `d` robust bestimmen und Nachbarschaften zunächst bei `2d`, `4d`, `8d` vergleichen. Diese Werte sind Versuchseinstellungen. Gegenüberliegende Wände und getrennte Oberflächen nicht allein wegen räumlicher Nähe zusammenfassen. Randlagen und zu wenige Stützpunkte kennzeichnen.
3. Normalen, Streuung, Krümmung und robuste Anpassungsfehler von Ebene, Zylinder und gekrümmter Fläche ermitteln. Bei vorhandener TSDF zusätzlich Beobachtungen, Residuen und Blickrichtungsvielfalt nutzen. Bei importierten Wolken fehlende Messqualität als unbekannt führen.
4. Kontinuierliche Normalenänderung gegen getrennte Flächengruppen prüfen. Zwei stabile Flächen sprechen für eine Kante, drei unabhängige für eine Ecke. Eine schmale, zusammenhängende Zwischenfläche mit zwei Übergängen spricht für eine Fase. Mehrere Skalen und räumlichen Zusammenhang verlangen. Bei widersprüchlicher Evidenz nicht schärfen.
5. Zusammenhängende Regionen bilden. Je Punkt speichern: Quellrevision, stabile lokale Zuordnung, automatische Klasse, Region, Sicherheitsscore und Begründung. Manuelle Klasse, Bearbeitungsregel und Sperre separat halten. Ein heuristischer Score ist keine kalibrierte Wahrscheinlichkeit.

## AP 1b – Gemeinsame Gauß-Ausgleichselemente für Detektion, Messung und CAD

**Vor AP 2b umsetzen.** Ein Gauß-Element minimiert die Summe der quadrierten geometrischen Abstände der verwendeten Messpunkte zum idealen Element. Es ist kein Gauß-Glättungsfilter. Den Fit immer auf der unveränderten Messbasis der gewählten Revision berechnen, nicht auf geglätteten Vorschaupunkten. Automatische Erkennung und manuelle Auswahl verwenden denselben Fit-Dienst.

- **Elemente:** zuerst Ebene, räumlicher Kreis, Zylinder und Kegel, später Kugel und Torus. Abgeleitete Achsen, Mittelpunkte, Schnittgeraden und Schnittpunkte mit ihren Bezugselementen verknüpfen. Ein Messobjekt bleibt unabhängig von der CAD-Konstruktion editierbar.
- **Punktauswahl:** automatisch, per Klick mit zusammenhängender Regionserweiterung oder per Pinsel. Robuste Startschätzung gegen Fremdpunkte, anschließend geometrischer Ausgleich. Bei Zylindern Achsrichtung aus Normalen schätzen, Kreis quer zur Achse initialisieren, Lage, Richtung und Radius gemeinsam verfeinern. Für Ebenen orthogonalen Ausgleich, für nichtlineare Elemente z. B. gedämpftes Gauß-Newton-Verfahren einsetzen. Nichtkonvergenz und schlecht bestimmte Lösungen melden.
- **Fit-Modi:** freier Gauß-Fit auf allen ausgewählten Punkten als nachvollziehbare Referenz. Optional robuster Vorauswahlmodus oder iterativer Sigma-Ausschluss mit einstellbarem Faktor, Abbruchgrenze und Mindeststützung. Ausgeschlossene Punkte sichtbar und wieder zuschaltbar halten. Gewichtete Fits und Fits mit festem Ø, fester Achse oder Rechtwinkligkeitsbedingung separat kennzeichnen. Freies Messergebnis nie überschreiben.
- **Bohrungswand:** axiales Auswertefenster im Schnitt verschiebbar machen, um Fase, Senkung und Grund auszuschließen. Mehrere achsnormal geschnittene Kreise entlang der Tiefe vergleichen. Sprung, stetige Radiusänderung oder wandernde Mittelpunkte als Hinweise auf Stufen, Konizität oder Achsabweichung prüfen. Kleine Kreisbögen und kurze Wandstücke trotz niedrigem RMS als potenziell instabil melden.
- **UI und Bericht:** verwendete und ausgeschlossene Punkte, signierte Abweichungskarte, RMS, Minimum, Maximum, Spannweite, Winkelabdeckung und axiale Stützlänge anzeigen. Kennzahlen auf der verwendeten und der gesamten Auswahl gegenüberstellen. Die Spannweite am Gauß-Element ist keine automatische Minimumzonenprüfung; RMS ist keine Durchmesserunsicherheit. Ein Gauß-Durchmesser ist kein garantierter Passdurchmesser.
- **Abnahme:** bekannte Referenzgeometrien mit Teilbögen, Stufen, Senkung, Fremdpunkten und ungleichmäßiger Abtastung. Nach Änderung des Auswertefensters Fit aktualisieren, physische Bohrungstiefe nicht aus dem Fenster ableiten. Freie und gebundene Ergebnisse nach Speichern und Laden reproduzieren. Prüfen, dass weder Glättungsstärke noch Vorschauauflösung den Messfit verändern.

**Fachliche Referenz:** lokal geprüftes Archiv `ScanRuler-0.15.6.zip`, nicht mit aktuellem Upstream gleichsetzen. Im Archiv unter `src/core/fit/`: `segment.ts:10` (Flächenregionen), `plane.ts:22` (Ebene), `cylinder.ts:2` (Zylinder und fester Radius), `fitCylinderFromSeed.ts:2` (Auswahl und Auswertefenster), `cylinderSlices.ts:2` (Querschnitte), `clip.ts:2` (Punktausschluss). Vergleichsfälle: `tests/cylinderStepped.test.ts:39` und `tests/cylinderTwoSurfaces.test.ts:72`. Fit-Dateien sind `AGPL-3.0-only`. Fachliche Anforderungen und eigene Referenzkörper verwenden; keine Übernahme oder direkte Portierung von Quellcode oder Tests ohne Lizenzprüfung.

## AP 2 – Farbige Punktvorschau und Korrektur

| Geometrie | Farbe | Automatische Behandlung im ersten Durchlauf |
|---|---|---|
| Ebene | Blau | Robuste lokale Ebenenanpassung, begrenzte Annäherung entlang der Normalen; Reduzierung im Inneren zulässig |
| Freie Rundung | Grün | Bilaterale Normalenglättung, schwache lokale Projektion |
| Zylinder / Bohrung | Türkis | Nur bei stabilem Fit radiusbewusst glätten, Durchmesser kontrollieren |
| Fase / kleiner Radius | Gelb | Eigene Region schützen, nicht über die Übergänge mitteln |
| Kante | Orange | Quer zur Kante sperren, keine automatische Schärfung |
| Ecke | Rot | Position und Dichte schützen |
| Feindetail, etwa Gewinde oder Steg | Magenta | Keine automatische Glättung oder Reduzierung |
| Unsicher / möglicher Ausreißer | Grau schraffiert | Unverändert lassen, zur Prüfung anbieten; nicht automatisch löschen |

- Ansichten: Originalfarbe, Klassen, Sicherheit, geplante Bearbeitungsstärke, Ergebnis und Abweichung in mm. Legende anklickbar, Klassen isolierbar. Originalfarben nie überschreiben. Sperren und manuelle Änderungen zusätzlich durch Kontur bzw. Symbol anzeigen.
- Auswahl per Klick auf Punkt oder Region, Pinsel mit Radius in mm und Lasso. Standardmäßig nur sichtbare Oberfläche; Durchwahl ausdrücklich einschalten. Hinzufügen, abziehen, Auswahl auf zusammenhängende Fläche erweitern. Bei reduzierter Anzeige die betroffene Vollauflösung vor Bestätigung hervorheben.
- Inspektor: automatische und wirksame Klasse, Gründe, Punktzahl, lokaler Abstand, Filter, Stärke, maximale Verschiebung in mm und Zielpunktabstand. Klasse ändern und Filter unabhängig davon überschreiben. Aktionen „Schützen“, „Auf Automatik zurücksetzen“, Undo/Redo, Abbrechen.
- Priorität: **Sperre vor manueller Bearbeitungsregel vor Klassenrezept**. Manuelle Klasse ersetzt die automatische Klasse für die Rezeptwahl. Sicherheitsgrenzen gelten immer. Erneute Analyse behält Korrekturen bei gleicher Quellrevision. Bei unklarer Zuordnung nach Schnitt, Merge oder neuer Abtastung Konflikt anzeigen, niemals still übertragen.
- Analyse und Vorschau abbrechbar im Hintergrund. Veraltete Ergebnisse verwerfen. Reduzierte Vorschau kennzeichnen. Vor Übernahme endgültige Variante in voller Auflösung prüfen und genau dieses Ergebnis speichern.

## AP 2b – Bohrungen erkennen und als editierbare CAD-Features konstruieren

**Ziel:** Eine Bohrung ist nicht nur eine geglättete Innenwand. Der Anwender kann aus einem geprüften Vorschlag einen parametrischen, materialabtragenden Schnitt erzeugen und später Durchmesser, Lage, Richtung und Tiefe ändern. Die Messung bleibt als getrennte Referenz sichtbar.

1. **Kandidaten finden:** Auf der Trägerfläche geschlossene oder teilweise sichtbare Eintrittskonturen suchen. Innenwandpunkte robust an einen Zylinder anpassen, Achse und Radius gemeinsam verfeinern. Den Eintrittspunkt durch Schnitt der Achse mit der Trägerfläche bestimmen. Bei schrägen Bohrungen ist die Eintrittskontur auf einer Ebene elliptisch. Innen- und Außenseite, Winkelabdeckung, axiale Abdeckung und Residuen prüfen. Einen runden Datenverlust ohne Wandnachweis nur als unbestätigten Kandidaten markieren. Bohrungsränder vor automatischem Lochfüllen und Reduzieren schützen.
2. **Typ bestimmen:** Durchgang nur bei nachgewiesenem Austritt, Sackloch nur bei erfasstem Grund vorschlagen. Sonst Tiefe „unbekannt“, beobachtete Mindesttiefe getrennt anzeigen. Flachen Grund und Bohrspitze unterscheiden, zylindrische Tiefe und Gesamttiefe getrennt führen. Koaxiale Stufen, Zylinder- und Kegelsenkungen als zusammengehörige Teilprofile behandeln. Gewinde, Langlöcher, offene Nuten und sich kreuzende Bohrungen im ersten Schritt zur manuellen Prüfung aussteuern. Kein Gewinde aus dem Durchmesser ableiten.
3. **Vorschau:** Kandidat anklicken. Zugeordnete Messpunkte, Eintrittskontur, Mittellinie, transparentes Schnittvolumen und axialen Querschnitt gemeinsam anzeigen. Messwerte und Konstruktionswerte nebeneinander führen: Mittelpunkt im gewählten Bezugssystem, Achse, Ø, Tiefe, Endbedingung, ggf. Senkmaß und Winkel. Fitfehler in mm und fehlende Messbereiche zeigen. Punkte hinzufügen oder ausschließen und neu einpassen. Achse optional senkrecht zur Bezugsfläche setzen, Werte manuell vorgeben. Niemals still auf Nennmaß runden. Abweichung nach jeder Änderung neu anzeigen.
4. **Konstruieren:** Ein bestätigter Vorschlag erzeugt ein editierbares Bohrungsobjekt mit Bezug, Parametern, Herkunft je Wert und Quellrevision. Bei vorhandenem gültigem CAD-Volumenkörper daraus einen analytischen Schnitt mit der gewählten Endbedingung erzeugen. Bei reiner Punktwolke oder Dreiecksmesh zunächst das Feature samt abgeleitetem Werkzeugkörper speichern; für den endgültigen Schnitt einen geeigneten Grundkörper auswählen oder rekonstruieren. Bestehende unregelmäßige Hohlräume nicht durch bloßes Nachbohren als repariert ausgeben: Fehlendes Material kann ein Schnitt nicht ergänzen. In diesem Fall Grundkörper vor der Bohrung rekonstruieren und bestätigen lassen.
5. **Ausgabe:** Gültigen Volumenkörper und analytische Zylinder-/Kegelflächen nach STEP-Export und erneutem Import prüfen. Parametrische Historie im Projekt erhalten; STEP nicht als Garantie für einen editierbaren Featurebaum im Ziel-CAD darstellen. Fehlgeschlagene Schnitte ohne Änderung am Ausgangskörper verwerfen.

**Erster Meilenstein:** einzelne zylindrische Durchgangs- und Sackbohrung auf ebener Bezugsfläche, inklusive unbekannter Tiefe, manueller Korrektur und Schnitt an einem Referenzquader. Danach Senkungen, Stufen und Lochbilder. Für Lochbilder gemeinsame Achsrichtung, Durchmesser und Raster nur auf ausdrückliche Bestätigung koppeln. CAD-Kernel-Anbindung und Austauschformate vorab auf Verfügbarkeit prüfen; keine Abhängigkeit von einem trainierten Modell.

## AP 3 – Lokale Verarbeitung und Qualitätssicherung

- Bestehende regionale Mesh-Reparatur erweitern. Bei Scans das erhaltene TSDF als Rekonstruktionsquelle verwenden; keine Neufusion einer reduzierten Vorschau. Für Importe den Punktwolkenpfad kennzeichnen. Zuordnung zum Mesh über lokale Quellunterstützung, Flächenseite und Normalen prüfen. Bei Konflikten schützen. Originaldaten, TSDF und Messfarben unverändert lassen.
- Glättung und Punktreduzierung getrennt einstellbar machen. Zuerst nur glätten. Bilateraler Startversuch: Radius `3d`, räumliches Sigma `1,5d`, Normalen-Sigma `12°`, zwei Durchläufe. Kumulative Verschiebung gegen die unveränderte Ausgangsgeometrie begrenzen. Keine Mittelung über Klassengrenzen. Schutzsaum zunächst `2d`, auf der bearbeitbaren Seite weich auslaufen lassen.
- Reduzierung separat zuschalten: im sicheren Ebeneninneren zunächst Zielabstand `2d` testen, sonst Originaldichte. Pro Zelle Flächengruppen trennen. Keine Löcher überbrücken. Punktreduktion nicht mit QEM-Dreiecksreduktion verwechseln. Keine spätere globale Bearbeitung darf Sperren aufheben.
- Ebenenschnitt zur Kanten- oder Eckrekonstruktion nur als spätere, ausdrücklich aktivierte Funktion. Keine reale Fase oder Rundung durch eine theoretische Spitze ersetzen. Rekonstruierte Geometrie kennzeichnen.
- Vorher/Nachher mit gleicher Kamera, Querschnitt und Abweichungskarte anbieten. Konkrete Prüftoleranzen je Bauteil vor dem Versuch in mm festlegen. Bei Überschreitung Bearbeitung zurücknehmen und Grund sowie tatsächlich angewendete Parameter je Region anzeigen. Unbekannte Abweichungen nicht als null werten.
- Variante mit Quellrevisionen, Transformationen, Detektorversion, Korrekturen, Rezept und Ergebnis speichern. Vorherige Variante wiederherstellbar halten.

## AP 4 – Abnahme und Lieferumfang

**Oberstes Ziel: kleinster nachgewiesener Messfehler auf unabhängigen Prüfstücken, nicht kleinster Abstand zum idealen CAD.** Echte Fertigungsabweichungen müssen erhalten bleiben. Punktzahl und optische Glätte sind nachrangig.

1. Je Prüfkörper Soll-CAD, unabhängig gemessenen Ist-Zustand desselben Exemplars (vorzugsweise Koordinatenmessgerät mit Messunsicherheit) und wiederholte Scans getrennt dokumentieren. Bauteilzustand, Einheit, Bezugssystem, Messstrategie und Ausgleichsverfahren abgleichen. Ohne unabhängige Referenz nur CAD-Abweichung oder Wiederholbarkeit berichten.
2. Referenzdaten vorab aufteilen: Entwicklung, Parameterauswahl und unangetastete Abschlussprüfung nach Bauteilfamilie. Für alle Varianten dieselbe Bezugsausrichtung verwenden, keine nachträgliche Bestanpassung auf den zu prüfenden Bohrungen. Aufnahmen nach neuer Aufspannung und aus unterschiedlichen Richtungen wiederholen.
3. Unbearbeitetes Ergebnis, bisherige Methode und neue Parameterreihen auf identischen Eingaben vergleichen. Pro Merkmal getrennt berichten: Ist minus Soll (Fertigung), Scan minus Ist (Messfehler), bearbeitet minus Ist (Restfehler) und bearbeitet minus Scan (Bearbeitungseinfluss). Für Maße und Lagen systematische Abweichung, Wiederholstreuung, absoluten P95-Fehler, Maximum und Ausfallquote ausweisen. Ausgeschlossene oder nicht erkannte Merkmale nicht als fehlerfrei zählen.
4. Vorab Toleranzen und Unsicherheitsbudget pro Merkmal festlegen. Parameter nur übernehmen, wenn die Verbesserung gegen die unabhängige Referenz belastbar ist und kein geschütztes Merkmal die vorher vereinbarte Grenze verletzt. Bei vergleichbarer Genauigkeit die schonendere Variante wählen. Testbericht mit Eingaberevisionen, Parametern, Softwarestand und reproduzierbarem Aufruf liefern.

**Externe Prüfdaten zur Evaluierung:** [4] für CT/KMG/CAD (Globus-Dateizugriff und Zuordnung vor Einsatz prüfen), [5] für die Recherche zu Bohrungen und Fertigungseinflüssen (Rohdatenumfang nicht bestätigt), [6] für STEP-Ist/Soll-Vergleiche an Profilen, nicht als unabhängige Scannerkalibrierung. Keine dieser Quellen ersetzt Wiederholungsmessungen mit dem Raptor.

- [4] https://doi.org/10.5683/SP3/5XLJVS
- [5] https://doi.org/10.15480/882.14720
- [6] https://doi.org/10.18150/WJGJR3

| Prüfung | Abnahmekriterium |
|---|---|
| Erkennung | Auf getrennten Referenzteilen je Klasse Präzision, Trefferquote und Verwechslungen berichten; Anteil „unsicher“ getrennt ausweisen. Keine Freigabe durch bloßes Einstufen aller Punkte als unsicher. |
| Glättung | Auf der definierten verrauschten Referenzebene als vorläufiges Entwicklungsziel mindestens 30 % weniger RMS-Abstand zur Sollfläche. Lage und Neigung separat prüfen. |
| Detailerhalt | Kantenlage, Fasenbreite, Radius, Bohrungsdurchmesser und Stegbreite gegen Sollwerte und vorab festgelegte Toleranzen prüfen. Kein Verlust einer aufgelösten Referenzfase. |
| Manuelle Sperre | Keine Verschiebung oder Entfernung gesperrter Quellpunkte in der abgeleiteten Punktwolke. Geschützte Mesh-Bereiche gegen die unbearbeitete Extraktion prüfen. Pinsel auf Vorderseite verändert Rückseite nicht. |
| Bohrungserkennung | Gerade und schräge Bohrungen, verdeckten Grund, fehlende Rückseite, Außenzapfen und kreisförmige Messlücke prüfen. Keine automatische Durchgangsannahme ohne Austrittsnachweis. Lage-, Achswinkel-, Durchmesser- und Tiefenfehler getrennt berichten. |
| CAD-Konstruktion | Am Referenzquader Durchgang und Sackloch erzeugen, Ø und Tiefe ändern, neu aufbauen, speichern und wieder öffnen. Schnitt im Querschnitt und nach STEP-Rückimport auf Innenfläche, Lage, Durchmesser, Restwand und gültiges Volumen prüfen. Ohne Grundkörper kein fertiges Volumen behaupten. |
| Projekt | Leitfall einschließlich Undo/Redo, Abbruch, Neuaufbau, Speichern und Wiederöffnen automatisiert prüfen. Originalquellen bleiben identisch. |
| Reale Scans | Gegen bisheriges Verfahren und unbearbeitete Variante vergleichen. Laufzeit, Speicher, Reduktionsrate, Korrekturaufwand und Rücknahmen dokumentieren. Ohne unabhängige Referenz keine Aussage über absolute Maßhaltigkeit. |

Liefern: integrierte Bedienoberfläche, reproduzierbare Testfälle, Vergleichsbericht mit Querschnitten, Bedienhinweise und dokumentierte Grenzen. Projektprüfungen gemäß `AGENTS.md`. Die vorgeschlagenen Zahlen sind Entwicklungsziele, keine Messergebnisse.

## AP 5 – Optionaler ML-Versuch, getrennte Freigabe

**Fragestellung:** Verwechselt ein Modell auf unbekannten realen Bauteilen seltener Fasen, Rundungen, Kanten und Messrauschen als der geometrische Detektor? Das Modell schlägt Klassen vor; es verschiebt oder löscht keine Messpunkte.

1. Referenzdaten aus CAD-Geometrie mit bekannten Flächen und Übergängen synthetisch abtasten. Scannerähnliche Lücken, Dichteunterschiede und Rauschen variieren. Reale, fachlich geprüfte Raptor-Scans für Validierung und unabhängigen Abschlusstest vorsehen.
2. Nur ausdrücklich bestätigte Klassenzuordnungen lokal und optional als Trainingsbeispiele exportieren. Eine Bearbeitungssperre ist kein Geometrie-Label. Auch korrekt erkannte Bereiche stichprobenartig prüfen, nicht nur Fehler sammeln. Keine automatische Übertragung oder Selbstschulung im Produkt.
3. Nach Bauteilfamilie aufteilen, bevor Varianten erzeugt werden. Alle Wiederholungsscans und synthetischen Ableitungen eines Teils bleiben im selben Datensatz. Testteile nicht für Parameterauswahl verwenden.
4. Zunächst einen kleinen Klassifikator auf den geometrischen Merkmalen trainieren, etwa Gradient Boosting. Erst bei belegtem Bedarf ein 3D-Punktnetz vergleichen. Offline-Training reproduzierbar dokumentieren. Lokale Inferenz ohne CUDA-Pflicht, geometrischer Rückfallpfad bei fehlendem Modell oder unsicherer Entscheidung.
5. Freigabe nur bei weniger übersehenen Schutzdetails und geringerem manuellem Aufwand auf zurückgehaltenen realen Teilen, ohne zusätzliche Toleranzverletzungen bei vergleichbarer Flächenglättung. Andernfalls bleibt der geometrische Detektor Standard.

## Einstieg in den Bestand

- `crates/scan-geom/src/goal_repair.rs:450` – bestehende Regionsklassifikation auf dem Mesh; Punktvorschau gesondert anbinden.
- `crates/scan-slam/src/editing.rs:9` – bisherige Voxelmittelung ohne Trennung der Flächenseiten.
- `crates/scan-api/src/types.rs:1108` – globale Rezeptableitung als Ausgangswert.
- `crates/scan-app/src/panels/mesh.rs:535` – bestehende Verfahrensauswahl.
- `docs/experiments/goal-meshing/README.md` – bisherige Sicherheitsprüfungen und Grenzen der Vergleichsdaten.
