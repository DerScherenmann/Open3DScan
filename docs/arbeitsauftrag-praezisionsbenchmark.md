# Arbeitsauftrag für den zweiten Agenten: Unabhängige Präzisionstests für Open3DScan

**Auftrag:** Entwickle und führe eine eigenständige Rust-Testsuite aus, die nachweist, ob Filter, Punktreduzierung, Geometrieerkennung und Gauß-Fits die reale Form genauer wiedergeben. Liefere ausführbaren Code, geprüfte Referenzfälle und einen ersten reproduzierbaren Bericht. Kein reines Konzept. Beginne sofort mit dem Prüfstand, auch wenn die neuen Filter noch nicht aufrufbar sind.

**Entscheidende Frage:** Entfernt eine Einstellung Messrauschen, ohne eine echte Maßabweichung, Fase oder Kante zu entfernen? Ein optisch glattes, aber maßlich falsches Bauteil muss durchfallen.

## 1. Parallelbetrieb mit Hermes / GLM 5.3

- Projekt: `/home/jensh/Open3DScan`. Zuerst `AGENTS.md` und `docs/arbeitsauftrag-feature-detection.md`, insbesondere AP 1b und AP 4, lesen. Branch, Revision und lokale Änderungen frisch prüfen. GLM 5.3 besitzt Filter, produktive Schnittstellen, UI und bestehende Tests. Du besitzt ausschließlich den neuen Prüfstand.
- Ausschließlich unter `tools/precision-bench/` neu anlegen, sofern dieser Pfad frei ist. Bei bestehender fremder Arbeit nichts überschreiben. Eigenständiges Rust-Paket mit eigenem `[workspace]`, Lockfile und separatem Cargo-Zielverzeichnis im Scratch-Bereich. Keine Änderungen an Root-Manifest, Root-Lockfile, `crates/`, vorhandenen Dokumenten, laufenden Prozessen oder Git-Zustand. Kein Checkout, Reset, Stash, Commit oder Push. Keine Scanneraktivierung. Kleine Läufe zuerst, umfangreiche Parameterreihen nicht parallel zu großen Builds starten.
- Produktivcode nur lesen. Für Vergleiche einen stabilen, eindeutig benannten Stand verwenden. Ein Git-Commit allein identifiziert uncommittete Änderungen nicht. Build-ID, Eingaben und Stand der relevanten Quellen dokumentieren; bei Änderungen während des Laufs Ergebnis als nicht vergleichbar verwerfen. Ein separater Checkout enthält laufende lokale Arbeiten nicht automatisch.
- Vorhandene Versuche als Kontext prüfen: `docs/experiments/goal-meshing/README.md`, `crates/scan-geom/src/goal_stress_tests.rs` und `crates/scan-backend/src/ops/goal_stress_tests.rs`. Keine bestehenden Ergebnisdateien überschreiben. Stabilitätstests ersetzen keine Maßprüfung.

## 2. Erster Meilenstein: Der Prüfstand muss absichtlich falsche Ergebnisse erkennen

Zuerst einen kleinen durchgängigen Test entwickeln: Referenz erzeugen, verrauschte Eingabe ableiten, bekannte Fehlvariante einspeisen, in mm auswerten, maschinenlesbaren Bericht und korrekten Exitstatus erzeugen. Pro Verhalten zuerst den erwarteten Fehler beobachten, dann den Auswerter implementieren und erneut testen. Fehlerpräparate sind Negativkontrollen, keine Ergebnisse eines echten Filters.

| Kontrollfall | Was der Prüfstand nachweisen muss |
|---|---|
| Unveränderte analytische Referenz | Kein systematischer Fehler innerhalb der dokumentierten numerischen Toleranz. |
| Ebene parallel um +0,020 mm versetzt | Versatz mit richtigem Vorzeichen erfassen, auch wenn die Fläche perfekt glatt ist. |
| Bohrung: CAD Ø 10,000 mm, synthetisches Ist Ø 10,025 mm, Ausgabe Ø 10,000 mm | Die Ausgabe hat trotz perfekter CAD-Übereinstimmung einen Durchmesserfehler von −0,025 mm gegen Ist. Radius und Durchmesser nicht verwechseln. |
| Kleine Fase entfernt, umliegende Großfläche unverändert | Detailverlust als Fehler erkennen, selbst wenn der globale RMS sinkt. |
| Punkte an schlecht passenden Stellen gelöscht | Abdeckung sinkt; fehlende Bereiche dürfen den Test nicht verbessern. |
| Rückseite einer dünnen Wand mit Vorderseite vermischt | Falsche Flächenzuordnung und Wandstärkenänderung erkennen. |
| Leere Ausgabe, NaN, falsche Einheit, fehlender Filter oder Datensatz | Ungültig bzw. nicht geprüft melden, niemals als Erfolg zählen. |

**Erste Übergabe an GLM:** ein lauffähiger Schnelltest mit mindestens Ebene, Bohrung und Fase, ein nachweislich erkannter Fehler und ein kleines Beispiel des Ein-/Ausgabeformats. Nicht bis zum Abschluss der Datensatzsuche warten.

## 3. Gemeinsamer Datenvertrag ohne gegenseitige Codeänderungen

Implementiere zunächst einen dateibasierten Adapter. Prüfe, welche bestehenden Ein-/Ausgabewege tatsächlich verfügbar sind. Der folgende Vertrag ist ein Vorschlag für den Prüfstand, keine Behauptung über vorhandene APIs. Verwende für einfache Fälle eine dokumentierte XYZ-Tabelle in mm mit optionaler Punkt-ID. Für bestehende Exporte bei Bedarf PLY ergänzen. Ein Manifest hält Einheit, Bezugssystem, Fall-ID, Revision, Seed, Verfahren und Parameter fest.

- **An den Filter:** nur Messpunkte, verfügbare Normalen und reale Qualitätsmerkmale; keine Sollmaße, Referenzklassen oder synthetischen Fehlerlabels. Gebundene Fits mit bekanntem Nennmaß separat testen.
- **Vom Filter:** Ergebnisgeometrie, wenn vorhanden Klassen, Fit-Parameter, abgelehnte Punkte, tatsächlich angewandtes Rezept, Rücknahmen und Laufzeit. Bei veränderter Punktzahl Quellzuordnung nutzen, soweit verfügbar; niemals gleiche Reihenfolge voraussetzen.
- **Nur im Prüfstand:** analytische oder unabhängige Ist-Referenz, Soll-CAD, Prüfregionen, Bezugsflächen und Grenzwerte. Keine Produktions-Fitfunktion als alleinige eigene Referenz verwenden.
- **Varianten:** unverarbeitet, bisheriges Verfahren, GLM-Kandidat. Dieselbe Eingabe, Ausrichtung, Maske und Auswertung verwenden. Detektion, Fit, Glättung, Reduzierung und Gesamtkette getrennt prüfen. Ist die GLM-Schnittstelle noch offen, liefere den funktionierenden Prüfstand mit Referenz- und Kontrollläufen. Echte Filterprüfung explizit als ausstehend melden. Keine Ersatzimplementierung der Filter bauen.

## 4. Prüfkörper und Datenbeschaffung

### A – Sofort reproduzierbar, ohne externe Downloads

Erzeuge analytisch definierte Ebenen, rechtwinklige Kanten und Dreiflächen-Ecken, echte Fasen neben scharfen Vergleichskanten, Innen-/Außenradien, dünne Stege, Nuten sowie Bohrungen. Ergänze schräg liegende, teilweise sichtbare, gestufte und gesenkte Bohrungen, Sackloch und Durchgang. Negativfälle: Außenzapfen, rundes Datenloch, verdeckter Grund und fehlende Rückseite. Fehlende Evidenz darf nicht automatisch als Durchgang gelten.

Trenne nominale Geometrie, absichtliche Fertigungsabweichung und Messstörung. Variiere unabhängig Achsversatz, Durchmesser, Ovalität, Konizität, Welligkeit, Punktdichte, schrägen Einfall, lokale Lücken, Ausreißer und streifenförmige Fehler. Kleine Details oberhalb und unterhalb der Abtastgrenze prüfen. Seeds, Einheiten und Generatorversion festhalten. Simulierte Messungen niemals als Raptor-Messung bezeichnen.

### B – Öffentliche Daten prüfen, nicht voraussetzen

| Kandidat | Prüfauftrag |
|---|---|
| https://doi.org/10.5683/SP3/5XLJVS | Priorität: Verfügbarkeit der CAD-, KMG-, Scan- und Transformationsdaten über Globus prüfen. Nur identisches Exemplar und identischen Bearbeitungszustand paaren. Keine vollständige CT-Serie für einen Oberflächentest herunterladen. |
| https://doi.org/10.15480/882.14720 | Prüfen, ob Rohscans und korrespondierende CAD-Dateien für Bohrungen, Spalte oder dünne Wände tatsächlich verfügbar sind. |
| https://doi.org/10.18150/WJGJR3 | STEP-Ist/Soll-Paar und Messberichte für reale Formabweichungen prüfen. Aus STEP abgetastete Punkte als synthetisch markieren; kein unabhängiger Nachweis der Scannerpräzision. |

Für jeden Kandidaten Zugang, Lizenz, tatsächliche Dateien, Größe, Einheiten, Bauteil-ID, Ausrichtung, Messunsicherheit und zulässige Aussage dokumentieren. Bevorzugt einen kleinen passenden Fall wirklich importieren und auswerten. Kein Login, keine kostenpflichtigen oder großen Downloads ohne Freigabe. Daten außerhalb des Repositories halten. Ist kein belastbares Paar verfügbar, konkrete fehlende Dateien nennen und mit A fortfahren.

### C – Raptor-Nachweis vorbereiten

Ein Aufnahmeprotokoll liefern: dasselbe eindeutig markierte Bauteil mit STEP-Soll und unabhängigem KMG-Ist, Bezugsflächen A/B/C, Messstrategie und Unsicherheit pro Merkmal. Wiederholungen mit neuer Aufspannung und geänderten Scanrichtungen; Scannerkonfiguration und Kalibrierung dokumentieren. Nur bereits freigegebene Offline-Aufzeichnungen auswerten. Wiederholbarkeit allein ist keine absolute Genauigkeit.

## 5. Auswertung und Entscheidung

1. **Ausrichtung einfrieren:** Bezug an unabhängigen Flächen einmal bestimmen und für alle Varianten übernehmen. Kein nachträglicher Best-Fit auf Prüfmerkmalen. Maßstab nicht optimieren. Einheiten und Transformationsrichtung durch Kontrollfälle prüfen.
2. **Fehler trennen:** Ist minus Soll = Fertigung; unbearbeitet minus Ist = Ausgangsfehler; bearbeitet minus Ist = Restfehler; bearbeitet minus unbearbeitet = Bearbeitungseinfluss. Jeweils dieselbe Messgröße und Ausgleichsdefinition verwenden. Ohne Ist-Referenz keine absolute Genauigkeit ausweisen.
3. **Pro Merkmal messen:** Ebene: Lage, Neigung und Streuung getrennt. Kante/Ecke: Lage, Winkel, ungewollte Verrundung. Fase: Breite und Erhalt. Bohrung: Durchmesser, Mittelpunkt in der Bezugsebene, Achswinkel, nutzbare Wandabdeckung und Tiefe. Erkennung: Trefferquote, Präzision, Verwechslungen und Anteil „unsicher“. Gesperrte Punkte dürfen nicht verschoben oder entfernt werden.
4. **Faire Auswertung:** Vorab definierte Prüfregionen mit gleicher räumlicher Gewichtung auch nach Reduzierung verwenden. Oberflächenabstand und Referenzabdeckung getrennt prüfen; keine unbeschränkte Zuordnung über Lücken. Je Region signierten Mittelwert, RMS, P95 der Absolutfehler, Maximum, gültige Stichproben und Ausfälle ausgeben. Nicht Millionen benachbarter Punkte als unabhängige Wiederholungen behandeln.
5. **Parameterreihen:** Zunächst je einen Parameter variieren, anschließend wenige sinnvolle Kombinationen. GLM-Parameter erst nach Prüfung ihrer wirklichen Namen, Einheiten und Grenzen verwenden. Angefordert und wirksam unterscheiden. Entwicklung, Auswahl und Abschlussprüfung vorab nach Bauteilfamilie trennen. Keine Nachoptimierung am Abschlusstest.
6. **Freigabe:** Grenzwerte pro Fall vor dem Vergleich versionieren. Vorläufiges Ziel aus AP 4: mindestens 30 % weniger RMS auf der definierten verrauschten Referenzebene, ohne Verletzung der Lage-, Winkel- und Schutzgrenzen. Kein Verlust einer aufgelösten Referenzfase. Kein globaler Mittelwert darf einen lokalen Toleranzverstoß verdecken. Bei realen Messdaten Unsicherheit und Wiederholstreuung berücksichtigen; bei fehlender Entscheidungsgrundlage „nicht entscheidbar“ ausgeben. Bei gleicher Genauigkeit schonendere Bearbeitung bevorzugen. Keine Produktionsdefaults ändern.

## 6. Fertigstellung und Übergabe

- `tools/precision-bench/` enthält Quellcode, eigene Tests, kleine reproduzierbare Fälle, dokumentiertes Austauschformat, Toleranzkonfiguration und README mit tatsächlich ausgeführten Befehlen. Offline-Schnelltest und längere Versuchsreihe getrennt aufrufbar machen.
- CSV für Einzelwerte, JSON für Laufmetadaten und kurzer Markdown-Bericht mit Ausgangslage, Kandidat, Differenz, Grenzwert und Status je Merkmal. Laufzeit, Speicher soweit messbar, Punktzahl, Abdeckung und Rücknahmen ergänzen. Ergebnisverzeichnisse pro Lauf trennen.
- Test, Formatprüfung und Clippy für das isolierte Paket ausführen. Nachweisen, dass eine absichtlich falsche Variante vom Bewertungsprogramm mit Fehlerstatus abgelehnt wird und der zugehörige Selbsttest diesen Fehler korrekt erwartet. Fehlende Pflichtfälle müssen einen vollständigen Freigabelauf blockieren.
- Abschlussmeldung: ausgeführte, fehlgeschlagene, übersprungene und blockierte Fälle getrennt zählen. Selbsttests, echte Produktläufe und externe Messdaten getrennt ausweisen. Je Produktfehler minimalen reproduzierbaren Fall, Parameter und Befehlszeile an GLM übergeben. Weder Filtercode reparieren noch Grenzwerte nachträglich lockern.

**Abgrenzung:** Ein funktionierender Prüfstand ist ein eigenständiges Lieferergebnis. Die Freigabe der GLM-Filter und der Nachweis der absoluten Raptor-Genauigkeit bleiben getrennte Entscheidungen, bis die jeweiligen Messdaten tatsächlich vorliegen.
