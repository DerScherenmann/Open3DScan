# Studio 0.12 – parametrischer Projektbaum links

## Implementierter Stand auf develop/0.12

In Studio ein neu erzeugtes Netz aufklappen. „Netz bearbeiten“, „Fusion bearbeiten“ und „Netzfilter → Filter bearbeiten“ öffnen denselben Entwurf auf der passenden Seite. Die Fusion erscheint als editierbarer Schritt nur bei nachvollziehbarer Einzelintegration. Sonst bleibt der Verweis auf die Arbeitswolke. Alte Netze ohne Rezept bekommen keine erfundene Historie; aus vorhandener Wolke einmal ein neues Studio-Netz erzeugen.

- **Nur Netz ändern:** `PartMesh` wertet die gebundene Wolke bzw. ihr Feld erneut aus. Ausgeblendete Quellen müssen nicht eingeblendet werden. Beim Punktimport wird das beim Erzeugen benutzte Raster gespeichert. Der Lochumfang im Netz-Tab ersetzt den allgemeinen Konturschließungswert. Die Regler sind Ziele der bestehenden Sicherheitsprüfung, keine Garantie für wasserdichte Geometrie.
- **Direktes Fusionsmodell:** Solange nur die Integration geändert wird, bleibt die Extraktion ohne Studio-Filter. Eine Änderung der Netz- oder Filterwerte wechselt in die Studio-Verarbeitung. Die angezeigten Filterwerte sind bis dahin Startwerte, keine bereits angewandten Filter.
- **Fusion ändern:** Aus der Eingabe eine neue ausgeblendete Arbeitswolke erzeugen, anschließend nur das gewählte Netz berechnen. Der alte Zweig bleibt erhalten. Bei abweichender Quellgeometrie oder nicht reproduzierbarem Messstand die erneute Integration verweigern. Keine automatische Übertragung von Schnitten oder manuell geänderten Bereichen.
- **Vorschau:** Zahlenvergleich, keine 3D-Umschaltung. Gezählt werden ungerichtete Flächenkanten mit einer bzw. mehr als zwei inzidenten Flächen. Quad-Diagonalen zählen nicht; die Dreiecksangabe ist das Renderäquivalent. Offene Kanten sind weder Lochzahl noch ein Beweis für fehlendes Material. Übernehmen berechnet erneut.
- **Ersetzen / als Variante:** Ergebnisse zunächst in einer privaten Szene mit geteilten unveränderten Puffern berechnen. Erst bei Erfolg veröffentlichen. Ersetzen erhält die Szenen-ID, Variante erhält eine neue. Undo/Redo umfasst den ganzen Schritt. Abbrechen verwirft den Dialog, unterbricht aber keine bereits laufende Backend-Berechnung. `RAPTPM01` in den Projektzweigen speichert das Rezept; beim Öffnen werden Laufzeitrevisionen neu gebunden.

Regression: `cargo test -p scan-backend --lib parametric` und `cargo test -p scan-app scene_tree`. Die Integrationstests verwenden synthetische Messfolgen mit realer TSDF-Auswertung, prüfen auch Speichern → Öffnen → Fusion ändern und vergleichen beim ungefilterten Direktmodell Positionen und Dreiecke exakt.

### Region malen – erster Rechenschritt

`PaintPlan` gehört zur parametrischen Netzrevision (auch direktes Fusionsmodell), nicht zur momentanen Punktauswahl. `RAPTPM01` ergänzt an Position 14 ein Paar aus Iterationszahl und geordneten Regionen. Alte Tupel mit 13 Einträgen erhalten einen leeren Plan. Striche enthalten Radiermodus, Radius in mm und Paare aus Position und Normale im lokalen Netzraum. Grenzen: 256 Regionen, insgesamt 200 000 Anker, Radius 0,05–100 mm, 0–10 Iterationen. Der Projektverlauf enthält die übernommenen Pläne, nicht die Farbkarte.

Die Maske wächst je Anker vom nächsten passenden Netzpunkt über Flächenkanten im Pinselradius. Gegenläufige Normalen (Skalarprodukt unter −0,15) stoppen die Ausbreitung; isolierte Nachbarschalen werden nicht per Radius allein erfasst. Kein Treffer bei einem Anker oder komplett leere Maske bei vorhandenen Regionen blockiert die Übernahme. Das ist noch keine sichere Wiedererkennung bei stark geänderter Geometrie. Radieren entfernt nur die aktuelle Schicht; eine zuvor verdeckte Region wird wieder wirksam.

Ausgehend vom neu erzeugten Grundnetz arbeitet ein zusätzlicher Glättungsdurchgang mit simultanen Positionsupdates. Pro Iteration: gemittelte Nachbardifferenz entlang der Flächenkanten, Faktor 0,2 außerhalb, 0,4 beim Profil Glätten, 0 bei Detailschutz. Die unterste treffende Region gewinnt. Leerer Plan: keine zusätzliche Glättung. Der Schutz gilt **nur für diesen Durchgang**, nicht rückwirkend für bereits vereinfachte oder geglättete Eingaben. Die Vorschau liefert die Länge des Verschiebungsvektors je Vertex in mm gegenüber dem Grundnetz. Keine Aussage über Messfehler, Abdeckung oder absolute Genauigkeit. Nach Positionsänderungen keine alte Abweichungsanalyse als aktuelle anzeigen.

Prüfungen: `cargo test -p scan-api --test paint`, `cargo test -p scan-backend --lib parametric`. Für private Daten `SCAN_PAINT_ROI=/privater/TSDF-Ordner cargo test -p scan-backend --lib private_paint_roi -- --ignored --nocapture` mit den fünf Band-2-Snapshots von `private_roi_sweep`. Je drei maschinell gesetzte Schutzbereiche mit Radius 2 mm. Über die fünf sich überlappenden Läufe blieben 4 505 geschützte Vertexpositionen exakt erhalten, 315 058 ungeschützte bewegten sich, 16 460 weitere blieben unverändert. Keine unabhängigen Messungen und kein Nachweis zur Lesbarkeit einer Gravur.

### Exakte Auswahlen am Netz

Fläche, Zylinder und Lasso speichern eine Auswahl als einen Strich mit Radius 0: jedes Positions-/Normalenpaar steht genau für einen Netzpunkt, ohne flächenhafte Ausdehnung. Der Freihandpinsel bleibt bei positivem Radius. Bei mehrdeutigen Positionen oder fehlenden Treffern wird der Neuaufbau abgelehnt. Die Zuordnung zwischen Grundnetz und geglättetem Netz gilt nur bei gleichem Netzrezept und unveränderter Topologie. Zum Wechsel der Netzbasis exakte Auswahlen zuerst entfernen. Die Begrenzung auf 200 000 Anker gilt insgesamt; große Auswahlen nicht still abschneiden. Shift zieht von der aktuellen Region ab.

Die Flächenfüllung folgt verbundenen Kanten, solange die Änderung der Vertexnormalen kleiner als die gewählte Winkelgrenze bleibt und die Normalen noch in die Halbkugel der angeklickten Fläche zeigen. Die Grenze ist keine CAD-Flächenerkennung. Für eine ganze Mantelfläche das separate Zylinderwerkzeug verwenden.

### Messdetails (Test) – lokale Neufusion

Studio → Netz → Region malen → Messdetails (Test). Die gewünschte kleinste Struktur in mm bestimmt den lokalen Rasterabstand (ein Drittel). Er muss kleiner sein als das Grundraster. Die gespeicherten Messframes müssen zur unveränderten Fusion passen. Keine Schätzung aus einer importierten STL. Das Grundnetz wird neu erzeugt; nur das feinere Feld wird räumlich begrenzt, mit einem Durchlauf je gewählter Strukturgröße. Bei Überlappung zählt die unterste treffende Region.

Die Projektion verschiebt bestehende Netzpunkte entlang der Normalen um höchstens 1,5 feine Zellen. Mindestens zwei Frames und ein eindeutiger gestützter Nulldurchgang sind nötig. Auch an Grenzen verschiedener Raster werden die gemeinsamen Flächen gegen Umklappen geprüft. Rot bedeutet unverändert (fehlende Stützung, Mehrdeutigkeit oder Geometrieschutz). Der Anteil bezieht sich nur auf ausgewählte Messdetailpunkte, nicht auf Fläche oder Maßhaltigkeit. Keine neuen Dreiecke, keine Lochfüllung. Zusätzliche Glättung außerhalb ist separat einstellbar.

Privater Regressionstest `private_measured_region` mit `SCAN_PAINT_ROI` (lokaler ROIF64V1-Auszug, 3854 Frames, drei Pinselstellen, Radius 3 mm): von 1905 gewählten Netzpunkten waren bei 0,30 / 0,45 / 0,60 mm Wunschstruktur jeweils 9 / 115 / 316 zulässig. Keine Verschiebung der übrigen Punkte. Kein Genauigkeitsnachweis, keine allgemeine Preset-Empfehlung. `mixed_pitch_foldover_is_rejected` prüft die gemeinsame Flächensicherung, `paint_region_preview_footer_fits_minimum_window_in_both_hosts` die Anzeige.

### Detailgrößen prüfen (explizite Vorschau)

Der Inspektor vergleicht den Wunschwert mit 1,2 / 1,8 / 2,4 × Grundraster als Strukturgrößen (jeweils durch drei für die Rasterweite; auf 0,001 mm gerundete Strukturgrößen, Dubletten und ungültige Alternativen entfallen). Für jeden Versuch vom selben Grundnetz ausgehen, nur die aktive Region variieren. Alle anderen Regionen weiter mitrechnen, damit der gemeinsame Flächenschutz gilt. Nur tatsächlich von der aktiven Region belegte Punkte zählen. Vorschlag: höchste Anzahl zulässiger Projektionen, bei Gleichstand feinere Einstellung. Unter zwei Versuchen oder ohne zulässige Projektion kein Vorschlag. Bei weniger als der Hälfte Hinweis auf Nachscan. Die Wahl ändert nur den Entwurf und verlangt eine neue Vorschau. Die Vergleichsbalken zeigen keine Messgenauigkeit.

Privater Test wie oben: bei 0,30 / 0,45 / 0,60 mm sind für Region 0 jeweils 0 / 14 / 209 von 605, für Region 1 jeweils 7 / 90 / 101 von 553 und für Region 2 jeweils 2 / 11 / 6 von 747 zulässig. Separat verifizierte gemeinsame Vorschau 0,60 / 0,60 / 0,45 mm: 321 zulässige Punkte. Kein Beleg für bessere Maßhaltigkeit.

### Warum unverändert? – Diagnose der Messdetail-Vorschau

`detail_status` speichert pro Vertex einen flüchtigen Status. Der Inspektor zählt den ersten ausschlaggebenden Prüfgrund über **alle** Messregionen des aktuellen Entwurfs; die Größenvergleichsbalken zählen dagegen nur die aktive Region. Rot bleibt für jede abgelehnte Projektion reserviert. Kein lokaler Treffer bedeutet: keine passende Kreuzung des bereits gefilterten Feinmeshs entlang der Normalen im Suchbereich ±1,5 Rasterzellen. Dies unterscheidet nicht zwischen fehlender Abdeckung, vorab weggefilterten Zellen und einer Oberfläche außerhalb des Suchbereichs.

Die Prüfung an getroffenen Dreiecken unterscheidet zu wenige Frames und zu hohe TSDF-Abweichung (Residual-EMA × Trunkierungsdistanz > 0,3 Rasterzellen an mindestens einer Ecke). Weitere Gründe: unvereinbare Normalen, Mehrfachtreffer, instabiler Nulldurchgang, drohendes Umklappen oder ungültiger Eingang. Keine Veränderung der Schwellen. Im privaten Test bei 0,30 / 0,45 / 0,60 mm: 1845 / 1254 / 544 ohne lokalen Treffer, 51 / 535 / 1042 über der Abweichungsschwelle, 0 / 1 / 3 instabile Nulldurchgänge. Kein Rückschluss auf absolute Sensorpräzision.

### Adaptive Kopie (Test) – zusätzlicher, statischer Netzstand

Nur für direkte Fusionsmodelle mit passender Messdetail-Vorschau. Die Vorschau zeigt die Verschiebung der bisherigen Punkte, **nicht** die neuen Dreiecke. „Anwenden“ bleibt topologieerhaltend. „Adaptive Kopie“ erzeugt dagegen aus dem geprüften Entwurf einen eigenen statischen Knoten, blendet das Quellnetz aus und lässt dessen Rezept und Geometrie unverändert. Wer den Entwurf dauerhaft editieren will, muss zuerst anwenden, erneut öffnen und die Vorschau berechnen. Undo entfernt die Kopie. Kein automatischer Rebuild der Kopie.

Ein Durchlauf: ausschließlich Dreiecke mit drei gestützten Ecken derselben gewinnenden Messregion. Kürzeste Höhe mindestens eine halbe Rasterzelle und mindestens 25 % der längsten Seite, längste Seite mindestens eine Zelle. Konsistente Normalen (Skalarprodukt > 0,7). Schwerpunkt entlang der orientierten Flächennormalen auf das lokale Messfeld projizieren, mit denselben Stützungs- und Residualprüfungen. Nur bei Abweichung zwischen 3 % einer Zelle und 20 % der kürzesten Höhe das Dreieck in drei gleich orientierte Dreiecke aufteilen. UV und Farbe baryzentrisch übertragen, Normalen neu berechnen. Gemeinsame Kanten bleiben erhalten. Bei veränderter Anzahl offener oder überbelegter Kanten oder leerem Ergebnis nicht veröffentlichen. Keine globale Selbstschnittprüfung, keine Reparatur und kein Genauigkeitsversprechen.

Privater Test bei 0,60 mm Wunschstruktur: 81 zusätzliche Punkte, 126600 → 126762 Dreiecke. Eine Vorversion erlaubte 254 Punkte, aber auch ungestützte Ecken. Regression prüft jede betroffene Ecke gegen die Vorschau sowie unveränderte Quelle und Undo. `only_supported_relief_splits_without_boundary_changes` prüft die Unterteilung isoliert mit einem und zwei Frames.

### Mehrfachfusion (Test) – Qualitätsnetz als Kopie

Nach Beschneiden, Ausrichten und Zusammenführen die gemeinsame Punktwolke in Studio → Vernetzen wählen. Bei mindestens zwei aktiven, vollständigen Feldern mit unterschiedlicher Herkunft erscheint die Konfliktgrenze (0,02–2 mm, Start 0,25 mm). Eine Kopie benötigt ein Rasterverhältnis bis 4:1. Keine Registrierung, keine neue Kameraauswertung. Der Standardpfad bleibt separat.

Die ausgerichteten Felder mit ihren lokalen Löschmasken am feinsten Raster abfragen. Nur gemessene Interpolationsecken zulassen. Je Rasterpunkt die Spannweite der vorzeichenbehafteten Abstände in mm prüfen. Gewicht je Quelle: `min(Gewicht, clamp(Frames,1,32)) / (1 + (Restfehler_mm / Raster_mm)^2)`. Innerhalb der Grenze gewichtet kombinieren. Darüber nur die eindeutig stärkste Messung mit mindestens zwei Frames und mindestens doppeltem Gewicht gegenüber der Summe widersprechender Quellen übernehmen. Gleichstand, fehlender eindeutiger Gegner oder unzureichende Dominanz: Rasterpunkt weglassen. Einzelbeiträge bleiben möglich. Nicht als kalibrierte Messunsicherheit interpretieren.

Surface Nets, Dreiecke, Balanced, keine nachträgliche Glättung oder Füllung. Konsole zählt überlappende Rasterpunkte, nicht Löcher oder Flächen. Ohne brauchbare Überlappung kein Ergebnis. Die statische Kopie ist rückgängig zu machen, kein editierbares Nahtprotokoll. Die Quelle bleibt erhalten. Bei Lücken zunächst Ausrichtung und Messabdeckung prüfen, nicht einfach die Grenze erhöhen.

### Qualitätskarten pro Variante im Projektbaum

Studio schaltet die aktive Kopie auf „Qualität“. Grau: kein Überlappungsentscheid in der Umgebung. Grün: vereinbare Messungen. Orange: dominante Quelle. Rot: Rand eines ungelösten Konflikts. In einem 3×3×3-Rasterfenster um den Netzpunkt gilt die höchste Klasse, die Darstellung interpoliert zwischen Eckfarben. In einer leeren Lücke gibt es keine Dreiecke zum Einfärben. Weder Abweichung in mm noch exakter Umriss der Lücke. Die Zahlen an der Legende (Hover) zählen Rasterpunkte, nicht rote Netzecken. „Color“ zeigt unverändertes RGB.

Die Legende trennt aktuellen Wert vom Entwurf. Neue Grenze einstellen und „Neue Kopie“ wählen: ursprüngliche Felder erneut auswerten, vorherige aktive Kopie nur ausblenden. Kein Überschreiben. Quelle und Projekt müssen zur Revision passen. Farbklassen sind an den konkreten Netzpuffer gebunden und werden nicht als Farb- oder Abweichungsdaten exportiert.

Im Studio-Projektbaum pro Netz „Qualitätskarte“ wählen. Andere ungesperrte Qualitätskopien derselben Quelle werden ausgeblendet. Unter „Entscheidungen“ stehen die drei Rasterpunktzähler. Vollprojekte speichern jede gültige Karte im prüfsummengeschützten Verlauf RAPTBR01, je Kopie RAPTQM01 + JSON-Zeile `[Netz-ID, Quell-ID, Grenze_mm, Zähler, erneut_berechenbar]` und vier 2-Bit-Klassen je Byte (niederwertigste zuerst, Restbits null). Keine doppelte Geometrie. Kompaktkopien enthalten bewusst keine Historie. Beim Öffnen IDs, Länge, Grenzwert, Duplikate und Restbits prüfen, dann erst aktuelle Puffer anbinden. Fehlende oder geänderte Quellen lassen die Karte als Ansicht stehen, ohne sie auf eine neue Quelle umzubiegen.

### Lokale Konfliktgrenze einer Qualitätskopie (Test)

In Studio die Qualitätskarte der Kopie öffnen → **Naht malen**. Unter **Lokal** die Grenze einstellen und mit links die Naht markieren. Umschalt radiert, Strg+Mausrad ändert den Durchmesser, **Strich zurück** nimmt den letzten Strich zurück. Die violette Markierung zeigt die Auswahl, nicht das Ergebnis der Fusion. **Neue Kopie** berechnet die Variante, **Abbrechen** verwirft den Entwurf. Eine Änderung der globalen Grenze außerhalb des Editors behält die gespeicherte lokale Regel. Um sie vollständig zu entfernen, im Editor **Leeren → Neue Kopie** wählen.

Pro Variante eine lokale Regel mit eigener Grenze (0,02–2 mm) und geordneten Pinselstrichen. Letzter passender Strich gewinnt; Radieren setzt auf die globale Regel zurück. Eingabe: aktive, sichtbare und unveränderte Qualitätskopie derselben Quellrevision. Keine Rohdatenänderung. Nicht mit dem lokalen Glätten von Netzen verwechseln.

Die Berechnung verwendet die ursprünglichen ausgerichteten Felder. Für überlappende Rasterzentren innerhalb des Pinselradius und maximal einer Rasterweite Normalabstand die Orientierung prüfen. In jedem beteiligten Feld bei ±0,25 Rasterweiten entlang der gemalten Normalen interpolieren. Nur wenn die Differenz jeweils größer als 0,1 Rasterweiten ist, gilt die lokale Grenze. Sonst bleibt der globale Wert. Das begrenzt das Übergreifen auf Gegenflächen, garantiert aber keine Trennung gleichgerichteter naher Schichten. Ohne lokal gestützte Überlappung keine neue Kopie. Strichvorschau und tatsächlich wirksame Rasterpunkte sind deshalb verschieden.

RAPTQM02 ergänzt hinter dem bisherigen Kopf eine JSON-Zeile `[lokale_Grenze, [[radieren, Radius_mm, [[Position, Normale], ...]], ...]]` (max. 32 MiB, 200000 Anker). Danach unverändert die gepackten Klassen. RAPTQM01 bleibt lesbar. Regression: 0,15 mm Versatz, 0,35 mm global, 0,05 mm lokal: nur die Mitte bleibt offen, außen bleibt die Ebene. Gegenrichtung und vollständiges Radieren erzeugen keine Kopie. Projekt-Rundlauf prüft Striche, Karten und Quellenbindung.

Vulkan-Test `overlap_colors_match_legend_and_restore_rgb_at_same_revision` liest alle vier Farben und den Wechsel zurück zu den ursprünglichen Farben vom Renderziel. `overlap_legend_requires_visible_active_original_mesh_and_current_project` prüft Sichtbarkeit und Projektbindung.

Regression: zwei gegeneinander gedrehte Ebenen mit 0,15 mm Versatz; bei 0,25 mm zentrale Fläche erhalten, bei 0,05 mm dort keine Punkte. Starke gegen schwache Quelle in beiden Reihenfolgen prüfen. Wiederholte Quelle, ungültige Grenze und alte Revision ablehnen. Verdeckte Quelle explizit binden, Undo und unveränderte Eingangsdaten prüfen. Ein realer Mehrlagenvergleich bleibt offen.

### Beschneiden pro Lage: Ebenenschnitte

Beim manuellen Drei-Punkt-Schnitt auf der gesamten Einzelwolke werden die Ebene im Koordinatenrahmen der Wolke, Toleranz, Seitenmodus und Aktivzustand gespeichert. Beim automatischen Schnitt bleibt die gefundene Ebene fest, nicht die Suche. Nur wenn die gespeicherte Ebene dieselben Punkte entfernt, wird sie aufgenommen. Bei automatisch ermittelten Normalen ist die Richtung nicht zwingend oben; Ausgangsmodus ist deshalb nur das Ebenenband.

Voraussetzung ist eine unveränderte Originalwolke, deren bisherige Schnittfolge die Arbeitspositionen in ursprünglicher Reihenfolge exakt reproduziert. Keine Übertragung auf bereits zusammengeführte Quellen oder Abweichungskarten. Die Neuberechnung prüft Projekt, Revision, bisherige Schritte, Sperren und Messbasis. Sie ersetzt die Arbeitswolke erst nach erfolgreicher Wiedergabe aller aktiven Schnitte, verwirft die Auswahl und übernimmt die aktuellen Marker. Keine leeren Ergebnisse beim Ändern. Abgeleitete Netze werden nicht automatisch neu erzeugt.

Vollprojekte: `RAPTCU01` im prüfsummengeschützten Verlauf, je Ziel einmal `[Ziel-ID, [[Normale, d, Toleranz, unterhalb_entfernen, aktiv], ...]]`, maximal 256 Schritte und 64 KiB pro Datensatz. Beim Laden gegen das Original prüfen und die aktuelle Revision binden. Kompaktkopien enthalten keine Schnittrezepte. Undo/Redo führt die Schrittfolge mit. Andere Geometrieänderungen wie eine nicht protokollierte Registrierung oder nicht unterstützte Filter können die Folge ungültig machen.

### Ausschlussmasken in der Schnittfolge

Box, Lasso oder Pinsel markieren zunächst nur Punkte. Erst **Auswahl löschen** wird bei passender Originalbasis als Maske gespeichert. Pro Schritt die ausgewählten Arbeitsindizes über die bisherigen aktiven Schnitte auf Originalindizes abbilden, nicht über Koordinatennähe. Auch bei gleichen XYZ müssen verschiedene Messpunkte unterscheidbar bleiben. Im Baum zeigt **Maske** die gespeicherte Anzahl, nicht die aktuell wirksame Differenz. **Aktiv** schaltet die gesamte Maske um; zum Ändern der Kontur die alte Maske deaktivieren und neu auswählen. Keine automatische Übertragung auf neu abgetastete Punkte.

`RAPTCU02` enthält denselben JSON-Kopf wie `RAPTCU01`, dann LF und pro Schritt eine u32-Anzahl, gefolgt von streng aufsteigenden u32-Originalindizes (Little Endian). Null bezeichnet einen Ebenenschnitt. Bei Masken ist nur der Aktivzustand aus dem Kopf relevant. Maximal 8 Millionen gespeicherte Indizes je Wolke, das Gesamtlimit des Projekthistorienblocks gilt zusätzlich. Bei nicht passender Basis oder Überschreiten des Aufzeichnungslimits bleibt die normale Löschfunktion ohne neues Rezept erhalten.

### Parametrische Punktfilter im Verlauf „Beschneiden“

Bei Anwendung auf die ganze Einzelwolke werden Ausreißer (0,2–10 σ, 16 Nachbarn, Qualitätsveto ab 0,5), Inseln (1–90 % der größten Gruppe, Raster 4 mm) und Mindestqualität (0–100 %) in ihrer wirklichen Reihenfolge gespeichert. Beim Ändern eines früheren Schritts werden die Filter auf die dann vorhandenen Punkte und deren passende Originalqualität neu angewandt. Die Maske eines späteren manuellen Löschschritts bleibt dagegen an die Originalindizes gebunden. Leere Rebuild-Ergebnisse und Änderungen der Filterart werden zurückgewiesen. Die Vorschau alleine erzeugt keinen Schritt. Eine separat übernommene Auswahl mit anschließendem Löschen ergibt eine Maske, kein Filterrezept.

`RAPTCU03` erweitert `RAPTCU02` vor jeder Maskenlänge um Typ (u8: 0 kein Filter, 1 Ausreißer, 2 Inseln, 3 Qualität) und Parameter (f32 Little Endian, Anteile als Bruch, bei Typ 0 Null). Filter und Ausschlussmaske schließen einander pro Schritt aus. Nur der Aktivzustand aus dem Ebenenkopf ist bei Filtern maßgeblich. Ältere Rezepte bleiben lesbar.

Bei Teilselektionen für Ausreißer, Inseln oder Mindestqualität kennzeichnet das hohe Bit des Typs (`0x81` bis `0x83`) den lokalen Modus. Die folgende nichtleere Indexliste enthält in diesem Fall die **gesamte Auswahl vor der Filterung**, nicht nur die entfernten Punkte. Keine stillschweigende Erweiterung auf die ganze Wolke bei fehlender Liste. Masken und Filterbereiche teilen das Indexbudget. Beim erneuten Anwenden mit der aktuell verbleibenden Originalmenge schneiden. Nur diese Schnittmenge geht in die Nachbarschaftsberechnung und in den Qualitätsvergleich ein; alle anderen Punkte behalten ihre Reihenfolge und Attribute. Bei leerer Schnittmenge bleibt der Schritt wirkungslos. Der Dialog zeigt die ursprüngliche Auswahlgröße; eine neue Markierung im Viewport verändert sie nicht. Der Schwellwert und der Aktivzustand sind editierbar, der Bereich ist fest. Eine Live-Vorschau innerhalb der Teilselektion wird nicht angeboten.

### Bauteilausrichtung im Verlauf einer Einzelwolke

Ausrichten und Schneiden folgen der tatsächlichen Bedienreihenfolge. Beispiel: nach einer Drehung um Z den Tisch abschneiden, das Vollprojekt öffnen und die Drehung abschalten. Der Schnitt bleibt im Koordinatensystem seines Schritts stehen und kann jetzt andere Punkte treffen. Auswahlmasken bleiben dagegen an die Originalindizes gebunden. PCA, Auflegen auf XZ, Zentrieren auf der Y-Achse oder am Ursprung und der Drehpunkt einer manuellen Transformation werden auf der jeweils verbliebenen Wolke neu bestimmt. Die drei Referenzpunkte einer gewählten Ebene bleiben fest; Umkehrung und Zentrierung sind änderbar. Das ist keine Registrierung zweier Scanlagen.

`RAPTCU03`, Typ 4: keine Auswahlindizes, Platzhalterwert 0, drei Headerbytes (Aktion 1–6 und zwei Optionsbits in eigenen Bytes), danach neun little-endian f32. PCA (1): Auflegen, Zentrieren. Ebene (2): Umkehren, Zentrieren, drei XYZ-Punkte. Auflegen (3), Y-Achse (4), Ursprung (5). Transformation (6): XYZ in Grad, XYZ in mm. Ungenutzte Felder null.

Beim Öffnen kann auch eine einzelne Quelle in der Liste der Volumenbindungen liegen. Nur bei identischem Feld und direkter Punktzuordnung aus dem Original neu aufbauen. Messpunkte bleiben im Feldkoordinatensystem, die zugeordneten Anzeigepunkte folgen dem neuen Ergebnis. Test `revise_orientation_replays_plane_and_volume_after_open`: Drehung und Schnitt speichern, laden, beide nacheinander deaktivieren, Drehung wieder aktivieren und jeden wiederhergestellten Punkt gegen die Volumenpose prüfen.

### Plausibilitätsprüfung vor automatischer Registrierung

Auto ICP und Global prüfen nach dem Lösen, aber vor der ersten Änderung der Szene, jedes Paar gegen die erste gewählte Lage. Für die transformierte ICP-Stichprobe und die Referenz jeweils den Anteil mit nächstem Nachbarn unter 5 mm in der anderen Stichprobe bestimmen. Liegt einer der Anteile unter 15 % oder ist der RMS nicht endlich, den gesamten Auftrag abbrechen. Beide Anteile in der Fehlermeldung bzw. bei Erfolg pro Paar im Protokoll ausgeben. Bei Ablehnung: **Ausrichten → Multi-Scan**, mindestens drei verteilte, nicht kollineare Punktpaare am Bauteil auswählen. Explizite Marker- und manuelle Paarregistrierung bleiben eigene Verfahren.

Die Grenzen sind vorläufige Heuristiken, keine gemessene Genauigkeit oder Flächenabdeckung. Große dünn abgetastete Teile können abgelehnt werden; parallele Flächen, Symmetrien und Verdrehungen sind trotz hoher Nachbarschaft möglich. Kein Ersatz für die Kontrolle der Naht. Regressionen: ein passender Teilstreifen bei ansonsten versetzter Ebene in beiden Richtungen, keine Teilanwendung im Stapel, identische gewellte Flächen und zweisprachiger Hinweis im Inspektor.

### Registrierung als korrigierbare Lage im Einzelverlauf

Jede erfolgreich eingepasste, wiedergebbare Einzelwolke erhält unter **Bearbeitung → Registrierung → #Referenz** einen eigenen Schritt. Der feste Scan bleibt unberührt. Bei mehreren Zielen zuerst alle Posen und deren Starrheit prüfen. Das gespeicherte Ergebnis ist die relative Bewegung beim Einpassen, keine Live-Verknüpfung zur Referenz. Manuelle Punktpaare, Marker, Auto ICP und Global werden unterschieden. Ohne passende Originalbasis ist weiterhin nur die bisherige Ausrichtung mit Undo verfügbar.

Die XYZ-Felder starten bei null. Sie korrigieren die gespeicherte Lage um die Mitte der bereits eingepassten Bounding-Box, danach folgt die Verschiebung in Weltachsen. Erst die zusammengesetzte Bewegung auf f32 runden. Abschalten überspringt beides. Folgeschnitte und Filter werden in ihrer Reihenfolge neu ausgewertet. Änderungen der Referenz starten keine neue Korrespondenzsuche. Dafür ist eine erneute Registrierung erforderlich; die historischen Punktpaare werden nicht als editierbare Eingabe gespeichert.

`RAPTCU03`, Typ 5, Wert 0: XYZ-Korrektur wie Typ 4 (Aktion 6), anschließend historische Referenz-ID u64, Methode u8 (1 Auto ICP, 2 Marker, 3 Global, 4 Punktpaare), neun f64 der Rotationsmatrix zeilenweise und drei f64 Translation in mm, alles little-endian. Keine Punktmaske. Nur endliche, rechtshändige Starrkörperbewegungen akzeptieren. Beim Editieren bleibt die gespeicherte Einpassung unveränderbar.

Regression: Beschneiden → Punktpaare → Vollprojekt speichern und laden → Registrierung deaktivieren (beschnittene Ausgangslage) → wieder aktivieren mit 2 mm Y-Korrektur. Außerdem globale Registrierung mit Undo/Redo und Auswahl der registrierten Zeile im Dialog prüfen.

### Abhängigkeiten zwischen registrierten Lagen

Bei einer rückgängig machbaren Änderung der Referenzpositionen oder beim Löschen einer Referenz markiert Studio die abhängigen Registrierungen mit **Prüfen**. Aktive Beziehungen reichen die Warnung entlang der Kette weiter. Jede Lage wird höchstens einmal besucht, auch bei Zyklen. Deaktivierte Beziehungen behalten den Hinweis für eine spätere Aktivierung. Änderungen früherer Schritte im selben Verlauf markieren nachfolgende Registrierungen vorsorglich. Die reine Punktauswahl zählt nicht als Lageänderung.

**Lage geprüft → Anwenden** bestätigt eine einzelne Registrierung. Ohne weitere Änderungen ist dies nur eine Änderung des Verlaufs, keine Geometrieberechnung. Undo und Vollprojekt erhalten den Status (`RAPTCU03` Typ 6 wie Typ 5, aber ungeprüft). Vereinen listet ausgewählte Wolken mit aktiven ungeprüften Registrierungen und bleibt bewusst möglich. Keine automatische neue Einpassung und keine automatische Aktualisierung bereits erzeugter Netze.

Test: B und D an A, C an B. Verschieben von B markiert nur C. Nach Undo markiert Verschieben von A die Lagen B, C und D. Vollprojekt öffnen, nur B bestätigen, unveränderte Wolke prüfen, Undo. Zusätzlich Dialog und Warnung für eine explizit gewählte ausgeblendete Quelle testen.

### Zusammenführung als eigener Berechnungsschritt

Neue Zusammenführungen speichern die direkten Eingabewolken und die tatsächlich verwendete Zellgröße der angezeigten Punktwolke. Diese Zellgröße ändert nicht die Auflösung archivierter Messfelder. Vollprojekt: `RAPTMG01` im geschützten Verlauf, JSON `[Ziel-ID, Eingabe-IDs, Zellgröße_mm, veraltet, nachbearbeitet]`. Eingaben sind aufsteigend, eindeutig und älter als das Ziel. Revisionen werden beim Öffnen neu gebunden. Aus alten Ergebnissen ohne Rezept keine Eingaben erraten.

Änderungen an Positionen, Normalen, Farbe, Qualität, Punktabstand oder Markern und ihren Rollen markieren nachgelagerte Zusammenführungen als veraltet. Auswahl allein nicht. Bei verschachtelten Zusammenführungen zuerst den ältesten veralteten Vorgänger aktualisieren. Fehlende Quellen blockieren den Neuaufbau, nicht die Anzeige des alten Ergebnisses. Vor Ausführung Projektgeneration, Rezept, Sperren, aktuelle Eingaberevisionen und Ziel kontrollieren.

Aktualisieren berechnet aus den aktuellen Eingaben die Zusammenführung neu und behält Ziel-ID, Namen und Sichtbarkeit. Eine nachbearbeitete Zielwolke darf nicht direkt ersetzt werden. Die Variante wird aus den Eingaben erzeugt, nicht aus nachträglichen Bearbeitungen des Ergebnisses. Undo stellt den vorherigen Zustand wieder her. Kein implizites Neulösen der Registrierung oder automatisches Vernetzen.

Tests `merge_history_*`: Quellen verschieben, Vollprojekt öffnen, veraltete Zusammenführung ersetzen, alte Anforderung ablehnen, Undo und Variante. Außerdem Rollenänderungen am Ergebnis schützen, verschachtelte Abhängigkeiten und Entfernen einer Quelle prüfen.

## Phase 20 – Netz nach geänderter Zusammenführung prüfen

Für direkt aus einer zusammengeführten Wolke erzeugte parametrische Netze ohne eigenes Fusionsrezept gilt: Solange die Zusammenführung veraltet ist, zuerst deren Eingaben prüfen und die Zusammenführung aktualisieren. Beim Ersetzen der Wolke bleibt das letzte Netz sichtbar. Der Projektbaum kennzeichnet die ausstehende Neuberechnung. „Netz bearbeiten“ → „Vorschau“ vergleicht offene und überbelegte Kanten; erst danach kann man das Netz ersetzen oder eine Variante erzeugen. Das ist keine Maßhaltigkeitsprüfung.

Die Freigabe gilt nur für den geprüften Entwurf und Quellstand. `RAPTPM01` speichert als zusätzliches Feld den Prüfbedarf, keine Sitzungsversion. Beim Öffnen bindet das Backend die aktuelle Quellrevision neu; ältere Tupel ohne dieses Feld bleiben lesbar. Die Vorschau wird nicht gespeichert.

Sind Regionen oder zusätzliche Glättung gespeichert, bleibt das Original mitsamt Rezept erhalten. Nur eine Variante ohne diese lokalen Einstellungen ist zulässig. Keine automatische Übertragung eines Pinsels oder einer Flächenauswahl auf andere Geometrie. Vor dem erneuten Malen das neue Netz wählen. Tests: `pending_merge_*` in Backend und Studio, einschließlich Projektwechsel und Undo.

## Weiterführender Entwurf (nicht vollständig implementiert)

Zielreihenfolge im Baum: Scans → Zusammenführung → Fusion → Bearbeitungsregionen → Vernetzung → Messmodell und separate Druckvariante. Das Bauteilprofil empfiehlt das Verfahren, Experten dürfen wechseln. Die kleinste relevante Struktur in mm ist eine Anforderung, kein Voxelversprechen. Fehlende Stützung zum Nachscannen markieren. Bei widersprüchlichen Messungen besser belegte Oberfläche wählen und Entscheidung editierbar protokollieren. Diese Qualitätskarte ist unabhängig von der Verschiebungskarte des Pinsels.

Die folgenden Abschnitte beschreiben das Zielbild. Insbesondere gemeinsame Änderungen mehrerer Zweige, editierbare Registrierung, Zuschnitt und Mehrlagenfusion, frei unterdrückbare Schritte sowie interaktive Zwischenstände sind noch kein Bestandteil des beschriebenen Rebuilds.

## Studio: Arbeitsfolge, Gruppenverlauf und aufgemalte Bereiche (Entwurf)

### Von mehreren Aufnahmen zum Bauteil

1. Je Umspannen eine eigene Lage mit unveränderlicher Messhistorie. Aufnahmezeit, Bearbeitungshistorie und Rückgängig-Stapel sind verschiedene Dinge. Live-Vorschau nur als Arbeitshilfe; für die Einzelfusion auf die gebundene Messrevision zurückgehen.
2. Pro Lage auf einer Vorschau die Tischebene manuell über drei Punkte definieren oder einen Ebenenvorschlag bestätigen. Seite, Abstand und Koordinatenrahmen speichern. Optional auf die Ebene ausrichten, bevor sie ausgeblendet wird. Ebene als Referenz behalten, auch wenn ihre Punkte später fehlen. Tisch, Halter und Fehlpunkte zuerst als Ausschlussmaske markieren, Ergebnis vor Übernahme anzeigen. Weitere Schnitte per Lasso, Volumen oder Pinsel; Ausreißerfilter separat. Ausgeschlossene Bereiche nicht zum Ausrichten verwenden. Nach feiner Einzelfusion Maskenübertrag prüfen.
3. Referenzlage festsetzen. Zuerst automatische Ausrichtung versuchen. Bei unsicherem Ergebnis am Bauteil mindestens drei gut verteilte, nicht kollineare Punktpaare manuell setzen. Starr bewegen und drehen, optional ICP nur auf bestätigtem Überlappungsbereich. Paarliste, manuelle Transformation, ICP-Korrektur und Freigabe getrennt speichern. Unbenutzte Kontrollpunkte und Schnitt durch die Naht prüfen. Bei Symmetrie keine stille Freigabe. Aufgeklebte Bauteilmarker sind nur bei unveränderter Lage am Teil gültig, Tellerpunkte nach dem Wenden nie.
4. Freigegebene Lagen mit eindeutigen Quellrevisionen in einem gemeinsamen Modell zusammenführen. Keine fertigen Dreieckshüllen aneinanderkleben. Gemeinsamen Ursprung und Achsen unabhängig von der relativen Scan-Ausrichtung festlegen. Korrektur des globalen Koordinatensystems bewegt das ganze Modell samt Masken; registriert die Scans nicht neu. Zusätzliche Bereinigung am Gesamtmodell als eigene Gruppe führen.
5. Gemeinsame Vorschau für Bereichsauswahl erzeugen. Lokale Rekonstruktion aus vorhandenen Messungen, anschließend globale Vernetzung mit lokalen Zielkantenlängen und danach lokale Oberflächenfilter. Messnetz ohne erzwungenen Verschluss; Reparatur und Ergänzungen in separater Druckvariante.

### Ordner als lokale Timeline

Jede Gruppe hat einen geordneten Verlauf und einen eigenen Vorschauzeiger. Links kompakt beispielsweise „Beschneiden · 4 Schritte“, beim Öffnen nummerierte Schritte und Leiste „Eingang | 1 | 2 | 3 | 4 | Ergebnis“. Klick auf 2 zeigt den Stand nach Schritt 2, nicht einen neuen Projektstand. „Zurück zum Ergebnis“ stellt vorherige Kamera und Sichtbarkeit wieder her. Nachfolgende Operationen bleiben sichtbar, aber ausgegraut. Eine Änderung am früheren Schritt ersetzt nicht still den Rest der Timeline: „Folgeschritte neu berechnen“ oder „Ab hier Variante“. Abbruch verwirft den Entwurf. Keine neue Gruppe je Mausklick.

- Ein bestätigter Schnitt, eine Filteranwendung, eine übernommene Pose oder ein zusammenhängender Pinselstrich ist ein Schritt. Pinselstriche liegen innerhalb der Maske, nicht als einzelne globale Szenenknoten. Optional mehrere Striche in einer benannten Sitzung bündeln. Änderungen an Reglern oder Auswahlbewegungen sind Entwürfe. Aktivieren/Unterdrücken ist von Sichtbarkeit getrennt. Nur typverträgliche Schritte verschieben; Reihenfolge von Maskenoperationen bleibt relevant.
- Speichern: stabile Schritt-ID, Eltern- und Eingangsrevisionen, Reihenfolge, Werkzeug und Version, lokale Parameter in mm, Bezugsrahmen, Maskenreferenz, Freigabe und Aktivzustand. Geometrie nicht pro Strich duplizieren: Original + Operationen + begrenzte Zwischenstände. Vorschauzeiger und Undo sind kein Ersatz für die persistente Historie. Ausgaberevisionen nur atomar nach erfolgreicher Prüfung austauschen.
- Beispiel: Änderung am zweiten Zuschnitt B invalidiert die nachfolgenden Schnitte B, B-Filter, Paarbezüge und gemeinsame Ergebnisse. A bleibt unangetastet. Verlorene Punktpaare zeigen „Bezug prüfen“; abhängige Schritte warten. Änderung am letzten Glättungsfilter baut weder Fusion noch Ausrichtung neu auf. Spätere Änderungen am Koordinatensystem verschieben keine im Bauteilraum gebundenen Striche relativ zum Teil.

### Bereichspinsel wie im Slicer

Werkzeug „Region malen“: benannte Masken mit Farbe, Muster und Text. Eine Maske lässt sich mit mehreren Operationen verknüpfen; Ändern der Farbe ändert keine Berechnung. Pinselgröße in mm, Stärke, Randübergang, Hinzufügen, Radieren, Bereich füllen bis zur Kante und Maske isolieren. Vorschau von Wirkung und Übergangszone. Über Kanten malen, aber niemals durch die Wand hindurch. Flächenausbreitung entlang verbundener Oberfläche mit Winkel- und Spaltgrenze, nicht per 3D-Kugel über gegenüberliegende Wände. Bei unverbundener Wolke nur Sicht- und Tiefenauswahl mit klarer Kennzeichnung.

| Modifikator | Wirkung | Sicherheitsregel |
|---|---|---|
| Schützen | Messfläche, Kanten, Schrift, Bohrungsrand bewahren | Nur dort schützen, wo keine spätere Region den Schutz überschreibt |
| Detail aus Messungen | lokal feiner aus den beitragenden Scanlagen integrieren | Nur bei verfügbarer Historie und ausreichender Stützung, sonst begründete Sperre |
| Netz verfeinern | lokale Zielkantenlänge reduzieren | Kein Genauigkeitsgewinn behaupten; gemeinsame Randknoten, keine T-Stöße |
| Glätten / Ausreißer | Intensität oder Filtergrenze nur im markierten Bereich | Vorher/Nachher-Abweichung in mm und verworfene Punkte anzeigen |
| Vereinfachen | weniger Dreiecke auf unkritischen Flächen | Fehlerbudget prüfen; Schutzbereiche ausnehmen |
| Nicht schließen | funktionale Öffnung sperren | Bei Konflikt mit Solid-Auftrag anhalten statt still füllen |

Operationen referenzieren Masken, nicht umgekehrt. Bei lokaler Einzelfusion eine auf der unveränderten Vorschau gemalte Maske über gespeicherte Transformationen in jede beitragende Lage zurückprojizieren. Keine zyklische Abhängigkeit von der neu generierten Oberfläche. Striche mit lokaler 3D-Bahn, Flächennormale, Seitenbindung, Radius, Abtrags-/Auftragsmodus, Versionsbezug und Anker speichern. Vertex- oder Dreiecksnummern nur als Cache. Nach Neuberechnung Distanz, Normalen, Zusammenhang und eindeutige Seite prüfen; mehrdeutige Zuordnungen hervorheben, manuell bestätigen oder neu malen. Originalmaske niemals still überschreiben.

Konflikte: Die weiter unten stehende Region gewinnt. Die Reihenfolge ist per Drag & Drop änderbar. Weichen Rand entlang der Oberfläche auswerten, nicht über scharfe Grenzen hinweg. Übergangssaum und eventuelle zusätzliche Nachbarzellen vor Ausführung zeigen. Außerhalb des ausgewiesenen Wirkbereichs keine Änderungen an der Geometrie. Bei nicht unterstützter lokaler Operation keinen globalen Ersatz ausführen.

### Abnahmefälle

- Zwei Lagen plus dritte Kontrolllage: Tisch vor dem Schnitt als Referenz wählen, B manuell ausrichten, ICP unterdrücken, Lagen zusammenführen, speichern und öffnen. Schritt 2 des Zuschnitts B ändern; A und unabhängige Lage C unverändert, weggefallene Paarpunkte blockieren Veröffentlichung. Abbruch lässt bisheriges Modell intakt.
- Brush-Test an dünner Doppelwand, Schlitz, scharfer Kante und Bohrung: Vorderseite markieren, Rückseite und Nachbarfläche bleiben unberührt. Radieren, frühere Striche ändern, Gruppe unterdrücken und wiederherstellen, Projekt neu laden. Keine Wirkung außerhalb des Saums; gleiche Zuweisung trotz veränderter Dreiecksreihenfolge, sonst Prüfhalt.
- Geschützte Schrift auf geglätteter Fläche: Profilhöhe und Kantenlage gegen Soll prüfen. Lokale Verfeinerung darf weder offene Nähte noch neue Überbelegungen schaffen. Bei fehlenden Rohmessungen muss nur „Detail aus Messungen“ gesperrt sein, nicht die reine Netzunterteilung. Auswertung je Bereich und separat im Übergang, nicht nur global.

## Bedienmodell

Links steht das Ergebnis oben, darunter seine Eingaben. Berechnet wird von den Quellen zum Ergebnis. Ein aufklappbarer Eintrag ist kein Dateisystemordner: dieselbe Fusion kann mehrere Ergebnisse versorgen. Rechts bleiben Messungen, erkannte Geometrie und Abweichungen. Die Scan-Ansicht behält ihre festen Aufnahmeaktionen und die kompakte Quellauswahl; kein Rebuild während einer aktiven, pausierten oder scharfgeschalteten Aufnahme.

```text
Projekt · Gehäuse
▾ Netz · Messmodell                          ✓
  ▾ Fusion · zwei Lagen                     ↗ 2 Netze
    ▾ Ausrichtung · A fest, B beweglich
      ▾ Lage A · Oberseite
        ③ Zuschnitt · Tisch ausblenden
        ② Einzelfusion · 0,25 mm · Band 3
        ① Registrierung
        ↗ Aufnahme A · Stand 1
      ▸ Lage B · Unterseite
  ▾ Netzbearbeitung
    ① Glätten · aus
    ② Lücken ergänzen · aus
    ③ Vereinfachen · aus
▸ Netz · Druckmodell                        ✓
▸ Aufnahmen und Importe
▸ Referenzen
```

Beispielwerte, keine Standardvorgaben. Der Netz-Eintrag selbst bearbeitet die Extraktion. Bei einer einzigen Lage steht „Fusion · 0,25 mm“ direkt unter dem Netz, ohne künstliche Ausrichtung oder zweite Fusion. Bei mehreren Lagen beschreibt „Fusion · zwei Lagen“ die gemeinsame Auswertung registrierter Felder, nicht zwingend einen neuen Zwischenpuffer. Die aufgelisteten Schritte der Netzbearbeitung folgen der Berechnungsrichtung. Schritte am Scan kennzeichnen ausdrücklich ihre Datenbasis: Messungen, fusionierte Oberfläche oder Dreiecke. Ein Filter vor der Fusion ist nicht derselbe wie ein Filter auf dem Netz.

**Ein Klick** wählt. **Auge** ändert nur die Sichtbarkeit. **Doppelklick oder Bearbeiten** öffnet den Dialog der gewählten Operation. **Bis hier anzeigen** isoliert ein Zwischenergebnis vorübergehend; Zurück stellt die vorherige Sichtbarkeit und Kamera wieder her. **Unterdrücken** umgeht einen optionalen, typverträglichen Schritt, ohne seine Parameter zu verlieren. Keine freie Sortierung über inkompatible Datentypen. Gesperrte, fehlende oder nicht reproduzierbare Schritte zeigen den Grund im Baum. Status in Text und Symbol, nicht nur Farbe.

## Beispiel: Einzelfusion nachträglich ändern

1. Doppelklick auf „Einzelfusion“ öffnet „Fusion bearbeiten – Messmodell / Lage A“. Der Dialog lädt die gespeicherten Werte, nicht den letzten globalen Werkzeugzustand. Oberhalb der Einstellungen stehen Quelle und Stand, darunter angeforderte und tatsächlich verwendete Werte, Einheiten, Hinweise auf Begrenzungen und betroffene Folgeoperationen.
2. Anwender ändert Band 2 auf 3. Der Dialog zeigt: „Neu: Fusion A, Zuschnitt prüfen, Ausrichtung prüfen, gemeinsames Feld, Netz. Unverändert: Aufnahme A, Lage B.“ Kein automatischer Vollauf bei jedem Tastendruck. Optional Vorschau auf einem Ausschnitt mit Kontextsaum; eindeutig als Ausschnitt kennzeichnen. Ergebnisse als Vorher/Nachher mit identischer Kamera und Schnittebene vergleichen.
3. Bei gemeinsam genutzten Eingaben explizit „Nur dieses Netz“ (Vorauswahl, eigener Zweig ab Änderung) oder „Alle abhängigen Netze“ mit Namensliste wählen. Einzelne Kopien teilen unveränderte Messungen. „Als Variante“ lässt das bisherige Netz unverändert und erzeugt einen zusätzlichen Ergebnisnamen. „Als Vorlage“ speichert nur Parameter und keine Projektbindungen.
4. „Neu berechnen“ erstellt einen vorläufigen vollständigen Stand. Fortschritt pro Schritt, Speicherbedarf und Abbrechen anzeigen. Letztes gültiges Ergebnis bleibt sichtbar; bei Abbruch, Konflikt oder Fehler bleibt es unverändert. „Übernehmen“ ersetzt die gewählte Ergebnisrevision in einem Undo-Schritt. Kein automatischer Export. Kein Überschreiben bereits exportierter Dateien.
5. Vor Übernahme pro Ergebnis Fläche, offene Randlänge, überbelegte Kanten, verworfene Komponenten und ergänzte Flächen vergleichen. Wenn Referenzmessungen vorliegen, Abstand und Abdeckung separat anzeigen. „Berechnet“ ist nicht „wasserdicht“ oder „maßhaltig“. Eine leere oder stark geschrumpfte Fläche darf nicht durch kurze Ränder als Verbesserung erscheinen.

## Änderungen und Abhängigkeiten

| Änderung | Frühester neu zu berechnender Schritt | Nicht unnötig wiederholen |
|---|---|---|
| Sichtbarkeit, Name, Farbe im Baum | keine Geometrie | alles |
| Glättung am Dreiecksnetz | diese Glättung und nachfolgende Schritte | Fusion, Ausrichtung, Extraktion |
| Lochfüllung | Füllung und Folgeoperationen | ursprüngliche Extraktion und frühere Reparaturen |
| Extraktionsmethode | Extraktion, wenn das gespeicherte Feld die Methode unterstützt | Registrierung und Integration |
| Mindestbeobachtungen | Extraktion aus Feld mit verfügbaren Beobachtungszählern | Integration, sofern unverändert nutzbar |
| Voxelweite, Band, robuste Gewichtung | Integration der betroffenen Lage aus Messungen | andere Einzellagen |
| Neue Pose zwischen A und B | gemeinsame Feldauswertung und abhängige Ergebnisse | lokale Einzelfusionen bei starrer Transformation |
| Weitere Aufnahme an Quelle A | neue Quellrevision explizit anbieten | bestehende Ergebnisse bis zur Zustimmung |

Cache nur bei identischem Rezept, Algorithmusversion, Eingaberevisionen, Posen, Masken und Koordinatenrahmen wiederverwenden. Fehlt ein Zwischenergebnis, ab dem nächsten verfügbaren gültigen Vorfahren rechnen. Bei integrierten Sammeloperationen zunächst den ganzen Block neu rechnen und diesen Umfang anzeigen. Keine Scheingenauigkeit durch getrennte Baumzeilen für noch nicht trennbare Schritte.

## Kritische Fälle

- **Zuschnitt und manuelle Löschungen:** Ebenen, Volumen und Pinsel in ihrem lokalen Bezugsrahmen speichern, nicht als alte Vertexnummern. Selektionsübertrag mit Bezug zur vollständigen ursprünglichen Oberfläche und Ausschlüssen validieren. Nach Raster- oder Posenwechsel entfallene und zurückgekehrte Bereiche farblich prüfen. Unauflösbare Masken blockieren automatische Übernahme; niemals still verwerfen.
- **Ausrichtung:** fest vorgegebene Transformation von automatisch geschätzter unterscheiden. Bei geänderten Eingaben feste Pose prüfen, automatische Zuordnung neu validieren. Fehlende Korrespondenzen verlangen eine Entscheidung. Tellermarker sind nach Umlegen keine Bauteilkorrespondenzen.
- **Messungen und Handarbeit:** Messpunkte, Schnitte und manuelle Netzreparaturen binden an Revision und geometrischen Bezug. Wenn Neubindung unklar ist, alten Stand behalten und „Bezug prüfen“ anzeigen. Nie eine Messung still auf das nächstgelegene Dreieck verschieben. Nicht wiederholbare manuelle Eingriffe als eingefrorenen Stand mit klarer Grenze führen.
- **Import / Altprojekt:** STL beginnt als vorhandenes Netz, ASC als Punktwolke. Keine erfundene Aufnahmehistorie. Gespeicherte Resultate auch ohne ihre Quellen anzeigen und exportieren. Nur Schritte freischalten, deren Eingaben und Parameter nachweisbar vorliegen. Neue Operationen dürfen auf eingefrorenen Ergebnissen aufsetzen.
- **Quellenentfernung:** referenzierte Quellen standardmäßig schützen. Abhängige Ergebnisse auflisten, Ausblenden oder eigenständigen Stand erzeugen anbieten. Keine kaskadierende Löschung ohne Bestätigung.
- **Speicher:** unveränderte Originale nur einmal speichern, große Zwischenstände bedarfsgerecht auf SSD auslagern. Messungen und nicht reproduzierbare Bearbeitungen niemals als Cache verwerfen. Vor Start Platz für bisherigen und vorläufigen Stand reservieren; bei Platzmangel bisheriges Projekt und Entwurf erhalten.

## Technischer Anschluss

`crates/scan-app/src/panels/scene_tree.rs:239` gruppiert links nach Objekttyp. `crates/scan-app/src/app.rs:919` zeichnet außerhalb Scan rechts den anderen Feature-Baum. `crates/scan-api/src/types.rs:576` beschreibt Szene und Darstellung, nicht den vollständigen Entstehungsweg. `FusionRequest` (Zeile 1218) betrifft die Integration; `FusionRecipe` (Zeile 1663) beschreibt dagegen Glättung. Nicht unter einem gemeinsamen untypisierten Einstellungsblock speichern.

Vorschlag: Backend verwaltet einen gerichteten azyklischen Graphen. Unveränderliche Revisionen speichern stabile Operations-ID, Version, typisierte geordnete Eingänge mit Rollen und Revisionen, angeforderte und wirksame Parameter, Algorithmusversion, Ergebnisverweis und Prüfbericht. Stabile Szenen-ID bleibt beim Ersetzen erhalten. Im Baum Verweise als solche kennzeichnen; Auswahl einer Zeile über Ergebnis und Pfad, nicht nur über die geteilte Operations-ID. Mehrfache Eingänge nicht mehrfach gewichten. Vor dem Ausführen und Veröffentlichen Projektgeneration, Eingabestände, aktive Entwurfsversion und Sperren prüfen. Veraltete Worker-Ergebnisse verwerfen. Keine zyklischen oder fehlenden Pflichtverweise akzeptieren. Graph, Quellen und letzter gültiger Stand müssen gemeinsam wiederherstellbar sein; Undo ist kein Ersatz für Persistenz.

## Ausbaureihenfolge und Abnahme

1. Lesbare Herkunft links, Dialog für bestehende Netzerzeugung, Revision ersetzen oder Variante, speichern und erneut öffnen. Test: Netzparameter ändern, keine Integration starten, gleiche Ergebnis-ID, Undo und Abbruch erhalten vorheriges Netz.
2. Einzelfusion aus Zeitfolge, Filter und Zuschnitt mit Prüfhalt. Test: zwei Ergebnisse teilen Fusion; lokale Änderung lässt Schwesterzweig bytegleich. Gemeinsame Änderung aktualisiert beide oder keinen. Entfernte Stelle bleibt entfernt oder verlangt Prüfung.
3. Zwei Lagen, Registrierung und gemeinsame Felder. Test: nur B ändern, A aus Cache; veraltete Zuordnung nicht übernehmen. Messbezug und Druckkopie getrennt prüfen.
4. Ausfallfälle: Projektwechsel im Dialog, verspätete Antwort, knapper Speicher, unterbrochener Schreibvorgang, fehlende Quelle, veralteter Algorithmus, Altprojekt ohne Rezept, doppelter Verweis, Zyklus. Kein Verlust des letzten gültigen Ergebnisses. DE/EN, schmaler Baum, Tastatur, sichtbare und ausgeblendete Quellen mit Mock prüfen.
