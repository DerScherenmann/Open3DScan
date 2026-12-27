# Nichtdestruktive Scanbearbeitung, Multi-Scan-Merge und Mesh-Historie

**Entwurf.** Die erste Änderung schützt die gemeinsame Ausrichtung vor Teilergebnissen. Der folgende Revisionsgraph ist ein Zielbild, kein bereits implementiertes Projektformat.

## Was heute erhalten bleibt

- `crates/scan-backend/src/live.rs` zeichnet Rohdaten, Kalibrierung, Einstellungen und abgeleitete Frames auf. Eine gültige Pose beweist keine tatsächliche Integration. `FrameDerived` hat keine Ebenen-ID pro Laserpunkt. XYZ allein genügt nicht zum späteren Filtern nach Laserlinie.
- Das feste TSDF verdichtet Messungen zu Distanz, Gewicht, Beobachtungen, Residuen und quantisierten Blickrichtungen. Es ersetzt keine Originalbilder. Die reguläre feste Live-Fusion verwendet einheitliche Gewichte, nicht kalibrierte Messunsicherheit.
- `ops/align.rs` richtet die Arbeitswolken aus. Beim Merge werden die Quellen ausgeblendet und die Originalfelder mit Lage, lokaler Punktunterstützung und Zuordnung zu Anzeigepunkten erhalten. [TSDF-Quellen und Extraktion](retained-tsdf-sources.md) beschreibt die gemeinsame Oberfläche. Die flache Quellenliste enthält nicht die gesamte Bearbeitungsreihenfolge.
- `ops/edit.rs` filtert die Arbeitswolke. `ops/sources.rs` respektiert verbleibende Punkte als Extraktionsmaske. Die 32 Undo-Schritte sind keine persistenten, einzeln schaltbaren Schnitte.
- Aus ausschließlich originalen, erhaltenen TSDFs erstellte Zielnetze besitzen eine [eingefrorene Eingabe, Parameter und Ergebnisbindung](retained-variant-archive.md). Das Archiv ist schreibgeschützt. Importierte Wolken, gemischte Quellen und adaptive Live-Ergebnisse bieten nicht automatisch dieselbe Rekonstruierbarkeit.

## Beispiel: Vorderseite, Rückseite und Bohrung

```text
A@1 Vorderseite ─ Schnitt A@2 ─ Referenz ──┐
B@1 Rückseite ─── Schnitt B@2 ─ Pose B@3 ──┼─ Merge M@1 ─ Schnitt M@2 ─ Mesh N@1
C@1 Bohrung ─────────────────── Pose C@2 ──┘                        └─ Mesh N@2
```

A, B, C sind eigenständige Aufnahmen. M ist ein editierbares Zusammenführungsobjekt, N ein einziges Mesh mit mehreren Revisionen. Die Kennung vor `@` ist stabil. Die Zahl bezeichnet eine unveränderliche Revision. Die Szene zeigt pro Objekt nur die aktive Revision. Der Benutzer kann eine weitere Variante ausdrücklich als eigenes Objekt anlegen.

**Ausrichten.** Erst alle Transformationen gegen dieselbe Referenz berechnen und die Ziele prüfen. Erst dann alle Änderungen gemeinsam veröffentlichen. Scheitert C, darf B weder verschoben noch sichtbar geschaltet werden. Erfolg bedeutet einen Undo-Schritt. Diese Grenze wird in diesem PR für `AlignScans` getestet und umgesetzt.

**Merge bearbeiten.** Für jeden Eingang Quell-ID und Revision, aktiv/inaktiv, Referenz, starre Transformation mit Richtung und Einheit, Ausrichtungsverfahren, manuelle Punktpaare bzw. Markerzuordnung, verwendete Schwellen, Inlier und RMS soweit verfügbar speichern. Außerdem Merge-Raster, Algorithmusversion und Ausreißerregeln festhalten. Eine nachträgliche globale Optimierung darf die zuvor bestätigten Posen nicht überschreiben. Nicht registrierte Aufnahmen nicht durch eine implizite Identität ersetzen.

**Beispieländerung.** Rückseite B neu ausrichten oder C deaktivieren. Die Vorschau zeigt nur betroffene Ergebnisse als veraltet. Beim Bestätigen entsteht eine neue M-Revision; A, B, C und die alte M-Revision bleiben unverändert. Sichtbarkeit steuert nur die Anzeige, nicht die Teilnahme am Merge. Fällt die Referenz weg, muss eine neue Referenz explizit bestätigt und die Transformation konsistent umgerechnet werden. Fehlen genügend Quellen, bleibt der letzte gültige Stand aktiv.

**Schnitte.** Vor dem Merge liegt ein Schnitt in der lokalen Quelle, folgt also deren neuer Pose. Ein Schnitt nach dem Merge liegt im definierten Koordinatensystem von M und wirkt auf alle beteiligten Beiträge. Bei einer Neuberechnung geometrische Schnitte neu auswerten. Freie Selektionen über stabile Mess-IDs oder verlustfreie Masken binden, nicht über flüchtige Vertex-Indizes. Bei uneindeutiger Zuordnung nachfragen. Frühere Schnitte nicht stillschweigend verwerfen.

**Überlappungen.** Den Revisionsgraphen getrennt von der flachen Extraktionsansicht speichern. Zyklen verbieten. Derselbe Messbeitrag über `Merge(M(A,B),A)` zählt nur einmal, auch nach erneutem Öffnen. Abweichende Posen derselben Aufnahme als Konflikt behandeln, nicht als neue Messung. Unabhängige Aufnahmen derselben Oberfläche bleiben getrennte Beobachtungen. Die Rasterweite der Anzeigewolke ist nicht die Messauflösung. Keine erneute Fusion einer bereits aus dem TSDF extrahierten Wolke, sofern das Originalfeld vorliegt. Eine Interpolation erfindet keine höhere Genauigkeit. Mischungen mit Importdaten klar kennzeichnen.

## Parametrisches Mesh

1. „Parameter bearbeiten“ lädt historische Benutzerwerte statt aktueller Defaults: Ziele, Verfahren, Topologie, Qualitätsgrenzen und angewendete Sicherheitskorrekturen getrennt darstellen.
2. „Neu berechnen“ nutzt standardmäßig die gespeicherte M-Revision einschließlich Schnittstand. „Aktuellen Merge übernehmen“ wechselt ausdrücklich die Quelle. Eine andere Fusionsauflösung erfordert geeignete Messdaten und eine neue Fusion; bloßes Verfeinern eines Rasters ist kein neuer Messwert.
3. N behält ID, Namen und Baumposition. Jede Revision speichert Eltern-ID, Quellrevision, Parameter, Algorithmusversion, Ergebnis, Bericht und Prüfsummen. Kein Überschreiben des archivierten Netzes, keine kumulative Glättung. Eine frühere Revision kann ohne erneute Berechnung angezeigt oder als Ausgangspunkt gewählt werden.
4. Abhängige Lochfüllungen, Reparaturen, UVs, Texturen und Messungen nach Topologieänderung neu zuordnen oder als ungeklärt markieren. Keine alten Vertex-Indizes ungeprüft anwenden.
5. Ergebnisse erst nach Validierung atomar umschalten. Abbruch, Speicherfehler oder eine inzwischen geänderte Eingaberevision dürfen keine halben Änderungen oder veralteten Ergebnisse veröffentlichen.

## Datenvertrag und Migration

- **Original:** empfangene Bytes einschließlich ungültiger Puffer, Sequenzen, Zeitstempel, aktive Kalibrierung, Gerätemodus, Einstellungen und Diagnosen unverändert erhalten. Eine unvollständige Aufnahme bleibt so gekennzeichnet. Das Entfernen eines Szenenknotens löscht weder Rohdateien noch historische Abhängigkeiten überlebender Revisionen.
- **Messungen:** stabile Aufnahme-, Segment-, Frame- und Punktbezüge. Pose, Koordinatenrahmen, Gültigkeit und Herkunft explizit führen. Strahlen verlustfrei herleitbar oder explizit gespeichert; Laser-Ebene, Filter und Fusionsentscheidung einschließlich Auslassungsgrund ergänzen. Normale, Messstrahl und Unsicherheit unterscheiden. Angeforderte und tatsächlich bestätigte Geräteeinstellungen separat behandeln. Unbekannte Werte bleiben unbekannt.
- **Speicher:** identische Datenblöcke einmal ablegen und von Revisionen referenzieren. Optional verlustfreie blockweise Kompression, z. B. Zstandard. Keine neue JPEG-Kodierung, Quantisierung oder Ausdünnung der Originale. Prüfsummen nach Entpacken auf Originalbytes vergleichen. Vor Veröffentlichung Speicher prüfen, temporär schreiben, validieren und atomar umschalten. Keine automatische Löschung des letzten Originals.
- **Projekte:** das portable Archiv muss die vollständige Abhängigkeitsmenge aller aufbewahrten Revisionen einschließlich deaktivierter Scans enthalten. Fehlende externe Dateien melden und Neuverknüpfung anbieten. v1–v5 lesbar halten, vorhandene Ergebnisse als Ausgangsrevision übernehmen, keine früheren Schritte erfinden. Adaptive Felder vollständig mit Hierarchie und Qualität sichern oder Neuberechnung ausdrücklich einschränken.

## Offene Abnahme vor Freigabe der Historie

| Test | Erwartung |
|---|---|
| A/B/C schneiden, ausrichten, zusammenführen, speichern und neu öffnen | Rohdaten und Kalibrierung bytegleich, Posen und beide Schnittarten reproduzierbar, auch nach mehr als 32 Schritten |
| B nachträglich verschieben, C deaktivieren und wieder aktivieren | Nur abhängige Revisionen ändern sich; alte Versionen bleiben abrufbar, keine doppelte Gewichtung |
| M(A,B) mit A zusammenführen, später A aus der Szene entfernen | Keine doppelte Beobachtung, keine verlorene Quelle; widersprüchliche Posen werden gemeldet |
| N mit einem geänderten Parameter neu berechnen | Eine Objekt-ID, zwei Revisionen, dieselbe historische Eingabe, bis ausdrücklich die aktuelle gewählt wird |
| Neustart und Wiederherstellung | Mesh, Bericht und Parameter stimmen überein; alte Ergebnisse bleiben auch ohne aktuellen Algorithmus sichtbar |
| Abbruch, fehlende Quelle, Zyklus, Speicher voll, veraltete Auswahl | Keine Teilrevision, kein Überschreiben, keine stille Ersatzquelle |
| Portables Archiv auf anderem Rechner entpacken | Originale bytegleich, kein alter absoluter Pfad erforderlich, alle referenzierten Scans vorhanden |
| Sieben Linien gegenüber nur Linie 4 | Alle beobachteten Linien im Original, nur die Auswahl in der Fusion; Tracking bleibt unabhängig |
| Gemischter Import oder unvollständige Aufnahme | Keine behauptete vollständige Messhistorie oder falsche Genauigkeitsangabe |
