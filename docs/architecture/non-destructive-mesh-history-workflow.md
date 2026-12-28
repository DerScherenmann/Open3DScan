# Nichtdestruktive Scanbearbeitung und Mesh-Historie: Bedienablauf

Ergänzung zum [Multi-Scan-Entwurf](non-destructive-mesh-history.md).

**Entwurf, kein implementiertes Dateiformat.** Ziel: Ein einmal erzeugtes Mesh behält seine Objekt-ID, seinen Namen und seine Position im Projektbaum. Änderungen erzeugen intern eine Revision, nicht automatisch ein neues Szenenobjekt. Die Originalaufnahme bleibt unabhängig davon lesbar.

## Ausgangslage im lokalen Arbeitsstand

- `scan-backend/src/live.rs`: Beim Scharfschalten beginnt die Rohaufzeichnung. Derivate werden vor Arbeitsraum- und Linienfilterung erzeugt. Pose und Trackingstatus sind nicht gleichbedeutend mit tatsächlicher Integration in die TSDF. Die Auswahl der Laserlinien steht in der Aufnahmekonfiguration, aber `FrameDerived` hat keine Ebenen-ID pro Punkt. Die Auswahl lässt sich deshalb nicht allein aus den abgeleiteten XYZ-Punkten reproduzieren.
- `scan-slam/src/tsdf.rs`: Die feste TSDF verdichtet Messungen zu Distanz, Gewicht, Beobachtungen, Residuen und quantisierten Blickrichtungen. Sie ist kein Ersatz für die originalen Bilder. Die Live-Fusion mit fester Auflösung verwendet einheitliche Gewichte, nicht kalibrierte Messunsicherheit.
- `scan-backend/src/ops/sources.rs`: Die Extraktion respektiert die verbleibende Punktunterstützung als Maske. `ops/edit.rs` filtert die Arbeitswolke; `ops/mod.rs` begrenzt Undo auf 32 Schritte. Laden stellt keine rückwärts editierbare Liste aller Schnitte wieder her.
- `scan-backend/src/ops/mesh.rs` und `project.rs`: Vollständig aus Original-TSDFs erzeugte Zielnetze besitzen eine eingefrorene Eingabe, Wunsch-/Effektivparameter, Bericht und Ergebnisbindung. Ein gespeicherter Bericht ist keine Funktion zur Neuberechnung. Importierte Wolken, gemischte Quellen und adaptive Live-Ergebnisse haben nicht automatisch dieselbe Quellenqualität.

## Gewünschte Bedienung

1. Scan auswählen. Die unveränderte Aufnahme ist schreibgeschützt. „Schnitt hinzufügen“, „Boden entfernen“, „Ausreißer filtern“ und „Ausrichten“ erzeugen benannte, einzeln deaktivierbare Schritte.
2. Mesh im Baum auswählen. „Parameter bearbeiten“ lädt die historischen Benutzerwerte, nicht die heutigen Standardwerte. Verfahren, Topologie, acht Ziele und tatsächlich wirksame Grenzen sind sichtbar. Eine abweichende automatische Sicherheitskorrektur wird separat angezeigt.
3. „Neu berechnen“ verwendet standardmäßig denselben gespeicherten Eingabestand. Hat sich der Scan geändert, bietet „Aktuellen Schnittstand übernehmen“ eine ausdrückliche zweite Wahl. Ein Wechsel der Fusionsauflösung erfordert eine neue Fusion aus geeigneten Messdaten und ist keine reine Mesh-Extraktion.
4. Erst nach erfolgreicher Berechnung wird die aktive Revision umgeschaltet. „Vorher/Nachher“, „Revision wiederherstellen“ und „Als separates Mesh duplizieren“ sind getrennte Aktionen. Ein Fehler oder Abbruch lässt die bisherige Geometrie, Historie und Auswahl unverändert.
5. Nachträgliche Lochfüllungen und lokale Reparaturen werden als abhängige Schritte gespeichert. Nach Topologieänderung müssen sie neu zugeordnet oder als ungeklärt markiert werden. Keine Anwendung alter Vertex-Indizes auf neue Geometrie. Dasselbe gilt für Messungen, UVs und Texturen.

## Datenvertrag und Schutz vor Verlust

- **Original:** unveränderte empfangene Nutzdaten einschließlich ungültiger Puffer, Zeitstempel, Sequenzen, aktive Kalibrierung, Gerätemodus, Einstellungen und Diagnose. Eine beschädigte Aufnahme bleibt als unvollständig markiert. Fehlende Messwerte werden nie erfunden. Kein Löschen von Rohdateien durch Entfernen einer Ansicht, eines Schnitts oder eines Meshes.
- **Messungen:** versionierte Datensätze mit eindeutiger Aufnahme-/Segment-/Frame-Zuordnung, Kamera- und Weltkoordinatensystem, Pose, Herkunft und Gültigkeit. Strahldaten entweder verlustfrei ableitbar oder explizit gespeichert. Punktweise Laser-Ebene, verwendete Filter und Fusionsentscheidung einschließlich Auslassungsgrund ergänzen. Oberflächennormale, Messstrahl und Unsicherheit nicht gleichsetzen. Angeforderte und tatsächlich bestätigte Geräteeinstellungen unterscheiden.
- **Bearbeitung:** unveränderter Ausgangszustand plus persistente Operationsliste. Schnitte in einem definierten Koordinatensystem und nicht ausschließlich anhand flüchtiger Anzeigeindizes binden. Freie Selektionen als verlustfreie Masken oder stabile Mess-IDs. Getrennte Quellbezüge für zusammengeführte Scans. Deaktivieren eines frühen Schrittes wertet abhängige Schritte erneut aus.
- **Mesh:** stabile Objekt-ID plus aktive Revisions-ID. Jede Revision besitzt Eltern-ID, Quellrevision, Parameter, Algorithmusversion, Ergebnis, Bericht und Prüfsummen. Kein Überschreiben des archivierten Ergebnisses: die aktuelle Bindungsprüfung würde bei anderer Geometrie zu Recht scheitern. Historische Ergebnisse auch ohne aktuelle Algorithmusversion anzeigen können.
- **Speicher:** identische eingefrorene Daten nur einmal pro Projekt ablegen und von Revisionen referenzieren. Optional verlustfreie blockweise Kompression, z. B. Zstandard. Keine neue JPEG-Kodierung, Quantisierung oder Ausdünnung der Originale. Prüfsummen nach dem Entpacken auf den ursprünglichen Bytes kontrollieren. Speicherplatzbedarf vor dem Schreiben prüfen. Temporär schreiben, prüfen und atomar veröffentlichen. Keine automatische Löschung des letzten Originals. Fehlende externe Abhängigkeiten beim Öffnen melden und Neuverknüpfung anbieten.
- **Bestehende Projekte:** v1–v5 lesbar halten. Vollständig archivierte Zielnetze als erste Revision übernehmen, keinen früheren Verlauf erfinden. Bei fehlender Quelle nur Anzeige und Export anbieten, mit konkreter Begründung. Für adaptive Scans das vollständige Feld mit Hierarchie und Qualitätsdaten sichern oder die Grenzen einer erneuten Fusion sichtbar machen.

## Abnahmetests vor Freigabe

| Test | Erwartung |
|---|---|
| Original aufnehmen, schneiden, ausrichten, zusammenführen, speichern, schließen, öffnen | Rohdaten und Kalibrierungsbytes unverändert; jede Operation einzeln abschaltbar, auch nach mehr als 32 Schritten |
| Mesh A berechnen, ein Ziel ändern, neu berechnen | Identische Szenen-ID, ein Baumobjekt, zwei auswählbare Revisionen; die zweite Revision entsteht aus der gespeicherten Quelle, nicht aus nochmaliger Glättung von A |
| Scan nachträglich schneiden | Historischer Stand bleibt unverändert; neuer Schnitt wird nur nach expliziter Übernahme verwendet |
| Alte Revision nach Projektneustart laden | Geometrie, Bericht und Parameter entsprechen exakt dem früheren Ergebnis; Bearbeiten erzeugt eine nachvollziehbare weitere Revision |
| Speicher voll, beschädigte Quelle, Abbruch, veraltete Auswahl | Keine halbe Revision, kein Überschreiben und keine stillschweigende Ersatzquelle |
| Portables Archiv auf anderem Rechner entpacken | Originaldateien bytegleich; keine Abhängigkeit von alten absoluten Pfaden; erneute Berechnung mit verfügbarem Verfahren möglich |
| Sieben Linien gegenüber nur Linie 4 | Alle beobachteten Linien im Original, nur die gewählte Teilmenge in der Fusion; Tracking bleibt unabhängig von der Auswahl |
| Unvollständige Aufnahme oder importierte STL | Einschränkungen bleiben erkennbar, keine behauptete Original-TSDF oder scheinbar vollständige Historie |
