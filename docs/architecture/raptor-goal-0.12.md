# Goal: Open3DScan 0.12 – Präzisionsrekonstruktion und stabiler Raptor-Treiber
Entwickle Open3DScan auf Basis unseres bestehenden Research-Papers, der dokumentierten REA-Erkenntnisse und der bisherigen experimentellen Treiberimplementierung zu einer stabilen, hochpräzisen 3D-Scan-Software für den Creality CR-Scan Raptor der ersten Generation.

- Ziel ist es, die maximal verfügbare Messgenauigkeit der Hardware auszuschöpfen, Aufnahmeabbrüche vollständig zu beseitigen und die Qualität der Rekonstruktion von der ursprünglichen Kameramessung bis zum exportierten Mesh nachweislich zu verbessern.


## Phase 1 – Treiber und Aufnahme stabilisieren

- Beseitige die mehrsekündigen Blockierungen beim Öffnen und Schließen der HID/IMU-Verbindung.
- Korrigiere fehlerhafte IMU-Zeitstempel und Synchronisationsprobleme.
- Stabilisiere den direkten USB-BULK-Treiber für dauerhafte 50 FPS bei voller Auflösung von 1920 × 1200 Pixeln auf beiden IR-Kameras.
- Beseitige die Ursachen von Paketverlusten, Dekodierfehlern und Bildverschiebungen, anstatt lediglich deren Auswirkungen zu kompensieren.
- Untersuche unterschiedliche Kamera- und Laserinitialisierungen anhand der Herstellerimplementierungen mit REA.
- Stelle zuverlässiges Starten, Pausieren, Fortsetzen und Stoppen einschließlich der überprüften Laserabschaltung sicher.
- Erhalte die manuelle Lüftersteuerung und die automatische Kühlung während des Betriebs.
- Verhindere, dass RAW-Aufzeichnung, Vorschau, Tracking, Fusion oder Projektspeicherung die Kameraaufnahme ausbremsen.

## Phase 2 – Markertracking und Kamerapositionen

- Reproduziere und analysiere die dokumentierten Trackingausfälle anhand der vorhandenen RAW-Aufnahmen.
- Prüfe sämtliche Begrenzungen der Markeranzahl, insbesondere bei wiederholten Scans und größeren Markerkarten.
- Verbessere Markeridentifikation, Stereo-Zuordnung, Relokalisierung und Wiederaufnahme.
- Implementiere eine globale Optimierung der Kamerapositionen unter Verwendung aller geeigneten Markerbeobachtungen, Überlappungen und validierten geometrischen Randbedingungen.
- Korrigiere schleichende Positionsabweichungen, Doppelkonturen und bewegungsbedingte Oberflächenverformungen.

## Phase 3 – Maximale optische Messgenauigkeit

- Nutze die vollständigen verfügbaren Bildinformationen beider IR-Kameras.
- Entwickle die gemeinsame beidseitige Lasertriangulation und die 10-Bit-Subpixel-Linienerkennung weiter.
- Berücksichtige individuelle Kameracharakteristiken, Kompressionsverfahren, Kalibrierungen und Laserliniengeometrien.
- Berechne für jeden Messpunkt eine physikalisch begründete Messunsicherheit unter Berücksichtigung von Intensität, Linienbreite, Signalqualität, Sättigung, Subpixelgenauigkeit, Reprojektionsfehlern, Beobachtungswinkel, Entfernung und Kameraposition.
- Erhalte diese Informationen durchgängig von der Aufnahme über RAW, Derived-Daten, Projekt und Journal bis zur finalen Rekonstruktion.

## Phase 4 – Intelligente Präzisionsfusion

- Entwickle das bestehende Fusionsmodell V2 auf Grundlage unseres Research-Papers weiter.
- Integriere die geeigneten Erkenntnisse aus dem experimentellen T14-Verfahren.
- Verwende die individuelle Messunsicherheit als Grundlage für eine robuste, qualitätsgewichtete Fusion.
- Implementiere eine geometrisch korrekte lokale Interpolation zwischen kompatiblen Messungen.
- Berücksichtige Beobachtungsrichtung, Messpunktdichte, zeitliche Abhängigkeiten und lokale Oberflächengeometrie.
- Implementiere eine adaptive räumliche Auflösung für unterschiedliche Detailbereiche.
- Rekonstruiere die finale Oberfläche aus den ursprünglichen Messungen mit den global korrigierten Kamerapositionen.
- Messqualität soll die Vertrauenswürdigkeit einer Messung bestimmen und nicht automatisch zu deren Entfernung führen. Verhindere künstliche Löcher in tatsächlich gemessenen Flächen. Erhalte gleichzeitig reale Bohrungen, Öffnungen, scharfe Kanten, Radien und kleinste Bauteilstrukturen.


## Phase 5 – Vernetzung und vollständiger Workflow

- Optimiere die gesamte Verarbeitungskette von der Aufnahme bis zum exportierten Mesh.
- Vermeide unnötige mehrfache Fusionen, redundante Berechnungen und irreversible Zwischenverarbeitung.
- Verbessere die kantenerhaltende Oberflächenrekonstruktion und Vernetzung.
- Reduziere Wellenbildung, Doppelkonturen, Rasterartefakte, künstliche Löcher und isolierte Geometriefragmente.
- Stelle sicher, dass sämtliche Verarbeitungsschritte nachvollziehbar, reproduzierbar und nachträglich veränderbar bleiben.
- Erhalte die ursprünglichen Messdaten vollständig und ermögliche eine erneute Rekonstruktion ohne erneuten Scan.

## Phase 6 – Wissenschaftliche Validierung und Freigabe

- Verwende vorhandene RAW-Aufnahmen für deterministische Offline-Tests und direkte A/B-Vergleiche.
- Vergleiche jede wesentliche Änderung mit dem bisherigen Verfahren unter identischen Eingangsbedingungen.
- Unterscheide Wiederholgenauigkeit, absolute Maßhaltigkeit, Oberflächenqualität, Detailerhaltung und Vollständigkeit.
- Validiere die Ergebnisse an geeigneten Referenzkörpern mit bekannten Abmessungen sowie anhand vorhandener Herstellerergebnisse.
- Dokumentiere alle Erkenntnisse, Fehlerursachen, Versuche, Messergebnisse und Entscheidungen im Repository.
- Überführe experimentelle Funktionen erst nach erfolgreicher Validierung in den regulären Standardworkflow.
- Pflege die Versionsnummer fortlaufend nach dem Schema 0.12 · Build N.

## Verbindliche Entwicklungsgrundsätze

- Keine versteckten Filter oder unbemerkten Messdatenverluste.
- Sämtliche qualitätsrelevanten Filter und Parameter müssen sichtbar, verständlich und einstellbar sein.
- Keine künstliche Reduzierung der Bildrate oder Auflösung zur Umgehung von Performanceproblemen.
- Keine erfundenen Messwerte oder Unsicherheitsangaben.
- Keine Verschlechterung bereits funktionierender Funktionen.
- Bestehende Projekte, Originalmessungen und Wiederherstellungsdaten schützen.
- Das bisherige Fusionsverfahren als Vergleichsreferenz erhalten, bis das neue Verfahren nachweislich überlegen ist.
- Rust und Vulkan als technische Grundlage beibehalten.
- Herstellerimplementierungen ausschließlich nach dem Clean-Room-Prinzip untersuchen.
- Hardwaretests kontrolliert durchführen und bestehende Schutzmechanismen erhalten.
- Aufgaben selbstständig priorisieren, geeignete Teilaufgaben parallel bearbeiten, implementieren, testen und dokumentieren.

## Erfolgskriterium

- Das Goal ist erst abgeschlossen, wenn Open3DScan bei voller Kameraauflösung und stabilen 50 FPS zuverlässig und ohne unerklärte Aufnahmeunterbrechungen arbeitet, die verfügbaren Kamerainformationen vollständig für die Präzisionsmessung nutzt und aus den ursprünglichen Messdaten eine nachweislich genauere, vollständigere und detailgetreuere Oberfläche erzeugt als das bisherige Verfahren.

- Entscheidend ist nicht, dass die Oberfläche lediglich glatter aussieht, sondern dass sie der tatsächlichen Geometrie des gescannten Bauteils messbar näherkommt.

## Nachweise und Freigabegrenzen

- [Forschungsplan](precision-reconstruction-research.md), [Workflow und offene Versuche](workflow-matrix-0.12.md), [Kamerarollen](raptor-camera-roles-0.12.md), [Abnahmematrix](fusion-validation-0.12.md).
- Ausgangspunkt 0.12 Build 0: 2612 und 2899 vollständige PTS-Paare, kein ungültiges IR-Nutzdatenformat. Im zweiten Lauf blieb das letzte IR1-Bild ungepaart. Journal: 2339 und 2605 Integrationen. In der 2740,741-ms-Lücke des zweiten Laufs 135 Bilder ohne Pose und ein Bild mit Pose. Keine Gleichsetzung mit USB-Verlust.
- [Treiberexperiment Build 1](../protocol/orbbec-rle-frame.md#25-direct-hid-lifetime-experiment-012-build-1): offline prüfen, keine Hardwarefreigabe.
- Qualitätsgewinn erst bei gepaartem Vergleich mit unabhängiger Referenz bis zum exportierten Netz behaupten. Keine aus der Streuung abgeleitete absolute Maßhaltigkeit.
