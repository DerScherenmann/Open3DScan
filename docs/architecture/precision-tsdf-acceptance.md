# Präzisions-TSDF: Abnahme auf `research/precision-adaptive-tsdf`

Referenz: Fork-Draft PR #1 und `precision-reconstruction-research.md`. Alte Ergebnisse und die unveränderten Aufnahmen gelten als Vergleichsbasis, nicht als physische Referenz. Kein Push oder Upstream-Write.

## P0: IR1-Resync zurückgestellt

Die Schleife betrifft die Live-Vorschau bzw. Live-Tiefenermittlung. Die gespeicherten Rohdaten für die Offline-TSDF-Arbeit sind davon getrennt; Decoder und Offline-Replay benötigen keinen Live-Stream-Neustart. Stationär erzeugten drei Aufnahmen in jeweils 15 zeitlich passenden, CRC-geprüften Stichproben denselben Kandidaten bei −460 px, ohne passende Bildzeilen oder Korrelation im erwarteten Wrap-Teil. Synthetische getrennte Reflexe reproduzierten den Alarm ohne Wrap. RLE-Dekodierfehler bleiben separat. Die lokale Analyse liegt neben dem wiederhergestellten Checkout in `ir-wrap-analysis/BEFUND.md`; Rohbilder und Logs werden nicht eingecheckt. Keine zusätzlichen Hardwaretests, keine Resync-Codeänderung im TSDF-Zweig.

## Anforderungen und Ausgangsstand

| Anforderung | Ausgangspunkt / noch offen |
|---|---|
| Deterministischer Baselinevergleich | Offline Raw-Stufencaches und synthetische Grundtests vorhanden. Keine unabhängige physische Vermessung der Referenzobjekte, keine empirisch validierten absoluten Sigmas. |
| Messqualität und Unsicherheit Raw → Fusion | Aktive Kalibrierung, Punkt-/Pose- und optionale Sigma-Felder vorhanden; bestehende Referenzsidecars haben keine per-Punkt-Sigmas oder Normalen. Relative Qualität ist keine metrische Unsicherheit. |
| Robuste gewichtete TSDF | Inverse Varianz, Huber/Tukey, Bootstrap und Sättigungsregeln im Core getestet; T14-Derived-Adapter ist experimentell, zählt derzeit alle eingelesenen Frames als einen Integrationsaufruf. |
| Varianz / Beobachtungszahl / Ausreißer | Distinkte Framezahl, Residual-EMA und Ausreißergewicht sind im Core vorhanden. EMA ist keine Varianz; produktive gewichtete Momente, Korrelationsgrenzen und synthetische Provenienz separat prüfen. |
| Lokale adaptive Auflösung / Übergänge | Sigma-Median wählt nur eine globale Größe. Zweistufen-Extraktor nur als privater synthetischer Spike, keine produktive Adaption. |
| UI und Grenzen | Fest/adaptiv konfigurierbar und Domain zentralisiert, adaptive produktive Ausführung nicht freigegeben. |
| Persistenz / Re-Rekonstruktion | Raw, Derived, feste TSDF-Snapshots und archivierte Varianten vorhanden; adaptive Volumen/Persistenz und Durchgängigkeit für gewichtete Inputs fehlen. |
| Iterationsvergleich | Native archivierte A/B-UI vorhanden; nicht als Beleg für neue adaptive Resultate zählen. |
| Validierung und Release | Vorhandene Befunde getrennt nach tatsächlichem Input und Machbarkeit. Kein Release ohne reale Drei-Wege-Vergleiche, Ende-zu-Ende-Tests und ehrliche Genauigkeitsgrenzen. |

## Abnahme dieser Implementierung

| Anforderung | Verifizierter Stand | Verbleibende Lücke |
|---|---|---|
| Erhalt von Messqualität und Unsicherheit | Beide gewichteten Pfade validieren reale Raw-/Derived-Bindung per Länge/CRC, und übernehmen vorhandenes σ, Originalpose und Normalen. Kein Ersatz-σ, kein Verwechseln von Residuum und Messunsicherheit. | Strahl-/Registrierungs-Unsicherheitsmodell und Ende-zu-Ende-Erzeugung validierter metrischer σ für echte Aufnahmen fehlen. |
| Robuste gewichtete Fusion | Feste Replay-Fusion zählt Frames einzeln; fehlerhaftes vorheriges Zusammenfassen als ein Frame per Regression nachgewiesen. Synthetische Füllung wird nie gegen die erste echte Beobachtung robust verrechnet. Umsetzung mit Huber und Core-Vergleichstests für Tukey. | Stabile Live-Fusion bleibt unverändert. Kein qualitätsgewichteter Live-Nachweis. |
| Lokale Varianz, Beobachtungen, Ausreißer | Adaptiver kanonischer Samplewert: gewichtete metrische Momente, saturierte Zählung pro Frame mit monotoner Identität, separat verworfene Beobachtungen, Huber/Tukey und bekannte σ. | Empirische Kalibrierung der lokalen Spread-/Confidence-Semantik und breitere Validierung, insbesondere dünne Wände und korrelierte Posen. |
| Räumlich adaptive Auflösung | Experimenteller Derived-Pfad wählt pro Region anhand Normalenstreuung, distinktem Frame-Support und lokaler σ-Schranke. Test: 719 grobe und 8 feine Leaves bei 0,50/0,25 mm; keine global gewählte Sigma-Median-Größe. | Der lokale Entscheider ist nicht gegenüber Messobjekten evaluiert; diese Stufe unterstützt ein 2:1-Verhältnis. |
| Feste/adaptive UI und Voxelgrenzen | Feature-Build bietet im Mesh-Panel feste Voxelgröße bzw. adaptive Min-/Max-Grenzen und einen gesonderten Raw/Derived-Replay. Der Backendbefehl verwendet denselben Bereich und weist zu enge Intervalle zurück. | Stabile Live-/Zielmeshing-Optionen bleiben unverändert. |
| Rissfreie Übergänge | Ein kanonischer Samplewert, gemeinsame Randtriangulation, keine überlappenden Eltern/Kindfelder. Synthetisches geschlossenes Mesh prüft genau zwei entgegengesetzte Inzidenzen je Kante; fehlende Unterstützung erfindet keine Flächen. | Nicht allgemein für reale Daten, komplexe Features und degenerierte Nullfälle abgenommen. |
| Persistenz und Re-Fusion | GUI und Offline-Werkzeug lesen unveränderte Raw/Derived-Paare. GUI speichert Ergebnisnetze als eigene Projektknoten mit Algorithmusparametern und beiden Aufnahmeabhängigkeiten; Save/Open wurde mit beiden Modi getestet. Projekt-/Raw-/Derived-Formate bleiben unverändert. | Raw→qualitätsbehaftetes Derived, adaptiver Volumensnapshot und automatisches erneutes Ausführen eines gespeicherten Variantenrezepts fehlen. |
| Iterationsvergleich | Bestehendes natives Archiv-A/B bleibt erhalten. Neue feste/adaptive Resultate koexistieren als getrennte Projektmeshes und können über den Szenenbaum eingeblendet werden. | Kein verknüpfter Archiv-A/B- oder metrischer Vergleich dieser neuen Varianten. |
| Realvergleich | Ungewichtete Referenzrekonstruktion zweimal im dichten Raw-Selektionsharness ausgeführt. Beide gewichteten Varianten wurden auf beiden identischen Originaldateipaaren aufgerufen und korrekt abgelehnt. | Geometrie, Streuung, Details, Abdeckung, Rechenzeit und Speicher sind damit **nicht dreifach** vergleichbar. Kein beliebiges Proxy-σ als Lösung. |
| Native Freigabe | Separater Linux-Release-Profil-Testbuild mit experimentellem Offline-Replay; stabile Live-Fusion bleibt die Voreinstellung. | Keine Metrologie-Freigabe ohne gewichteten Drei-Wege-Vergleich und unabhängige physische Referenz. |

### Gleiche Referenzen, ungewichtete TSDF (0,50 mm)

| Aufnahme-Endung | 50-mm-ROI-Auswahl | Dreiecke | Abdeckung gemessener Zellen | Median-zentrierte RMS | Wandzeit der Fusion/Extraktion inkl. Prozess | Peak-RSS |
|---|---:|---:|---:|---:|---:|---:|
| `20931299862` | 42.200 Punkte | 8.166 | 98,51 % | 0,0991 mm | 0,07 s | 11.660 KiB |
| `21008802033` | 30.695 Punkte | 9.232 | 98,69 % | 0,0916 mm | 0,06 s | 10.340 KiB |

Die angegebenen Residuen sind relativ zur verwendeten Auswertung, keine Ebenheits- oder Genauigkeitsangaben einer real vermessenen Platte. Ressourcen enthalten die vorbereitende Raw-Dekodierung nicht. Separater vollständiger Raw-Decode/Tracking-Replay produzierte Punktwolken mit 74.376 bzw. 73.663 Punkten; diese PLY sind **keine TSDF-Meshes**.

Die Originalsidecars zählen 1.726.067 bzw. 981.788 Punkte ohne bekannte σ und ohne Normalen. Alle vier gewichteten Aufrufe (2 Datensätze × 2 Modi) lehnen bereits Frame 0 mit expliziter fehlender Messunsicherheit ab; kein OBJ wurde erzeugt. Alle sieben Originalprüfsummen blieben unverändert. Das ist eine belegte Eingangs- und Abnahmegrenze, kein Nachweis gegen den Solver. Die alte optische Implementierungsparität und der vorläufige Laserprofilfit liefern keine unabhängige physische Kalibrierung. Für die Abnahme sind ein validierter Producer von zugeordneten Normalen/Messunsicherheiten und unabhängige Referenzmessungen nötig. Die synthetische Probe hat ausdrücklich bekannte Test-σ und ist kein Ersatz hierfür.

### Maßstäbliche Voxelansicht (Testbuild)

Im Mesh-Panel steht die Voxelauflösung oben. `Fix` hat eine numerisch editierbare Kantenlänge. `Adaptiv` hat Minimum und Maximum; beim Zweistufenverfahren ist die grobe Kante das Maximum und die feine genau halb so groß. Das Minimum begrenzt die Verfeinerung; ein Intervall ohne zulässige feine Stufe wird abgelehnt.

`Größenvorschau` zeigt Vergleichswürfel in Szenenmillimetern, auch ohne Messdatei. `Ergebniszellen` zeigt dagegen eine begrenzte Stichprobe tatsächlicher Zellen der letzten gewählten, sichtbaren gewichteten Rekonstruktion. Die Drahtgitter sind zur Inspektion über das Netz gezeichnet, nicht als verdeckte Flächen gerastert. Der Voxel-Detailzoom verwendet dieselbe 3D-Kamera. Die Stichprobe ist flüchtig (kein adaptiver Volumensnapshot) und wird nach einem Projektwechsel nicht wiederverwendet. Live-Fusion bleibt unverändert.
