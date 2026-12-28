# T14: Offline-Vergleich im Studio

Ergänzung zu [A](weighted-observations.md), [B](weighted-processing.md) und [RGB](color-keyframes.md). Sie ersetzt deren Ausblick auf die noch fehlende Befehlsanbindung. Nur `experimental-t14`, keine Umstellung des Standard-Livepfads. Kein mitgeliefertes physisch validiertes Modell.

## Bedienung

Studio → Netz → Rekonstruieren → Offline-Vergleich. Die Rasterwahl oberhalb gilt auch für das Replay. Nicht mit der normalen Wolkenoperation verwechseln: **Raw/Derived rekonstruieren** wählt eine `.raptor-raw` mit gleichnamiger `.raptor-derv`. Nur dieser Schritt fordert ein neues Netz aus der Datei an. Kein Oktree, kein Schließen von Löchern, keine Lichtsteuerung. Die Methode, das Raster, die Projektepoche und die aktive Auswahl werden beim Öffnen des Dialogs festgehalten. Kein stiller Wechsel bei fehlenden Daten.

| Auswahl | Eingang und Wirkung |
|---|---|
| Referenz · Strahl | Siebenlinien-v3, fest, Einheitsgewichte, Strahl statt Normale. Kein σ. Nicht identisch mit gefilterter Livefusion. |
| Referenz · Normale | Fest, gleiche modellgebundene Normalen und Gruppenauswahl wie Huber, aber ohne inverse Varianz und robuste Dämpfung. Für den gepaarten Vergleich verwenden. |
| Gewichtet · Huber | Dieselbe v3-Quelle und Tabelle, δ = 0,1 mm, σ_ref = 0,05 mm, Varianz-Floor = 0,0001 mm². Das sind Rechenparameter, keine Sensorwerte. Fest oder zwei Stufen h und h/2 bei zulässigem Minimum; h = Maximum, Budget 500000 Samples. Die adaptive Auswertung durchläuft zunächst auch die feste Validierungsfusion. |
| Altformat · gewichtet | Bestehende T14-Diagnose auf Posen, Normalen und σ-Arrays, ohne v3-Nachweis. Kein automatischer Rückfall. |
| Huber-Rezept wiederholen | Ursprünglichen Huber-Knoten auswählen, ursprüngliche Rastergrenzen wieder einstellen und Quelle erneut angeben. Ohne passendes Rezept, Quellpaar oder Auswertung kein neues Netz. |

Die Ergebnisanzeige des zuletzt erzeugten, ausgewählten Netzes zeigt tatsächlich verwendete Rasterstufen und, soweit erhoben, eingereichte bzw. unregistrierte Frames, doppelte Gruppen und robuste Ablehnungen. Letztere sind bei festem Raster Splats, bei adaptivem Raster abgelehnte Frame-Sample-Paare. Huber kann Beiträge verkleinern, ohne sie ganz zu verwerfen. Rasterweite und Zähler sind keine Genauigkeitswerte. Vorschau und Zähler sind flüchtig, nicht Teil des wieder geöffneten Netzes. Der Szenenbaum erlaubt getrenntes Einblenden der Resultate; kein automatischer metrischer A/B-Bericht.

## Externe Auswertung

Nur die modellgebundenen Methoden lesen neben der gewählten Datei eine gleichnamige reguläre `.laser-model` (UTF-8-JSON, keine Symlinks, höchstens 64 MiB). Das Format ist ein Array, in dieser Reihenfolge:

```text
["laser-model/1", RAW_SHA256, DERIVED_SHA256, ACTCAL01_SHA256, VALIDIERUNGS_ID,
 [[IR1_SEQ, TIMESTAMP_US, PUNKTINDEX, [NX, NY, NZ], SIGMA_MM, GRUPPE], …]]
```

Digests sind jeweils 32 u8 als JSON-Array, keine Hexstrings. Die ID ist ein nichtleerer Text ohne Steuerzeichen, höchstens 128 UTF-8-Bytes. Ohne private Identifikatoren wählen: die ID wird archiviert. Zeilen beziehen sich auf die Originalreihenfolge (u32, i64, u32 ab null), sichtseitige optische Einheitsnormale (f64), positives Gesamt-σ inkl. Registrierung (f32) und Stützgruppe (u64). Keine doppelte Beobachtungs-ID. Jede vom Replay abgefragte Beobachtung benötigt eine Zuordnung. Unbenutzte Zeilen sind kein Nachweis. Das Programm prüft technische Bindungen, **nicht** die Validierungsstudie oder Vertrauenswürdigkeit des Erzeugers. Eine Tabelle erst nach unabhängiger Validierung benutzen, niemals aus Voxelgewicht, Helligkeit oder Pixelresiduum ableiten.

`MeshCmd::ReconstructMeasured` speichert ein neues Netz mit `measured-tsdf/1:`-Iteration. Bei Huber bindet die Iteration den SHA-256 des `laser-result/1`-Rezepts. Save/Open prüfen Mesh-ID, eindeutige Zuordnung und Digest vor Übernahme. Wiederholung prüft die frisch ausgewerteten Beobachtungen, das Raster und die Masken/Posen und erzeugt eine Kopie. Sie wiederholt die Rekonstruktion, keine nachträglichen Mesh-Edits. Kein kryptografischer Echtheitsnachweis. Die Modell-Tabelle bleibt **extern**, auch bei Portable; RAW und Derived bleiben Projektabhängigkeiten. Die Wiederholung erfordert die passenden Dateien unter dem Namensschema. RGB-Originale bleiben separate Projektmetadaten. Keine automatische Ausführung beim Öffnen.

Reproduzierbar mit `cargo test --locked --release -p scan-backend --features experimental-t14 --test weighted_laser measured_command_roundtrip -- --nocapture`. Die Tabelle in diesem Test ist ausschließlich synthetisch. Sie ist kein Profil für reale Aufnahmen.
