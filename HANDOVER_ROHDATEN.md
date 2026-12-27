# Übergabebereicht: Rohdatenaufzeichnung & Projektspeicherformat (14 Aufgaben)

**Zielgruppe:** übernehmender Entwicklungsagent
**Repo:** `jenhaert/Open3DScan` (Fork von `DerScherenmann/Open3DScan`), Branch `research/precision-adaptive-tsdf`
**Stand:** 21.12.2026, Workspace-Grün (`cargo test --workspace`: 22 Suiten ok, `cargo clippy --workspace --all-targets`: nur 3 Alt-Warnungen in `live.rs`/`cleanup.rs`)
**Autor:** vorausgegangene Session (robuste TSDF-Fusion + Auflösungskonsolidierung)

---

## 0. Kontext und verbindliche Regeln

Lies zuerst **`AGENTS.md`** (Repo-Root). Die wichtigsten Punkte für dich:

- **Nie selbst committen/pushen** ohne explizite Nutzeranweisung; Branch-Hygiene beachten.
- Clean-Room: keine proprietären Binaries/Shaders/Decompilates; nur öffentliche mathematische Prinzipien.
- Crate-Grenzen einhalten (`scan-api` zero-dep; `scan-slam` nur `scan-cal`; Tabellen in AGENTS.md §3).
- Rust/Vulkan only (kein CUDA, kein C++-FFI im Echtzeitpfad), Linux-first.
- Verifikation: `cargo check --workspace && cargo test --workspace && cargo clippy --workspace --all-targets`.
- Git-Identität im Clone: `Jens Haertel <jenhaert@users.noreply.github.com>` (lokal gesetzt).

**Branch-Stand bei Übergabe (3 Commits auf PR #2-Basis):**
1. `39f6c25` — Research-Proposal `docs/architecture/precision-reconstruction-research.md`
2. `wip(research)` — unsicherheitsgewichtete TSDF-Integration (`FusionWeighting`/`WeightingMode`, `integrate_points_world_weighted`) + Stufe-0-Baseline-Harness `crates/scan-slam/tests/precision_baseline.rs` (deterministische Fixtures, Metriken, gemessene Werte im Testkopf)
3. `feat(resolution)` — zentrale Auflösungsdomain `scan_api::resolution` (Fixed 0.02–2.00 mm, experimentell < 0.10 mm, Adaptive-Schnittstellen + Presets, Persistenz in Scanprofilen, Regressionstests)

**Wichtig für dein Paket:** Die qualitätsgewichtete Fusion erzeugt künftig pro Punkt
σ-Werte (`integrate_points_world_weighted(..., sigmas_mm, ...)`) und die Vertex-Qualität
existiert bereits als `TsdfMesh.quality`. **Beides geht aktuell beim Projectspeichern
verloren** — dein Paket schließt genau diese Lücke. Nach deinem Abschluss soll die
Fusion (Original-Ziel) die gespeicherten abgeleiteten Daten als Eingabe nutzen.

---

## 1. Bestandsanalyse (Aufgabe 1 — als Startpunkt vorgeprüft)

| Datei | Zeilen | Befund |
|---|---:|---|
| `crates/scan-io/src/raw_recording.rs` | 352 | Container `RAPTRAW1`, Version 1, 28-Byte-Record-Header. `StreamKind` 1–8: Ir1, Ir2, Rgb, Imu(HID), CalibBlob, CaptureConfig, RecordingEnd, ScannerMeta. `RawWriter`/`RawReader`/`RawRecorder`/`RawRecordSink` (Queue + Thread). **Fehlt:** Prüfsummen, Frame-Index, Kompression, Pause/Resume-Ereignisse, Drop/Reject-Records, Synchronisationsmetadaten. |
| `crates/scan-io/src/project.rs` | 384 | `RAPTPRJ1`-Format: `RaptorProject { active_node_id, nodes }`, `ProjectNode` mit positions/normals/colors/indices/uvs/point_spacing_mm/markers/deviation_mm/cross_section. **Fehlt:** Vertex-Qualität, Punkt-Unsicherheit, Rekonstruktionsiterationen, Referenz auf Raw-Aufnahme, Versions-/Provenance-Felder. |
| `crates/scan-backend/src/ops/project.rs` | 411 | Save/Load-Handler. **`quality: None` beim Speichern (Zeile ~198)** — bestehende Vertex-Qualitäten gehen beim Project-Roundtrip verloren. Node-Name trägt einzige Auflösungs-Metadaten. |
| `crates/scan-app/src/replay.rs` | 163 | Replay nur für IR1/IR2-Stereo-Blob-Erkennung (`StreamKind::Ir1/Ir2`); kein vollständiger Pipeline-Replay, kein konsum von Kind 6/8-Metadaten. |
| `docs/protocol/raptor-raw-recording.md` | 22 | Dokumentiert Kind 1–7(+8), 28-Byte-Header, Ablehnungsregeln (partielle Header, >32 MiB Payload), "Metadata precedes image data", Kind 7 = sauberes Ende, historische Aufnahmen werden nie modifiziert. |

**Format-Erweiterungsstrategie (Vorgabe: erweitern, nicht parallel erfinden):**
`RAPTRAW1` über **neue StreamKinds ≥ 9** erweitern (alte Reader ignorieren/handeln das
dokumentiert), `RAPTPRJ1` über **Versionsbump + optional-kompatible Felder**. Die
bestehenden Reader lehnen Version ≠ 1 ab → Load-Pfad muss Version 2 lesen und Version 1
weiterhin öffnen können.

---

## 2. Die 14 Aufgaben

Vorspann des Pakets (nutzerwortlaut, sinngemäß): Vollständig nichtdestruktive,
reproduzierbare, iterative Rekonstruktion ohne erneutes Scannen; Rohdaten haben immer
Vorrang vor abgeleiteten Daten; nichts darf unbemerkt verlustbehaftet sein.

### Block A — Vollständige Rohdatenerfassung (Aufgaben 2–5)

**T2 — Kameradaten & Sensorströme vollständig halten.**
Unveränderte IR1-, IR2-, RGB-Bilder + originale IMU/HID-Reports + Zeitstempel,
Sequenznummern, eindeutige Frame-IDs. *Ist:* Kinds 1–4 existieren; prüfe, ob IR/RGB
wirklich **unkomprimierte Transportbytes** sind (laut Protokolldok ja) und ob HID alle
Felder enthält. Ergänze, was fehlt.

**T3 — Kontext-Metadaten.**
Aktive werksseitige Kalibrierung (Kinds 5/4026/4027 existieren — verifiziere, dass sie
**während** der Aufnahme bei Moduswechsel erneut geschrieben werden), Scanner-Modell,
Firmware, Scanmodus (Kind 6 + Kind 8 `ScannerMeta`), Belichtung/Gain/Laser/LED,
**Änderungen dieser Einstellungen während der Aufnahme** (neues Event-Record, z. B.
Kind 9 `SettingsChanged` mit us-Timestamp + Feld-Set).

**T4 — Synchronisation & Lücken.**
Start/Pause/Resume/Stop-Ereignisse (neue Kinds), Sync-Informationen (Geräte- vs
Host-Clock), verlorene/abgelehnte/nicht synchrone Frames **mit Grund, soweit
erfassbar** (neues Kind `FrameGap`/`FrameRejected`; USB-Seq-Lücken aus V4L2-Sequence
ableitbar). Keine erfundenen Ersatzwerte: fehlende Info explizit als „nicht verfügbar"
kennzeichnen.

**T5 — Unveränderlichkeit.**
Original-Records sind append-only; eine Rekonstruktion darf `.raptor-raw` nie
überschreiben. Schreibpfad: `RawRecorder::finish()` schreibt Kind 7 — stell sicher,
dass nach Kind 7 keine Writes möglich sind (Writer-Konsum) und Reader das
durchsetzen (tut `RawReader` laut Doku — Regressionstest).

### Block B — Abgeleitete Messdaten (Aufgabe 6)

**T6 — Abgeleitete Daten persistent + zuordenbar speichern.**
Erkannte Laserlinien + Subpixelpositionen, triangulierte 3D-Punkte, Intensität,
Messunsicherheit/Kovarianz, Normalen, Kalibrierungs-/Korrespondenzresiduen, Posen,
Trackingqualität/Pose-Unsicherheit, Marker+Zuordnungen, Integrationsergebnisse +
Ausreißerflags. Designhinweis: als **abgeleitetes, versioniertes Seitenformat** neben
dem Raw-Container (z. B. `RAPTDERV1`, chunckig, referenziert per
`(raw_datei, frame_seq)`), NICHT in die Raw-Datei selbst (Unveränderlichkeit T5).
Diese Daten sind später die σ-Quelle für `integrate_points_world_weighted`.

### Block C — Projektspeicherformat (Aufgaben 7–8)

**T7 — Rekonstruktionsiterationen im Projektformat.**
`RAPTPRJ1` v2: jede Iteration mit eindeutiger ID, Referenz auf Originalaufnahme,
verwendete Kalibrierung, Algorithmusversion, **alle** Parameter (inkl. Fixed/Adaptive
`ResolutionMode` — Typ existiert in `scan_api::resolution`), Gewichts-/Ausreißerfilter,
optimierte Posen, Ergebnisreferenzen (Punktwolke/TSDF/Mesh — Inline ODER
Dateireferenz), Qualitätsstatistiken, Laufzeit/Speicherverbrauch.

**T8 — Qualitäten nicht mehr verlieren.**
`ProjectNode` um `quality: Option<Vec<f32>>` (Vertex) und optional
`point_sigma_mm: Option<Vec<f32>>` erweitern; `ops/project.rs` speichert/lädt sie
(*derzeit Zeile ~198 `quality: None`*). **Explizite Akzeptanzkriterium des Nutzers:**
gespeicherte Qualitätsdaten müssen nach erneutem Öffnen vollständig erhalten bleiben
(Roundtrip-Test!). Fehlende Felder in v1-Projekten beim Load als `None` = „nicht
verfügbar" kennzeichnen, nicht mit Defaultwerte füllen.

### Block D — Iterative Rekonstruktion (Aufgabe 9)

**T9 — Unabhängige Verarbeitungsschritte + Abhängigkeitsmodell.**
(1) Laserlinienerkennung, (2) Triangulation, (3) Kalibrierungsupdate, (4) Tracking/
Pose-Graph, (5) TSDF-Re-Fusion, (6) Meshing, (7) geometrischer Vergleich von
Iterationen. Jeder Schritt liest aus T6-Persistenz und schreibt neue Iterationsartefakte
(T7). Bei Parameteränderung nur betroffene Nachfolgeschritte invalidieren — explizite
Neuberechnung, kein stiller Fallback. Empfehlung: kleines DAG-Modell
`StepKind → depends_on[StepKind]` in den Iterationsmetadaten.

### Block E — Speicher- & Performancearchitektur (Aufgaben 10–11)

**T10 — Chunked Storage.**
Chunkbasierte Ablage, verlustfreie Kompression (z. B. LZ4/zstd — **Crate-Abwägung:
`scan-io` ist bisher fast dep-frei; Budget in AGENTS.md-Kontext abklären**), asynchrones
Schreiben, RAM-Budget, Frame-Index für Direktzugriff, Prüfsummen pro Chunk/Record,
atomare Projektspeicherung (temp file + rename), Erkennung unvollständiger Aufnahmen
(Kind 7 fehlt → als unvollständig melden, nicht still reparieren), optional
separate relocatable Rohdatendateien mit Integritätsprüfung.

**T11 — Portabilität.**
Projekt + alle benötigten Rohdaten als Archiv exportieren/importieren (Pfadreferenzen
relativieren; Prüfsummen beim Import verifizieren).

### Block F — Kompatibilität & Tests (Aufgaben 12–13)

**T12 — Versionierung & Abwärtskompatibilität.**
`RAPTRAW1` bleibt Version 1 + neue Kinds (Reader-Verhalten dokumentieren);
`RAPTPRJ1` → Version 2 mit Load-Pfad für v1 (fehlende Felder = explizit „nicht
verfügbar"). Alte Aufnahmen/Projekte müssen sich weiter öffnen lassen.

**T13 — Testmatrix.**
Roundtrip (alle neuen Structs), Migration (v1-Projekt + v1-Raw öffnen), Integrität
(bitflip → erkannt), Replay (Kind-für-Kind deterministisch), **Qualitätsdaten-Erhalt**
(T8, explizit gefordert), unvollständige-Aufnahme-Erkennung, atomares Speichern
(Interrupt-Simulation). Testort: Unit-Tests in `scan-io` + Integrationstests über
`ops/project.rs` + Mock-Backend (Harness: `MockScannerBackend::new()`, `b.send(...)`).

### Block G — Übergang zurück (Aufgabe 14)

**T14 — Fusion fortsetzen.**
Nach Abschluss: ursprüngliche Entwicklung der robusten, qualitätsgewichteten, adaptiven
TSDF-Fusion fortsetzen — konkret die offenen Punkte in
`docs/architecture/precision-reconstruction-research.md` (Stufe 0: physikalische
Validierung; Stufe 1: σ-Modell aus echten Profilmittlungen + Jacobian, Live-Pfad
anbinden; Stufe 2/3). Die in T6 gespeicherten Unsicherheiten füttern dann
`integrate_points_world_weighted` statt synthetischer σ.

---

## 3. Offene Fragen (vor Umsetzung klären)

1. **Kompressions-Crate** in `scan-io` zulässig? (Bisher fast dependency-frei.)
2. **Abgeleitetes Seitenformat** als eigene Datei (`*.raptor-derv`) oder im Projekt? (Empfehlung: separat + relocatable, wie T10 es nahelegt.)
3. **Iterative Rekonstruktion im Live-Pfad** oder nur Offline/Replay? (Spez.kontext deutet auf Offline/Replay-Fokus; Live bleibt 60fps-critical.)
4. **Bleibt alles auf `research/precision-adaptive-tsdf`** oder eigener Branch? (Bisherige Nutzeranweisung war „aktueller Entwicklungsbranch".)

## 4. Nützliche Anker im Code

- `crates/scan-io/src/raw_recording.rs` — `StreamKind::from_u8` (neue Kinds hier + in der Protokolldoku ergänzen), `RawRecorder::finish()` (Kind 7).
- `crates/scan-io/src/project.rs` — `RaptorProject::save/load` (Versionsbump-Stelle).
- `crates/scan-backend/src/ops/project.rs:198` — `quality: None` (T8-Hauptfix).
- `crates/scan-app/src/replay.rs` — Replay-Erweiterungspunkt.
- `crates/scan-api/src/resolution.rs` — `ResolutionMode` für Iterationsparameter.
- `crates/scan-slam/src/tsdf.rs` — `integrate_points_world_weighted` (σ-Konsument).
- `crates/scan-slam/tests/precision_baseline.rs` — deterministischer Teststil (xorshift64*, keine externen Crates) als Vorbild für T13.
