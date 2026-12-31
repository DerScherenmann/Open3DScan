# Backlog

## P0 – Bestehenden Scan fortsetzen (erste Umsetzung, Live-Abnahme offen)

**Zeitleiste:** Neue 7-Linien-Markerscans mit festem Raster speichern die
integrierten Messschritte. Nach Stop/Disarm Scan auswählen und am Regler eine
reduzierte 3D-Vorschau prüfen. Orange markiert die Stichprobe des gewählten
Schritts. „Aktuell“ verwirft die Vorschau. „Messstand laden“ baut das Volumen
aus der gewählten Vorgängerkette neu auf. Das kann bei langen Scans dauern.
„Weiter scannen · Laser“ im Scan-Panel oder Szenenbaum stellt den Bezug zu
bekannten Markern wieder her. Start erst bei sicher ausgerichtetem Scanner.
Nach dem Zurücksetzen führt jede neue Messung den gewählten Stand weiter;
der alte Verlauf ist weiterhin über die ursprünglichen Schrittnummern erreichbar.

Die Projektdatei enthält für diese Scans einen verlustfrei komprimierten
`SCNTIME1`-Block mit TSDF-Quelle, Messpunkten, Strahlen, optionalen Farben,
Markerständen, Zeitstempeln und Vorgänger-IDs. Kein Ersatz für Kamera-RAW:
übersprungene Fusionen sind keine Schritte. Nur der geladene Stand wird
bearbeitet, nicht die Vorschau. Ältere Projekte ohne Historie, adaptive Scans,
verschobene, geschnittene oder zusammengeführte Quellen nicht fortsetzen.
Projekte mit Zeitleiste benötigen eine entsprechend neue Version. Speicherbedarf
für Historie, Undo und Neuaufbau bei großen Scans noch im Langzeittest prüfen.

**Ziel:** Im Scan-Panel oder Szenenbaum einen vorhandenen Scan auswählen und mit
„Weiter scannen“ ergänzen, ohne einen neuen Scan anzulegen oder später manuell
zusammenzuführen. „Neuer Scan“ bleibt eine getrennte Aktion.

**Abnahmekriterien:**

- [ ] Nach Stop/Disarm und nach Speichern, Programmneustart und erneutem Öffnen
  denselben Scan mit unveränderter Objekt-ID, Lage und bisheriger Geometrie erweitern.
- [ ] Vor der Fusion Scanner, Kalibrierung, Modus und Raster auf Kompatibilität prüfen.
  Erst nach bestätigter Relokalisierung im bisherigen Koordinatensystem integrieren.
  Bei fehlendem TSDF oder unsicherer Pose den Grund anzeigen, nichts zurücksetzen.
- [ ] Gewichte, Beobachtungen, Qualitätsdaten, Markerkarte und Bearbeitungsstand
  erhalten. Vorherigen Stand als wiederherstellbare Revision sichern.
- [ ] Im High-End-Profil pro Fortsetzung neue RAW-/Derived-Segmente demselben Scan
  zuordnen. Originaldateien nie überschreiben; spätere Neufusion über alle Segmente.
  Im klassischen Profil muss Fortsetzen auch ohne RAW-Archiv möglich sein.
- [ ] Speichern → komprimieren oder reduzieren → neu öffnen → weiter scannen:
  Originaldaten nur verlustfrei komprimieren. Reduzierte Punktwolken und Meshes
  als abgeleitete Varianten speichern, nie als Ersatz für das Messvolumen.
  Beim Fortsetzen aus einer Variante die zugehörige Scanquelle anzeigen und
  verwenden. Fehlt die Quelle, keine erfundenen Messgewichte aus der Vorschau.
- [ ] Vergleichstest: denselben Abschnitt vor und nach verlustfreier Kompression
  fortsetzen. Entpackte Originaldaten müssen bytegleich sein, die reduzierte
  Ansicht darf weder die Fusionsauflösung noch den bisherigen Messstand verändern.
- [ ] Test: zweimal fortsetzen, dabei eine zuvor verdeckte Stelle ergänzen, speichern
  und neu laden. Genau ein Scanobjekt, alte und neue Bereiche vorhanden. Abbruch,
  fehlgeschlagene Relokalisierung und inkompatible Einstellungen verändern den Altstand nicht.

**Technischer Ansatz:**

- **Idea**: Since `SceneStore.volumes` retains each scan's live TSDF volume (detached
  `Arc<Mutex<TsdfVolume>>`), a "continue scan" mode can hand an old volume back to the
  fusion worker instead of resetting: selecting an existing scan node + Start would keep
  integrating new frames into the SAME volume (weights, obs frames, residuals and view
  masks keep accumulating), instead of always creating a fresh node.
- **Prerequisites**:
  - `FusionWorker::reset` variant that adopts a caller-provided volume
    (`FusionCmd::AdoptVolume(Arc<Mutex<TsdfVolume>>)`) plus re-aligning the new session's
    tracking frame to the old volume's world frame (marker map relocalization already
    covers this via preloaded global markers).
  - UI: "Weiter scannen" action in the scene tree / scan panel for scan nodes with a
    retained volume; marker-hole state must be re-seeded for the new session.

---

## Blue Laser Color Scanning via Alternating Strobes

- **Next PR**: [Measure an isolated ambient-light RGB keyframe and laser recovery](experiments/raptor-rgb-keyframe.md) before attempting frame interleaving.
- **Current state**: On Raptor FW 1.5.9, starting continuous RGB in LaserLines suppressed laser stripes or corrupted IR in A/B/A tests. The cause is unknown. Keep the production guard. White texture LEDs are property 192, IR LED enable is 157, and blue marker mode is 158.
- **Idea to investigate**: Test hardware or firmware-synchronized **alternating strobes** — interleaving blue-laser/marker frames (white LEDs off) with short white-LED RGB color frames (laser off), or running RGB capture in ambient light on a separate low-priority channel that cannot starve IR1/IR2 stereo pairing.
- **Prerequisites**:
  - Verify whether Raptor firmware XU sync/strobe properties (`PROP_SYNC_CONFIG`, `PROP_LASER_STROBE`, `PROP_WHITE_LED_LEVEL`) support frame-alternated white-LED flashing without dropping stereo lock.
  - Decouple RGB frame delivery into a latest-frame slot separate from the IR1/IR2 stereo queue so 1280x800 YUYV bandwidth never introduces stereo pairing jitter.

---

## Hardware, Calibration & Multi-Scanner Features (Planned)

Features identified in vendor scanner capabilities that are not yet implemented in Open3DScan:

- **IMU factory calibration (`T_cam_imu`, `timeshift_cam_imu`, biases)**: Parse device-specific IMU-to-camera extrinsics and timestamp offset instead of using fixed axis defaults (requires live verification of the flash/XU IMU block per scanner model).
- **Laser current / power control**: Implement safe laser brightness / current scaling (`laser_power_supported = true`) and combined exposure + laser-current stepping once verified on hardware.
- **USB 2.0 & Wireless Bridge fallback stream profiles**: Add connection-speed-aware stream profiles (`USB2`, `Ethernet`/WiFi) and support for `Scan Bridge` (`2bc5:0c01`) and `Lite Bridge` (`2bc5:0c07`).
- **Temperature- & multi-distance calibration**: Support multi-distance stereo calibration tables, temperature-indexed calibration drift compensation, and precomputed undistortion LUTs.
- **Full calibration write-back**: Extend `scan-cli calibrate` from read-only verification to intrinsics/extrinsics + laser light-plane re-calibration and flash write-back (with mandatory backup & user confirmation).
- **Device extras**: Battery telemetry for wireless/battery models, button beep mute, double-click & Otter button mappings, and Sermoon P1 USB/ADB/MTP/WiFi mode switching.

---

## Scanning & Post-Processing Features (Planned)

- **Live scan rewind**: Frame/checkpoint rollback during live scanning to undo recent frames after a tracking slip (post-scan Undo and non-destructive `.raptor-raw` replay already exist).
- **Super-detail ROI scanning**: Higher-resolution voxel grid (`detail_voxel_size`) inside a user-selected region of interest.
- **Photogrammetry reference rods & global marker framework**: QR-coded scale bars for metrological scale lock over large objects, plus global marker-framework import/export and bundle optimization.
- **Multi-view texture blending & RGB keyframe replacement**: MVE-style multi-view texture projection with seamless blending and manual RGB keyframe replacement.
- **Auto-orientation & connected-component segmentation**: Automatic upright mesh orientation and multi-object connected-component splitting.
- **Per-mode default meshing presets**: Mode-specific default voxel size, smoothing, and hole-fill thresholds.
- **3D Gaussian Splatting (3DGS) export**: Export fused RGB+geometry captures as 3DGS splats.
