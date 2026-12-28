# Capture RC1 – automatisierte Abnahme und bekannte Grenzen

## Quellstand und eingefrorenes Experiment

Der Sicherungstag `checkpoint/t14-paused-20261221` zeigt auf `1cc7f3150f96756094e09a6800a6d352980895e8`. `derived_fusion.rs` ist gegenüber diesem Checkpoint unverändert. Die Release-Arbeit ist auf `release/raw-capture-rc1-20261221` getrennt. Der ausführbare Kandidat wird erst aus einem sauberen, committeten Stand gebaut; dessen vollständige Identität steht im Paket in `VERSION.txt` und `build-manifest.json`.

## Tatsächlich ausgeführte Prüfungen

| Prüfung | Beobachtung | Evidenz |
|---|---|---|
| `cargo check --workspace` | Exit 0 | `evidence/capture-rc-stable-check.log` |
| `cargo test --workspace -- --nocapture` | Testrunner: 365 bestanden, 0 fehlgeschlagen, 8 ignoriert (darunter ein bestandener Test mit übersprungenem historischen Replay-Testkörper; siehe unten) | `evidence/capture-rc-stable-tests.log` |
| `cargo clippy --workspace --all-targets` | Exit 0, vorhandene Warnungen bleiben sichtbar | `evidence/capture-rc-stable-clippy.log` |
| Expliziter T14-Diagnoselauf mit `--features experimental-t14` | Exit 101, 3 bestanden, 1 fehlgeschlagen; Fehler unverändert erhalten | `evidence/capture-rc-t14-explicit-diagnostic.log` |
| Backend-erzeugte synthetische Aufnahme → `scan-cli process` | Exit 0: 5 Stereo-Paare, 10 IMU-Samples, 1 angenommene/4 abgelehnte Registrierungsschritte, 50 Fusionspunkte im Ergebnis | `evidence/capture-rc-backend-produced-reconstruction-replay.log` |
| Portabler Export → CRC-Prüfung → Import/Open mit synthetischer 2.147.483.665-Byte-Seitendatei | Exit 0; 75,29 s, Peak RSS 12.808 KiB; kein Ganzdatei-Buffer | `evidence/capture-rc-portable-2gib.log` |
| `cargo test -p scan-app portable_ui_tests -- --nocapture` | 4 bestanden; echter Headless-egui-Befehlsweg, kein nativer Dialog-Klicktest | `evidence/capture-rc-portable-ui.log` |
| `cargo test -p scan-compute vulkan_ -- --ignored --nocapture` | 2 bestanden; Vulkan/CPU-Parität mit synthetischen Eingaben | `evidence/capture-rc-vulkan-compute.log` |
| `cargo test -p scan-backend live_nir_fuses_only_scanning_frames_and_publishes_final_surface -- --ignored --nocapture` | 1 bestanden; synthetische Live-NIR-Fusion, kein Scannerzugriff | `evidence/capture-rc-vulkan-live.log` |
| T14-Implementierung gegen Sicherungstag vergleichen, Shell-Syntax, `git diff --check` | unverändert / erfolgreich | vor Kandidaten-Commit ausgeführt |

Der als bestanden gemeldete stationäre Aufzeichnungs-Replay in der normalen Suite **überspringt seinen Testkörper**, weil die ältere Referenzaufnahme/Kalibrierung lokal fehlt. Das ist keine bestandene historische Hardware-Rekonstruktion. Die acht ignorierten Tests werden nicht pauschal als erfolgreich gewertet. Opt-in-Stresstests benötigen ihre jeweiligen Parameter.

## Funktionsketten und negative Fälle

Die Tests prüfen Original-IR/RGB-/HID-Bytes vor Decodierung/Verwerfung, mehrsampleige HID-Berichte, alle zehn Samples eines 248-Byte-Berichts, separate Geräte-/Hostzeiten, Kalibrierungskontext und Einstellungsänderungen. Schreib-/Control-/Queuefehler verhindern eine scheinbar saubere Aufnahme. Derived-Daten werden vor Fusionspruning archiviert; ihre Pose entspricht dem tatsächlichen CAD-Fusionskoordinatensystem. Nicht verfügbare Trackingposen und Unsicherheiten bleiben ausdrücklich unbekannt.

Der Integritätsprüfer liest die gespeicherten Raw-Records tatsächlich wieder und verifiziert CRC/Framing; Derived-Records werden serialisiert und erneut gelesen, einschließlich bitgetreu erhaltener unbekannter NaN-Posen. Fehlende Streams, Kontextlücken, unbekannte Unsicherheiten, fehlende Normalen, abgelehnte Frames und beschädigte/unvollständige Dateien bleiben sichtbar. Ein fehlender Pflichtstrom verhindert eine unqualifizierte Erfolgsmeldung. Atomare Berichtspublikation überschreibt keine vorhandene Datei und folgt keinen Zielsymboliclinks.

Der GUI-Exportpfad wurde als Headless-egui-Befehlsweg geprüft: Dialogresultat → Panel-Polling → wirklicher `UiCommand` → Backend → Save/Export → Ortswechsel/Löschen der Originalfixture → Import/Open → bytegleiche Raw-/Derived-Rücklesung. Referenzen, Kalibrierungskontext, Integritätsbericht und zwei Iterations-IDs bleiben erhalten. Aufnahme ohne rekonstruierten Szenenknoten wird ebenfalls mit Projektabhängigkeiten exportiert. Diese Prüfung ist **kein interaktiver Klicktest des nativen Linux-Dateidialogs**.

## Anforderung → konkrete Evidenz

Alle Testnamen unten gehören zur normalen Workspace-Suite, sofern kein separates Protokoll genannt ist. Synthetische Eingaben sind keine Hardwarebelege.

| Anforderung | Implementierung / ausgeführte Regression | Abnahmegrenze |
|---|---|---|
| Original-IR1/IR2/RGB und vollständige HID-Berichte, vor Decode/Reject | Driver `record_camera_frame`; `original_rle_jpeg_yuyv_and_ten_sample_hid_roundtrip_without_transcoding`, `short_ir1_fragment_is_archived_then_rejection_is_reported` | Bytes unverändert; tatsächliche dauerhafte Gerätedatenrate hardware-pending |
| Alle IMU-Samples, Geräte-/Hostzeit getrennt | `ten_sample_248_byte_hid_report_is_not_rejected_by_an_eight_sample_cap`, `two_sample_hid_batches_keep_host_and_device_clocks_separate`, `malformed_hid_batch_cannot_be_partially_counted_as_complete` | Hostzeit pro HID-Empfang; keine erfundene Einzel-Sample-Hostmessung |
| Aktive Kalibrierung und Factory-Blobs | ACTCAL01 in `scan-cal/capture.rs`; `shared_active_calibration_codec_matches_live_wire_and_preserves_coefficients`, `backend_actcal01_snapshot_is_validated_without_driver_dependency` | Factory-Präsenz ≠ Messgenauigkeit; Herkunft effektiver Overrides nicht vollständig spezifiziert |
| Initiale Belichtung/Gain/Konfiguration und Änderungen | `capture_first_session_starts_automatically_and_keeps_initial_settings`, `initial_unchanged_scan_mode_setting_does_not_invalidate_active_calibration`, `late_calibration_and_mode_changes_do_not_cover_earlier_frames` | Initialkontext vor Sink; asynchrone Sollwerte sind keine nachgewiesene Control-Rücklesung |
| Verluste/abgelehnte Frames/Queue-/Disk-/Controlfehler | `packet_overflow_is_counted`, `async_overflow_or_disk_failure_never_writes_success_end`, `asynchronous_control_write_failure_invalidates_capture_without_hiding_cause`, `stop_scan_rejects_unpolled_recording_error_without_fatal_error`, `stop_recording_checks_unpolled_transport_failure_before_sealing` | Erkannte Transport-/Verarbeitungsverluste getrennt; vor Sink-Anschluss keine Aufzeichnung |
| Derived-Punkte/Normalen/Pose vor Fusionspruning, auch Pause/Pre-start | `offline_cpu_frames_are_archived_before_fusion_pruning`; fünf Frames aus echtem Backend-Producer in separatem Rekonstruktionsprotokoll | Unverfügbare Unsicherheiten fehlen absichtlich; verlorenes Tracking hat keine erfundene Pose |
| Koordinaten und Verfügbarkeit korrekt | `tracked_untracked_nan_pose_then_tracked_replays_and_counts_all_frames`, Derived-CAD-Pose in Backend-CPU-Test und Vulkan-Live-Test | Serialisierungsreplay separat von Rekonstruktion; kein Versprechen identischer SLAM-Trajektorie |
| Projekt-Raw-/Derived-Referenzen und Iterationshistorie | `portable_save_relocate_import_open_replays_original_capture`, `portable_ui_save_export_relocate_import_open_replays_original_artifacts` | Zwei Iterations-IDs, Referenzen, Bericht, Kalibrierungskontext und Originalbytes nach Ortswechsel erhalten |
| Erfassung ohne rekonstruierte Szene | `arm_stop_without_scene_keeps_capture_through_portable_relocation`, `completed_capture_without_scene_can_be_saved_from_export_panel` | Projektweite Abhängigkeiten statt bloßer Node-Referenzen |
| Funktionaler portabler UI-Export/Import | Vier `portable_ui_tests`; Save → Export → Originalfixture entfernen → Import/Open → Raw-/Derived-Replay | Headless-egui plus wirkliche Backend-Befehle; nativer Dialog nicht interaktiv geklickt |
| Keine fremden Sidecars übernehmen/überschreiben | `stop_recording_never_replaces_existing_or_symlinked_integrity_report`, `active_capture_sidecar_collisions_save_and_export_only_owned_artifacts` | Reguläre Dateien und Symlinks; Inline-Fehlerbericht über Save/Open/Export erhalten |
| Automatischer Stop-Bericht: Counts/Raten/Dauer/Lücken/Verlust | `stop_scan_seals_sidecar_and_publishes_integrity_report`, `backend_drop_finishes_capture_and_writes_report`, Timing-/Korruptionsfälle in `scan-io/tests/capture_integrity.rs` | Berechnung nur aus vorhandenen Zeitstempeln; nicht berechenbare Raten ausdrücklich unbekannt |
| Fehlende Streams/Attribute nicht still grün | `missing_expected_rgb_and_imu_are_explicit_not_green`, `absent_derived_normals_are_explicitly_reported_not_complete`, `actual_derived_roundtrip_validates_raw_reference_and_unknown_sigma` | Fehlende Unsicherheit erzeugt Warnung; auch sauber versiegelte Datei kann FAIL / INCOMPLETE sein |
| Integrität und tatsächliches Replay | CRC-v2/Framing, zweiter RawReader, Derived-Writer/Reader-Roundtrip; `legacy_replay_is_not_mislabeled_as_bitflip_verified`; Backend-Producer → CLI-Rekonstruktion | Automatischer Bericht = Record-/Derived-Replay; vollständige Rekonstruktion nur separat synthetisch geprüft |
| Große portable Aufnahmen, bounded memory | `portable_streams_sidecars_larger_than_old_64_mib_limit`, eigener 2-GiB-Lauf mit `/usr/bin/time -v` | Archivstreaming belegt; Hardwareaufnahmelast und große SLAM-Rekonstruktion nicht belegt |
| Kein stiller Mock-Fallback; stabiles T14-freies RC | `capture_release_never_silently_substitutes_mock_data`, `mock_and_smoke_test_modes_are_explicit_and_unambiguous`; unveränderte T14-Datei; explizit fehlgeschlagene Diagnose | Laufende Benutzer-App unangetastet; Hardware-Test und nativer Desktop-Klicktest stehen aus |

Reproduktion des separaten Producer-Belegs: einen neuen leeren Ordner über `OPEN3DSCAN_CAPTURE_FIXTURE_DIR` setzen und `cargo test -p scan-backend offline_cpu_frames_are_archived_before_fusion_pruning -- --nocapture` ausführen; anschließend `scan-cli process <ordner>/capture.raptor-raw <neue-datei>.ply`. Für den großen Archivtest `OPEN3DSCAN_PORTABLE_TEST_BYTES=2147483665` setzen und den exakt benannten Backend-Test ausführen. Die Protokolle enthalten reale Resultate; nur abschließende Leerzeilen werden für `git diff --check` entfernt.

## Nicht als erwiesen ausgegeben

- Keine Scanneraufnahme, Dauerlast, Geräte-Control-Rücklesung oder Messgenauigkeit auf deiner Hardware wurde für diesen Kandidaten bestätigt.
- Originale vor dem Anbringen des Recording-Sinks beim Session-Anlauf stehen nicht in der Aufnahme. Die verlässliche Aufzeichnungsgrenze beginnt mit dem angehängten Sink nach gespeichertem Anfangskontext.
- Die automatische Abschlussprüfung führt Record-/Derived-Replay aus, keine neue SLAM-Rekonstruktion. Der zusätzliche CLI-Rekonstruktionsweg ist separat mit tatsächlichen synthetischen Stereo-Frames bis zur Oberfläche geprüft.
- Der CLI-Rekonstruktionsweg weist Moduswechsel innerhalb einer Aufnahme ausdrücklich ab; die Original-Records bleiben lesbar. Identische Live-/Replay-Trackingtrajektorien werden nicht versprochen.
- Proprietäres Nicht-JPEG-MJPG/Raptor-RLE wird in der IO-Inhaltsprüfung als unvalidiertes Layout gemeldet, nicht als defektes JPEG. Die Bytes bleiben erhalten; ein Container-/CRC-Erfolg ist kein positiver RLE-Decodiertest.
- CRC ist eine Korruptionsprüfung, keine Authentizitätsgarantie. Legacy-Aufnahmen ohne CRC werden nicht als bitflip-verifiziert ausgegeben.
- Der große Seitendateitest belegt Streaming beim Archivexport/-import, nicht die Speicherlast einer Hardwareaufnahme oder eine mehrgigabytegroße Rekonstruktion.

Die Paketfreigabe gilt als **Hardware-Testkandidat**. Nach Übergabe wird auf die Hardwaretestergebnisse gewartet; keine Fortsetzung von T14/TSDF-Experimenten ohne diesen nächsten Abnahmeschritt.
