# Capture RC1 — T14 pausiert

## Sicherung vor der Release-Arbeit

- Unveränderter T14-Checkpoint: `1cc7f31`.
- Annotierter Sicherungstag: `checkpoint/t14-paused-20261221`.
- Release-Arbeitsbranch: `release/raw-capture-rc1-20261221`.
- Das Experiment in `crates/scan-backend/src/ops/derived_fusion.rs` bleibt erhalten.

## Bekannter Fehler, nicht als Erfolg gewertet

Im isolierten Checkpoint-Worktree wurde ausgeführt:

```sh
cargo test -p scan-backend t14_tests -- --nocapture
```

Ergebnis: **3 bestanden, 1 fehlgeschlagen, Exit 101**. Der Test
`t14_sigma_weighted_fusion_beats_uniform_on_mixed_quality` meldete
`σ-weighted fusion (-0.000) must beat uniform (0.220) vs truth 0.2`.
Dieser Test und seine Implementierung werden für diesen Kandidaten nicht repariert
oder abgeschwächt. Das ursprüngliche Protokoll bleibt als Release-Evidenz erhalten.

Der Capture-Kandidat aktiviert `experimental-t14` **nicht**. Ein expliziter
Diagnoselauf bleibt möglich:

```sh
cargo test -p scan-backend --features experimental-t14 t14_tests -- --nocapture
```

Die Standard-Fusion bleibt die vorhandene gleichgewichtete CPU-Integration in
`fusion_worker.rs` (`integrate_points_world`). Der experimentelle σ-/Adaptive-Pfad
wird nicht für die Erfassung benötigt. Vollständige Rohdaten haben Vorrang vor
Vorschau, Tracking und Fusion.

## Abnahmegrenze

Automatisierte Offline-, Format-, Export- und Replay-Tests ersetzen keinen
Scanner-Hardwaretest. Die laufende Benutzer-App wird während der Erstellung
nicht beendet oder neu gestartet. Nach Auslieferung dieses Kandidaten pausiert
die TSDF-/T14-Entwicklung bis zum Hardwaretestergebnis des Benutzers.
