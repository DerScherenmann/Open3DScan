# RGB-Keyframes als optionale Messquellen

`scan_io::project::ColorKeyframe` archiviert ein vollständiges Bild in seiner ursprünglichen Aufnahme, nicht eine Farbe pro aktuell sichtbarem Punkt. Es gehört wie die RAW-Abhängigkeiten zum Projekt, auch wenn gerade keine Geometrie existiert. Das Paar `(source_id, frame_id)` identifiziert eine Aufnahme eindeutig: `source_id` ist eine unveränderliche, vom Erzeuger zu vergebende 32-Byte-Aufnahmekennung, kein Dateipfad, Punktindex oder Szenenknoten. Beim Zusammenführen die ursprüngliche Identität und die Transformation der jeweiligen Quelle beibehalten. Die Zuordnung zu einer konkreten Kalibrierung ist separat. Das Format prüft keine externen Kalibrierdaten und selbst keine optische Synchronität.

## Abgrenzung

- Keine Bilder bedeutet unbekannte Farbe; ein schwarzes Bild hat gültige Pixel. Die Farbkonfidenz ist optional, dimensionslos und kein Gewicht der Geometriefusion. Eine Bildaufnahme beweist weder Sichtbarkeit eines bestimmten Punktes noch dessen Lage.
- `host_timestamp_us` ist die Empfangszeit. `exposure_start_us` ist nur bei belegter Zuordnung zur monotonen Aufnahmezeit vorhanden. Belichtungsdauer und gemessene optische Weißlicht-Pulsdauer sind getrennte optionale Angaben in µs. Keine Pulszeit aus einem Schaltbefehl ableiten.
- `camera_to_source` ist eine optionale starre Pose von der RGB-Kamera in das unveränderte Quellsystem: Einheitsquaternion xyzw, Translation xyz in mm. Eine spätere Projektion benötigt eine zur Bildgröße passende Kalibrierung, belegte Pose/Zeitzuordnung und einen Sichtbarkeitstest. Zuschnitt, Undo und Neuvernetzung schreiben keine Originalpixel um.
- Das ist die Speichergrundlage, **keine Hardwarefreigabe**. Weder kontinuierliches RGB noch gepulste LEDs werden hier aktiviert. Ein Keyframe schließt keine Lücke in einem kontinuierlichen Stream. Siehe [Versuchsplan](../experiments/raptor-rgb-keyframe.md).

## Projektformat

Ohne Keyframes bleibt `RAPTCAP1` unverändert. Projekte ohne Metadaten bleiben lesbar. Mit Keyframes steht stattdessen `RAPTCAP2` hinter den unveränderten Geometriedaten. Für solche Projekte ist ein neuer Metadatenleser erforderlich. Nach Abhängigkeiten und Integritätsbericht folgen ein Byte für das Vorhandensein des bisherigen `RAPTCYL1`-Blocks, der obligatorische `RAPTRGB1`-Block und gegebenenfalls `RAPTCYL1`. Zum Bearbeiten und erneuten Speichern immer `load_with_metadata`/`save_with_metadata` verwenden, nicht das reine Geometrie-API.

`RAPTRGB1`: Anzahl u32, dann je Bild Quellkennung [32], Frame-ID u64, Empfang i64, Breite und Höhe u32, Format u8 (1: RGB8, 2: YUYV 4:2:2 mit gerader Breite), Präsenzmaske u8. In aufsteigender Bitreihenfolge folgen bei gesetztem Bit: Belichtungsbeginn i64, Belichtungsdauer u32, Pulsdauer u32, Kalibrierungs-SHA256 [32], Pose 7×f32, Farbkonfidenz f32. Anschließend dicht gepackte Zeilen ohne Padding und SHA-256 über genau diesen Bildkopf und die Pixel. Alle Zahlen little-endian. Maximal 4096 Bilder, 32 MiB pro Bild und 512 MiB Pixel insgesamt. Größere Sammlungen benötigen später eine separate streamingfähige Ablage; der Schreiber kürzt nicht still.

Prüfung: `cargo test -p scan-io --test color_keyframes` und `cargo test -p scan-backend --lib project::archive_tests`. Die Portabilitätstests verwenden künstliche Pixel, keine Kamera.
