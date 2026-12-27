# Übergabe 05 · Produktfälle

**Bitte zuerst [BERICHT.md](BERICHT.md) lesen**, Abschnitt „Reproduzierbare Fälle“. Stand `686a20af…`: 14/18 Fit-Varianten bestanden. Prüfstellen: kurze Wandfenster, freie Ausreißerpassung, Trennung von gebundenem und freiem Ø sowie Voxel-Seitentrennung. `fits-05/` ist auswertbar, `fits-04/` wegen Quellenwechsel ungültig. Bitte bei neuer Revision in ein neues Verzeichnis rechnen.

## Übergabe 01 · nur synthetische Negativkontrolle

Im Paket mit eigenem CARGO_TARGET_DIR (Scratch): `cargo run --offline --locked -- quick NEU` (Referenz, Exit 0); `cargo run --offline --locked -- cad ANDERES_NEU` (Exit 1). Erste Läufe handoff-01 und handoff-cad-01. Bohrung Ø 10,025 → 10,000 mm: −0,025 mm gegen Ist, Grenze 0,005. Kein Produktfehler.

Nur input.xyz übergeben, niemals output.xyz der Referenz oder metrics.csv. UTF-8 `# mm ABC x y z id`, z.B. `0 0 -0.0003991331300696199 0` → `0 0 0 0` (ideale Kontrolle). Reihenfolge frei, ID beibehalten, Löschungen nicht auffüllen. Bitte Rezept, Revision/Build, Stufe, Laufzeit, Rücknahmen und Zuordnung mitliefern. Keine Anpassung an Nennmaße.
