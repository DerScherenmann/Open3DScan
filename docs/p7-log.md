# P7 – Raptor-Diagnose und Stream-Neustarts

`./start-live.sh` startet eine separate Testversion. P6 vor dem Hardwaretest schließen. Speicher und Filter wie in p6-live.md. Keine Änderung der Originalaufnahmen oder der Marker-Freigabeschwellen.

- IR1: gemeinsamer RLE-Tokenparser für Treiber und Prüfer. IR2: JPEG-Header, Abmessungen, Scanabschluss und begrenztes Nullpadding im beobachteten Laserformat prüfen. Fragmente ohne JPEG-Anfang sind bei 1920×1200 IR2 keine IR1-RLE-Fehler. Strukturprüfung ist keine Garantie für vollständige Bilddekodierung.
- Aufnahmezähler werden über Transport-Neustarts fortgeschrieben. Die Summe der Ablehnungen umfasst auch Teilbilder; das ist nicht der Zähler für verlorene Pakete. Tracking-Hinweis beim Übergang zu Lost statt periodischer Debug-Meldungen. RGB im Lasermodus weiterhin nicht verfügbar; Warnung pro Start statt bei jedem Neustart.
- Ein leeres Bild allein löst keine erneute Laseransteuerung mehr aus. Auto-Resync verlangt zusätzlich zum globalen Profil lokale Unterstützung auf beiden Seiten des vermuteten Umbruchs. Risiko: Ein realer Versatz bei wenig Struktur kann unerkannt bleiben. Kein unabhängig bestätigter realer Versatz als Referenz.

## Offline-Nachprüfung der P6-Dateien mit --derived

| Capture PID 356103 | IR1 ungültig | IR2 ungültig | Ablehnungen im Raw (Decoder + Teilbild) |
|---|---:|---:|---:|
| 20546600201 | 11 / 1224 | 0 / 1221 | 11 + 0 |
| 20616704121 | 105 / 3760 | 4 / 3680 | 88 + 21 |

Transportflags und Payloadprüfung sind verschiedene Kriterien; trotz gleicher Gesamtsumme keine Gleichheit auf Einzelbildebene ableiten. Beide Berichte bleiben FAIL / INCOMPLETE. Keine Wiederherstellung verlorener Bilder oder Posen. Aktive P7-Hardwareprüfung und längere Tracking-Serie offen.
