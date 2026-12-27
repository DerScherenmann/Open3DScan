# P5 – Voxelgröße per Raptor-Taste

`./start-live.sh` startet Live. Vor dem Scharfschalten unter **Scan → Live Fusion → Manuell** Grundgröße oder Detailgröße eingeben und **Übernehmen** drücken. Beide Felder ändern einander: Der gemeinsame TSDF-Kern teilt jede Achse in zwei, z. B. 0,50/0,25 oder 0,40/0,20 mm. Das ist keine Änderung des Kamerarasters. Fix bleibt Standard, Adaptiv (WIP) ist separat wählbar.

Unter **Scan → Scanner → Zahnrad → Raptor Buttons** z. B. Zoom + auf **Voxel: Umschalten** legen. Alternativ zwei Tasten auf **Voxel: Detail** und **Voxel: Grundgröße** legen. Änderungen der Belegung werden gespeichert. Die bisherige Funktion der jeweiligen Taste entfällt. Mitte für Start/Pause und Stop belassen. Kein Haltemodus: Ein Loslass-Ereignis ist nicht belegt.

Während des Scannens steht die angeforderte Größe über der Scannerkarte. Pause und Stop setzen die Anforderung zurück. Umschalten betrifft die nächsten verarbeiteten Messungen im gesamten erfassten Feld, nicht rückwirkend den ganzen Scan. Erfolgreich verfeinerte Bereiche bleiben im laufenden Volumen fein. Auch bei Adaptiv (WIP) erzwingt Detail die Verfeinerung, Grundgröße gibt wieder die Automatik frei. Bei Fix sind die Voxelaktionen wirkungslos.

**Kontrolle:** Live-Voxel im 3D-View, feine Zellen und Budgetwarnung prüfen. Das Replay früherer Beobachtungen ist auf den vorhandenen Cache begrenzt. Bereits eingereihte Fusionsjobs behalten ihre Einstellung. Lange Detailphasen können Zeit und RAM deutlich erhöhen. Keine Garantie für bessere Messgenauigkeit. Raw bleibt unabhängig; die Detail-Betätigung wird nicht als Raw-Zeitspur gespeichert.

## Softwaretest, kein Hardwaretest

`p3_live_fusion_replay CACHE.rptcache manual 0.5 --detail 800 849` simuliert eingeschaltetes Detail für die Cache-Record-IDs 800 bis einschließlich 849 (einsbasiert). Kontrolle: `p3_live_fusion_replay CACHE.rptcache adaptive 0.5`. Derselbe Input `ccd4b358161312d2`, 361494 Punkte, 1592 Frames. Automatik: keine feinen Blätter. Manuell: erste Verfeinerung ID 801, am Ende 83025 grobe und 39032 feine Blätter, 136021 Replay-Updates. Beide ohne Kapazitätsbegrenzung. Keine geometrische Referenz, kein gemessener Tastendruck. Physische Tasten, Stop/Disarm und Live-Latenz offen.
