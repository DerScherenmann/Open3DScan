# Vom gespeicherten Scan zum geprüften Körper

Die Werkzeuge liegen im normalen Studio unter **Netz**. Sie starten keine Aufnahme. Der getrennte Build-Schalter `experimental-t14` für die Raw/Derived-Rekonstruktion ist nicht erforderlich.

1. Scan stoppen und die fertige, sichtbare Scanwolke auswählen. Die Punktauswahl aufheben. Unter **Fusionsmodell glätten** die Glättung für ebene und runde Flächen, Kanten- und Detailschutz, Messpunktbindung sowie die maximale Verschiebung in mm einstellen. Nur Original-TSDF-Quellen sind zugelassen, auch nach starrer Ausrichtung oder Zusammenführung. Ein reiner Punktimport ist kein Fusionsvolumen.
2. **Glättung vorschauen** zeigt die verschobenen Punkte in derselben Kameraposition. Blau steht für 0, Rot für das angezeigte Maximum, Grau für fehlende lokale Stütze. RMS und Maximum beziehen sich auf die Länge der Verschiebung gestützter Anzeigepunkte, nicht auf einen Soll-Ist-Vergleich. Über **Original zum Vergleich zeigen** umschalten. Nach einer Änderung neu berechnen. **Als Fusionskopie übernehmen** legt die angezeigte Geometrie mit Originalfarben und eigenen Volumendaten an; die vorherige Wolke wird nur ausgeblendet. Für eine andere Variante wieder das Original wählen. Nicht übernommene Vorschauen werden nicht gespeichert.
3. Mit der aktiven Kopie **Rekonstruieren (zielgerichtet)** verwenden. Dieser Weg nutzt das gefilterte Volumen; die Neufusion im Expertenmodus dagegen baut ein neues Volumen auf. Die Glättung im Zielprofil und die nachträgliche Netzglättung sind zusätzliche Schritte. Für maßkritische Teile die Glättung nicht unbesehen mehrfach anwenden. Punktwolken bei Bedarf über das Auge ausblenden.
4. Netz auswählen → **Löcher schließen → Wasserdichter Körper**. Ohne Boden und Beschnitt wird zuerst eine lokale Ergänzung kleiner Ränder versucht, sonst ein Volumenaufbau. Bereits geschlossene Eingaben werden nur auf Wunsch vereinfacht. Der Neuaufbau kann auch bewusst entfernte Bereiche schließen. **Boden erzeugen** ergänzt eine Platte in der Innenkontur; Mindeststärke zwei Rasterzellen. Die Ebene liegt am tiefsten verwendeten Netzpunkt plus Beschnitt entlang der lokalen Z-Achse, optional entlang der kleinsten Hauptachse. Hauptachsen sind keine erkannte Auflagefläche. Senkrechte Durchgänge werden anhand freier Säulen und Wandstütze geschätzt. Nicht jede Öffnung ist eindeutig. Der optionale Bogen am +X-Ende ist werkstückspezifisch und nur ohne Durchgangsschutz verfügbar.
5. **Körper als Kopie erstellen** publiziert nur einen zusammenhängenden, orientierten, geschlossenen und selbstschnittfreien Körper mit positivem Volumen in f32-Genauigkeit. Das Protokoll nennt Methode, Volumen, Dreieckszahl und topologische Tunnel. Bei Ablehnung bleibt das Netz erhalten. Geometrie, Bohrungen und Bodenlage prüfen, dann den Körper unter **Export** als STL ausgeben. Die Prüfung gilt für den erzeugten Zustand, nicht für spätere Bearbeitungen. Ein geschlossenes Netz ist kein Maßnachweis.

## Grenzen der Glättung

Ein gleichzeitiger Schritt im vorzeichenbehafteten Distanzfeld verwendet gegenüberliegende Nachbarn, lokale Gradienten und Normalenänderung. Messpunktbindung bedeutet hier Rückhaltung anhand des akkumulierten Gewichts, der Beobachtungszahl und des Residuenverlaufs. Das ist weder ein erneuter Abgleich mit einzelnen Kamerabildern noch eine kalibrierte Unsicherheit. Fehlende, synthetische und maskierte Voxel werden nicht geglättet. Das Vorzeichen bleibt gleich. Die Korrektur begrenzt die Verschiebung von Surface-Nets-Schnittpunkten und der Vorschau, nicht die spätere Vernetzung, Dual Contouring, Reduktion oder den Bodenaufbau. Das Projekt speichert die übernommene Kopie und das Original, keine nachträglich editierbare Reglerhistorie.

## Lokale Installation

Der Rust-Build bettet die Python-Quellen ein. Das Körperwerkzeug benötigt daneben einen Python-Interpreter mit NumPy, SciPy, libigl (einschließlich `igl.copyleft.cgal`) und fast-simplification. Im Projektstamm für einen Release-Build:

```sh
uv venv --python 3.13 target/release/solid-runtime
uv pip install --python target/release/solid-runtime/bin/python -r crates/scan-geom/src/offline/requirements.txt
target/release/solid-runtime/bin/python -I -c 'import numpy, scipy, igl.copyleft.cgal, fast_simplification'
```

Alternativ `OPEN3DSCAN_SOLID_PYTHON` auf einen absoluten Interpreterpfad setzen. Nach `cargo clean` muss die Umgebung wieder bereitgestellt werden. Auf dem Host prüfen, nicht nur in der Build-Umgebung. Kein Netzwerkzugriff beim Verarbeiten eines Netzes.
