# Scanner-Ersteinrichtung unter Linux

**Geltungsbereich:** CR-Scan Raptor der ersten Generation, USB `2bc5:06a8`. Andere Geräte bleiben unverändert. Open3DScan läuft als normaler Benutzer. Es lehnt UID 0 und abweichende effektive Benutzer-IDs vor dem Laden von Einstellungen, Grafik und Treibern ab.

## Einrichtung ohne Terminal

1. Die native Open3DScan-Version in der lokalen grafischen Sitzung starten, nicht mit sudo, in Distrobox oder in einer Flatpak-Sandbox. Scanner anschließen, die Aufnahme ggf. beenden. Ist beim regulären Start ein Raptor mit fehlenden Rechten oder abweichender Energieeinstellung angeschlossen, öffnet sich die Prüfung automatisch. Alternativ: **Einstellungen → Hardware** oder **Einstellungen → Scanner → Scanner einrichten**.
2. **Geräte prüfen.** Die App liest die USB-Identität und die zugehörigen Geräteknoten direkt aus sysfs. Sie prüft Lese-/Schreibzugriff auf USB und die drei Video-Capture-Knoten sowie Lesezugriff auf HIDRAW (Tasten und IMU). Sie prüft die tatsächlichen Zugriffsrechte inklusive ACLs, ohne den Laser zu aktivieren oder Streams zu starten. „Geräteknoten fehlt“ ist nicht dasselbe wie „Zugriff fehlt“: Kabel, Port, Treiber und Anschluss prüfen. Die Prüfung ersetzt keinen Funktionstest der Kamera.
3. **Helferpaket** nur falls nötig: Unter Debian/Ubuntu das mitgelieferte DEB, unter Fedora das RPM im grafischen Paketmanager öffnen und bestätigen. Unter Bazzite stellt die App das mitgelieferte RPM über rpm-ostree bereit; nach erfolgreicher Bereitstellung neu starten und **Hardware** erneut öffnen. Die Paketinstallation allein verändert noch keine USB-Regel. Nur vertrauenswürdige Builds verwenden. Die Distribution muss lokale Pakete erlauben; eine Signaturpflicht wird nicht umgangen.
4. **udev-Regel installieren → Fortfahren.** Den Systemdialog von Polkit bestätigen. Die App fragt nie selbst nach einem Passwort. Dafür werden systemd-udev, logind, pkexec und ein grafischer Polkit-Agent benötigt. Ohne Freigabe findet keine Regelinstallation statt. Bei einem Konflikt bleibt die lokale Regel erhalten. Das Schließen der Einstellungen macht bereits bestätigte Systemänderungen nicht rückgängig.
5. **Scanner trennen und wieder anschließen**, falls angefordert. Die App prüft nach dem Helferlauf und auf der Hardware-Seite alle zwei Sekunden erneut. „Erneut prüfen“ aktualisiert außerdem die Geräteauswahl. Ist der Scanner nach dem Umstecken weiterhin nicht nutzbar, die lokale aktive Sitzung, den USB-Port und eventuelle abweichende Administratorregeln prüfen.

## Was bedeuten die Werte?

`power/control=auto` erlaubt Laufzeit-Energiesparen; es beweist nicht, dass der Scanner gerade schläft. Ein negativer Wert für `autosuspend_delay_ms` verhindert automatische Suspend-Vorgänge auch bei `auto`. `runtime_status` zeigt den aktuellen Zustand, etwa `active` oder `suspended`. Ziel der Regel ist `control=on` und `active` bzw. kein Runtime-PM-Support. `?` bedeutet nicht lesbar. Eine stabile Energieeinstellung garantiert keine fehlerfreie Bildübertragung.

## Sicherheitsgrenze

Das native Paket installiert `/usr/libexec/open3dscan-setup` (root:root, 0755, kein setuid) und die Polkit-Aktion `org.open3dscan.setup.install-raptor` (aktive lokale Sitzung, `auth_admin`, kein dauerhaftes Behalten). Der Prozessaufruf hat einen festen absoluten Pfad. Der Helfer akzeptiert keine Argumente, Skripte oder vom Benutzer gelieferten Regelinhalte. Er veröffentlicht nur die einkompilierte `70-open3dscan-raptor.rules` in `/etc/udev/rules.d`, prüft den Inhalt und lädt die Regeln neu. Kein globaler Trigger, kein USB-Reset, kein Eingriff in Kernelparameter, Benutzergruppen oder Firmware. Die aktive lokale Sitzung erhält Zugriff per `uaccess` vor `73-seat-late.rules`. Nur die unveränderte frühere Projektregel `99-creality-raptor.rules` wird migriert; Symlinks und fremde Regeln werden abgewiesen. Das Entfernen des Helferpakets löscht die lokale Regel nicht.

## Für Paketbauer

`sh tools/udev/build-packages.sh` baut ohne Root beide Helferpakete mit Cargo, dpkg-deb und rpmbuild. Danach `OPEN3DSCAN_SETUP_PACKAGES="$PWD/target/setup-packages" cargo build --locked --release -p scan-app` zum Einbetten beider Pakete. `tools/package_capture_rc.sh` führt diese Schritte im sauberen Release-Baum aus. Ein reiner Cargo-Build ohne Paketverzeichnis kann die Diagnose und einen bereits systemweit installierten Helfer nutzen, installiert jedoch keine beliebigen benachbarten Programme. Vor Veröffentlichung Pakete und Release nach Distributionsvorgabe signieren und auf den Zielsystemen testen.

`scan-app --hardware-check` ist eine optionale, rein lesende Diagnose für Tests (0 bereit, 2 kein Raptor, 3 Einrichtung nötig, 4 sysfs-Fehler). `--hardware-settings` öffnet die Seite direkt. Abnahmetest je Distribution: nicht autorisieren, erneut versuchen, autorisieren, umstecken, `control` und ACLs erneut prüfen. Andere USB-Geräte müssen unverändert bleiben.
