"""Install the extracted Linux capture package's launcher for this user only."""
import os
from pathlib import Path
from tempfile import NamedTemporaryFile


def install(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        tmp.write(data)
    Path(tmp.name).replace(path)


def main():
    package = Path(__file__).resolve().parent
    start = package / "start-capture-rc.sh"
    if not start.is_file() or not os.access(start, os.X_OK):
        raise SystemExit("Run this installer from the extracted Open3DScan package.")
    # A quoted Desktop Entry Exec argument is not a shell command. Refuse
    # field codes and characters requiring a second layer of escaping.
    if any(c in str(start) for c in '\n\r\t"`$%\\'):
        raise SystemExit("Move the package to a simpler path and retry.")
    root = Path(os.environ.get("XDG_DATA_HOME", ""))
    if not root.is_absolute():
        root = Path.home() / ".local/share"
    desktop = f'''[Desktop Entry]
Type=Application
Name=Open3DScan
Exec="{start}"
Icon=Open3DScan
StartupWMClass=Open3DScan
Terminal=false
Categories=Graphics;3DGraphics;
'''
    install(root / "icons/hicolor/256x256/apps/Open3DScan.png",
            (package / "app-icon-light.png").read_bytes())
    launcher = root / "applications/Open3DScan.desktop"
    install(launcher, desktop.encode())
    print(launcher)


if __name__ == "__main__":
    main()
