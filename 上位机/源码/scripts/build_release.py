"""Build standalone desktop and sensor-node console artifacts."""

from __future__ import annotations

import platform
import shutil
import subprocess
import sys
import zipfile
from hashlib import sha256
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VERSION = (ROOT / "VERSION").read_text(encoding="utf-8").strip()
PLATFORM_NAME = platform.system().lower()
ARTIFACT_DIR = ROOT / "dist" / f"ws302-reader-{VERSION}-{PLATFORM_NAME}"
ARTIFACT_ZIP = ROOT / "dist" / f"{ARTIFACT_DIR.name}.zip"
CHECKSUMS_NAME = "SHA256SUMS.txt"


def run(command: list[str]) -> None:
    print("+", " ".join(command), flush=True)
    subprocess.run(command, cwd=ROOT, check=True)


def ensure_pyinstaller() -> None:
    try:
        import PyInstaller  # noqa: F401
    except ImportError as exc:
        raise SystemExit(
            "PyInstaller is not installed. Run: python -m pip install -e \".[build]\""
        ) from exc


def executable_name(base: str) -> str:
    return f"{base}.exe" if platform.system() == "Windows" else base


def sha256_file(path: Path) -> str:
    digest = sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def releasable_files(artifact_dir: Path) -> list[Path]:
    return sorted(
        path
        for path in artifact_dir.rglob("*")
        if path.is_file() and path.name != CHECKSUMS_NAME
    )


def write_checksums(artifact_dir: Path) -> Path:
    checksum_path = artifact_dir / CHECKSUMS_NAME
    lines = [
        f"{sha256_file(path)}  {path.relative_to(artifact_dir).as_posix()}"
        for path in releasable_files(artifact_dir)
    ]
    checksum_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return checksum_path


def create_release_zip(artifact_dir: Path, zip_path: Path) -> Path:
    if zip_path.exists():
        zip_path.unlink()
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(artifact_dir.rglob("*")):
            if path.is_file():
                archive_name = (
                    artifact_dir.name + "/" + path.relative_to(artifact_dir).as_posix()
                )
                archive.write(path, archive_name)
    return zip_path


def write_windows_version(name: str, build_dir: Path) -> Path:
    """在资源管理器显示发行名。Windows 的数值版本固定用四段。"""
    parts = [int(value) for value in VERSION.removeprefix("v").split(".")]
    while len(parts) < 4:
        parts.append(0)
    numbers = tuple(parts)
    build_dir.mkdir(parents=True, exist_ok=True)
    path = build_dir / f"{name}.version.txt"
    resource = f"""VSVersionInfo(
    ffi=FixedFileInfo(
        filevers={numbers}, prodvers={numbers}, mask=0x3f, flags=0,
        OS=0x40004, fileType=1, subtype=0, date=(0, 0)
    ),
    kids=[
        StringFileInfo([StringTable('040904B0', [
            StringStruct('FileDescription', '{name} {VERSION}'),
            StringStruct('FileVersion', '{VERSION}'),
            StringStruct('InternalName', '{name}'),
            StringStruct('OriginalFilename', '{name}.exe'),
            StringStruct('ProductName', 'KA'),
            StringStruct('ProductVersion', '{VERSION}')
        ])]),
        VarFileInfo([VarStruct('Translation', [1033, 1200])])
    ]
)
"""
    path.write_text(resource, encoding="utf-8")
    return path


def build_pyinstaller(
    name: str,
    script: Path,
    *,
    build_dir: Path,
    work_dir: Path,
    artifact_dir: Path,
    windowed: bool = False,
    hidden_imports: tuple[str, ...] = (),
) -> None:
    command = [
        sys.executable,
        "-m",
        "PyInstaller",
        "--clean",
        "--noconfirm",
        "--onefile",
    ]
    if platform.system() == "Windows":
        command.extend(["--version-file", str(write_windows_version(name, build_dir))])
    if windowed:
        command.append("--windowed")
    command.extend(
        [
            "--name",
            name,
            "--distpath",
            str(artifact_dir),
            "--workpath",
            str(work_dir),
            "--specpath",
            str(build_dir),
        ]
    )
    for hidden_import in hidden_imports:
        command.extend(["--hidden-import", hidden_import])
    command.append(str(script))
    run(command)


def main() -> int:
    ensure_pyinstaller()
    if ARTIFACT_DIR.exists():
        shutil.rmtree(ARTIFACT_DIR)
    if ARTIFACT_ZIP.exists():
        ARTIFACT_ZIP.unlink()
    ARTIFACT_DIR.mkdir(parents=True)

    build_dir = ROOT / "build" / "pyinstaller"
    work_dir = ROOT / "build" / "work"
    for path in (build_dir, work_dir):
        if path.exists():
            shutil.rmtree(path)

    build_pyinstaller(
        "ws302-reader",
        ROOT / "scripts" / "ws302_reader_cli.py",
        build_dir=build_dir,
        work_dir=work_dir / "cli",
        artifact_dir=ARTIFACT_DIR,
    )
    build_pyinstaller(
        "ws302-reader-gui",
        ROOT / "scripts" / "ws302_reader_gui.py",
        build_dir=build_dir,
        work_dir=work_dir / "gui",
        artifact_dir=ARTIFACT_DIR,
        windowed=True,
    )
    build_pyinstaller(
        "sensor-node-console",
        ROOT / "scripts" / "sensor_node_console_cli.py",
        build_dir=build_dir,
        work_dir=work_dir / "sensor-node-console",
        artifact_dir=ARTIFACT_DIR,
        hidden_imports=("host.node_console.gui",),
    )
    build_pyinstaller(
        "sensor-node-console-gui",
        ROOT / "scripts" / "sensor_node_console_gui.py",
        build_dir=build_dir,
        work_dir=work_dir / "sensor-node-console-gui",
        artifact_dir=ARTIFACT_DIR,
        windowed=True,
    )

    shutil.copy2(ROOT / "scripts" / "desktop_release_readme.md", ARTIFACT_DIR / "README.md")
    shutil.copy2(ROOT / "VERSION", ARTIFACT_DIR / "VERSION")
    checksum_path = write_checksums(ARTIFACT_DIR)
    zip_path = create_release_zip(ARTIFACT_DIR, ARTIFACT_ZIP)
    print(f"Built {ARTIFACT_DIR}")
    print(f"CLI: {ARTIFACT_DIR / executable_name('ws302-reader')}")
    print(f"GUI: {ARTIFACT_DIR / executable_name('ws302-reader-gui')}")
    print(
        "Sensor node console: "
        f"{ARTIFACT_DIR / executable_name('sensor-node-console')}"
    )
    print(
        "Sensor node GUI: "
        f"{ARTIFACT_DIR / executable_name('sensor-node-console-gui')}"
    )
    print(f"Checksums: {checksum_path}")
    print(f"Zip: {zip_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
