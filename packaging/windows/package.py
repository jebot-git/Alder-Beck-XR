#!/usr/bin/env python3
"""Cross-compile and package Alder Beck for Windows OpenXR (x86_64)."""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parents[2]
PACKAGING_DIR = Path(__file__).resolve().parent
TOOLCHAIN = PACKAGING_DIR / "toolchain.cmake"
DEFAULT_BUILD = ROOT / "build-windows"
DEFAULT_DIST = ROOT / "dist"
PACKAGE_NAME = "alder-beck-windows-x86_64"

# Standard Windows OS & UCRT DLLs that are guaranteed present on Windows 10/11 (and Wine).
SYSTEM_DLLS = {
    "advapi32.dll",
    "bcrypt.dll",
    "cfgmgr32.dll",
    "comctl32.dll",
    "comdlg32.dll",
    "crypt32.dll",
    "d3d11.dll",
    "d3d9.dll",
    "dxgi.dll",
    "gdi32.dll",
    "imm32.dll",
    "kernel32.dll",
    "kernelbase.dll",
    "msvcrt.dll",
    "ntdll.dll",
    "ole32.dll",
    "oleaut32.dll",
    "opengl32.dll",
    "powrprof.dll",
    "psapi.dll",
    "rpcrt4.dll",
    "secur32.dll",
    "setupapi.dll",
    "shell32.dll",
    "shlwapi.dll",
    "ucrtbase.dll",
    "user32.dll",
    "userenv.dll",
    "uxtheme.dll",
    "version.dll",
    "winmm.dll",
    "ws2_32.dll",
    "xinput1_4.dll",
}

SYSTEM_DLL_PREFIXES = (
    "api-ms-win-",
    "ext-ms-win-",
)

SKIP_ASSET_NAMES = {".DS_Store", "Thumbs.db", "__pycache__"}
SKIP_ASSET_SUFFIXES = {".pyc", ".pyo", ".swp", ".tmp"}


def find_objdump(build_dir: Path) -> Path:
    candidates: list[Path] = []
    cache = build_dir / "CMakeCache.txt"
    if cache.is_file():
        for line in cache.read_text(encoding="utf-8", errors="ignore").splitlines():
            if line.startswith("LLVM_MINGW_DIR:"):
                tc = Path(line.split("=", 1)[1].strip())
                candidates.append(tc / "bin" / "llvm-objdump")
                candidates.append(tc / "bin" / "x86_64-w64-mingw32-objdump")
    env_tc = os.environ.get("LLVM_MINGW_DIR")
    if env_tc:
        candidates.append(Path(env_tc) / "bin" / "llvm-objdump")
    candidates.append(ROOT.parent / "de-xr" / "Iron-Soldier-XR" / ".deps" / "src" / "llvm-mingw" / "bin" / "llvm-objdump")
    for name in ("llvm-objdump", "x86_64-w64-mingw32-objdump"):
        found = shutil.which(name)
        if found:
            candidates.append(Path(found))
    for path in candidates:
        if path.is_file():
            return path
    raise RuntimeError("Could not find llvm-objdump or x86_64-w64-mingw32-objdump for PE DLL audit")


def pe_imported_dlls(objdump: Path, binary: Path) -> list[str]:
    proc = subprocess.run(
        [str(objdump), "-p", str(binary)],
        check=True,
        capture_output=True,
        text=True,
    )
    return re.findall(r"^\s*DLL Name:\s*(\S+)\s*$", proc.stdout, flags=re.MULTILINE)


def is_system_dll(name: str) -> bool:
    low = name.lower()
    return low in SYSTEM_DLLS or low.startswith(SYSTEM_DLL_PREFIXES)


def copy_assets(src: Path, dst: Path) -> int:
    if not src.is_dir():
        raise RuntimeError(f"Missing assets directory: {src}")
    count = 0
    for item in sorted(src.rglob("*")):
        rel = item.relative_to(src)
        if any(part in SKIP_ASSET_NAMES for part in rel.parts):
            continue
        if item.is_dir():
            (dst / rel).mkdir(parents=True, exist_ok=True)
            continue
        if item.suffix.lower() in SKIP_ASSET_SUFFIXES:
            continue
        target = dst / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(item, target)
        count += 1
    return count


def audit_staged_dlls(stage: Path, objdump: Path) -> None:
    bundled = {p.name.lower(): p for p in stage.glob("*.dll")}
    exe = stage / "vhunt.exe"
    if not exe.is_file():
        raise RuntimeError(f"Expected staged executable not found: {exe}")

    queue: list[Path] = [exe] + sorted(bundled.values())
    visited: set[Path] = set()
    missing: list[tuple[str, str]] = []
    report: dict[str, list[str]] = {}

    while queue:
        cur = queue.pop(0)
        if cur in visited:
            continue
        visited.add(cur)
        imports = pe_imported_dlls(objdump, cur)
        non_sys = [dll for dll in imports if not is_system_dll(dll)]
        report[cur.name] = non_sys
        for dll in non_sys:
            if dll.lower() not in bundled:
                missing.append((cur.name, dll))

    print("PE DLL dependency audit:")
    for binary_name, deps in report.items():
        dep_list = ", ".join(deps) if deps else "(Windows system DLLs only)"
        print(f"  {binary_name}: {dep_list}")

    if missing:
        details = ", ".join(f"{src} -> {dll}" for src, dll in missing)
        raise RuntimeError(f"Missing non-system runtime DLLs in Windows package: {details}")


def write_readme(stage: Path) -> None:
    readme = (
        "Alder Beck — Windows OpenXR (x86_64) Portable Release\n"
        "=====================================================\n\n"
        "Quick Start\n"
        "-----------\n"
        "1. Extract the entire archive to a folder (keep vhunt.exe, all *.dll files,\n"
        "   and the assets/ directory together).\n"
        "2. Start your PC VR OpenXR runtime (SteamVR, Meta Quest Link, Virtual Desktop,\n"
        "   or Windows Mixed Reality) and put on your headset.\n"
        "3. Double-click 'Alder Beck.cmd' (or run 'vhunt.exe' directly).\n\n"
        "Alder Beck starts directly inside the 3D Hunting Lodge in VR with zero flat-screen\n"
        "HUD or desktop mirror. Use the Left Menu button in VR to open the 3D menu\n"
        "(Stats, Save/Load, Smooth/Snap Turn, Left-Handed Mode, Return to Lodge, Quit).\n\n"
        "Save Data\n"
        "---------\n"
        "Saves and wardrobe unlocks are stored under:\n"
        "  %APPDATA%\\alder-beck\\\n\n"
        "Command-Line Options\n"
        "--------------------\n"
        "  vhunt.exe                    Launch in OpenXR VR (default)\n"
        "  vhunt.exe --test             Run headless simulation, firearms, lodge & audio self-tests\n"
        "  vhunt.exe --probe-xr         Request 120 OpenXR frames and exit (0 = stereo rendered)\n"
        "  vhunt.exe --root DIR         Override assets root directory\n"
        "  vhunt.exe --data DIR         Override save/profile data directory\n\n"
        "Third-party licenses are included in the licenses/ folder, and asset credits are\n"
        "documented inside assets/*/CREDITS.md.\n"
    )
    (stage / "README-WINDOWS.txt").write_text(readme, encoding="utf-8", newline="\r\n")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=DEFAULT_BUILD, help="CMake cross-build directory")
    parser.add_argument("--dist-dir", type=Path, default=DEFAULT_DIST, help="Output directory for release zip")
    parser.add_argument("--jobs", type=int, default=6, help="Parallel build jobs")
    parser.add_argument("--skip-build", action="store_true", help="Package an existing build directory without rebuilding")
    args = parser.parse_args()

    build_dir = args.build_dir.resolve()
    dist_dir = args.dist_dir.resolve()

    if not args.skip_build:
        subprocess.run(
            [
                "cmake",
                "-S",
                str(PACKAGING_DIR),
                "-B",
                str(build_dir),
                "-DCMAKE_BUILD_TYPE=Release",
                f"-DCMAKE_TOOLCHAIN_FILE={TOOLCHAIN}",
            ],
            check=True,
        )
        subprocess.run(
            [
                "cmake",
                "--build",
                str(build_dir),
                "--target",
                "vhunt",
                "--parallel",
                str(args.jobs),
            ],
            check=True,
        )

    objdump = find_objdump(build_dir)
    dist_dir.mkdir(parents=True, exist_ok=True)
    final_zip = dist_dir / f"{PACKAGE_NAME}.zip"

    with TemporaryDirectory(dir=dist_dir) as tmp:
        work = Path(tmp)
        stage = work / PACKAGE_NAME
        stage.mkdir(parents=True, exist_ok=True)

        subprocess.run(
            ["cmake", "--install", str(build_dir), "--strip", "--prefix", str(stage)],
            check=True,
        )

        asset_count = copy_assets(ROOT / "assets", stage / "assets")
        print(f"Staged {asset_count} asset files.")

        (stage / "Alder Beck.cmd").write_bytes(b'@echo off\r\n"%~dp0vhunt.exe" %*\r\n')
        write_readme(stage)
        audit_staged_dlls(stage, objdump)

        tmp_zip = work / f"{PACKAGE_NAME}.zip"
        with ZipFile(tmp_zip, "w", compression=ZIP_DEFLATED, compresslevel=6) as bundle:
            for path in sorted(stage.rglob("*")):
                if path.is_file():
                    bundle.write(path, Path(PACKAGE_NAME) / path.relative_to(stage))
        tmp_zip.chmod(0o644)
        tmp_zip.replace(final_zip)

    size_mb = final_zip.stat().st_size / (1024 * 1024)
    print(f"Created {final_zip} ({size_mb:.2f} MiB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
