#!/usr/bin/env python3
"""Package a portable Linux x86_64 OpenXR release tarball for Alder Beck."""
import argparse
import os
from pathlib import Path
import shutil
import stat
import subprocess
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_BUILD = ROOT / "build"
DEFAULT_OUTPUT = ROOT / "dist/alder-beck-linux-x86_64.tar.gz"

RUN_SH = """#!/bin/sh
set -eu
base=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$base"
exec "$base/vhunt" "$@"
"""

LINUX_README = """Alder Beck — Linux OpenXR (x86_64)
==================================

Requirements:
- An active OpenXR runtime (WiVRn, Monado, SteamVR, etc.)
- System libraries: SDL2, OpenXR loader (libopenxr_loader), OpenGL / EGL / GLX, X11

Launch:
  ./run.sh          # Launch in OpenXR VR (Hunting Lodge -> Reserve)
  ./run.sh --test   # Run headless self-tests
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=DEFAULT_BUILD)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--skip-build", action="store_true")
    args = parser.parse_args()

    if not args.skip_build:
        subprocess.run(["cmake", "-S", str(ROOT), "-B", str(args.build_dir), "-DCMAKE_BUILD_TYPE=Release"], check=True)
        subprocess.run(["cmake", "--build", str(args.build_dir), "--parallel", "6", "--target", "vhunt"], check=True)

    binary = args.build_dir / "vhunt"
    if not binary.is_file():
        raise FileNotFoundError(f"Missing Linux binary: {binary}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        stage = Path(tmp) / "alder-beck-linux-x86_64"
        stage.mkdir(parents=True)
        dst_bin = stage / "vhunt"
        shutil.copy2(binary, dst_bin)
        dst_bin.chmod(dst_bin.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
        shutil.copytree(ROOT / "assets", stage / "assets")
        run_sh = stage / "run.sh"
        run_sh.write_text(RUN_SH, encoding="utf-8")
        run_sh.chmod(0o755)
        (stage / "README-LINUX.txt").write_text(LINUX_README, encoding="utf-8")
        if (ROOT / "README.md").is_file():
            shutil.copy2(ROOT / "README.md", stage / "README.md")

        def normalize(ti: tarfile.TarInfo) -> tarfile.TarInfo:
            ti.uid = 0
            ti.gid = 0
            ti.uname = ""
            ti.gname = ""
            if ti.isdir():
                ti.mode = 0o755
            elif ti.name in ("alder-beck-linux-x86_64/vhunt", "alder-beck-linux-x86_64/run.sh"):
                ti.mode = 0o755
            else:
                ti.mode = 0o644
            return ti

        with tarfile.open(args.output, "w:gz") as tf:
            tf.add(stage, arcname=stage.name, filter=normalize)

    os.chmod(args.output, 0o644)
    print(f"Built Linux tarball: {args.output} ({args.output.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
