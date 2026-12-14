#!/usr/bin/env python3
"""Build, align, sign, and verify the standalone Meta Quest arm64-v8a APK for Alder Beck."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT / "packaging/quest"
BUILD = ROOT / "build-quest"
DEFAULT_JDK = Path.home() / ".local/share/entryway-toolchains/jdk-17.0.20.1+1"
SDK = Path(os.environ.get("ANDROID_HOME", Path.home() / "Android/Sdk")).resolve()
NDK = Path(os.environ.get("ANDROID_NDK_HOME", SDK / "ndk/29.0.14206865")).resolve()
TOOLS = SDK / "build-tools/36.1.0"
if not (TOOLS / "aapt2").is_file():
    TOOLS = SDK / "build-tools/35.0.0"
PLATFORM = SDK / "platforms/android-34/android.jar"
LLVM = NDK / "toolchains/llvm/prebuilt/linux-x86_64"
MECHA_QUEST_BUILD = Path(os.environ.get(
    "MECHA_QUEST_BUILD_DIR",
    ROOT.parent / "de-xr/Mecha-Hack-XR/build-mecha-quest"
)).resolve()
IRON_DEPS = Path(os.environ.get(
    "IRON_DEPS",
    ROOT.parent / "de-xr/Iron-Soldier-XR/.deps/src"
)).resolve()
XR64_DIR = Path(os.environ.get(
    "XR64_SOURCE_DIR",
    (ROOT / "engine") if (ROOT / "engine/include/xr64.hpp").is_file()
    else (ROOT.parent / "de-xr/xr-engine")
)).resolve()
OUTPUT = ROOT / "dist/alder-beck-quest-arm64.apk"


def run(*args, **kwargs):
    print("+", " ".join(str(a) for a in args), flush=True)
    subprocess.run([str(a) for a in args], check=True, **kwargs)


def ensure_jdk_on_path():
    if shutil.which("javac") and shutil.which("jar"):
        return
    java_home = Path(os.environ.get("JAVA_HOME", DEFAULT_JDK))
    if not (java_home / "bin/javac").is_file():
        raise FileNotFoundError(f"JDK with javac/jar not found (checked JAVA_HOME={java_home})")
    os.environ["JAVA_HOME"] = str(java_home)
    os.environ["PATH"] = str(java_home / "bin") + os.pathsep + os.environ.get("PATH", "")


def ensure_debug_keystore(ks_path: Path):
    if ks_path.is_file():
        return
    ks_path.parent.mkdir(parents=True, exist_ok=True)
    run(
        "keytool", "-genkeypair", "-v",
        "-keystore", ks_path,
        "-storepass", "android",
        "-keypass", "android",
        "-alias", "androiddebugkey",
        "-keyalg", "RSA", "-keysize", "2048", "-validity", "10000",
        "-dname", "CN=Alder Beck Debug,O=de-xr,C=US",
    )


def stage_assets(game_dir: Path):
    src_assets = ROOT / "assets"
    if not src_assets.is_dir():
        raise FileNotFoundError(f"Missing assets directory: {src_assets}")
    for sub in sorted(src_assets.iterdir()):
        if sub.is_dir():
            shutil.copytree(sub, game_dir / sub.name, dirs_exist_ok=True)
        elif sub.is_file():
            game_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(sub, game_dir / sub.name)
    licenses = game_dir / "licenses"
    licenses.mkdir(parents=True, exist_ok=True)
    for src, dst_name in [
        (IRON_DEPS / "sdl2/LICENSE.txt", "SDL2.txt"),
        (IRON_DEPS / "openxr-android/META-INF/LICENSE", "openxr.txt"),
        (NDK / "NOTICE", "Android-NDK.txt"),
    ]:
        if src.is_file():
            shutil.copy2(src, licenses / dst_name)
    digest = hashlib.sha256()
    for p in sorted(game_dir.rglob("*")):
        if p.is_file():
            digest.update(p.relative_to(game_dir).as_posix().encode() + b"\0" + hashlib.sha256(p.read_bytes()).digest())
    (game_dir / "revision.txt").write_text(digest.hexdigest() + "\n", encoding="utf-8")


def package_apk(tmp: Path, output: Path):
    game_dir = tmp / "assets/game"
    stage_assets(game_dir)

    libs = tmp / "lib/arm64-v8a"
    libs.mkdir(parents=True)
    for src in [
        BUILD / "libvhunt.so",
        MECHA_QUEST_BUILD / "deps/sdl2/libSDL2.so",
        IRON_DEPS / "openxr-android/jni/arm64-v8a/libopenxr_loader.so",
        LLVM / "sysroot/usr/lib/aarch64-linux-android/libc++_shared.so",
    ]:
        if not src.is_file():
            raise FileNotFoundError(f"Missing Quest native library: {src}")
        dst = libs / src.name
        shutil.copy2(src, dst)
        run(LLVM / "bin/llvm-strip", "--strip-unneeded", dst)

    (tmp / "classes").mkdir()
    (tmp / "dex").mkdir()
    sdl_java = IRON_DEPS / "sdl2/android-project/app/src/main/java"
    java_files = sorted(PACKAGE.glob("*.java")) + sorted(sdl_java.rglob("*.java"))
    javac_cmd = [
        "javac", "-source", "8", "-target", "8",
        "-bootclasspath", PLATFORM,
    ]
    lambda_stubs = TOOLS / "core-lambda-stubs.jar"
    if lambda_stubs.is_file():
        javac_cmd += ["-classpath", lambda_stubs]
    javac_cmd += ["-d", tmp / "classes", *java_files]
    run(*javac_cmd)
    run("jar", "cf", tmp / "classes.jar", "-C", tmp / "classes", ".")
    run(TOOLS / "d8", "--min-api", "30", "--lib", PLATFORM, "--output", tmp / "dex", tmp / "classes.jar")

    unsigned = tmp / "unsigned.apk"
    run(TOOLS / "aapt2", "link", "-I", PLATFORM, "--manifest", PACKAGE / "AndroidManifest.xml", "-o", unsigned)
    with zipfile.ZipFile(unsigned, "a", zipfile.ZIP_DEFLATED) as zf:
        zf.write(tmp / "dex/classes.dex", "classes.dex")
        for directory in (tmp / "assets", tmp / "lib"):
            for p in sorted(directory.rglob("*")):
                if p.is_file():
                    zf.write(p, p.relative_to(tmp).as_posix())

    aligned = tmp / "alder-beck.apk"
    run(TOOLS / "zipalign", "-P", "16", "-f", "4", unsigned, aligned)

    store = os.environ.get("ALDER_BECK_KEYSTORE")
    pw_file = os.environ.get("ALDER_BECK_KEYSTORE_PASSWORD_FILE")
    if bool(store) != bool(pw_file):
        raise ValueError("Set both ALDER_BECK_KEYSTORE and ALDER_BECK_KEYSTORE_PASSWORD_FILE for custom signing")
    ks = Path(store) if store else (Path.home() / ".android/debug.keystore")
    if not store:
        ensure_debug_keystore(ks)
    run(
        TOOLS / "apksigner", "sign",
        "--ks", ks,
        "--ks-pass", f"file:{pw_file}" if store else "pass:android",
        "--v4-signing-enabled", "false",
        aligned,
    )
    run(TOOLS / "apksigner", "verify", "--verbose", aligned)
    run(TOOLS / "zipalign", "-c", "-P", "16", "4", aligned)
    output.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(aligned, output)
    os.chmod(output, 0o644)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT, help="Output APK path")
    parser.add_argument("--jobs", type=int, default=6, help="Parallel ninja jobs")
    args = parser.parse_args()

    ensure_jdk_on_path()
    run(
        "cmake", "-S", PACKAGE, "-B", BUILD, "-G", "Ninja",
        "-DCMAKE_BUILD_TYPE=Release",
        f"-DCMAKE_TOOLCHAIN_FILE={NDK / 'build/cmake/android.toolchain.cmake'}",
        "-DANDROID_ABI=arm64-v8a",
        "-DANDROID_PLATFORM=android-30",
        "-DANDROID_STL=c++_shared",
        f"-DXR64_SOURCE_DIR={XR64_DIR}",
        f"-DMECHA_QUEST_BUILD_DIR={MECHA_QUEST_BUILD}",
        f"-DIRON_DEPS={IRON_DEPS}",
    )
    run("cmake", "--build", BUILD, "--parallel", str(args.jobs))
    with tempfile.TemporaryDirectory(dir=BUILD) as tmp_dir:
        package_apk(Path(tmp_dir), args.output)
    run(TOOLS / "aapt2", "dump", "badging", args.output)
    print(f"Built Quest APK: {args.output} ({args.output.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
