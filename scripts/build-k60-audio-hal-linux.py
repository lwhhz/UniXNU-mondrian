#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Build and ad-hoc sign ShengAudio.driver (arm64e-apple-ios27.0) on Linux/WSL.
import hashlib
import json
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path("/opt/k60/project/repos/UniXNU-mondrian")
HDRS = pathlib.Path("/opt/k60/project/tmp/macos-coreaudio-headers")
SDK = pathlib.Path("/opt/k60/sdk/iPhoneOS16.5.sdk")
STUBS = pathlib.Path("/opt/k60/sdk/arm64e-stubs")
CC = pathlib.Path("/opt/k60/build/turnip-ios27/clang-arm64e")
LD = pathlib.Path("/opt/k60/toolchain/CommandLineTools/usr/bin/ld")
SIGNER = ROOT / "scripts/adhoc-sign-macho.py"
OUT = pathlib.Path("/opt/k60/build/audio-ios27")

TC_IN = pathlib.Path("/opt/k60/project/build/u0-runtime/24A446-trustcache-nmv2m.bundle")
TC_OUT = pathlib.Path("/opt/k60/project/build/u0-runtime/24A446-trustcache-nmv2n.bundle")

def main():
    OUT.mkdir(parents=True, exist_ok=True)
    bundle = OUT / "ShengAudio.driver"
    shutil.rmtree(bundle, ignore_errors=True)
    bundle.mkdir(parents=True)

    obj = OUT / "ShengAudioPlugIn.o"
    exe = bundle / "ShengAudio"

    with tempfile.TemporaryDirectory() as tmp:
        ca = pathlib.Path(tmp) / "CoreAudio"
        ca.mkdir()
        for name in ("AudioServerPlugIn.h", "AudioHardwareBase.h", "AudioHardware.h"):
            (ca / name).symlink_to(HDRS / name)
        subprocess.run([
            str(CC), "-target", "arm64e-apple-ios27.0",
            "-isysroot", str(SDK),
            "-I", tmp,
            "-I", str(ROOT / "package"),
            "-DkAudioObjectPropertyElementMain=0",
            "-O2", "-g0",
            "-Wall", "-Wextra", "-Wno-deprecated-declarations",
            "-fvisibility=hidden",
            "-c", str(ROOT / "package/audio-abi/hal/ShengAudioPlugIn.c"),
            "-o", str(obj),
        ], check=True)

    subprocess.run([
        str(LD),
        "-arch", "arm64e",
        "-platform_version", "ios", "27.0", "27.0",
        "-bundle",
        "-L" + str(STUBS / "usr/lib"),
        "-F" + str(STUBS / "System/Library/Frameworks"),
        "-F" + str(SDK / "System/Library/Frameworks"),
        str(obj),
        "-framework", "CoreFoundation",
        "-framework", "IOKit",
        "-lSystem",
        "-o", str(exe),
    ], check=True)

    shutil.copy2(ROOT / "package/audio-abi/hal/Info.plist", bundle / "Info.plist")

    res = subprocess.run([
        sys.executable, str(SIGNER),
        str(exe), "--ident", "org.unixnu.sheng.audio",
    ], capture_output=True, text=True, check=True)
    out_txt = res.stdout + res.stderr
    print(out_txt.strip())
    m = re.search(r"([0-9a-f]{40})", out_txt)
    if not m:
        raise SystemExit(f"Could not parse CDHash from signer output: {out_txt!r}")
    cdhash = m.group(1)

    meta = {
        "cdhash": cdhash,
        "exe_bytes": exe.stat().st_size,
        "exe_sha256": hashlib.sha256(exe.read_bytes()).hexdigest(),
        "plist_bytes": (bundle / "Info.plist").stat().st_size,
        "plist_sha256": hashlib.sha256((bundle / "Info.plist").read_bytes()).hexdigest(),
    }
    (OUT / "cdhashes.json").write_text(json.dumps(meta, indent=2) + "\n")

    subprocess.run([
        sys.executable,
        "/opt/k60/project/repos/UniXNU/scripts/trust-append-module.py",
        str(TC_IN), str(TC_OUT), cdhash,
    ], check=True)
    print(f"BUILT {bundle} CDHash={cdhash}")
    print(f"TRUSTCACHE {TC_OUT} sha256={hashlib.sha256(TC_OUT.read_bytes()).hexdigest()}")

if __name__ == "__main__":
    main()
