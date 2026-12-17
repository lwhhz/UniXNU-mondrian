#!/usr/bin/env python3
"""Produce build/native-legacy-display/libNativeLegacyDisplay.late.a for the tree.

Called by board.toml [kernel].archives as `build-k60-legacy-display-archive.py --tree .`:

  1. stage the GopFramebuffer component under drivers/ if it is missing;
  2. generate OriginalLegacyFramebufferABI.h with the native 24A446 iPhone17,2 fixture;
  3. compile NativeLegacyDisplay.cpp with scripts/build-k60-driver.sh;
  4. strip __mod_init_func from NativeLegacyDisplay.o and globalize its static ctor
     so LegacyDisplayProbe invokes it AFTER IOMobileGraphicsFamily loads;
  5. compile LegacyDisplayProbe.cpp, original-bindings.S, original-addresses.S, and
     minimal GPU-trace/Adreno-fence stubs;
  6. pack libNativeLegacyDisplay.late.a and write build-report.json.
"""
import argparse
import json
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

STAGE0_TRACE_STUBS = """/* Stage-0 links the display component without the GPU addon / SM8550 DPU. */
typedef unsigned int u32;
typedef unsigned long long u64;
int native_gpu_trace_enabled(void) { return 0; }
void native_gpu_trace_record(u32 e, u32 p, const u64 *v, u32 c)
{ (void)e; (void)p; (void)v; (void)c; }
u32 native_gpu_trace_snapshot(void *o, u32 b)
{ (void)o; (void)b; return 0; }
int native_adreno_fences(u32 *s, u32 *r)
{ (void)s; (void)r; return 0; }
int native_adreno_fences_detail(u32 *a, u32 *b, u32 *c)
{ (void)a; (void)b; (void)c; return 0; }
unsigned long long native_ufs_dpu_map(void) { return 0; }
unsigned long long native_ufs_dpu_state(void) { return 0; }
"""

REFERENCE = Path("/opt/k60/project/repos/UniXNU/drivers/GopFramebuffer")


def run(cmd, **kw):
    print("+", " ".join(str(c) for c in cmd))
    subprocess.run([str(c) for c in cmd], check=True, **kw)


def compile_kernel_cpp(tree: Path, src: Path, obj: Path, env: dict):
    """Compile a C++ kernel driver file using the exact XNU IOKit compile record."""
    rec_path = tree / os.environ.get(
        "UNIXNU_DRIVER_RECORD",
        "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOCommandGate.cpo.json",
    )
    rec = json.loads(rec_path.read_text().strip().rstrip(","))
    cmd = list(rec.get("arguments") or shlex.split(rec["command"]))
    out_cmd = []
    skip_next = False
    for idx, tok in enumerate(cmd):
        if skip_next:
            skip_next = False
            continue
        if idx == 0:
            out_cmd.append("clang++")
            out_cmd.extend(["-target", "arm64e-apple-ios27.0"])
            continue
        if tok in ("-o", "-MF", "-MT", "-MQ", "-c"):
            if tok != "-c":
                skip_next = True
            continue
        if tok.endswith((".cpp", ".c", ".m", ".mm", ".s", ".S")):
            continue
        if tok in ("-MD", "-MMD", "-MP", "-Werror"):
            continue
        out_cmd.append(tok)
    out_cmd.extend(["-Wno-unused-parameter", "-Wno-missing-designated-field-initializers",
                    "-c", str(src), "-o", str(obj)])
    run(out_cmd, cwd=rec["directory"], env=env)


def defer_mod_init(obj_path: Path) -> None:
    """Move __mod_init_func into __DATA,__k60_disp_init so the probe can call
    the constructors inside OSMetaClass::preModLoad/postModLoad."""
    import struct

    raw_obj = bytearray(obj_path.read_bytes())
    magic, _, _, _, ncmds, _ = struct.unpack_from("<6I", raw_obj, 0)
    if magic != 0xfeedfacf:
        raise SystemExit(f"Unexpected Mach-O magic {hex(magic)} in {obj_path}")
    off = 32
    renamed = 0
    for _ in range(ncmds):
        cmd, cmdsz = struct.unpack_from("<II", raw_obj, off)
        if cmd == 0x19:  # LC_SEGMENT_64
            nsects = struct.unpack_from("<I", raw_obj, off + 64)[0]
            soff = off + 72
            for _ in range(nsects):
                secname = bytes(raw_obj[soff:soff + 16]).split(b"\x00", 1)[0]
                if secname == b"__mod_init_func":
                    raw_obj[soff:soff + 16] = b"__k60_disp_init\x00"
                    raw_obj[soff + 16:soff + 32] = b"__DATA\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"
                    struct.pack_into("<I", raw_obj, soff + 64, 0)  # S_REGULAR
                    renamed += 1
                soff += 80
        off += cmdsz
    if renamed != 1:
        raise SystemExit(f"Expected 1 __mod_init_func section in {obj_path.name}, found {renamed}")
    obj_path.write_bytes(raw_obj)
    print(f"+ deferred __mod_init_func -> __DATA,__k60_disp_init in {obj_path.name}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tree", default=".")
    ap.add_argument("--gpu-probe", action="store_true")
    ap.add_argument("--gpu-probe-stage", choices=("gmu", "cp"), default="gmu")
    args = ap.parse_args()
    tree = Path(args.tree).resolve()
    scripts = tree / "scripts"
    out = tree / "build/native-legacy-display"
    out.mkdir(parents=True, exist_ok=True)

    # Clean stale objects so old stubs cannot linger
    for stale in out.glob("*.o"):
        stale.unlink()

    component = tree / "drivers/GopFramebuffer"
    if not component.is_dir():
        if not REFERENCE.is_dir():
            raise SystemExit(f"GopFramebuffer component missing and no reference at {REFERENCE}")
        shutil.copytree(REFERENCE, component)

    # 24A446 IOMobileFramebufferLegacy::swap_submit gates enqueueing on [this+7180] (requested != 0);
    # with {1,0,0,1,1,{}} (skipRequested=1), requested stays 0 and every swap returns success without
    # calling validateSwap()/kickSwapQueue(). Patch announcePoweredByFirmware() to {0,1,0,1,1,{}}.
    nld_src = component / "NativeLegacyDisplay.cpp"
    nld_txt = nld_src.read_text(encoding="utf-8")
    old_req = "OriginalLegacyStateRequest request={1,0,0,1,1,{}};"
    new_req = "OriginalLegacyStateRequest request={0,1,0,1,1,{}};"
    if old_req in nld_txt:
        nld_src.write_text(nld_txt.replace(old_req, new_req, 1), encoding="utf-8")
        print("+ patched announcePoweredByFirmware() request={0,1,0,1,1,{}} in NativeLegacyDisplay.cpp")
    elif new_req not in nld_txt:
        raise SystemExit(f"Unexpected announcePoweredByFirmware() body in {nld_src}")

    # The firmware framebuffer is reserved RAM. K60 chooses its mapping policy
    # in the board probe so the baseline remains selectable by boot argument.
    nld_txt = nld_src.read_text(encoding="utf-8")
    old_mapping = "provider->mapDeviceMemoryWithIndex(0,kIOMapInhibitCache)"
    new_mapping = "provider->mapDeviceMemoryWithIndex(0,native_legacy_scanout_cache_mode())"
    declaration = 'extern "C" IOOptionBits native_legacy_scanout_cache_mode(void);\n'
    if old_mapping in nld_txt:
        if nld_txt.count(old_mapping) != 1:
            raise SystemExit("Expected exactly one GOP framebuffer mapping")
        nld_txt = nld_txt.replace(old_mapping, new_mapping)
        hook = 'extern "C" void native_legacy_copy_timing_observed(uint64_t ticks,uint64_t bytes);'
        if nld_txt.count(hook) != 1:
            raise SystemExit("GOP display observation interface changed")
        nld_txt = nld_txt.replace(hook, hook + "\n" + declaration)
        nld_src.write_text(nld_txt, encoding="utf-8")
    elif new_mapping not in nld_txt or declaration not in nld_txt:
        raise SystemExit("Unexpected GOP framebuffer mapping policy")

    env = {**os.environ, "UNIXNU_XNU_ARCH": "arm64e", "UNIXNU_IOS_VERSION": "27.0",
           "PYTHONPATH": str(scripts)}
    run([sys.executable, scripts / "gen-legacy-display-abi.py"], env=env)
    run([scripts / "build-k60-driver.sh", tree, "NativeLegacyDisplay"], env=env)

    archive = out / "libNativeLegacyDisplay.a"
    if not archive.is_file():
        raise SystemExit("the driver build produced no archive")

    component_obj = out / "NativeLegacyDisplay.o"
    if not component_obj.is_file():
        raise SystemExit("NativeLegacyDisplay.o missing after build")

    # Defer NativeLegacyDisplay's static C++ constructor out of __mod_init_func into
    # __DATA,__k60_disp_init (S_REGULAR) so LegacyDisplayProbe invokes it AFTER
    # com.apple.iokit.IOMobileGraphicsFamily has loaded and initialized its gMetaClass.
    defer_mod_init(component_obj)

    abi = tree / "kits/mondrian/display-abi"
    for name in ("original-bindings", "original-addresses"):
        source = abi / (name + ".S")
        if not source.is_file():
            raise SystemExit(f"Missing required display ABI assembly: {source}")
        obj = out / (name + ".o")
        run(["clang", "-target", "arm64e-apple-ios27.0", "-c", str(source), "-o", str(obj)], env=env)

    probe_src = abi / "LegacyDisplayProbe.cpp"
    if not probe_src.is_file():
        raise SystemExit(f"Missing required display probe: {probe_src}")
    compile_kernel_cpp(tree, probe_src, out / "LegacyDisplayProbe.o", env)

    stub_src = abi / "K60AppleBacklightStub.cpp"
    if not stub_src.is_file():
        raise SystemExit(f"Missing required backlight stub: {stub_src}")
    stub_obj = out / "K60AppleBacklightStub.o"
    compile_kernel_cpp(tree, stub_src, stub_obj, env)
    defer_mod_init(stub_obj)

    dsi_src = abi / "K60DsiBacklight.cpp"
    if not dsi_src.is_file():
        raise SystemExit(f"Missing required DSI backlight transport: {dsi_src}")
    compile_kernel_cpp(tree, dsi_src, out / "K60DsiBacklight.o", env)

    # Check any remaining undefined _native_legacy_* symbols (e.g. optional IOAV/hotplug hooks)
    nm = subprocess.run(["llvm-nm", "-u", str(component_obj)],
                        capture_output=True, text=True, check=True).stdout
    hooks = sorted({line.split()[-1].lstrip("_") for line in nm.splitlines()
                    if "_native_legacy_" in line})
    defined = set()
    for obj in sorted(out.glob("*.o")):
        got = subprocess.run(["llvm-nm", "--defined-only", str(obj)],
                             capture_output=True, text=True, check=True).stdout
        defined |= {line.split()[-1].lstrip("_") for line in got.splitlines() if line.strip()}
    missing_hooks = [h for h in hooks if h not in defined]
    if missing_hooks:
        print("Generating fallback stubs for optional display hooks:", missing_hooks)

    stub = out / "display-no-gpu-trace.c"
    body = [STAGE0_TRACE_STUBS, "typedef unsigned long long u64;"]
    for hook in missing_hooks:
        body.append(f"u64 {hook}(void) {{ return 0; }}")
    stub.write_text("\n".join(body) + "\n", encoding="utf-8")
    run(["clang", "-target", "arm64e-apple-ios27.0", "-c", str(stub),
         "-o", str(out / "display-no-gpu-trace.o")], env=env)

    if archive.exists():
        archive.unlink()
    run(["llvm-ar", "rcs", str(archive), *[str(o) for o in sorted(out.glob("*.o"))]], env=env)
    if args.gpu_probe:
        run([sys.executable, scripts / "build-k60-gpu-probe.py", "--tree", tree,
             "--stage", args.gpu_probe_stage], env=env)
        probe_dir = "k60-gpu-probe-cp" if args.gpu_probe_stage == "cp" else "k60-gpu-probe"
        probe_objects = sorted((tree / "build" / probe_dir).glob("*.o"))
        if not probe_objects:
            raise SystemExit("GPU probe produced no objects")
        run(["llvm-ar", "rcs", str(archive), *map(str, probe_objects)], env=env)
    shutil.copyfile(archive, out / "libNativeLegacyDisplay.late.a")
    run([sys.executable, scripts / "write-display-report.py", tree], env=env)


if __name__ == "__main__":
    main()
