#!/usr/bin/env python3
"""Build the A730 GMU-only probe against the current iOS 27 compile records."""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess

C_SOURCES = [
    "AdrenoFirmware", "PongAdrenoHfi", "PongAdrenoGmu", "PongAdrenoSmmu",
    "PongAdrenoPower", "PongAdrenoClocks",
] + ["ArmSmmu4K/" + name for name in (
    "ArmSmmu4K", "ArmSmmu4KContext", "ArmSmmu4KProgram", "ArmSmmu4KStreams",
    "ArmSmmu4KAudit", "ArmSmmu4KLive", "ArmSmmu4KTableMemory",
)]

PROBE = r"""// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
extern "C" void pong_adreno_start_optional(void);
static void gpu_probe_worker(void *, wait_result_t) {
    // Touch initializes at +8 seconds and shares the same RPMh mutex.
    IOSleep(30000);
    printf("K60-GPU: GMU-only probe, iOS27 source ABI, no accelerator publication\n");
    pong_adreno_start_optional();
    thread_terminate(current_thread());
    thread_block(THREAD_CONTINUE_NULL);
}
extern "C" void k60_gpu_probe_start(void) {
    unsigned requested = 0;
    if (!PE_parse_boot_argn("pong_adreno_start", &requested, sizeof(requested)) || requested != 1) return;
    static unsigned started;
    if (__atomic_exchange_n(&started, 1, __ATOMIC_ACQ_REL)) return;
    thread_t thread = THREAD_NULL;
    kern_return_t result = kernel_thread_start(gpu_probe_worker, nullptr, &thread);
    if (result == KERN_SUCCESS) thread_deallocate(thread);
    else printf("K60-GPU: thread start failed rc=%u\n", (unsigned)result);
}
"""

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, required=True)
    parser.add_argument("--check-only", action="store_true",
                        help="compile hardware sources without firmware or a linkable archive")
    parser.add_argument("--source", type=Path,
                        default=Path("/opt/k60/project/repos/UniXNU-mondrian"))
    parser.add_argument("--firmware", type=Path,
                        default=Path(os.environ.get("K60_GPU_FIRMWARE_DIR",
                                                    "/opt/k60/project/build/firmware/k60-gpu")))
    args = parser.parse_args()
    tree = args.tree.resolve()
    source = args.source.resolve() / "drivers/PongAdreno"
    firmware = args.firmware / "gmu_gen70000.bin"
    out = tree / "build/k60-gpu-probe"
    out.mkdir(parents=True, exist_ok=True)
    (out / "libK60GpuProbe.a").unlink(missing_ok=True)
    for obj in out.glob("*.o"):
        obj.unlink()
    spec = importlib.util.spec_from_file_location("k60_input_builder", tree / "scripts/build-k60-input-archive.py")
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    record = "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOCommandGate.cpo.json"
    extra = ["-I", str(source), "-I", str(source / "ArmSmmu4K"),
             "-I", str(source / "submit"), "-DK60_GPU_GMU_ONLY=1",
             "-Wno-unused-function", "-Wno-deprecated-declarations"]
    env = dict(os.environ)
    inputs = {}
    for name in C_SOURCES:
        src = source / (name + ".c")
        helper.compile_record(tree, src, out / (Path(name).name + ".o"),
                              record, env, extra, c_mode=True)
        inputs[str(src)] = hashlib.sha256(src.read_bytes()).hexdigest()
    for name in ("PongAdrenoPlatform", "submit/NativeAdrenoCpu"):
        src = source / (name + ".cpp")
        helper.compile_record(tree, src, out / (Path(name).name + ".o"), record, env, extra)
        inputs[str(src)] = hashlib.sha256(src.read_bytes()).hexdigest()
    if args.check_only:
        print("K60 GPU source-ABI compilation passed; firmware and hardware untested")
        return
    data = firmware.read_bytes()
    if not data:
        raise SystemExit("Empty GMU firmware")
    generated = out / "PongAdrenoFirmware.generated.c"
    generated.write_text(
        "#include <stddef.h>\n#include <stdint.h>\n"
        "const uint8_t PongAdrenoGmuFirmware[] = {" +
        ",".join(str(value) for value in data) +
        "};\nconst size_t PongAdrenoGmuFirmwareBytes = sizeof(PongAdrenoGmuFirmware);\n")
    helper.compile_record(tree, generated, out / "PongAdrenoFirmware.o", record, env, extra, c_mode=True)
    probe = out / "K60GpuProbe.cpp"
    probe.write_text(PROBE)
    helper.compile_record(tree, probe, out / "K60GpuProbe.o", record, env)
    objects = sorted(out.glob("*.o"))
    archive = out / "libK60GpuProbe.a"
    archive.unlink(missing_ok=True)
    subprocess.run(["llvm-ar", "rcs", str(archive), *map(str, objects)], check=True)
    report = {
        "mode": "gmu-only", "target": "arm64e-apple-ios27",
        "firmware": {"path": str(firmware), "bytes": len(data),
                     "sha256": hashlib.sha256(data).hexdigest()},
        "source_sha256": inputs,
        "archive_sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
        "objects": [str(obj) for obj in objects],
        "hardware_validated": False,
    }
    (out / "build-report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(archive)

if __name__ == "__main__":
    main()
