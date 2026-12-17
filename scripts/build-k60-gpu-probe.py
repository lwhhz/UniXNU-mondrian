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

CP_C_SOURCES = ["PongAdrenoZap", "submit/AdrenoPM4"]
CP_CPP_SOURCES = ["PongAdrenoCp"] + ["submit/" + name for name in (
    "NativeAdrenoRing", "NativeAdrenoCpInit", "NativeAdrenoTimer", "NativeAdrenoIrq",
    "NativeAdrenoPwrup", "NativeAdrenoMemory", "NativeAdrenoSmmuMemory",
    "NativeAdrenoSmmuContext", "NativeAdrenoVm", "NativeAdrenoSubmit",
)]

PROBE = r"""// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#if defined(K60_GPU_CP_PROBE)
#include "PongAdrenoCp.h"
#include "PongAdrenoZap.h"
#include "submit/AdrenoPM4.h"
extern "C" {
extern uint64_t gPhysBase, gPhysSize;
unsigned int pong_adreno_zap_reserved;
volatile uint32_t native_adreno_wc_enabled = 1;
volatile uint32_t native_adreno_method_stats[20][4];
}
#endif
extern "C" void pong_adreno_start_optional(void);
static void gpu_probe_worker(void *, wait_result_t) {
    // Touch initializes at +8 seconds and shares the same RPMh mutex.
    IOSleep(30000);
#if defined(K60_GPU_CP_PROBE)
    const uint64_t end = uint64_t(PongZapReservedPhysical) + PongZapReservedBytes;
    if (gPhysSize && gPhysBase <= UINT64_MAX - gPhysSize &&
        (end <= gPhysBase || gPhysBase + gPhysSize <= PongZapReservedPhysical))
        pong_adreno_zap_reserved = 1;
    printf("K60-GPU: CP probe ZAP reserved=%u RAM=0x%llx+0x%llx\n",
           pong_adreno_zap_reserved, gPhysBase, gPhysSize);
#else
    printf("K60-GPU: GMU-only probe, iOS27 source ABI, no accelerator publication\n");
#endif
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

#if defined(K60_GPU_CP_PROBE)
bool k60_gpu_validate_cp(PongCpBackend *backend) {
    if (!backend || !backend->healthy || !backend->healthy()) return false;
    // Retain the allocation on any uncertain completion or mapping failure.
    NativeAdrenoMemory *memory = new NativeAdrenoMemory;
    if (!memory) return false;
    uint64_t address = 0, handle = 0;
    IOReturn status = memory->allocate(4096, backend->output_bits, true, 4096);
    if (!status) status = memory->makeWriteCombined();
    if (!status) status = backend->vm->findAddress(0, 4096, 4096, &address);
    if (!status) status = backend->vm->map(memory, 0, address, 3, 0, 2, &handle);
    if (status) {
        memory->quarantine();
        printf("K60-GPU: CP test allocation/map failed rc=0x%x\n", (unsigned)status);
        return false;
    }
    volatile uint32_t *word = static_cast<volatile uint32_t *>(memory->mapping());
    uint32_t last_fence = 0;
    for (unsigned iteration = 0; iteration < 8; ++iteration) {
        const uint32_t expected = 0x73000000u | iteration;
        *word = 0;
        status = memory->publishForDevice(0, 4096, true);
        uint32_t commands[4] = {0, uint32_t(address), uint32_t(address >> 32), expected};
        uint32_t observed = 0;
        if (!status && AdrenoPM4Type7(0x3d, 3, commands) != AdrenoPM4Success)
            status = kIOReturnBadArgument;
        if (!status) status = backend->ring->submit(commands, 4, &last_fence);
        if (!status && backend->ring->wait(last_fence, &backend->clock, 500000, &observed) != NativeAdrenoRingFenceComplete)
            status = kIOReturnTimeout;
        if (!status) status = memory->acquireDeviceWrites(0, 4096);
        if (!status && (!backend->healthy() || *word != expected)) status = kIOReturnIOError;
        printf("K60-GPU: CP writeback n=%u rc=0x%x expected=0x%x actual=0x%x fence=%u observed=%u\n",
               iteration, (unsigned)status, expected, *word, last_fence, observed);
        if (status) {
            memory->quarantine();
            return false;
        }
    }
    status = backend->vm->unmap(handle);
    if (!status) status = memory->release();
    if (status) {
        memory->quarantine();
        printf("K60-GPU: CP test cleanup failed rc=0x%x\n", (unsigned)status);
        return false;
    }
    delete memory;
    printf("K60-GPU: CP writeback/fence PASS count=8 last_fence=%u; rendering and Metal untested\n", last_fence);
    return true;
}
#endif
"""

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, required=True)
    parser.add_argument("--stage", choices=("gmu", "cp"), default="gmu")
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
    out = tree / ("build/k60-gpu-probe-cp" if args.stage == "cp" else "build/k60-gpu-probe")
    out.mkdir(parents=True, exist_ok=True)
    (out / "libK60GpuProbe.a").unlink(missing_ok=True)
    for obj in out.glob("*.o"):
        obj.unlink()
    spec = importlib.util.spec_from_file_location("k60_input_builder", tree / "scripts/build-k60-input-archive.py")
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    record = "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOCommandGate.cpo.json"
    extra = ["-I", str(source), "-I", str(source / "ArmSmmu4K"),
             "-I", str(source / "submit"), "-DK60_GPU_HW_ONLY=1",
             "-DK60_GPU_CP_PROBE=1" if args.stage == "cp" else "-DK60_GPU_GMU_ONLY=1",
             "-Wno-unused-function", "-Wno-deprecated-declarations"]
    env = dict(os.environ)
    inputs = {}
    for name in C_SOURCES + (CP_C_SOURCES if args.stage == "cp" else []):
        src = source / (name + ".c")
        helper.compile_record(tree, src, out / (Path(name).name + ".o"),
                              record, env, extra, c_mode=True)
        inputs[str(src)] = hashlib.sha256(src.read_bytes()).hexdigest()
    for name in ["PongAdrenoPlatform", "submit/NativeAdrenoCpu"] + (CP_CPP_SOURCES if args.stage == "cp" else []):
        src = source / (name + ".cpp")
        helper.compile_record(tree, src, out / (Path(name).name + ".o"), record, env, extra)
        inputs[str(src)] = hashlib.sha256(src.read_bytes()).hexdigest()
    if args.check_only:
        print("K60 GPU source-ABI compilation passed; firmware and hardware untested")
        return
    blobs = [("PongAdrenoGmuFirmware", "gmu_gen70000.bin")]
    if args.stage == "cp":
        blobs += [("PongAdrenoSqeFirmware", "a730_sqe.fw"),
                  ("PongAdrenoZapMdt", "a730_zap.mdt"),
                  ("PongAdrenoZapCode", "a730_zap.b01"),
                  ("PongAdrenoZapSignature", "a730_zap.b02")]
    generated = out / "PongAdrenoFirmware.generated.c"
    embedded = ["#include <stddef.h>\n#include <stdint.h>\n"]
    firmware_report = {}
    for symbol, name in blobs:
        data = (args.firmware / name).read_bytes()
        if not data:
            raise SystemExit("Empty firmware: " + name)
        embedded.append("const uint8_t " + symbol + "[] = {" +
                        ",".join(str(value) for value in data) + "};\n")
        embedded.append("const size_t " + symbol + "Bytes = sizeof(" + symbol + ");\n")
        firmware_report[name] = {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
    generated.write_text("".join(embedded))
    helper.compile_record(tree, generated, out / "PongAdrenoFirmware.o", record, env, extra, c_mode=True)
    probe = out / "K60GpuProbe.cpp"
    probe.write_text(PROBE)
    helper.compile_record(tree, probe, out / "K60GpuProbe.o", record, env, extra)
    objects = sorted(out.glob("*.o"))
    archive = out / "libK60GpuProbe.a"
    archive.unlink(missing_ok=True)
    subprocess.run(["llvm-ar", "rcs", str(archive), *map(str, objects)], check=True)
    report = {
        "mode": args.stage, "target": "arm64e-apple-ios27",
        "firmware_directory": str(args.firmware),
        "firmware": firmware_report,
        "source_sha256": inputs,
        "archive_sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
        "objects": [str(obj) for obj in objects],
        "hardware_validated": False,
    }
    (out / "build-report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(archive)

if __name__ == "__main__":
    main()
