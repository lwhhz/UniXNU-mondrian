// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, UniXNU contributors.
// K60 (mondrian / SM8475) iOS 27 Stage-A1 probe & Stage-A2 playback tone test.
//
// Boot-arg `k60_audio_probe`:
//   0 (or unset): completely inert.
//   1: Stage-A1 probe (SMMU scan, SE15/AW88261 ID reads, GLINK adsp_apps SPF ready).
//   2: Stage-A1 + Stage-A2 (SID 0x1801 stage-1 SMMU 64 KiB DMA at IOVA 0x10000000,
//      GPIO121..124 tert_tdm active mux, AudioReach speaker+playback graph over
//      TERTIARY I2S SD1, dual AW88261 power-up/unmute, 750 Hz test tone).
//
// Optional Stage-A2 tuning boot-args:
//   k60_audio_tone_ms (default 2500)
//   k60_audio_atten   (default 18 dB)
//   k60_audio_i2s_idx (default 2 = TERTIARY)
//   k60_audio_sd      (default 2 = SD1 / GPIO124)
//   k60_audio_spksw   (default 0; 1 drives GPIO52 high)
//
// Threading invariant: NEVER calls k60_glink_poll_shared() from this worker.
// K60Battery's single workloop owns all transport.poll() calls so its battmgr
// state machine and requestTimer stay race-free.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSSharedPtr.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
extern "C" {
#include "GeniI2c.h"
#include "ShengGpr.h"
#include "K60AudioReach.h"
#include "../../drivers/PongAdreno/ArmSmmu4K/ArmSmmu4KProgram.h"
bool pong_smmu_lease_lock(void);
void pong_smmu_lease_unlock(void);
}
#include "ShengAudioAbi.h"
#include "K60PmicGlink.h"
#include "../../drivers/NativeUfs/SmmuTakeover.h"

extern "C" void sheng_audio_service_start(void);
extern "C" { extern volatile int32_t native_audio_service[8]; }

namespace {

constexpr uint64_t kGccBase = 0x00100000ULL;
constexpr uint64_t kTlmmBase = 0x0f100000ULL;
constexpr uint64_t kSe15Base = 0x00880000ULL;
constexpr uint64_t kSmmuBase = 0x15000000ULL;
constexpr uint64_t kSmmuSize = 0x100000ULL;

constexpr uint32_t kGccWrap2Vote = 0x62010u;
constexpr uint32_t kGccWrap2Mask = 0x1fu;
constexpr uint32_t kGccWrap2Halts[] = {0x33280u, 0x2e008u, 0x2e004u, 0x3328cu, 0x2e00cu};
constexpr uint32_t kGccWrap2S0Rcg = 0x2e014u;
constexpr uint32_t kCbcrClkOff = (1u << 31);

/* GENI I2C at 400 kHz from 19.2 MHz (i2c-qcom-geni.c) */
constexpr uint32_t kClkCfg400k = (2u << 4) | 1u;
constexpr uint32_t kSclCounters400k = (5u << 20) | (11u << 10) | 22u;

constexpr uint32_t kGprPort = 0x2001u;
constexpr uint32_t kGprIntentSize = 512u;
constexpr uint32_t kGprIntentCount = 20u;
constexpr uint32_t kRingSize = 16u;
constexpr uint32_t kMsgCap = 128u;

/* Audio SMMU & DMA (live_k60.dts: qcom,msm-audio-ion) */
constexpr uint16_t kAudioSid = 0x1801u;
constexpr uint64_t kAudioIova = 0x10000000ULL;
constexpr uint32_t kAudioBufferBytes = 64u * 1024u;
constexpr uint32_t kTableBytes = 64u * 1024u;
constexpr uint32_t kRate = 48000u;
constexpr uint32_t kChannels = 2u;
constexpr uint32_t kPeriodFrames = 480u; /* 10 ms */
constexpr uint32_t kPeriodBytes = kPeriodFrames * kChannels * 2u; /* 1920 B */
constexpr uint32_t kSlotStride = 2048u;
constexpr uint32_t kSlots = 8u;
constexpr uint32_t kInFlightMax = 4u;

/* AW88261 registers & bitfields (sound/soc/codecs/aw88261.h) */
constexpr uint8_t kAwRegId = 0x00u;
constexpr uint8_t kAwRegSysst = 0x01u;
constexpr uint8_t kAwRegSysint = 0x02u;
constexpr uint8_t kAwRegSysctrl = 0x04u;
constexpr uint8_t kAwRegSysctrl2 = 0x05u;
constexpr uint8_t kAwRegI2sCtrl1 = 0x06u;
constexpr uint8_t kAwRegI2sCtrl2 = 0x07u;
constexpr uint8_t kAwRegI2sCtrl3 = 0x08u;
constexpr uint8_t kAwRegI2sCfg1 = 0x13u;
constexpr uint8_t kAwRegPllCtrl1 = 0x54u;

constexpr uint16_t kAwPwdnBit = (1u << 0);
constexpr uint16_t kAwAmppdBit = (1u << 1);
constexpr uint16_t kAwBckInvBit = (1u << 4);
constexpr uint16_t kAwHmuteBit = (1u << 8);
constexpr uint16_t kAwUlsHmuteBit = (1u << 14);
constexpr uint16_t kAwPllCheck = (1u << 4) | (1u << 0); /* CLKS | PLLS */
constexpr uint16_t kAwMuteVolReg = (15u << 6); /* DB_TO_REG_VAL(90*8) */

/* 64-sample sine -> 48000 / 64 = 750 Hz */
static const int16_t kSine[64] = {
    0, 3212, 6393, 9512, 12539, 15446, 18204, 20787,
    23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
    32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329,
    23170, 20787, 18204, 15446, 12539, 9512, 6393, 3212,
    0, -3212, -6393, -9512, -12539, -15446, -18204, -20787,
    -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329,
    -23170, -20787, -18204, -15446, -12539, -9512, -6393, -3212,
};

struct Region {
    OSSharedPtr<IOMemoryMap> map;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t pa, size_t len, Region &out, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, len);
    if (!mem) return false;
    out.map = OSSharedPtr<IOMemoryMap>(mem->map(kIOMapAnywhere | cache), OSNoRetain);
    mem->release();
    out.va = out.map ? static_cast<uintptr_t>(out.map->getVirtualAddress()) : 0;
    return out.va != 0;
}

inline uint32_t rd32(uintptr_t base, uint32_t off) {
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

inline void wr32(uintptr_t base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

void cacheClean(const void *p, size_t len) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const size_t line = 4u << ((ctr >> 16) & 15u);
    uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1u);
    uintptr_t end = reinterpret_cast<uintptr_t>(p) + len;
    for (; a < end; a += line) {
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t geniRd(void *ctx, uint32_t reg) { return rd32(reinterpret_cast<uintptr_t>(ctx), reg); }
void geniWr(void *ctx, uint32_t reg, uint32_t val) { wr32(reinterpret_cast<uintptr_t>(ctx), reg, val); }

uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

/* dB attenuation (0..90) -> linear Q15 multiplier approximation (6 dB = /2). */
uint16_t attenDbToQ15(uint32_t db) {
    static const uint16_t kFineQ15[6] = {32767, 29204, 26028, 23197, 20675, 18426};
    if (db >= 90u) return 0u;
    uint32_t coarse = db / 6u;
    uint32_t fine = db % 6u;
    return static_cast<uint16_t>(kFineQ15[fine] >> coarse);
}

static uint32_t gStarted;
static uint8_t gGprIntents[kGprIntentCount * kGprIntentSize];
static volatile uint32_t gGprUp;
static IOLock *gRxLock;
static IOSimpleLock *gRingLock;
static struct { uint32_t len; uint8_t data[kMsgCap]; } gRing[kRingSize];
static uint32_t gRingHead, gRingCount;
static uint32_t gToken;
static uint32_t gMapHandle;
static uint32_t gRxDropped;

/* Retained SMMU + DMA resources for the lifetime of the active context. */
static Region gSmmu;
static OSSharedPtr<IOBufferMemoryDescriptor> gDmaBuf;
static OSSharedPtr<IOBufferMemoryDescriptor> gTableBuf;
static uint8_t *gDmaVa;
static uint64_t gDmaPa;
static uint64_t gDspAddr;
static bool gSmmuReady;

/* Stage-A3 CoreAudio shared-ring state (ShengAudioAbi.h). */
constexpr uint32_t kRingFrames = SHENG_AUDIO_RING_FRAMES;
constexpr uint32_t kLeadFrames = 30u * kPeriodFrames; /* 300 ms */
constexpr uint32_t kKeepMs = 5000u;
constexpr int64_t kDriftLimit = 3 * static_cast<int64_t>(kPeriodFrames);

static OSSharedPtr<IOBufferMemoryDescriptor> gCtlBuf, gOutRingBuf, gInRingBuf;
static ShengAudioControl *gCtl;
static int16_t *gOutRing, *gInRing;
static volatile uint32_t gWant;
static bool gSvcRunning;
static bool gSvcTone;
static uint64_t gSvcNext, gSvcDone, gSvcFirst, gSvcStopAsked;
static uint32_t gSvcInFlight;
static int64_t gBaseLead;
static uint32_t gSvcAttenDb = 6u;
static QcomGlinkChannel *gSvcCh;
static GeniI2c *gSvcPaBus;
static Region *gSvcTlmm;

int smmuRd32(void *, size_t off, uint32_t *out) {
    if ((off & 3u) || off > kSmmuSize - 4u) return -1;
    *out = rd32(gSmmu.va, static_cast<uint32_t>(off));
    return 0;
}
int smmuRd64(void *, size_t off, uint64_t *out) {
    if ((off & 7u) || off > kSmmuSize - 8u) return -1;
    *out = *reinterpret_cast<volatile uint64_t *>(gSmmu.va + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return 0;
}
int smmuWr32(void *, size_t off, uint32_t val) {
    if ((off & 3u) || off > kSmmuSize - 4u) return -1;
    wr32(gSmmu.va, static_cast<uint32_t>(off), val);
    return 0;
}
int smmuWr64(void *, size_t off, uint64_t val) {
    if ((off & 7u) || off > kSmmuSize - 8u) return -1;
    *reinterpret_cast<volatile uint64_t *>(gSmmu.va + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}
int smmuBarrier(void *) {
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

void glinkAudioState(void *, QcomGlinkChannel *, int up) {
    __atomic_store_n(&gGprUp, up ? 1u : 0u, __ATOMIC_RELEASE);
    if (gRxLock) IOLockWakeup(gRxLock, &gRingCount, false);
    IOLog("K60-AUDIO: glink adsp_apps state=%d\n", up);
}

void glinkAudioReceive(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
    if (!gRingLock || !data || !len) return;
    IOSimpleLockLock(gRingLock);
    if (gRingCount < kRingSize) {
        auto &slot = gRing[(gRingHead + gRingCount) % kRingSize];
        slot.len = len < kMsgCap ? len : kMsgCap;
        memcpy(slot.data, data, slot.len);
        gRingCount++;
    } else {
        gRxDropped++;
    }
    IOSimpleLockUnlock(gRingLock);
    if (gRxLock) IOLockWakeup(gRxLock, &gRingCount, false);
}

bool ensureLocks() {
    if (!gRxLock) gRxLock = IOLockAlloc();
    if (!gRingLock) gRingLock = IOSimpleLockAlloc();
    return gRxLock != nullptr && gRingLock != nullptr;
}

bool nextAnswer(ArAnswer &a, uint32_t ms) {
    const uint64_t end = nowMs() + ms;
    for (;;) {
        uint8_t data[kMsgCap];
        uint32_t len = 0;
        IOSimpleLockLock(gRingLock);
        if (gRingCount) {
            auto &slot = gRing[gRingHead];
            len = slot.len;
            memcpy(data, slot.data, len);
            gRingHead = (gRingHead + 1u) % kRingSize;
            gRingCount--;
        }
        IOSimpleLockUnlock(gRingLock);
        if (len) {
            int k = ar_parse(data, len, &a);
            if (k == ArBad) continue;
            return true;
        }
        const uint64_t now = nowMs();
        if (now >= end) return false;
        uint64_t deadline = 0;
        clock_interval_to_deadline(static_cast<uint32_t>(end - now), kMillisecondScale, &deadline);
        IOLockLock(gRxLock);
        if (!gRingCount) IOLockSleepDeadline(gRxLock, &gRingCount, deadline, THREAD_UNINT);
        IOLockUnlock(gRxLock);
    }
}

bool gprSend(QcomGlinkChannel *ch, const uint8_t *pkt, uint32_t len, uint32_t timeoutMs = 2000u) {
    if (!ch || !pkt || !len) return false;
    uint64_t end = nowMs() + timeoutMs;
    while (nowMs() < end) {
        int rc = k60_glink_send_extra(ch, pkt, len);
        if (rc == QcomGlinkOk) return true;
        if (rc != QcomGlinkAgain) {
            IOLog("K60-AUDIO: glink send failed rc=%d len=%u\n", rc, len);
            return false;
        }
        IOSleep(10);
    }
    IOLog("K60-AUDIO: glink send timed out len=%u\n", len);
    return false;
}

bool gprCommand(QcomGlinkChannel *ch, const char *label, const uint8_t *pkt, uint32_t len, uint32_t expectOp) {
    if (!len || !gprSend(ch, pkt, len)) {
        IOLog("K60-AUDIO: %s send failed (len=%u)\n", label, len);
        return false;
    }
    ArAnswer a = {};
    uint64_t end = nowMs() + 2500u;
    while (nowMs() < end) {
        uint64_t now = nowMs();
        if (now >= end) break;
        if (!nextAnswer(a, static_cast<uint32_t>(end - now))) break;
        if (a.opcode == AR_OP_MEM_MAP_DONE && expectOp == AR_OP_MEM_MAP) {
            gMapHandle = a.handle;
            IOLog("K60-AUDIO: %s OK handle=0x%08x\n", label, a.handle);
            return true;
        }
        if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == expectOp) {
            IOLog("K60-AUDIO: %s status=0x%08x\n", label, a.status);
            return a.status == 0;
        }
        IOLog("K60-AUDIO: %s skipped op=0x%08x res=0x%08x st=0x%08x\n", label, a.opcode, a.result_opcode, a.status);
    }
    IOLog("K60-AUDIO: %s timed out\n", label);
    return false;
}

bool probeSpfReady(QcomGlinkChannel *ch) {
    uint8_t pkt[GPR_HEADER_BYTES];
    for (unsigned attempt = 1; attempt <= 20; ++attempt) {
        const GprPacket q = {
            .dst_domain = GPR_DOMAIN_ADSP,
            .src_domain = GPR_DOMAIN_APPS,
            .src_port = kGprPort,
            .dst_port = GPR_PORT_APM,
            .token = ++gToken,
            .opcode = GPR_OP_APM_GET_SPF_STATE,
        };
        uint32_t plen = gpr_encode(pkt, sizeof(pkt), &q, nullptr, 0);
        if (!gprSend(ch, pkt, plen)) return false;
        ArAnswer a = {};
        uint64_t end = nowMs() + 1000u;
        while (nowMs() < end) {
            uint64_t now = nowMs();
            if (now >= end) break;
            if (!nextAnswer(a, static_cast<uint32_t>(end - now))) break;
            if (a.opcode == GPR_OP_APM_SPF_STATE) {
                IOLog("K60-AUDIO: GPR SPF_STATE attempt=%u status=0x%08x\n", attempt, a.status);
                if (a.status == 1u) return true;
                break;
            }
            if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == GPR_OP_APM_GET_SPF_STATE) {
                IOLog("K60-AUDIO: GPR GET_SPF_STATE basic result status=0x%08x\n", a.status);
                break;
            }
        }
        IOSleep(100);
    }
    IOLog("K60-AUDIO: GPR SPF not ready after 20 attempts\n");
    return false;
}

bool readReg16BE(GeniI2c &g, uint8_t reg, uint16_t &val, uint32_t &errOut) {
    if (geni_i2c_start_read_bytes(&g, &reg, 1, 2) != 0) {
        errOut = 0xdead0001u;
        return false;
    }
    uint64_t deadline = nowMs() + 20;
    for (;;) {
        int r = geni_i2c_poll(&g);
        if (r == GeniDone) {
            uint8_t hi = static_cast<uint8_t>(g.rx & 0xffu);
            uint8_t lo = static_cast<uint8_t>((g.rx >> 8) & 0xffu);
            val = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
            errOut = 0;
            return true;
        }
        if (r == GeniFailed) {
            errOut = g.error_status ? g.error_status : static_cast<uint32_t>(g.error);
            return false;
        }
        if (nowMs() >= deadline) {
            geni_i2c_timeout(&g);
            deadline = nowMs() + 10;
            if (!geni_i2c_busy(&g)) {
                errOut = g.error_status ? g.error_status : 0xdead0002u;
                return false;
            }
        }
        IODelay(50);
    }
}

bool writeReg16BE(GeniI2c &g, uint8_t reg, uint16_t val, uint32_t &errOut) {
    uint8_t buf[3] = {reg, static_cast<uint8_t>((val >> 8) & 0xffu), static_cast<uint8_t>(val & 0xffu)};
    if (geni_i2c_start_write_bytes(&g, buf, 3) != 0) {
        errOut = 0xdead0011u;
        return false;
    }
    uint64_t deadline = nowMs() + 20;
    for (;;) {
        int r = geni_i2c_poll(&g);
        if (r == GeniDone) { errOut = 0; return true; }
        if (r == GeniFailed) {
            errOut = g.error_status ? g.error_status : static_cast<uint32_t>(g.error);
            return false;
        }
        if (nowMs() >= deadline) {
            geni_i2c_timeout(&g);
            deadline = nowMs() + 10;
            if (!geni_i2c_busy(&g)) {
                errOut = g.error_status ? g.error_status : 0xdead0012u;
                return false;
            }
        }
        IODelay(50);
    }
}

bool updateReg16BE(GeniI2c &g, uint8_t reg, uint16_t mask, uint16_t value, uint16_t &afterOut) {
    uint16_t cur = 0;
    uint32_t err = 0;
    if (!readReg16BE(g, reg, cur, err)) {
        IOLog("K60-AUDIO: AW88261@0x%02x rd reg 0x%02x failed err=0x%08x\n", g.address, reg, err);
        return false;
    }
    uint16_t next = static_cast<uint16_t>((cur & ~mask) | (value & mask));
    if (next != cur && !writeReg16BE(g, reg, next, err)) {
        IOLog("K60-AUDIO: AW88261@0x%02x wr reg 0x%02x=0x%04x failed err=0x%08x\n", g.address, reg, next, err);
        return false;
    }
    afterOut = next;
    return true;
}

void logAwState(GeniI2c &g, const char *tag) {
    static const uint8_t kPaAddrs[] = {0x34u, 0x35u};
    for (uint8_t addr : kPaAddrs) {
        g.address = addr;
        uint16_t r0 = 0, r1 = 0, r2 = 0, r4 = 0, r5 = 0, r6 = 0, r7 = 0, r8 = 0, r54 = 0;
        uint16_t r13 = 0, r14 = 0, r20 = 0, r21 = 0, r23 = 0, r24 = 0, r25 = 0, r26 = 0, r27 = 0, r28 = 0;
        uint32_t e = 0;
        readReg16BE(g, kAwRegId, r0, e);
        readReg16BE(g, kAwRegSysst, r1, e);
        readReg16BE(g, kAwRegSysint, r2, e);
        readReg16BE(g, kAwRegSysctrl, r4, e);
        readReg16BE(g, kAwRegSysctrl2, r5, e);
        readReg16BE(g, kAwRegI2sCtrl1, r6, e);
        readReg16BE(g, kAwRegI2sCtrl2, r7, e);
        readReg16BE(g, kAwRegI2sCtrl3, r8, e);
        readReg16BE(g, kAwRegI2sCfg1, r13, e);
        readReg16BE(g, 0x14u, r14, e);
        readReg16BE(g, 0x20u, r20, e);
        readReg16BE(g, 0x21u, r21, e);
        readReg16BE(g, 0x23u, r23, e);
        readReg16BE(g, 0x24u, r24, e);
        readReg16BE(g, 0x25u, r25, e);
        readReg16BE(g, 0x26u, r26, e);
        readReg16BE(g, 0x27u, r27, e);
        readReg16BE(g, 0x28u, r28, e);
        readReg16BE(g, kAwRegPllCtrl1, r54, e);
        IOLog("K60-AUDIO: AW88261[%s]@0x%02x ID=%04x ST=%04x INT=%04x SC=%04x SC2=%04x I2S=%04x/%04x/%04x PLL1=%04x\n",
              tag, addr, r0, r1, r2, r4, r5, r6, r7, r8, r54);
        IOLog("K60-AUDIO: AW88261[%s]@0x%02x CFG1=%04x DBG=%04x DACST=%04x VBAT=%04x PVDD=%04x ISN=%04x VSN=%04x I2SINT=%04x CAP=%04x ANA1=%04x\n",
              tag, addr, r13, r14, r20, r21, r23, r24, r25, r26, r27, r28);
    }
}

void setSpksw(Region &tlmm, bool high) {
    const uint32_t off = 52u * 0x1000u;
    const uint32_t old = rd32(tlmm.va, off);
    uint32_t cfg = (old & ~0x3ffu) | (1u << 9);
    if (old & (1u << 11)) cfg |= (1u << 12);
    wr32(tlmm.va, off + 4u, high ? 2u : 0u);
    wr32(tlmm.va, off, cfg);
    IOLog("K60-AUDIO: TLMM gpio52 (spksw) -> %s (cfg=0x%08x io=0x%08x)\n",
          high ? "HIGH" : "LOW", rd32(tlmm.va, off), rd32(tlmm.va, off + 4u));
}

void logAwBstAndDac(GeniI2c &g, const char *tag) {
    g.address = 0x34u;
    uint16_t d[8] = {}, b[6] = {};
    uint32_t e = 0;
    for (uint8_t i = 0; i < 8; ++i) readReg16BE(g, 0x09u + i, d[i], e);
    for (uint8_t i = 0; i < 6; ++i) readReg16BE(g, 0x60u + i, b[i], e);
    IOLog("K60-AUDIO: AW88261[%s]@0x34 DAC9..10=%04x %04x %04x %04x %04x %04x %04x %04x BST60..65=%04x %04x %04x %04x %04x %04x\n",
          tag, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], b[0], b[1], b[2], b[3], b[4], b[5]);
}

void awPowerUpAll(GeniI2c &g, uint16_t i2sBckBits = 0u) {
    static const uint8_t kPaAddrs[] = {0x34u, 0x35u};
    for (uint8_t addr : kPaAddrs) {
        g.address = addr;
        uint16_t v = 0;
        /* Ensure muted and AMPPD before leaving PWDN */
        updateReg16BE(g, kAwRegSysctrl2, 0x03ffu, kAwMuteVolReg, v);
        updateReg16BE(g, kAwRegSysctrl, kAwHmuteBit | kAwUlsHmuteBit | kAwAmppdBit | kAwBckInvBit,
                      kAwHmuteBit | kAwUlsHmuteBit | kAwAmppdBit, v);
        /* Power up core (PWDN=0) */
        updateReg16BE(g, kAwRegSysctrl, kAwPwdnBit, 0u, v);
        IOSleep(2);
        /* I2S mode (SLOT_NUM=0), RXL=slot 0, RXR=slot 1, TX=slot 0 */
        updateReg16BE(g, kAwRegI2sCtrl2, 0x7fffu, 0x0010u, v);
        /* CCO_MUX=1 (bypass) for 48 kHz (linux-aw88261.c) */
        updateReg16BE(g, kAwRegPllCtrl1, (1u << 6), (1u << 6), v);
        /* I2SCTRL1: Philips(0), 16-bit(0), i2sBckBits (0=32FS, 2<<4=64FS), 48kHz(8) */
        updateReg16BE(g, kAwRegI2sCtrl1, 0x03ffu, static_cast<uint16_t>(0x0008u | i2sBckBits), v);
    }
    logAwState(g, "pwr_up");
}

void awEnableAll(GeniI2c &g, uint32_t attenDb) {
    static const uint8_t kPaAddrs[] = {0x34u, 0x35u};
    uint32_t volSteps = attenDb * 8u;
    if (volSteps > 90u * 8u) volSteps = 90u * 8u;
    uint16_t volReg = static_cast<uint16_t>(((volSteps / 48u) << 6) | (volSteps % 48u));
    for (uint8_t addr : kPaAddrs) {
        g.address = addr;
        uint16_t st = 0, v = 0;
        uint32_t err = 0;
        bool pllOk = false;
        for (unsigned i = 0; i < 20; ++i) {
            if (readReg16BE(g, kAwRegSysst, st, err) && (st & kAwPllCheck) == kAwPllCheck) {
                pllOk = true;
                break;
            }
            IOSleep(2);
        }
        IOLog("K60-AUDIO: AW88261@0x%02x PLL check ok=%u SYSST=0x%04x\n", addr, pllOk ? 1u : 0u, st);
        /* Release AMPPD -> wait 1 ms -> clear mutes -> set volume */
        updateReg16BE(g, kAwRegSysctrl, kAwAmppdBit, 0u, v);
        IOSleep(2);
        readReg16BE(g, kAwRegSysst, st, err);
        IOLog("K60-AUDIO: AW88261@0x%02x post-AMPPD SYSST=0x%04x\n", addr, st);
        updateReg16BE(g, kAwRegSysctrl, kAwUlsHmuteBit | kAwHmuteBit, 0u, v);
        updateReg16BE(g, kAwRegSysctrl2, 0x03ffu, volReg, v);
        /* Clear latched interrupts */
        readReg16BE(g, kAwRegSysint, v, err);
        readReg16BE(g, kAwRegSysint, v, err);
    }
    logAwState(g, "enabled");
}

void awDisableAll(GeniI2c &g) {
    static const uint8_t kPaAddrs[] = {0x34u, 0x35u};
    for (uint8_t addr : kPaAddrs) {
        g.address = addr;
        uint16_t v = 0;
        uint32_t err = 0;
        readReg16BE(g, kAwRegSysint, v, err);
        updateReg16BE(g, kAwRegSysctrl2, 0x03ffu, kAwMuteVolReg, v);
        updateReg16BE(g, kAwRegSysctrl, kAwUlsHmuteBit | kAwHmuteBit, kAwUlsHmuteBit | kAwHmuteBit, v);
        updateReg16BE(g, kAwRegI2sCfg1, (1u << 6), 0u, v);
        IOSleep(1);
        updateReg16BE(g, kAwRegSysctrl, kAwAmppdBit, kAwAmppdBit, v);
        updateReg16BE(g, kAwRegSysctrl, kAwPwdnBit, kAwPwdnBit, v);
    }
    logAwState(g, "stopped");
}

bool setupSmartPa(GeniI2c &busOut, Region &tlmmOut, bool configureI2s, bool driveSpksw) {
    Region gccVote, gcc2e, gcc33, se15;
    if (!mapRegion(kGccBase + 0x62000ULL, 0x1000, gccVote) ||
        !mapRegion(kGccBase + 0x2e000ULL, 0x1000, gcc2e) ||
        !mapRegion(kGccBase + 0x33000ULL, 0x1000, gcc33) ||
        !mapRegion(kTlmmBase, 0xd0000, tlmmOut)) {
        IOLog("K60-AUDIO: failed to map GCC/TLMM windows\n");
        return false;
    }

    const uint32_t voteBefore = rd32(gccVote.va, kGccWrap2Vote & 0xfffu);
    IOLog("K60-AUDIO: GCC wrap2 before vote=0x%08x core=0x%08x s_ahb=0x%08x m_ahb=0x%08x core2x=0x%08x s0=0x%08x rcg=0x%08x\n",
          voteBefore, rd32(gcc33.va, 0x280u), rd32(gcc2e.va, 0x008u), rd32(gcc2e.va, 0x004u),
          rd32(gcc33.va, 0x28cu), rd32(gcc2e.va, 0x00cu), rd32(gcc2e.va, kGccWrap2S0Rcg & 0xfffu));

    wr32(gccVote.va, kGccWrap2Vote & 0xfffu, voteBefore | kGccWrap2Mask);
    bool clkOk = false;
    for (unsigned t = 0; t < 50; ++t) {
        bool allOn = true;
        for (uint32_t h : kGccWrap2Halts) {
            const uintptr_t page = (h >> 12) == 0x33u ? gcc33.va : gcc2e.va;
            const uint32_t v = rd32(page, h & 0xfffu);
            if ((v & kCbcrClkOff) && !(v & 2u)) allOn = false;
        }
        if (allOn) { clkOk = true; break; }
        IOSleep(1);
    }
    IOLog("K60-AUDIO: GCC wrap2 after vote=0x%08x clkOk=%u\n", rd32(gccVote.va, kGccWrap2Vote & 0xfffu), clkOk ? 1u : 0u);
    if (!clkOk) return false;

    if (!mapRegion(kSe15Base, 0x4000, se15)) {
        IOLog("K60-AUDIO: failed to map SE15 (0x880000)\n");
        return false;
    }
    const uint32_t fwRev = rd32(se15.va, GENI_FW_REVISION);
    const uint32_t clkCfg = rd32(se15.va, GENI_CLK_CFG);
    const uint32_t sclCnt = rd32(se15.va, GENI_SCL_COUNTERS);
    IOLog("K60-AUDIO: SE15 fw_rev=0x%08x (proto=%u) clk_cfg=0x%08x scl=0x%08x\n",
          fwRev, (fwRev >> 8) & 0xffu, clkCfg, sclCnt);
    if (((fwRev >> 8) & 0xffu) != GENI_PROTO_I2C) return false;

    /* GPIO56/57 -> qup15 (fn=1), pull-up (3), 2 mA (0). */
    static const unsigned kI2cPins[] = {56u, 57u};
    for (unsigned p : kI2cPins) {
        const uint32_t off = p * 0x1000u;
        const uint32_t old = rd32(tlmmOut.va, off);
        uint32_t cfg = (old & ~0x3ffu) | (1u << 2) | 3u;
        if (old & (1u << 11)) cfg |= (1u << 12);
        wr32(tlmmOut.va, off, cfg);
    }

    if (configureI2s) {
        /* live_k60.dts tert_tdm_*_active (0x5cb..0x5ce): fn=1, 2 mA, no pull; 121/123 output-low. */
        static const unsigned kTdmPins[] = {121u, 122u, 123u, 124u};
        for (unsigned p : kTdmPins) {
            const uint32_t off = p * 0x1000u;
            const uint32_t old = rd32(tlmmOut.va, off);
            uint32_t cfg = (old & ~0x3ffu) | (1u << 2);
            if (old & (1u << 11)) cfg |= (1u << 12);
            if (p == 121u || p == 123u) wr32(tlmmOut.va, off + 4u, 0u);
            wr32(tlmmOut.va, off, cfg);
        }
        IOLog("K60-AUDIO: TLMM tert_tdm pins 121..124 configured fn=1 2mA no-pull\n");
    }

    if (driveSpksw) {
        const uint32_t off = 52u * 0x1000u;
        const uint32_t old = rd32(tlmmOut.va, off);
        uint32_t cfg = (old & ~0x3ffu) | (1u << 9);
        if (old & (1u << 11)) cfg |= (1u << 12);
        wr32(tlmmOut.va, off + 4u, 2u);
        wr32(tlmmOut.va, off, cfg);
        IOLog("K60-AUDIO: TLMM gpio52 (spksw) driven HIGH\n");
    }

    /* Reset AW88261 TOP(GPIO1) and BOT(GPIO3). */
    static const unsigned kRstPins[] = {1u, 3u};
    for (unsigned p : kRstPins) {
        const uint32_t off = p * 0x1000u;
        const uint32_t old = rd32(tlmmOut.va, off);
        uint32_t cfg = (old & ~0x3ffu) | (1u << 9);
        if (old & (1u << 11)) cfg |= (1u << 12);
        wr32(tlmmOut.va, off + 4u, 0u);
        wr32(tlmmOut.va, off, cfg);
    }
    IOSleep(2);
    for (unsigned p : kRstPins) wr32(tlmmOut.va, p * 0x1000u + 4u, 2u);
    IOSleep(5);

    if (!(clkCfg & 1u) || !sclCnt) {
        wr32(se15.va, 0x28u, rd32(se15.va, 0x28u) | 0x7fu);
        wr32(se15.va, 0xe30u, rd32(se15.va, 0xe30u) | 0xfu);
        wr32(se15.va, 0x24u, 0x7fu);
        wr32(se15.va, 0x20u, 1u);
        wr32(se15.va, 0xe18u, 0u);
        wr32(se15.va, GENI_CLK_CFG, kClkCfg400k);
        wr32(se15.va, GENI_SCL_COUNTERS, kSclCounters400k);
    }

    const GeniIo io = {geniRd, geniWr, reinterpret_cast<void *>(se15.va)};
    uint32_t prepCfg = 0;
    if (geni_i2c_prepare(&busOut, &io, 0x34, &prepCfg) != 0) {
        IOLog("K60-AUDIO: geni_i2c_prepare failed cfg=0x%08x\n", prepCfg);
        return false;
    }
    /* Retain SE15 MMIO mapping across Stage-A2. */
    se15.map.detach();
    logAwState(busOut, "por");
    return true;
}

void probeSmmuAudio() {
    Region smmu;
    if (!mapRegion(kSmmuBase, 0x10000, smmu)) {
        IOLog("K60-AUDIO: failed to map APPSSMMU GR0\n");
        return;
    }
    const uint32_t idr0 = rd32(smmu.va, 0x20u);
    const uint32_t idr1 = rd32(smmu.va, 0x24u);
    const unsigned smrg = idr0 & 0xffu;
    const unsigned maxSlots = smrg && smrg <= 128 ? smrg : 128;
    unsigned valid = 0, audioHits = 0;
    for (unsigned i = 0; i < maxSlots; ++i) {
        const uint32_t smr = rd32(smmu.va, 0x800u + 4u * i);
        if (!(smr & (1u << 31))) continue;
        valid++;
        const uint32_t id = smr & 0x7fffu;
        const uint32_t mask = (smr >> 16) & 0x7fffu;
        const uint32_t s2cr = rd32(smmu.va, 0xc00u + 4u * i);
        if (((id ^ kAudioSid) & ~mask) == 0 || (id >= 0x1800u && id < 0x1810u)) {
            audioHits++;
            IOLog("K60-AUDIO: SMMU match slot=%u SMR=0x%08x id=0x%04x mask=0x%04x S2CR=0x%08x\n",
                  i, smr, id, mask, s2cr);
        }
    }
    IOLog("K60-AUDIO: SMMU IDR0=0x%08x IDR1=0x%08x smrg=%u valid=%u audioHits=%u\n",
          idr0, idr1, maxSlots, valid, audioHits);
}

bool setupAudioSmmu() {
    if (!mapRegion(kSmmuBase, kSmmuSize, gSmmu)) {
        IOLog("K60-AUDIO: SMMU map failed\n");
        return false;
    }
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    gDmaBuf = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, opts, kAudioBufferBytes, 4096), OSNoRetain);
    gTableBuf = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, opts, kTableBytes, 4096), OSNoRetain);
    if (!gDmaBuf || !gTableBuf) {
        IOLog("K60-AUDIO: DMA/table buffer alloc failed\n");
        return false;
    }
    IOByteCount span = 0;
    gDmaPa = gDmaBuf->getPhysicalSegment(0, &span, kIOMemoryMapperNone);
    if (!gDmaPa || span < kAudioBufferBytes) {
        IOLog("K60-AUDIO: DMA buffer not contiguous pa=0x%llx span=%llu\n", gDmaPa, static_cast<unsigned long long>(span));
        return false;
    }
    uint64_t tablePa = gTableBuf->getPhysicalSegment(0, &span, kIOMemoryMapperNone);
    if (!tablePa || span < kTableBytes) {
        IOLog("K60-AUDIO: table buffer not contiguous pa=0x%llx span=%llu\n", tablePa, static_cast<unsigned long long>(span));
        return false;
    }
    gDmaVa = static_cast<uint8_t *>(gDmaBuf->getBytesNoCopy());
    memset(gDmaVa, 0, kAudioBufferBytes);
    cacheClean(gDmaVa, kAudioBufferBytes);

    struct Lease {
        bool held;
        Lease() : held(pong_smmu_lease_lock()) {}
        ~Lease() { if (held) pong_smmu_lease_unlock(); }
    } lease;
    if (!lease.held) {
        IOLog("K60-AUDIO: SMMU lease lock failed\n");
        return false;
    }
    auto plan = planUfsSmmu(kAudioSid, kAudioIova, kAudioBufferBytes,
                            [](unsigned o) { return rd32(gSmmu.va, o); }, 78, 120);
    if (plan.error) {
        IOLog("K60-AUDIO: SMMU plan failed: %s\n", plan.error);
        return false;
    }

    uint64_t *tv = static_cast<uint64_t *>(gTableBuf->getBytesNoCopy());
    memset(tv, 0, kTableBytes);
    ArmSmmu4KConfig bc = {32, 36, tablePa, kAudioBufferBytes / 4096u};
    ArmSmmu4KRange range = {kAudioIova, gDmaPa, kAudioBufferBytes, 3, 0, 2};
    ArmSmmu4KResult br = {};
    auto built = ArmSmmu4KBuild(&bc, &range, 1, tv, kTableBytes / 4096u, &br);
    if (built != ArmSmmu4KSuccess) {
        IOLog("K60-AUDIO: ArmSmmu4KBuild failed status=%u\n", static_cast<unsigned>(built));
        return false;
    }
    cacheClean(tv, br.table_pages * 4096u);

    ArmSmmu4KContextConfig cc = {};
    cc.lower = &bc;
    cc.lower_tables = &br;
    cc.id0 = rd32(gSmmu.va, 0x20u);
    cc.id2 = rd32(gSmmu.va, 0x28u);
    cc.asid = kAudioSid;
    cc.coherent_walk = 1;
    cc.polled_faults = 1;
    cc.ignore_top_byte = 1;
    const unsigned banks = rd32(gSmmu.va, 0x24u) & 255u;
    for (unsigned b = 0; b < banks; ++b) {
        if (b == plan.bank) continue;
        const size_t cb = (plan.pages + b) * 4096u;
        if (!(rd32(gSmmu.va, cb) & 1u) || !((rd32(gSmmu.va, 0x1000u + 4u * b) >> 16) & 3u)) continue;
        uint64_t t0 = 0, t1 = 0;
        if (smmuRd64(nullptr, cb + 0x20u, &t0) || smmuRd64(nullptr, cb + 0x28u, &t1)) return false;
        if ((t0 >> 48) == cc.asid || (t1 >> 48) == cc.asid) {
            IOLog("K60-AUDIO: ASID 0x%x conflicts with bank %u\n", cc.asid, b);
            return false;
        }
    }
    cc.shared_asid = 1;

    ArmSmmu4KIo io = {nullptr, kSmmuSize, smmuRd32, smmuRd64, smmuWr32, smmuWr64, smmuBarrier, 1};
    ArmSmmu4KProgramResult pr = {};
    auto st = ArmSmmu4KProgramDisabledContext(&io, plan.bank, &cc, 20000, &pr);
    if (st != ArmSmmu4KSuccess) {
        IOLog("K60-AUDIO: SMMU program failed st=%u bank=%u phase=%u TTBR0=%llx TCR=%x CBAR=%x SCTLR=%x FSR=%x\n",
              static_cast<unsigned>(st), plan.bank, pr.phase, pr.readback.ttbr0,
              pr.readback.tcr, pr.readback.cbar, pr.readback.sctlr, pr.fault_status);
        return false;
    }
    const bool exids = (cc.id0 >> 8) & 1u;
    const uint32_t validSmr = exids ? 0u : (1u << 31);
    const uint32_t validS2cr = exids ? (1u << 10) : 0u;
    wr32(gSmmu.va, 0xc00u + 4u * plan.slot, plan.bank);
    wr32(gSmmu.va, 0x800u + 4u * plan.slot, validSmr | kAudioSid);
    if (exids) wr32(gSmmu.va, 0xc00u + 4u * plan.slot, plan.bank | validS2cr);
    const uint32_t rbS2cr = rd32(gSmmu.va, 0xc00u + 4u * plan.slot);
    const uint32_t rbSmr = rd32(gSmmu.va, 0x800u + 4u * plan.slot);
    if (rbS2cr != (plan.bank | validS2cr) || rbSmr != (validSmr | kAudioSid)) {
        IOLog("K60-AUDIO: SID 0x1801 routing readback mismatch SMR=%08x S2CR=%08x\n", rbSmr, rbS2cr);
        return false;
    }
    gDspAddr = kAudioIova | (static_cast<uint64_t>(kAudioSid & 0xfu) << 32);
    gSmmuReady = true;
    IOLog("K60-AUDIO: SMMU SID=0x%04x slot=%u bank=%u IOVA=0x%llx PA=0x%llx dspAddr=0x%llx tables=%lu OK\n",
          kAudioSid, plan.slot, plan.bank, kAudioIova, gDmaPa, gDspAddr, static_cast<unsigned long>(br.table_pages));
    return true;
}

void fillToneSlot(uint32_t slot, uint64_t frameBase, uint16_t gainQ15) {
    int16_t *dst = reinterpret_cast<int16_t *>(gDmaVa + slot * kSlotStride);
    for (uint32_t f = 0; f < kPeriodFrames; ++f) {
        int32_t raw = kSine[(frameBase + f) & 63u];
        int16_t s = static_cast<int16_t>((raw * static_cast<int32_t>(gainQ15)) >> 15);
        dst[f * 2u] = s;
        dst[f * 2u + 1u] = s;
    }
    cacheClean(dst, kPeriodBytes);
}

void runOneTonePass(QcomGlinkChannel *ch, GeniI2c &paBus, Region &tlmm,
                    const char *label, bool spkswHigh, uint32_t i2sIdx, uint32_t sdLine,
                    uint16_t i2sBckBits, uint32_t toneMs, uint32_t attenDb) {
    const uint16_t gainQ15 = attenDbToQ15(attenDb);
    IOLog("K60-AUDIO: === %s (spksw=%u i2s=%u sd=%u bck=%s toneMs=%u atten=%udB) ===\n",
          label, spkswHigh ? 1u : 0u, i2sIdx, sdLine, i2sBckBits ? "64FS" : "32FS", toneMs, attenDb);
    setSpksw(tlmm, spkswHigh);
    awPowerUpAll(paBus, i2sBckBits);

    uint8_t pkt[GPR_MAX_PACKET];
    const ArFormat fmt = {kRate, 16u, static_cast<uint16_t>(kChannels)};
    if (!gprCommand(ch, "OPEN_SPK_DEV", pkt, ar_open_speaker_device(pkt, sizeof(pkt), kGprPort, ++gToken), AR_OP_GRAPH_OPEN)) return;
    if (!gprCommand(ch, "CFG_SPK_DEV", pkt,
                    ar_config_speaker_device_ex(pkt, sizeof(pkt), kGprPort, ++gToken, &fmt,
                                                AR_LPAIF, i2sIdx, static_cast<uint16_t>(sdLine), AR_I2S_WS_INTERNAL),
                    AR_OP_SET_CFG)) return;
    if (!gprCommand(ch, "OPEN_PLAY", pkt, ar_open_playback_stream(pkt, sizeof(pkt), kGprPort, ++gToken), AR_OP_GRAPH_OPEN)) return;
    if (!gprCommand(ch, "CFG_PLAY", pkt, ar_config_playback_stream(pkt, sizeof(pkt), kGprPort, ++gToken, &fmt), AR_OP_SET_CFG)) return;
    if (!gprCommand(ch, "CFG_SHMEM", pkt, ar_config_playback_shmem(pkt, sizeof(pkt), kGprPort, ++gToken, &fmt), AR_OP_SET_CFG)) return;
    if (!gprCommand(ch, "MEM_MAP", pkt, ar_map(pkt, sizeof(pkt), kGprPort, ++gToken, gDspAddr, kAudioBufferBytes), AR_OP_MEM_MAP)) return;
    if (!gprCommand(ch, "PREP_SPK", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_PREPARE, AR_SG_SPEAKER), AR_OP_GRAPH_PREPARE)) return;
    if (!gprCommand(ch, "PREP_PLAY", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_PREPARE, AR_SG_PLAY), AR_OP_GRAPH_PREPARE)) return;
    if (!gprCommand(ch, "START_SPK", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_START, AR_SG_SPEAKER), AR_OP_GRAPH_START)) return;
    if (!gprCommand(ch, "START_PLAY", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_START, AR_SG_PLAY), AR_OP_GRAPH_START)) return;

    const uint32_t totalPeriods = (toneMs + 9u) / 10u;
    uint32_t sent = 0, done = 0, errs = 0, inFlight = 0;
    uint64_t frame = 0;
    while (sent < totalPeriods && inFlight < kInFlightMax) {
        uint32_t slot = sent % kSlots;
        fillToneSlot(slot, frame, gainQ15);
        uint32_t plen = ar_write(pkt, sizeof(pkt), kGprPort, ++gToken, gDspAddr + slot * kSlotStride, gMapHandle, kPeriodBytes);
        if (!gprSend(ch, pkt, plen)) break;
        frame += kPeriodFrames;
        sent++;
        inFlight++;
    }
    IOSleep(20);
    awEnableAll(paBus, attenDb);

    bool midLogged = false;
    while (done < sent && errs < 5u) {
        ArAnswer a = {};
        if (!nextAnswer(a, 1000u)) {
            IOLog("K60-AUDIO: %s WRITE_DONE timeout sent=%u done=%u inFlight=%u\n", label, sent, done, inFlight);
            break;
        }
        if (a.opcode == AR_OP_WRITE_DONE) {
            done++;
            if (inFlight) inFlight--;
            if (a.status != 0) errs++;
            if (!midLogged && done >= totalPeriods / 2u) {
                midLogged = true;
                logAwState(paBus, label);
                IOLog("K60-AUDIO: %s mid sent=%u done=%u errs=%u rxDrop=%u\n", label, sent, done, errs, gRxDropped);
            }
            while (sent < totalPeriods && inFlight < kInFlightMax) {
                uint32_t slot = sent % kSlots;
                fillToneSlot(slot, frame, gainQ15);
                uint32_t plen = ar_write(pkt, sizeof(pkt), kGprPort, ++gToken, gDspAddr + slot * kSlotStride, gMapHandle, kPeriodBytes);
                if (!gprSend(ch, pkt, plen)) break;
                frame += kPeriodFrames;
                sent++;
                inFlight++;
            }
        }
    }
    IOLog("K60-AUDIO: %s done sent=%u done=%u errs=%u total=%u\n", label, sent, done, errs, totalPeriods);

    awDisableAll(paBus);
    gprCommand(ch, "STOP_PLAY", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_STOP, AR_SG_PLAY), AR_OP_GRAPH_STOP);
    gprCommand(ch, "STOP_SPK", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_STOP, AR_SG_SPEAKER), AR_OP_GRAPH_STOP);
    gprCommand(ch, "CLOSE_PLAY", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_CLOSE, AR_SG_PLAY), AR_OP_GRAPH_CLOSE);
    gprCommand(ch, "CLOSE_SPK", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_CLOSE, AR_SG_SPEAKER), AR_OP_GRAPH_CLOSE);
    if (gMapHandle) {
        gprCommand(ch, "MEM_UNMAP", pkt, ar_unmap(pkt, sizeof(pkt), kGprPort, ++gToken, gMapHandle), AR_OP_MEM_UNMAP);
        gMapHandle = 0;
    }
}

void runStageA2Tone(QcomGlinkChannel *ch, GeniI2c &paBus, Region &tlmm) {
    uint32_t toneMs = 2000u, attenDb = 6u, i2sIdx = AR_I2S_TERTIARY;
    PE_parse_boot_argn("k60_audio_tone_ms", &toneMs, sizeof(toneMs));
    PE_parse_boot_argn("k60_audio_atten", &attenDb, sizeof(attenDb));
    PE_parse_boot_argn("k60_audio_i2s_idx", &i2sIdx, sizeof(i2sIdx));
    if (!setupAudioSmmu()) {
        IOLog("K60-AUDIO: Stage-A2 aborted (SMMU/DMA setup failed)\n");
        return;
    }
    logAwBstAndDac(paBus, "por_ext");
    runOneTonePass(ch, paBus, tlmm, "TONE1_SW1_SD1_32FS", true,  i2sIdx, AR_I2S_SD1, 0x0000u, toneMs, attenDb);
    IOSleep(600);
    runOneTonePass(ch, paBus, tlmm, "TONE2_SW1_SD0_32FS", true,  i2sIdx, AR_I2S_SD0, 0x0000u, toneMs, attenDb);
    IOSleep(600);
    runOneTonePass(ch, paBus, tlmm, "TONE3_SW0_SD0_32FS", false, i2sIdx, AR_I2S_SD0, 0x0000u, toneMs, attenDb);
    IOSleep(600);
    runOneTonePass(ch, paBus, tlmm, "TONE4_SW1_SD1_64FS", true,  i2sIdx, AR_I2S_SD1, 0x0020u, toneMs, attenDb);
}

/* Exact 128-bit / 64-bit unsigned division (avoids ___udivti3 in kernel). */
uint64_t div128by64(uint64_t hi, uint64_t lo, uint64_t d) {
    if (!d) return 0;
    if (hi >= d) hi %= d;
    uint64_t q = 0;
    for (int i = 0; i < 64; ++i) {
        const uint64_t carry = hi >> 63;
        hi = (hi << 1) | (lo >> 63);
        lo <<= 1;
        q <<= 1;
        if (carry || hi >= d) {
            hi -= d;
            q |= 1ULL;
        }
    }
    return q;
}

bool setupSharedRings() {
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) |
                                static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    gCtlBuf = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, 4096, 4096), OSNoRetain);
    gOutRingBuf = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRingFrames * kChannels * 2u, 4096), OSNoRetain);
    gInRingBuf = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2u, 4096), OSNoRetain);
    if (!gCtlBuf || !gOutRingBuf || !gInRingBuf) return false;
    gCtl = static_cast<ShengAudioControl *>(gCtlBuf->getBytesNoCopy());
    gOutRing = static_cast<int16_t *>(gOutRingBuf->getBytesNoCopy());
    gInRing = static_cast<int16_t *>(gInRingBuf->getBytesNoCopy());
    memset(gCtl, 0, 4096);
    memset(gOutRing, 0, kRingFrames * kChannels * 2u);
    memset(gInRing, 0, kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2u);

    mach_timebase_info_data_t tb;
    clock_timebase_info(&tb);
    gCtl->rate = kRate;
    gCtl->out_channels = kChannels;
    gCtl->in_channels = SHENG_AUDIO_IN_CHANNELS;
    gCtl->period_frames = kPeriodFrames;
    gCtl->ring_frames = kRingFrames;
    gCtl->lead_frames = kLeadFrames;
    /* (1000000000 * tb.denom << 32) / (kRate * tb.numer) without ___udivti3 */
    const __uint128_t num128 = (static_cast<__uint128_t>(1000000000ULL) * tb.denom) << 32;
    gCtl->ticks_per_frame_q32 = div128by64(static_cast<uint64_t>(num128 >> 64),
                                           static_cast<uint64_t>(num128),
                                           static_cast<uint64_t>(kRate) * tb.numer);
    gCtl->out_anchor_host = mach_absolute_time();
    gCtl->in_anchor_host = gCtl->out_anchor_host;
    uint32_t tranSel = 0u;
    PE_parse_boot_argn("k60_audio_tran", &tranSel, sizeof(tranSel));
    gCtl->reserved0 = tranSel;
    gCtl->version = SHENG_AUDIO_VERSION;
    __atomic_store_n(&gCtl->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
    IOLog("K60-AUDIO-SVC: rings ready tb=%u/%u ticks_per_frame_q32=0x%llx lead=%u tran=%u\n",
          tb.numer, tb.denom, gCtl->ticks_per_frame_q32, gCtl->lead_frames, tranSel);
    return true;
}

uint64_t svcFramesNow() {
    const uint64_t now = mach_absolute_time();
    const uint64_t anchor = gCtl->out_anchor_host;
    if (now <= anchor || !gCtl->ticks_per_frame_q32) return 0ULL;
    const __uint128_t diff = static_cast<__uint128_t>(now - anchor) << 32;
    return div128by64(static_cast<uint64_t>(diff >> 64),
                      static_cast<uint64_t>(diff),
                      gCtl->ticks_per_frame_q32);
}

void svcSyncPlayback() {
    const uint64_t now = svcFramesNow();
    const uint64_t played = gSvcDone - gSvcFirst;
    const int64_t lead = static_cast<int64_t>(gSvcNext * kPeriodFrames) - static_cast<int64_t>(now);
    if (played < 2u * kInFlightMax) return;
    if (played == 2u * kInFlightMax) {
        gBaseLead = lead;
        int64_t want = lead + 2 * static_cast<int64_t>(kPeriodFrames);
        gCtl->lead_frames = static_cast<uint32_t>(
            want < static_cast<int64_t>(kLeadFrames) ? kLeadFrames : (want > 24000 ? 24000 : want));
        return;
    }
    const int64_t drift = lead - gBaseLead;
    if (drift > kDriftLimit || drift < -kDriftLimit) {
        gSvcNext = static_cast<uint64_t>(static_cast<int64_t>(now) + gBaseLead + kPeriodFrames / 2) / kPeriodFrames;
    }
}

bool svcSubmit(uint64_t n) {
    uint8_t pkt[GPR_MAX_PACKET];
    const uint32_t slot = static_cast<uint32_t>(n % kSlots);
    int16_t *dst = reinterpret_cast<int16_t *>(gDmaVa + slot * kSlotStride);
    const uint32_t at = static_cast<uint32_t>((n * kPeriodFrames) % kRingFrames);
    const uint32_t head = (kRingFrames - at < kPeriodFrames) ? (kRingFrames - at) : kPeriodFrames;
    memcpy(dst, gOutRing + at * kChannels, head * kChannels * 2u);
    if (head < kPeriodFrames) {
        memcpy(dst + head * kChannels, gOutRing, (kPeriodFrames - head) * kChannels * 2u);
    }
    if (!gSvcTone) {
        memset(gOutRing + at * kChannels, 0, head * kChannels * 2u);
        if (head < kPeriodFrames) memset(gOutRing, 0, (kPeriodFrames - head) * kChannels * 2u);
        uint64_t recent = 0;
        nanoseconds_to_absolutetime(100000000ULL, &recent);
        if ((gWant & ShengAudioOutputRunning) && mach_absolute_time() - gCtl->out_written_host < recent &&
            gCtl->out_written < (n + 1u) * kPeriodFrames) {
            gCtl->out_late = gCtl->out_late + 1u;
        }
    }
    cacheClean(dst, kPeriodBytes);
    uint32_t plen = ar_write(pkt, sizeof(pkt), kGprPort, static_cast<uint32_t>(n),
                             gDspAddr + slot * kSlotStride, gMapHandle, kPeriodBytes);
    if (!plen || k60_glink_send_extra(gSvcCh, pkt, plen) != QcomGlinkOk) return false;
    gSvcInFlight++;
    return true;
}

void drainRxRing() {
    if (!gRingLock) return;
    IOSimpleLockLock(gRingLock);
    gRingHead = 0;
    gRingCount = 0;
    IOSimpleLockUnlock(gRingLock);
}

void svcStartOutput() {
    if (gSvcRunning) return;
    drainRxRing();
    k60_glink_set_fast_poll(true);
    setSpksw(*gSvcTlmm, true);
    awPowerUpAll(*gSvcPaBus, 0x0000u);
    uint8_t pkt[GPR_MAX_PACKET];
    if (!gprCommand(gSvcCh, "SVC_PREP_SPK", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_PREPARE, AR_SG_SPEAKER), AR_OP_GRAPH_PREPARE) ||
        !gprCommand(gSvcCh, "SVC_PREP_PLAY", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_PREPARE, AR_SG_PLAY), AR_OP_GRAPH_PREPARE) ||
        !gprCommand(gSvcCh, "SVC_START_SPK", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_START, AR_SG_SPEAKER), AR_OP_GRAPH_START) ||
        !gprCommand(gSvcCh, "SVC_START_PLAY", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_START, AR_SG_PLAY), AR_OP_GRAPH_START)) {
        awDisableAll(*gSvcPaBus);
        setSpksw(*gSvcTlmm, false);
        k60_glink_set_fast_poll(false);
        return;
    }
    if (!gSvcTone) memset(gOutRing, 0, kRingFrames * kChannels * 2u);
    const uint64_t nowF = svcFramesNow();
    gSvcNext = gSvcDone = gSvcFirst = (nowF + kPeriodFrames - 1u) / kPeriodFrames;
    gCtl->out_frames = 0;
    gSvcInFlight = 0;
    gSvcRunning = true;
    while (gSvcInFlight < kInFlightMax && svcSubmit(gSvcNext)) gSvcNext++;
    IOSleep(20);
    awEnableAll(*gSvcPaBus, gSvcAttenDb);
    __atomic_or_fetch(&gCtl->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    IOLog("K60-AUDIO-SVC: output STARTED atten=%udB tone=%u next=%llu now=%llu\n",
          gSvcAttenDb, gSvcTone ? 1u : 0u, gSvcNext, nowF);
}

void svcStopOutput() {
    if (!gSvcRunning) return;
    gSvcRunning = false;
    awDisableAll(*gSvcPaBus);
    setSpksw(*gSvcTlmm, false);
    uint8_t pkt[GPR_MAX_PACKET];
    gprCommand(gSvcCh, "SVC_STOP_PLAY", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_STOP, AR_SG_PLAY), AR_OP_GRAPH_STOP);
    gprCommand(gSvcCh, "SVC_STOP_SPK", pkt, ar_graph_command(pkt, sizeof(pkt), kGprPort, ++gToken, AR_OP_GRAPH_STOP, AR_SG_SPEAKER), AR_OP_GRAPH_STOP);
    drainRxRing();
    gSvcInFlight = 0;
    gSvcNext = gSvcDone;
    __atomic_and_fetch(&gCtl->state, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    k60_glink_set_fast_poll(false);
    IOLog("K60-AUDIO-SVC: output STOPPED frames=%llu late=%u\n", gCtl->out_frames, gCtl->out_late);
}

static char printable4(uint32_t v, unsigned shift) {
    uint8_t c = static_cast<uint8_t>((v >> shift) & 0xffu);
    return (c >= 0x20u && c < 0x7fu) ? static_cast<char>(c) : '.';
}

void logNewHalDiags(uint32_t &loggedDiag, uint32_t &loggedTrace) {
    ShengAudioDiag *d = reinterpret_cast<ShengAudioDiag *>(reinterpret_cast<uint8_t *>(gCtl) + SHENG_AUDIO_DIAG_OFFSET);
    uint32_t dc = d->count;
    if (dc > SHENG_AUDIO_DIAG_SLOTS) dc = SHENG_AUDIO_DIAG_SLOTS;
    for (; loggedDiag < dc; ++loggedDiag) {
        uint32_t sel = d->selector[loggedDiag];
        uint32_t wh = d->where[loggedDiag];
        IOLog("K60-AUDIO-DIAG: unknown[%u] '%c%c%c%c' (0x%08x) obj=%u scope='%c'\n",
              loggedDiag, printable4(sel, 24), printable4(sel, 16), printable4(sel, 8), printable4(sel, 0),
              sel, wh >> 24, printable4(wh, 0));
    }
    ShengAudioTrace *tr = reinterpret_cast<ShengAudioTrace *>(reinterpret_cast<uint8_t *>(gCtl) + SHENG_AUDIO_TRACE_OFFSET);
    uint32_t tc = tr->count;
    if (tc > SHENG_AUDIO_TRACE_SLOTS) tc = SHENG_AUDIO_TRACE_SLOTS;
    for (; loggedTrace < tc; ++loggedTrace) {
        uint32_t sel = tr->entry[loggedTrace][0];
        uint32_t info = tr->entry[loggedTrace][1];
        IOLog("K60-AUDIO-TRACE: [%u] '%c%c%c%c' (0x%08x) obj=%u scope='%c' kind=%u fail=%u\n",
              loggedTrace, printable4(sel, 24), printable4(sel, 16), printable4(sel, 8), printable4(sel, 0),
              sel, info >> 24, printable4(info, 16), info & 1u, (info >> 1) & 1u);
    }
}

void svcServe(uint32_t ms) {
    const uint64_t end = ms ? nowMs() + ms : 0ULL;
    const uint64_t mid = ms ? nowMs() + ms / 2u : 0ULL;
    bool midAwLogged = false;
    uint64_t lastLog = nowMs();
    uint32_t lastWant = __atomic_load_n(&gWant, __ATOMIC_ACQUIRE);
    uint32_t loggedDiag = 0, loggedTrace = 0;
    for (;;) {
        const uint32_t want = __atomic_load_n(&gWant, __ATOMIC_ACQUIRE);
        if (!ms && want != lastWant) {
            IOLog("K60-AUDIO-SVC: want 0x%x -> 0x%x (run=%u)\n", lastWant, want, gSvcRunning ? 1u : 0u);
            lastWant = want;
        }
        if (!ms) {
            if (want & ShengAudioOutputRunning) {
                gSvcStopAsked = 0;
                if (!gSvcRunning) svcStartOutput();
            } else if (gSvcRunning && !gSvcStopAsked) {
                gSvcStopAsked = nowMs();
            } else if (gSvcRunning && nowMs() - gSvcStopAsked >= kKeepMs) {
                gSvcStopAsked = 0;
                svcStopOutput();
            }
        }
        ArAnswer a = {};
        if (nextAnswer(a, gSvcRunning ? 100u : 500u)) {
            if (a.opcode == AR_OP_WRITE_DONE) {
                if (gSvcInFlight) gSvcInFlight--;
                gSvcDone++;
                gCtl->out_frames = (gSvcDone - gSvcFirst) * kPeriodFrames;
                if (gSvcRunning) {
                    if (!gSvcTone) svcSyncPlayback();
                    while (gSvcInFlight < kInFlightMax && svcSubmit(gSvcNext)) gSvcNext++;
                }
            }
        }
        const uint64_t now = nowMs();
        if (ms && mid && !midAwLogged && now >= mid && gSvcRunning) {
            midAwLogged = true;
            logAwState(*gSvcPaBus, "chime_mid");
        }
        if (!ms && now - lastLog >= 5000u) {
            lastLog = now;
            ShengAudioDiag *d = reinterpret_cast<ShengAudioDiag *>(reinterpret_cast<uint8_t *>(gCtl) + SHENG_AUDIO_DIAG_OFFSET);
            ShengAudioTrace *tr = reinterpret_cast<ShengAudioTrace *>(reinterpret_cast<uint8_t *>(gCtl) + SHENG_AUDIO_TRACE_OFFSET);
            IOLog("K60-AUDIO-SVC: run=%u want=%u inf=%u opens=%d maps=%d loads=%u wr=%u fr=%u out=%llu late=%u vol=%u(%u) peak=%u ahead=%d..%d skew=%d..%d ovl=%u gap=%u hc=%u(%d) diag=%u tr=%u\n",
                  gSvcRunning ? 1u : 0u, want, gSvcInFlight, native_audio_service[1], native_audio_service[5],
                  d->loads, d->writes, d->frames_total, gCtl->out_frames, gCtl->out_late,
                  d->volume_milli, d->volume_sets, d->mix_peak,
                  d->ahead_min, d->ahead_max, d->skew_min, d->skew_max,
                  d->overlaps, d->gaps, d->host_clock, d->host_clock_result, d->count, tr->count);
            logNewHalDiags(loggedDiag, loggedTrace);
            if (gSvcRunning) logAwState(*gSvcPaBus, "live");
        }
        if (end && now >= end) return;
    }
}

void runStageA3Service(QcomGlinkChannel *ch, GeniI2c &paBus, Region &tlmm) {
    uint32_t i2sIdx = AR_I2S_TERTIARY, chimeMs = 600u;
    PE_parse_boot_argn("k60_audio_i2s_idx", &i2sIdx, sizeof(i2sIdx));
    PE_parse_boot_argn("k60_audio_atten", &gSvcAttenDb, sizeof(gSvcAttenDb));
    PE_parse_boot_argn("k60_audio_chime_ms", &chimeMs, sizeof(chimeMs));
    gSvcCh = ch;
    gSvcPaBus = &paBus;
    gSvcTlmm = &tlmm;

    if (!setupAudioSmmu() || !setupSharedRings()) {
        IOLog("K60-AUDIO-SVC: SMMU or shared ring setup failed\n");
        return;
    }
    uint8_t pkt[GPR_MAX_PACKET];
    const ArFormat fmt = {kRate, 16u, static_cast<uint16_t>(kChannels)};
    if (!gprCommand(ch, "SVC_OPEN_SPK", pkt, ar_open_speaker_device(pkt, sizeof(pkt), kGprPort, ++gToken), AR_OP_GRAPH_OPEN) ||
        !gprCommand(ch, "SVC_CFG_SPK", pkt,
                    ar_config_speaker_device_ex(pkt, sizeof(pkt), kGprPort, ++gToken, &fmt,
                                                AR_LPAIF, i2sIdx, AR_I2S_SD1, AR_I2S_WS_INTERNAL),
                    AR_OP_SET_CFG) ||
        !gprCommand(ch, "SVC_OPEN_PLAY", pkt, ar_open_playback_stream(pkt, sizeof(pkt), kGprPort, ++gToken), AR_OP_GRAPH_OPEN) ||
        !gprCommand(ch, "SVC_CFG_PLAY", pkt, ar_config_playback_stream(pkt, sizeof(pkt), kGprPort, ++gToken, &fmt), AR_OP_SET_CFG) ||
        !gprCommand(ch, "SVC_CFG_SHMEM", pkt, ar_config_playback_shmem(pkt, sizeof(pkt), kGprPort, ++gToken, &fmt), AR_OP_SET_CFG) ||
        !gprCommand(ch, "SVC_MEM_MAP", pkt, ar_map(pkt, sizeof(pkt), kGprPort, ++gToken, gDspAddr, kAudioBufferBytes), AR_OP_MEM_MAP)) {
        IOLog("K60-AUDIO-SVC: graph setup failed\n");
        return;
    }
    if (chimeMs > 0) {
        /* Total attenuation matches verified TONE1_SW1_SD1_32FS (-6 dB PCM + -6 dB PA). */
        const uint16_t gain = attenDbToQ15(6u);
        for (uint32_t i = 0; i < kRingFrames; ++i) {
            int16_t s = static_cast<int16_t>((static_cast<int32_t>(kSine[i & 63u]) * gain) >> 15);
            gOutRing[2u * i] = s;
            gOutRing[2u * i + 1u] = s;
        }
        gSvcTone = true;
        svcStartOutput();
        svcServe(chimeMs);
        memset(gOutRing, 0, kRingFrames * kChannels * 2u);
        svcServe(80u);
        svcStopOutput();
        gSvcTone = false;
        memset(gOutRing, 0, kRingFrames * kChannels * 2u);
    }
    __atomic_or_fetch(&gCtl->state, ShengAudioOutputReady, __ATOMIC_ACQ_REL);
    sheng_audio_service_start();
    svcServe(0u);
}

QcomGlinkChannel *waitForAudioChannel() {
    bool alive = false;
    for (unsigned i = 0; i < 60; ++i) {
        if (k60_glink_shared_alive()) { alive = true; break; }
        IOSleep(250);
    }
    if (!alive) {
        IOLog("K60-AUDIO: shared GLINK not alive after 15s\n");
        return nullptr;
    }
    QcomGlinkChannel *ch = k60_glink_find_extra("adsp_apps");
    if (!ch) {
        const QcomGlinkClient cb = {glinkAudioState, glinkAudioReceive};
        ch = k60_glink_open_extra("adsp_apps", kGprIntentSize, kGprIntentCount, gGprIntents, &cb, nullptr, 1);
    }
    if (!ch) {
        IOLog("K60-AUDIO: failed to open/find adsp_apps\n");
        k60_glink_dump_unknown();
        return nullptr;
    }
    uint64_t end = nowMs() + 10000u;
    while (nowMs() < end && !__atomic_load_n(&gGprUp, __ATOMIC_ACQUIRE)) {
        IOSleep(25);
    }
    k60_glink_dump_unknown();
    if (!__atomic_load_n(&gGprUp, __ATOMIC_ACQUIRE)) {
        IOLog("K60-AUDIO: adsp_apps did not come up (up=%u open_sent=%u acked=%u remote=%u)\n",
              ch->up, ch->open_sent, ch->open_acked, ch->remote_open);
        return nullptr;
    }
    IOLog("K60-AUDIO: adsp_apps UP (no cross-thread poll)\n");
    return ch;
}

void audioProbeWorker(void *, wait_result_t) {
    unsigned mode = 0, driveSpksw = 0;
    PE_parse_boot_argn("k60_audio_probe", &mode, sizeof(mode));
    PE_parse_boot_argn("k60_audio_spksw", &driveSpksw, sizeof(driveSpksw));

    /* Let battery publish its first sample cleanly before audio starts. */
    IOSleep(6000);
    IOLog("K60-AUDIO: worker starting mode=%u spksw=%u\n", mode, driveSpksw);
    if (!ensureLocks()) {
        IOLog("K60-AUDIO: lock alloc failed\n");
        thread_terminate(current_thread());
        return;
    }

    probeSmmuAudio();
    GeniI2c paBus = {};
    Region tlmm;
    bool paOk = setupSmartPa(paBus, tlmm, mode >= 2u, driveSpksw != 0);

    QcomGlinkChannel *ch = waitForAudioChannel();
    if (ch && probeSpfReady(ch)) {
        IOLog("K60-AUDIO: SPF READY!\n");
        if (mode == 2u && paOk) {
            runStageA2Tone(ch, paBus, tlmm);
        } else if (mode >= 3u && paOk) {
            runStageA3Service(ch, paBus, tlmm);
        }
    }
    IOLog("K60-AUDIO: worker finished mode=%u\n", mode);
    thread_terminate(current_thread());
}

} // namespace

extern "C" IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type) {
    OSSharedPtr<IOBufferMemoryDescriptor> &m =
        type == ShengAudioMemoryControl ? gCtlBuf :
        type == ShengAudioMemoryOutput ? gOutRingBuf :
        type == ShengAudioMemoryInput ? gInRingBuf : gCtlBuf;
    if (type > ShengAudioMemoryInput || !m) return nullptr;
    m->retain();
    return m.get();
}

extern "C" int sheng_audio_request(uint32_t selector) {
    if (!gCtl) return -1;
    switch (selector) {
    case ShengAudioStartOutput: __atomic_or_fetch(&gWant, ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStopOutput:  __atomic_and_fetch(&gWant, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStartInput:
    case ShengAudioStopInput:   return 0; /* Mic Stage-A4 not wired yet */
    default:                    return -1;
    }
    if (gRxLock) IOLockWakeup(gRxLock, &gRingCount, false);
    return 0;
}

extern "C" void k60_audio_probe27_arm_glink(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("k60_audio_probe", &mode, sizeof(mode)) || mode == 0) {
        return;
    }
    ensureLocks();
    const QcomGlinkClient cb = {glinkAudioState, glinkAudioReceive};
    k60_glink_set_early_audio(&cb, nullptr, gGprIntents, kGprIntentSize, kGprIntentCount);
}

extern "C" void k60_audio_probe27_start(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("k60_audio_probe", &mode, sizeof(mode)) || mode == 0) {
        return;
    }
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) {
        return;
    }
    thread_t t = THREAD_NULL;
    if (kernel_thread_start(audioProbeWorker, nullptr, &t) == KERN_SUCCESS && t != THREAD_NULL) {
        thread_deallocate(t);
    } else {
        IOLog("K60-AUDIO: failed to start audio worker\n");
    }
}
