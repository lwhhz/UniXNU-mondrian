// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * Minimal K60 DSI0 DCS command writer for the iOS 27 backlight service.
 *
 * This is the transport half of drivers/PongAdreno/PongDsiPanel.cpp, which was
 * validated on the same board (brightness-19: slider changed DBV 0x4..0xfff).
 * K60 has no backlight IC; the panel's brightness is DSI DCS 0x51 (online
 * 12-bit DBV, two bytes high first).  The iOS 27 display path uses
 * GopFramebuffer + IOMobileFramebufferLegacy, so the old PongDsiPanel code is
 * not built.  Here we keep only the command FIFO transport: no panel bring-up
 * (the firmware GOP has already lit the panel), no 120 Hz timing switch, and no
 * clock/power changes.  If the DSI0 controller is not a running command-mode
 * DSI 2.x controller we leave the panel untouched and report that state.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <stdint.h>

namespace {

enum : uint32_t {
    DsiPa = 0x0ae94000u,
    DsiLen = 0x400,
    DsiHwVersion = 0x000,
    DsiCtrl = 0x004,
    DsiStatus = 0x008,
    DsiCmdDmaCtrl = 0x03c,
    DsiDmaCmdLength = 0x04c,
    DsiTrigCtrl = 0x084,
    DsiCmdDmaSwTrigger = 0x090,
    DsiIntCtrl = 0x110,
    DsiTpgCtrl = 0x15c,
    DsiTpgCmdDmaInitVal = 0x17c,
    DsiTpgDmaFifoReset = 0x1ec,
};

constexpr uint32_t DsiDmaBusy = 1u << 1;
constexpr uint32_t DsiMdpBusy = 1u << 2;
constexpr uint32_t DsiIntDmaDone = 1u << 0;
constexpr uint32_t DsiIntEnableBits = 0xaaaaaaaau;
constexpr uint32_t DsiTpgFifoOn = 3u << 16 | 1u << 2 | 1u << 1;
constexpr uint32_t DsiTrigSw = 4u;
constexpr uint32_t DsiMaxPayload = 60;

vm_offset_t gMap;
IOMemoryDescriptor *gDesc;
IOMemoryMap *gMapObj;
unsigned gFailures;
uint32_t gLastDbv;
bool gAttempted;
bool gReady;

inline uint32_t dsi_rd(uint32_t off)
{
    return *(volatile uint32_t *)(gMap + off);
}

inline void dsi_wr(uint32_t off, uint32_t v)
{
    *(volatile uint32_t *)(gMap + off) = v;
}

bool dsi_init(void)
{
    if (gAttempted) {
        return gReady;
    }
    gAttempted = true;
    gLastDbv = 0xffffffffu;
    if (!gMap) {
        gDesc = IOMemoryDescriptor::withPhysicalAddress(DsiPa, DsiLen, kIODirectionInOut);
        if (gDesc) {
            gMapObj = gDesc->map();
        }
        if (gMapObj) {
            gMap = (vm_offset_t)gMapObj->getVirtualAddress();
        }
    }
    if (!gMap) {
        printf("K60-DSI: no mapping of DSI0 at %#x\n", DsiPa);
        return false;
    }
    const uint32_t ver = dsi_rd(DsiHwVersion);
    const uint32_t ctl = dsi_rd(DsiCtrl);
    printf("K60-DSI: DSI0 version=0x%08x ctrl=0x%08x status=0x%08x dma_ctrl=0x%08x tpg=0x%08x\n",
        ver, ctl, dsi_rd(DsiStatus), dsi_rd(DsiCmdDmaCtrl), dsi_rd(DsiTpgCtrl));
    if ((ver >> 28) != 2 || (ctl & 5u) != 5u) {
        printf("K60-DSI: DSI0 is not a running command-mode DSI 2.x controller; no DCS\n");
        return false;
    }
    gReady = true;
    return true;
}

/* One DCS write: short 0x05/0x15 or long 0x39, virtual channel 0.  Same FIFO
 * flow as the validated PongDsiPanel.cpp bring-up path. */
int dsi_dcs(const uint8_t *buf, uint32_t len, bool lp)
{
    uint32_t words[2 + (DsiMaxPayload + 3) / 4];
    uint32_t n = 0, i;

    if (!gMap || !len || len > DsiMaxPayload) {
        return -1;
    }
    if (len <= 2) {
        words[n++] = 1u << 31 | (len == 1 ? 0x05u : 0x15u) << 16 |
            (len == 2 ? uint32_t(buf[1]) << 8 : 0u) | buf[0];
    } else {
        words[n++] = 1u << 31 | 1u << 30 | 0x39u << 16 | len;
        for (i = 0; i < len; i += 4) {
            uint32_t w = 0;
            for (uint32_t b = 0; b < 4 && i + b < len; ++b) {
                w |= uint32_t(buf[i + b]) << (8 * b);
            }
            words[n++] = w;
        }
    }
    const uint32_t bytes = n * 4;
    if (n & 1u) {
        words[n++] = 0; /* the FIFO takes an even number of words */
    }

    int rc = 0;
    for (i = 0; i < 250 && (dsi_rd(DsiStatus) & DsiDmaBusy); ++i) {
        IODelay(20);
    }
    if (dsi_rd(DsiStatus) & DsiDmaBusy) {
        rc = -2;
    } else {
        for (i = 0; i < 1000 && (dsi_rd(DsiStatus) & DsiMdpBusy); ++i) {
            IODelay(20);
        }
        const uint32_t tpg = dsi_rd(DsiTpgCtrl);
        const uint32_t dma = dsi_rd(DsiCmdDmaCtrl);
        const uint32_t trig = dsi_rd(DsiTrigCtrl);
        if ((trig & 0xfu) != DsiTrigSw) {
            dsi_wr(DsiTrigCtrl, (trig & ~0xfu) | DsiTrigSw);
        }
        dsi_wr(DsiIntCtrl, (dsi_rd(DsiIntCtrl) & DsiIntEnableBits) | DsiIntDmaDone);
        dsi_wr(DsiTpgCtrl, DsiTpgFifoOn);
        for (uint32_t w = 0; w < n; ++w) {
            dsi_wr(DsiTpgCmdDmaInitVal, words[w]);
        }
        dsi_wr(DsiCmdDmaCtrl, (dma & ~(1u << 31 | 1u << 30 | 1u << 26)) | 1u << 28 |
            (lp ? 1u << 26 : 0u));
        dsi_wr(DsiDmaCmdLength, bytes);
        dsi_wr(DsiCmdDmaSwTrigger, 1);
        bool done = false;
        for (i = 0; i < 1250 && !done; ++i) { /* 25 ms */
            done = (dsi_rd(DsiIntCtrl) & DsiIntDmaDone) != 0;
            if (!done) {
                IODelay(20);
            }
        }
        if (!(dsi_rd(DsiStatus) & DsiDmaBusy)) {
            dsi_wr(DsiIntCtrl, (dsi_rd(DsiIntCtrl) & DsiIntEnableBits) | DsiIntDmaDone);
            dsi_wr(DsiTpgCtrl, 0);
            dsi_wr(DsiTpgDmaFifoReset, 1);
            IODelay(1);
            dsi_wr(DsiTpgDmaFifoReset, 0);
            dsi_wr(DsiTpgCtrl, tpg);
            dsi_wr(DsiCmdDmaCtrl, dma);
            if ((trig & 0xfu) != DsiTrigSw) {
                dsi_wr(DsiTrigCtrl, trig);
            }
        }
        if (!done) {
            rc = -3;
        }
    }
    if (rc) {
        ++gFailures;
        if (gFailures <= 8) {
            printf("K60-DSI: DCS 0x%02x (%u bytes) failed %d status=0x%x int=0x%x\n",
                buf[0], len, rc, dsi_rd(DsiStatus), dsi_rd(DsiIntCtrl));
        }
    }
    return rc;
}

} // namespace

extern "C" bool k60_dsi_init(void);
extern "C" int k60_dsi_set_dbv(uint32_t dbv);
extern "C" int k60_dsi_panel_on(void);
extern "C" int k60_dsi_panel_off(void);
extern "C" uint32_t k60_dsi_last_dbv(void);

extern "C" bool
k60_dsi_init(void)
{
    return dsi_init();
}

/* 0..0xfff; 12-bit DBV, most significant byte first (bl-inverted-dbv wire
 * order on this panel, as validated by brightness-19). */
extern "C" int
k60_dsi_set_dbv(uint32_t dbv)
{
    if (!dsi_init()) {
        return -1;
    }
    if (dbv > 0xfff) {
        dbv = 0xfff;
    }
    uint8_t payload[3] = { 0x51, (uint8_t)(dbv >> 8), (uint8_t)dbv };
    const int rc = dsi_dcs(payload, sizeof(payload), false);
    if (rc == 0) {
        gLastDbv = dbv;
    }
    return rc;
}

extern "C" uint32_t
k60_dsi_last_dbv(void)
{
    return gLastDbv;
}

/* True panel wake: DCS 0x11 Sleep Out, 120 ms, DCS 0x29 Display On, 20 ms.
 * The caller sends the brightness after this returns. */
extern "C" int
k60_dsi_panel_on(void)
{
    uint8_t sleep_out = 0x11;
    uint8_t display_on = 0x29;
    int rc;

    if (!dsi_init()) {
        return -1;
    }
    rc = dsi_dcs(&sleep_out, 1, false);
    if (rc != 0) {
        return rc;
    }
    IODelay(120 * 1000);
    rc = dsi_dcs(&display_on, 1, false);
    if (rc != 0) {
        return rc;
    }
    IODelay(20 * 1000);
    return 0;
}

/* True panel sleep: DCS 0x28 Display Off, 20 ms, DCS 0x10 Enter Sleep, 100 ms
 * (the live m11a term sequence).  DBV 0 alone is not a panel sleep. */
extern "C" int
k60_dsi_panel_off(void)
{
    uint8_t display_off = 0x28;
    uint8_t sleep_in = 0x10;
    int rc;

    if (!dsi_init()) {
        return -1;
    }
    rc = dsi_dcs(&display_off, 1, false);
    if (rc != 0) {
        return rc;
    }
    IODelay(20 * 1000);
    rc = dsi_dcs(&sleep_in, 1, false);
    if (rc != 0) {
        return rc;
    }
    IODelay(100 * 1000);
    return 0;
}
