// SPDX-License-Identifier: BSD-2-Clause-Patent
// Redmi K60 (mondrian) iOS 27 NativeLegacyDisplay probe & real IOSurface bridge.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/thread.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/libkern.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <ptrauth.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);
int PE_initialize_console(PE_Video *newInfo, int op);
extern uintptr_t const k60_disp_init_start[] __asm__("section$start$__DATA$__k60_disp_init");
extern uintptr_t const k60_disp_init_end[] __asm__("section$end$__DATA$__k60_disp_init");

IOService *native_legacy_display_allocate(void);

// Real com.apple.iokit.IOSurface bindings (original-bindings.S / original-addresses.S)
OSObject *native_legacy_surface_create(OSObject *root, void *client, OSDictionary *props);
int native_legacy_surface_allocate(OSObject *surface);
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *surface);

// Counters for diagnostics
extern volatile uint32_t native_legacy_swapstat[16];
extern void k60_print_live_daemons(void);
extern void k60_sample_ui_stacks(void);
extern void k60_dump_exec_ring(void);
// Run 44: last mach sends made by SpringBoard (ring fed by ipc_kmsg.c hook)
extern void k60_dump_msgsend_ring(void);
extern void k60_list_launchdaemons(const char *path);
extern void k60_dump_file(const char *path);
extern void k60_applebacklight_stub_start(void);
extern void k60_touch_probe_start(void);
extern void k60_gpu_probe_start(void) __attribute__((weak_import));
// Run 40: cryptex OS view state, exported by zzyb-native-cryptex-os-view.patch
extern volatile int native_cryptex_os_stage;
extern volatile int native_cryptex_os_status;

volatile uint32_t k60_disp_stage = 0;
volatile uint32_t k60_disp_start_ok = 0;
volatile uint32_t k60_disp_def_ok = 0;
volatile uint32_t k60_disp_dt_ok = 0;
volatile uint32_t k60_disp_pm_rc = 0xdeadbeefU;
volatile uint32_t k60_disp_pm_step = 0;
volatile uint32_t k60_disp_pm_ord = 0;
volatile uint32_t k60_disp_clients = 0;
volatile uint32_t k60_disp_swaps_ok = 0;
volatile uint32_t k60_disp_swaps_rej = 0;
volatile uint32_t k60_disp_transfers = 0;
volatile uint32_t k60_disp_retires = 0;
volatile uint32_t k60_disp_vsyncs = 0;
volatile uint32_t k60_disp_last_rej_reason = 0;
volatile uint32_t k60_disp_last_upd = 0;
volatile uint32_t k60_disp_last_dis = 0;
volatile uint32_t k60_disp_last_bg = 0;
volatile uint32_t k60_disp_last_opts = 0;
volatile uint32_t k60_disp_last_dim_w = 0;
volatile uint32_t k60_disp_last_dim_h = 0;
volatile uint32_t k60_disp_last_surf_w = 0;
volatile uint32_t k60_disp_last_surf_h = 0;
volatile uint32_t k60_disp_last_surf_fmt = 0;
volatile uint32_t k60_disp_last_surf_planes = 0;
volatile uint64_t k60_disp_last_surf_stride = 0;
volatile uint64_t k60_disp_last_surf_alloc = 0;
volatile uint64_t k60_disp_last_surf_desc = 0;
volatile uint32_t k60_disp_last_xfer_rc = 0;
volatile uint32_t k60_disp_last_smask = 0;
volatile uint32_t k60_disp_last_r0w = 0;
volatile uint32_t k60_disp_last_r0h = 0;

static bool g_display_started = false;
static bool g_scanout_claimed = false;
static IOService *g_provider = nullptr;
static IOService *g_display = nullptr;

// The display work loop writes cumulative counters. The heartbeat reads them
// atomically so timing never logs or takes a lock in the pixel-copy path.
static uint64_t k60_copy_count, k60_copy_us, k60_copy_bytes, k60_copy_max_us;
static uint64_t k60_copy_over_16ms, k60_copy_over_33ms, k60_copy_over_100ms;
static uint64_t k60_present_count, k60_present_last, k60_present_max_gap_us;

static uint64_t k60_display_clock(void) {
    uint64_t ticks;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(ticks));
    return ticks;
}

static uint64_t k60_display_microseconds(uint64_t ticks) {
    uint64_t frequency;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    return ticks / frequency * 1000000 + ticks % frequency * 1000000 / frequency;
}

static void k60_display_maximum(uint64_t *counter, uint64_t value) {
    uint64_t previous = __atomic_load_n(counter, __ATOMIC_RELAXED);
    while (previous < value &&
           !__atomic_compare_exchange_n(counter, &previous, value, false,
                                        __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
}

static void k60_display_performance(void) {
    static uint64_t previous_time, previous_copies, previous_us, previous_bytes;
    static uint64_t previous_presents, previous_16ms, previous_33ms, previous_100ms;
    const uint64_t now = k60_display_clock();
    const uint64_t elapsed_us = previous_time ? k60_display_microseconds(now - previous_time) : 0;
    const uint64_t copies = __atomic_load_n(&k60_copy_count, __ATOMIC_RELAXED);
    const uint64_t copy_us = __atomic_load_n(&k60_copy_us, __ATOMIC_RELAXED);
    const uint64_t bytes = __atomic_load_n(&k60_copy_bytes, __ATOMIC_RELAXED);
    const uint64_t presents = __atomic_load_n(&k60_present_count, __ATOMIC_RELAXED);
    const uint64_t over16 = __atomic_load_n(&k60_copy_over_16ms, __ATOMIC_RELAXED);
    const uint64_t over33 = __atomic_load_n(&k60_copy_over_33ms, __ATOMIC_RELAXED);
    const uint64_t over100 = __atomic_load_n(&k60_copy_over_100ms, __ATOMIC_RELAXED);
    const uint64_t count = copies - previous_copies;
    const uint64_t maximum = __atomic_exchange_n(&k60_copy_max_us, 0, __ATOMIC_RELAXED);
    const uint64_t gap = __atomic_exchange_n(&k60_present_max_gap_us, 0, __ATOMIC_RELAXED);
    if (elapsed_us) {
        // Completed CPU transfers measure submissions to the GOP memory, not panel vblank.
        printf("K60-PERF: window_us=%llu presents=%llu fps_milli=%llu copies=%llu copy_mean_us=%llu copy_max_us=%llu copy_bytes=%llu over16=%llu over33=%llu over100=%llu present_max_gap_us=%llu\n",
               elapsed_us, presents - previous_presents,
               (presents - previous_presents) * 1000000000 / elapsed_us,
               count, count ? (copy_us - previous_us) / count : 0, maximum,
               bytes - previous_bytes, over16 - previous_16ms, over33 - previous_33ms,
               over100 - previous_100ms, gap);
    }
    previous_time = now;
    previous_copies = copies;
    previous_us = copy_us;
    previous_bytes = bytes;
    previous_presents = presents;
    previous_16ms = over16;
    previous_33ms = over33;
    previous_100ms = over100;
}

static void k60_disp_heartbeat_thread(void *arg, wait_result_t wres) {
    (void)arg; (void)wres;
    for (unsigned tick = 1; ; ++tick) {
        IOSleep(15000);
        k60_display_performance();
        uint32_t req = 0, pwr = 0;
        const void *hd = nullptr, *vsc = nullptr;
        if (g_display) {
            const uint8_t *d = reinterpret_cast<const uint8_t *>(g_display);
            memcpy(&req, d + 7180, sizeof(req));
            memcpy(&pwr, d + 7184, sizeof(pwr));
            memcpy(&hd, d + 6728, sizeof(hd));
            memcpy(&vsc, d + 6840, sizeof(vsc));
        }
        printf("K60-DISP-LIVE[%us]: cl=%u req=%u pwr=%u hd=%u vsc=%u pm=%u/%u/0x%x cli=%u ok=%u rej=%u xfer=%u(0x%x) ret=%u vs=%u ss=%u/%u/%u/%u/%u\n",
               tick * 15, g_scanout_claimed ? 1U : 0U, (unsigned)req, (unsigned)pwr, hd ? 1U : 0U, vsc ? 1U : 0U,
               (unsigned)k60_disp_pm_step, (unsigned)k60_disp_pm_ord, (unsigned)k60_disp_pm_rc,
               (unsigned)k60_disp_clients, (unsigned)k60_disp_swaps_ok, (unsigned)k60_disp_swaps_rej,
               (unsigned)k60_disp_transfers, (unsigned)k60_disp_last_xfer_rc,
               (unsigned)k60_disp_retires, (unsigned)k60_disp_vsyncs,
               (unsigned)native_legacy_swapstat[0], (unsigned)native_legacy_swapstat[1],
               (unsigned)native_legacy_swapstat[2], (unsigned)native_legacy_swapstat[3],
               (unsigned)native_legacy_swapstat[4]);
        if (k60_disp_swaps_rej > 0) {
            printf("K60-DISP-REJ: r=%u sm=0x%x masks=%x/%x/%x opts=%x dims=%ux%u r0=%ux%u surf=%ux%u fmt=0x%08x pl=%u str=%llu\n",
                   (unsigned)k60_disp_last_rej_reason, (unsigned)k60_disp_last_smask,
                   (unsigned)k60_disp_last_upd, (unsigned)k60_disp_last_dis, (unsigned)k60_disp_last_bg,
                   (unsigned)k60_disp_last_opts, (unsigned)k60_disp_last_dim_w, (unsigned)k60_disp_last_dim_h,
                   (unsigned)k60_disp_last_r0w, (unsigned)k60_disp_last_r0h,
                   (unsigned)k60_disp_last_surf_w, (unsigned)k60_disp_last_surf_h,
                   (unsigned)k60_disp_last_surf_fmt, (unsigned)k60_disp_last_surf_planes,
                   (unsigned long long)k60_disp_last_surf_stride);
        }
        k60_print_live_daemons();

        // Run 34 sampling fix: Run 33 gated the UI stack sampler on transfers <= 2,
        // but the boot froze at transfers == 3, so the sampler never fired and we
        // got zero stacks. Now sample on a real stall (120s without a new frame)
        // plus fixed checkpoints, bounded to 6 dumps per boot.
        static uint32_t k60_last_xfer = 0xffffffffU;
        static unsigned k60_stall_ticks = 0;
        static unsigned k60_samples = 0;
        if (k60_disp_transfers == k60_last_xfer) {
            k60_stall_ticks++;
        } else {
            k60_stall_ticks = 0;
            k60_last_xfer = k60_disp_transfers;
        }
        bool due = false;
        if (tick >= 8 && k60_samples < 6) {
            if (k60_stall_ticks == 8) {
                due = true;
            } else if (tick == 20 || tick == 40 || tick == 60 || tick == 80) {
                due = true;
            }
        }
        if (due) {
            printf("K60-STACK-TRIG: tick=%u xfer=%u stall=%u sample=%u\n",
                   tick, (unsigned)k60_disp_transfers, k60_stall_ticks, k60_samples + 1);
            k60_sample_ui_stacks();
            // Run 44: show which messages SpringBoard was sending around the stall
            k60_dump_msgsend_ring();
            k60_samples++;
        }

        // Run 35: dump the last 64 exec()s at 300s and 450s.  Bracketing the
        // AMFI "Constraint not matched" lines by exec sequence number tells us
        // which launch the constraint check is rejecting.
        if (tick == 20 || tick == 30) {
            k60_dump_exec_ring();
        }

        // Run 37: list the launchd job plists the device actually sees, so the
        // "should run" set can be diffed against the spawn ring.
        if (tick == 12 || tick == 30) {
            printf("K60-CRYPTEX stage=%d status=%d\n",
                   (int)native_cryptex_os_stage, (int)native_cryptex_os_status);
            // Run 47: what does the identity chain actually report?  hw.target
            // returning EINVAL is a known launchd/SpringBoard killer elsewhere.
            if (tick == 12) {
                char k60_tgt[64] = {0}, k60_prod[64] = {0};
                char k60_mach[64] = {0}, k60_model[64] = {0};
                unsigned int ok_t = PEGetTargetName(k60_tgt, 63);
                unsigned int ok_p = PEGetProductName(k60_prod, 63);
                unsigned int ok_m = PEGetMachineName(k60_mach, 63);
                unsigned int ok_o = PEGetModelName(k60_model, 63);
                printf("K60-HWID target=%u:%s product=%u:%s machine=%u:%s model=%u:%s\n",
                       ok_t, k60_tgt, ok_p, k60_prod, ok_m, k60_mach, ok_o, k60_model);
            }
            // Run 41: did the 0218 init block (keybag write + cryptex view) ever run?
            k60_list_launchdaemons("/private/var/keybags");
            k60_dump_file("/private/var/keybags/systembag.kb");
            k60_list_launchdaemons("/private/preboot/Cryptexes/OS/System/Library/LaunchAgents");
            // Run 44: control group - LaunchDaemons is known to hold ~622 entries.
            // If this still lists entries after the cryptex view exists, then
            // LaunchAgents really is empty; if it collapsed to 0, the union view
            // is what broke, not the directory content.
            k60_list_launchdaemons("/System/Library/LaunchDaemons");
            k60_list_launchdaemons("/System/Library/LaunchAgents");
        }

        // Run 38: dump the job plists that matter for the stall, byte-exact.
        if (tick == 31) {
            k60_dump_file("/System/Library/LaunchDaemons/com.apple.SpringBoard.plist");
            k60_dump_file("/System/Library/LaunchDaemons/com.apple.purplebuddy.budd.plist");
            k60_dump_file("/System/Library/LaunchDaemons/com.apple.watchdogd.plist");
        }
    }
}

static bool set_u32(OSDictionary *dict, const char *key, uint32_t val) {
    OSNumber *num = OSNumber::withNumber(val, 32);
    if (!num) return false;
    bool ok = dict->setObject(key, num);
    num->release();
    return ok;
}

OSObject *native_legacy_default_surface_create(OSObject *root, uint32_t width, uint32_t height) {
    if (!root || !width || !height) return nullptr;
    uint32_t stride = (width * 4U + 63U) & ~63U;
    uint32_t alloc_sz = stride * height;
    OSDictionary *props = OSDictionary::withCapacity(8);
    if (!props) return nullptr;
    bool ok = set_u32(props, "IOSurfaceWidth", width) &&
              set_u32(props, "IOSurfaceHeight", height) &&
              set_u32(props, "IOSurfaceBytesPerElement", 4) &&
              set_u32(props, "IOSurfaceBytesPerRow", stride) &&
              set_u32(props, "IOSurfaceAllocSize", alloc_sz) &&
              set_u32(props, "IOSurfacePixelFormat", 0x42475241U);
    OSObject *surface = nullptr;
    if (ok) {
        surface = native_legacy_surface_create(root, nullptr, props);
        if (surface && !native_legacy_surface_descriptor(surface)) {
            int rc = native_legacy_surface_allocate(surface);
            kprintf("K60-DISP: default surface allocate rc=%d desc=%p\n",
                    rc, native_legacy_surface_descriptor(surface));
        }
    }
    props->release();
    if (surface && native_legacy_surface_descriptor(surface)) {
        k60_disp_def_ok = 1;
    }
    printf("K60-DISP: default surface %ux%u stride=%u -> %p (desc=%p)\n",
           width, height, stride, surface,
           surface ? native_legacy_surface_descriptor(surface) : nullptr);
    return surface;
}

__attribute__((noreturn)) void native_legacy_backend_guard(unsigned slot, void *self, void *lr) {
    panic("K60-DISP: unimplemented IOMobileFramebufferLegacy leaf slot %u self=%p lr=%p",
          slot, self, lr);
}

bool native_legacy_gop_mapping_observed(IOService *disp, IOMemoryMap *map, uint32_t w, uint32_t h) {
    printf("K60-DISP: GOP mapped disp=%p %ux%u pa=0x%llx va=0x%llx len=0x%llx\n",
           disp, w, h,
           map ? (unsigned long long)map->getPhysicalAddress() : 0ULL,
           map ? (unsigned long long)map->getVirtualAddress() : 0ULL,
           map ? (unsigned long long)map->getLength() : 0ULL);
    return true;
}

void native_legacy_registration_observed(IOService *disp) {
    k60_disp_stage = 5;
    printf("K60-DISP: IOMobileFramebufferLegacy REGISTERED (%p)\n", disp);
}

void native_legacy_swap_stage(unsigned stage) { (void)stage; }

void native_legacy_client_enter(task_t task, uint32_t type) {
    if (k60_disp_clients < 6) {
        kprintf("K60-DISP: newUserClient enter task=%p type=%u\n", task, type);
    }
}

void native_legacy_client_observed(IOReturn status, IOUserClient *client) {
    k60_disp_clients = k60_disp_clients + 1;
    if (k60_disp_clients <= 4 || status != kIOReturnSuccess) {
        printf("K60-DISP: newUserClient #%u status=0x%x client=%p\n",
               (unsigned)k60_disp_clients, (unsigned)status, client);
    }
}

void native_legacy_pm_observed(unsigned step, IOReturn status, unsigned long ordinal) {
    k60_disp_pm_step = step;
    k60_disp_pm_ord = (uint32_t)ordinal;
    k60_disp_pm_rc = (uint32_t)status;
    printf("K60-DISP: PM step=%u status=0x%x ordinal=%lu\n", step, (unsigned)status, ordinal);
}

void native_legacy_frame_observed(unsigned kind, uint64_t count, uint64_t minx,
                                  uint64_t miny, uint64_t maxx, uint64_t maxy) {
    if (k60_disp_transfers < 4) {
        kprintf("K60-DISP: frame kind=%u nonblack=%llu bbox=[%llu,%llu..%llu,%llu]\n",
                kind, (unsigned long long)count,
                (unsigned long long)minx, (unsigned long long)miny,
                (unsigned long long)maxx, (unsigned long long)maxy);
    }
}

void native_legacy_frame_colors_observed(const uint32_t *colors, const uint64_t *counts, uint64_t other) {
    (void)colors; (void)counts; (void)other;
}

void native_legacy_swap_validation_observed(bool accepted, unsigned reason,
                                            const void *req, const void *surf) {
    if (accepted) {
        k60_disp_swaps_ok = k60_disp_swaps_ok + 1;
        if (k60_disp_swaps_ok <= 3) {
            kprintf("K60-DISP: swap validated #%u reason=%u req=%p surf=%p\n",
                    (unsigned)k60_disp_swaps_ok, reason, req, surf);
        }
    } else {
        k60_disp_swaps_rej = k60_disp_swaps_rej + 1;
        k60_disp_last_rej_reason = reason;
        if (req) {
            const uint8_t *b = reinterpret_cast<const uint8_t *>(req);
            uint32_t u = 0, d = 0, bg = 0, o0 = 0, o1 = 0, o2 = 0, dw = 0, dh = 0;
            uint32_t r0[4] = {};
            void *surfs[4] = {};
            memcpy(&u, b + 984, 4);
            memcpy(&d, b + 988, 4);
            memcpy(&bg, b + 992, 4);
            memcpy(&o0, b + 996, 4);
            memcpy(&o1, b + 1000, 4);
            memcpy(&o2, b + 1004, 4);
            memcpy(&dw, b + 1008, 4);
            memcpy(&dh, b + 1012, 4);
            memcpy(r0, b + 17, sizeof(r0));
            memcpy(surfs, b + 2944, sizeof(surfs));
            uint32_t sm = 0;
            for (unsigned i = 0; i < 4; ++i) {
                if (surfs[i]) sm |= (1U << i);
            }
            k60_disp_last_smask = sm;
            k60_disp_last_r0w = r0[2];
            k60_disp_last_r0h = r0[3];
            k60_disp_last_upd = u;
            k60_disp_last_dis = d;
            k60_disp_last_bg = bg;
            k60_disp_last_opts = o0 | o1 | o2;
            k60_disp_last_dim_w = dw;
            k60_disp_last_dim_h = dh;
        }
        if (k60_disp_swaps_rej <= 4) {
            printf("K60-DISP: swap REJECTED #%u reason=%u req=%p surf=%p masks=%x/%x/%x dims=%ux%u\n",
                   (unsigned)k60_disp_swaps_rej, reason, req, surf,
                   (unsigned)k60_disp_last_upd, (unsigned)k60_disp_last_dis,
                   (unsigned)k60_disp_last_bg, (unsigned)k60_disp_last_dim_w,
                   (unsigned)k60_disp_last_dim_h);
        }
    }
}

void native_legacy_surface_rejected(uint64_t w, uint64_t h, uint32_t fmt, uint32_t planes,
                                    uint64_t stride, uint64_t alloc, uint64_t desc_len) {
    k60_disp_last_surf_w = (uint32_t)w;
    k60_disp_last_surf_h = (uint32_t)h;
    k60_disp_last_surf_fmt = fmt;
    k60_disp_last_surf_planes = planes;
    k60_disp_last_surf_stride = stride;
    k60_disp_last_surf_alloc = alloc;
    k60_disp_last_surf_desc = desc_len;
    if (k60_disp_swaps_rej <= 4) {
        printf("K60-DISP: surface rejected %llux%llu fmt=0x%08x planes=%u stride=%llu alloc=%llu desc=%llu\n",
               (unsigned long long)w, (unsigned long long)h, fmt, planes,
               (unsigned long long)stride, (unsigned long long)alloc, (unsigned long long)desc_len);
    }
}

IOOptionBits native_legacy_scanout_cache_mode(void) {
    unsigned write_combine = 0;
    PE_parse_boot_argn("k60_fb_wc", &write_combine, sizeof(write_combine));
    IOOptionBits mode = write_combine == 1 ? kIOMapWriteCombineCache : kIOMapInhibitCache;
    printf("K60-DISP: GOP cache mode=0x%x write_combine=%u\n",
           (unsigned)mode, write_combine == 1);
    return mode;
}

bool native_legacy_prepare_scanout(void) {
    if (!g_scanout_claimed) {
        g_scanout_claimed = true;
        printf("K60-DISP: claiming GOP scanout (releasing text console)\n");
        PE_initialize_console(nullptr, kPEReleaseScreen);
    }
    return true;
}

void native_legacy_transfer_observed(IOReturn status, const void *req, uint64_t bytes) {
    k60_disp_transfers = k60_disp_transfers + 1;
    k60_disp_last_xfer_rc = (uint32_t)status;
    if (status == kIOReturnSuccess) {
        const uint64_t now = k60_display_clock();
        const uint64_t previous = __atomic_exchange_n(&k60_present_last, now, __ATOMIC_RELAXED);
        if (previous) k60_display_maximum(&k60_present_max_gap_us,
                                         k60_display_microseconds(now - previous));
        __atomic_fetch_add(&k60_present_count, 1, __ATOMIC_RELAXED);
    }
    if (k60_disp_transfers <= 5 || status != kIOReturnSuccess) {
        printf("K60-DISP: transfer #%u status=0x%x req=%p bytes=%llu\n",
               (unsigned)k60_disp_transfers, (unsigned)status, req, (unsigned long long)bytes);
    }
}

void native_legacy_copy_timing_observed(uint64_t ticks, uint64_t bytes) {
    const uint64_t microseconds = k60_display_microseconds(ticks);
    __atomic_fetch_add(&k60_copy_us, microseconds, __ATOMIC_RELAXED);
    __atomic_fetch_add(&k60_copy_bytes, bytes, __ATOMIC_RELAXED);
    if (microseconds > 16667) __atomic_fetch_add(&k60_copy_over_16ms, 1, __ATOMIC_RELAXED);
    if (microseconds > 33333) __atomic_fetch_add(&k60_copy_over_33ms, 1, __ATOMIC_RELAXED);
    if (microseconds > 100000) __atomic_fetch_add(&k60_copy_over_100ms, 1, __ATOMIC_RELAXED);
    k60_display_maximum(&k60_copy_max_us, microseconds);
    __atomic_fetch_add(&k60_copy_count, 1, __ATOMIC_RELAXED);
}

void native_legacy_retirement_observed(IOService *disp) {
    (void)disp;
    k60_disp_retires = k60_disp_retires + 1;
    if (k60_disp_retires <= 3) {
        kprintf("K60-DISP: swap retired #%u\n", (unsigned)k60_disp_retires);
    }
}

bool native_legacy_gpu_offer(void *display, IOMemoryDescriptor *mem, uint64_t stride,
                             uint32_t width, uint32_t height, uint32_t format) {
    (void)display; (void)mem; (void)stride; (void)width; (void)height; (void)format;
    return false;
}

void native_legacy_gpu_fallback_observed(int status) { (void)status; }

void native_legacy_vsync_observed(unsigned event, unsigned hz) {
    if (event == 1) {
        k60_disp_vsyncs = k60_disp_vsyncs + 1;
    } else if (event == 4 || event == 0) {
        kprintf("K60-DISP: vsync event=%u hz=%u\n", event, hz);
    }
}

void native_legacy_display_probe(void) {
    // Early probe before IOBSD; actual startup runs in native_legacy_display_late_probe().
}

void native_legacy_display_late_probe(void) {
    if (g_display_started) return;
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("offline-legacy-gop", &enabled, sizeof(enabled)) || enabled != 1) {
        return;
    }
    g_display_started = true;
    k60_disp_stage = 1;

    kern_return_t surf_kr = OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");
    kern_return_t gfx_kr = OSKextLoadKextWithIdentifier("com.apple.iokit.IOMobileGraphicsFamily");
    printf("K60-DISP: load IOSurface=0x%x IOMobileGraphicsFamily=0x%x\n",
           (unsigned)surf_kr, (unsigned)gfx_kr);
    if (gfx_kr != KERN_SUCCESS) {
        return;
    }

    // Initialize NativeLegacyDisplay's OSMetaClass AFTER IOMobileGraphicsFamily's gMetaClass is ready,
    // properly bracketed with OSMetaClass::preModLoad / postModLoad so className becomes an OSSymbol.
    void *mod_handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!mod_handle) {
        printf("K60-DISP: OSMetaClass::preModLoad failed\n");
        return;
    }
    for (const uintptr_t *p = k60_disp_init_start; p < k60_disp_init_end; ++p) {
        void *raw = ptrauth_strip((void *)(*p), ptrauth_key_asia);
        if (raw) {
            void (*ctor)(void) = (void (*)(void))ptrauth_sign_unauthenticated(raw, ptrauth_key_asia, 0);
            ctor();
        }
    }
    IOReturn post_rc = OSMetaClass::postModLoad(mod_handle);
    if (post_rc != kIOReturnSuccess) {
        printf("K60-DISP: OSMetaClass::postModLoad failed rc=0x%x\n", (unsigned)post_rc);
        return;
    }
    k60_disp_stage = 2;

    PE_Video video = {};
    if (PE_current_console(&video) != 0 || !video.v_baseAddr || !video.v_width || !video.v_height) {
        printf("K60-DISP: PE_current_console invalid (base=0x%lx %lux%lu)\n",
               video.v_baseAddr, video.v_width, video.v_height);
        return;
    }
    uint64_t fb_len = (uint64_t)video.v_rowBytes * (uint64_t)video.v_height;
    printf("K60-DISP: GOP %lux%lu depth=%lu rowBytes=%lu display=%lu rot=%u pa=0x%lx len=0x%llx\n",
           video.v_width, video.v_height, video.v_depth, video.v_rowBytes,
           video.v_display, (unsigned)video.v_rotate, video.v_baseAddr, (unsigned long long)fb_len);

    // Publish /chosen display-scale=3 and display-rotation=0 for MobileGestalt / FrontBoardServices.
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        uint32_t scale = 3;
        uint32_t rot = 0;
        chosen->setProperty("display-scale", &scale, sizeof(scale));
        chosen->setProperty("display-rotation", &rot, sizeof(rot));
        chosen->release();
    }

    IOService *platform = IOService::getPlatform();
    IOService *provider = new IOService;
    if (!provider || !provider->init()) {
        OSSafeReleaseNULL(provider);
        kprintf("K60-DISP: provider init failed\n");
        return;
    }
    provider->setName("display-subsystem");
    if (OSData *dt_str = OSData::withBytes("display-subsystem", sizeof("display-subsystem"))) {
        provider->setProperty("device_type", dt_str);
        provider->setProperty("compatible", dt_str);
        dt_str->release();
    }
    IODeviceMemory *mem = IODeviceMemory::withRange(video.v_baseAddr, fb_len);
    OSArray *mem_arr = mem ? OSArray::withObjects((const OSObject **)&mem, 1) : nullptr;
    if (!mem || !mem_arr) {
        OSSafeReleaseNULL(mem);
        OSSafeReleaseNULL(mem_arr);
        provider->release();
        kprintf("K60-DISP: failed to create GOP device memory\n");
        return;
    }
    provider->setDeviceMemory(mem_arr);
    mem_arr->release();
    mem->release();
    if (IORegistryEntry *armio = IORegistryEntry::fromPath("/arm-io", gIODTPlane)) {
        if (provider->attachToParent(armio, gIODTPlane)) {
            k60_disp_dt_ok = 1;
        }
        armio->release();
    }
    if (platform) {
        provider->attach(platform);
    }
    provider->registerService();
    g_provider = provider;
    k60_disp_stage = 3;

    IOService *display = native_legacy_display_allocate();
    if (!display) {
        kprintf("K60-DISP: native_legacy_display_allocate failed\n");
        return;
    }
    bool inited = display->init(nullptr);
    bool attached = inited && display->attach(provider);
    if (attached && k60_disp_dt_ok) {
        if (display->attachToParent(provider, gIODTPlane)) {
            k60_disp_dt_ok = 2;
        }
    }
    bool started = attached && display->start(provider);
    k60_disp_start_ok = started ? 1 : 0;
    printf("K60-DISP: display=%p init=%d attach=%d dt=%u start=%d\n",
           display, (int)inited, (int)attached, (unsigned)k60_disp_dt_ok, (int)started);
    if (started) {
        g_display = display;
        if (k60_disp_stage < 4) k60_disp_stage = 4;
        thread_t hb = THREAD_NULL;
        if (kernel_thread_start(k60_disp_heartbeat_thread, nullptr, &hb) == KERN_SUCCESS && hb != THREAD_NULL) {
            thread_deallocate(hb);
        }
    } else {
        if (attached) display->detach(provider);
        display->release();
    }
    k60_applebacklight_stub_start();
    k60_touch_probe_start();
    if (&k60_gpu_probe_start) k60_gpu_probe_start();
}

} // extern "C"
