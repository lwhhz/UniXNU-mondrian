// SPDX-License-Identifier: BSD-2-Clause-Patent
// The sheng built-in audio device for the iOS audio server: one device with a stereo output stream (the six speakers) and a mono input
// stream (the microphones). Samples move through rings shared with the kernel service ShengAudio (package/ShengAudioAbi.h); the service
// feeds the audio DSP. Objects: the plug-in (1), the device (2), the output stream (3), the input stream (4), the output volume (5).
#include <CoreAudio/AudioServerPlugIn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <dlfcn.h>
#if __has_feature(ptrauth_calls)
#include <ptrauth.h>
#endif
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <mach/mach.h>
#include <mach/thread_policy.h>
#include <math.h>
#include <stddef.h>
#include <pthread.h>
#include <dirent.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <mach-o/dyld.h>
#include <os/log.h>
#include "ShengAudioAbi.h"

enum {kPlugIn = kAudioObjectPlugInObject, kDevice = 2, kOutStream = 3, kInStream = 4, kVolume = 5};
#define kPlugInBundleID "org.unixnu.sheng.audio"
#define kDeviceUID "ShengAudioDevice"
#define kModelUID "ShengAudioModel"
static const Float64 kRate = SHENG_AUDIO_RATE;
// The time stamp period. It must exceed the safety offset plus an IO cycle, or the audio server never runs IO (i543: 8192, no writes).
static const UInt32 kZeroPeriod = SHENG_AUDIO_RING_FRAMES;
// The time stamps start at the frame IO started on, as in Apple's sample driver, not on a grid from boot: the audio server took the first
// stamp, up to a period old, for the start, and wrote that much late (least write-ahead -734 frames with a 16384 period, i539; about
// -9700 with 65536, i540 to i542). Sample times stay those of the shared timeline. Playback is smooth this way (i544); i545 went back to
// the grid with a 32768 period and SimpleIIR, and both directions stuttered.
static uint64_t gZeroOrigin, gZeroSeed;

static AudioServerPlugInHostRef gHost;
static pthread_mutex_t gLock = PTHREAD_MUTEX_INITIALIZER;
static atomic_uint gRefs = 1;
static io_connect_t gConnect;
static ShengAudioControl *gControl;
static int16_t *gOut, *gIn;
static UInt32 gIoUsers;
static UInt32 gExsm;
static Float32 gVolume = 1.0f;   // the volume control's scalar (slider position)
static Float64 gHostTicksPerFrame;
static void setHostClock(void);

// ---- Kernel service ------------------------------------------------------------------------------------------------------------
static int mapType(uint32_t type, void **out) {
    mach_vm_address_t address = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(gConnect, type, mach_task_self(), &address, &size, kIOMapAnywhere) != kIOReturnSuccess) return -1;
    *out = (void *)(uintptr_t)address;
    return 0;
}
static int connectService(void) {
    if (gControl) return 0;
    io_service_t service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(SHENG_AUDIO_CLASS));
    if (!service) return -1;
    kern_return_t kr = IOServiceOpen(service, mach_task_self(), 0, &gConnect);
    IOObjectRelease(service);
    if (kr != KERN_SUCCESS) return -1;
    void *control = NULL, *out = NULL, *in = NULL;
    if (mapType(ShengAudioMemoryControl, &control) || mapType(ShengAudioMemoryOutput, &out) || mapType(ShengAudioMemoryInput, &in)) {
        IOServiceClose(gConnect); gConnect = 0; return -1;
    }
    ShengAudioControl *c = control;
    if (c->magic != SHENG_AUDIO_MAGIC || c->version != SHENG_AUDIO_VERSION) {IOServiceClose(gConnect); gConnect = 0; return -1;}
    gOut = out; gIn = in; gControl = c;
    gHostTicksPerFrame = (Float64)c->ticks_per_frame_q32 / 4294967296.0;
    setHostClock();
    return 0;
}
static kern_return_t call(uint32_t selector) {return gConnect ? IOConnectCallScalarMethod(gConnect, selector, NULL, 0, NULL, NULL) : KERN_FAILURE;}
static void halLog(const char *msg) {
    if (!gConnect || !msg) return;
    size_t n = strlen(msg);
    if (n > 190) n = 190;
    IOConnectCallStructMethod(gConnect, 5u, msg, n, NULL, NULL);
}
static UInt32 transportType(void) {
    UInt32 sel = gControl ? gControl->reserved0 : 0u;
    switch (sel) {
    case 1: return kAudioDeviceTransportTypeBuiltIn;
    case 2: return kAudioDeviceTransportTypeVirtual;
    case 3: return kAudioDeviceTransportTypeUSB;
    case 4: return kAudioDeviceTransportTypeDisplayPort;
    case 5: return kAudioDeviceTransportTypePCI;
    case 6: return kAudioDeviceTransportTypeHDMI;
    case 7: return kAudioDeviceTransportTypeAirPlay;
    default: return kAudioDeviceTransportTypeThunderbolt;
    }
}
static void dumpDefaults(const char *tag,
                         OSStatus (*getData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *)) {
    char line[192];
    static const struct { const char *lbl; AudioObjectPropertySelector sel; } kSys[] = {
        {"dOut", 'dOut'}, {"sOut", 'sOut'}, {"dIn ", 'dIn '},
    };
    for (unsigned k = 0; k < 3; ++k) {
        AudioObjectPropertyAddress a = {kSys[k].sel, kAudioObjectPropertyScopeGlobal, 0};
        AudioObjectID id = 0;
        UInt32 sz = sizeof(id);
        OSStatus r = getData(1, &a, 0, NULL, &sz, &id);
        snprintf(line, sizeof(line), "def[%s] %s=%u rc=%d", tag, kSys[k].lbl, (unsigned)id, (int)r);
        halLog(line);
    }
}
static void getCFStrProp(OSStatus (*getData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *),
                         AudioObjectID id, AudioObjectPropertySelector sel, char *buf, size_t cap) {
    buf[0] = '-'; buf[1] = 0;
    CFStringRef s = NULL;
    UInt32 sz = sizeof(s);
    AudioObjectPropertyAddress a = {sel, kAudioObjectPropertyScopeGlobal, 0};
    if (getData(id, &a, 0, NULL, &sz, &s) == 0 && s) {
        CFStringGetCString(s, buf, (CFIndex)cap, kCFStringEncodingUTF8);
        CFRelease(s);
    }
}
static void dumpDevProps(const char *tag, AudioObjectID id,
                         OSStatus (*getData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *),
                         OSStatus (*getSize)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *));
static void dumpDevProps(const char *tag, AudioObjectID id,
                         OSStatus (*getData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *),
                         OSStatus (*getSize)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *)) {
    char line[192];
    static const struct { const char *lbl; AudioObjectPropertySelector sel; AudioObjectPropertyScope sc; } kP[] = {
        {"siso", 'siso', kAudioObjectPropertyScopeGlobal},
        {"exsm", 'exsm', kAudioObjectPropertyScopeGlobal},
        {"drte", 'drte', kAudioObjectPropertyScopeGlobal},
        {"accs", 'accs', kAudioObjectPropertyScopeGlobal},
        {"auto", 'auto', kAudioObjectPropertyScopeGlobal},
        {"dfltO", 'dflt', kAudioObjectPropertyScopeOutput},
        {"dfltI", 'dflt', kAudioObjectPropertyScopeInput},
        {"sfltO", 'sflt', kAudioObjectPropertyScopeOutput},
        {"hidn", 'hidn', kAudioObjectPropertyScopeGlobal},
        {"livn", 'livn', kAudioObjectPropertyScopeGlobal},
        {"ltncO", 'ltnc', kAudioObjectPropertyScopeOutput},
        {"saftO", 'saft', kAudioObjectPropertyScopeOutput},
        {"ring", 'ring', kAudioObjectPropertyScopeGlobal},
    };
    unsigned pos = (unsigned)snprintf(line, sizeof(line), "dp[%s:%u]", tag, (unsigned)id);
    for (unsigned k = 0; k < sizeof(kP) / sizeof(kP[0]) && pos + 16 < sizeof(line); ++k) {
        AudioObjectPropertyAddress a = {kP[k].sel, kP[k].sc, 0};
        UInt32 v = 0, sz = 4;
        OSStatus r = getData(id, &a, 0, NULL, &sz, &v);
        if (r == 0) pos += (unsigned)snprintf(line + pos, sizeof(line) - pos, " %s=%u", kP[k].lbl, (unsigned)v);
        else pos += (unsigned)snprintf(line + pos, sizeof(line) - pos, " %s=E", kP[k].lbl);
    }
    halLog(line);
    static const struct { const char *lbl; AudioObjectPropertySelector sel; } kL[] = {
        {"ownd", 'ownd'}, {"ctrl", 'ctrl'}, {"grup", 'grup'}, {"sub#", 'sub#'}, {"acsd", 'acsd'},
    };
    for (unsigned k = 0; k < sizeof(kL) / sizeof(kL[0]); ++k) {
        AudioObjectPropertyAddress a = {kL[k].sel, kAudioObjectPropertyScopeGlobal, 0};
        UInt32 lsz = 0;
        if (getSize(id, &a, 0, NULL, &lsz) == 0 && lsz > 0) {
            if (kL[k].sel == 'grup') {
                CFTypeRef refs[8];
                UInt32 rsz = lsz > sizeof(refs) ? (UInt32)sizeof(refs) : lsz;
                if (getData(id, &a, 0, NULL, &rsz, refs) == 0) {
                    for (unsigned i = 0; i < rsz / sizeof(CFTypeRef); ++i) {
                        char ub[64] = "?";
                        if (refs[i] && CFGetTypeID(refs[i]) == CFStringGetTypeID())
                            CFStringGetCString((CFStringRef)refs[i], ub, sizeof(ub), kCFStringEncodingUTF8);
                        if (refs[i]) CFRelease(refs[i]);
                        snprintf(line, sizeof(line), "dl[%s:%u] grup[%u]=%s", tag, (unsigned)id, i, ub);
                        halLog(line);
                    }
                }
            } else {
                AudioObjectID ids[16];
                UInt32 rsz = lsz > sizeof(ids) ? (UInt32)sizeof(ids) : lsz;
                if (getData(id, &a, 0, NULL, &rsz, ids) == 0) {
                    pos = (unsigned)snprintf(line, sizeof(line), "dl[%s:%u] %s(%u):", tag, (unsigned)id, kL[k].lbl, (unsigned)(lsz / 4));
                    for (unsigned i = 0; i < rsz / 4 && pos + 8 < sizeof(line); ++i)
                        pos += (unsigned)snprintf(line + pos, sizeof(line) - pos, " %u", (unsigned)ids[i]);
                    halLog(line);
                }
            }
        }
    }
    {
        AudioObjectPropertyAddress ma = {'mast', kAudioObjectPropertyScopeGlobal, 0};
        CFStringRef m = NULL; UInt32 msz = sizeof(m);
        if (getData(id, &ma, 0, NULL, &msz, &m) == 0 && m) {
            char mb[64] = "?";
            CFStringGetCString(m, mb, sizeof(mb), kCFStringEncodingUTF8);
            CFRelease(m);
            snprintf(line, sizeof(line), "dp[%s:%u] mast=%s", tag, (unsigned)id, mb);
            halLog(line);
        }
    }
    {
        AudioObjectPropertyAddress ca = {'acom', kAudioObjectPropertyScopeGlobal, 0};
        CFDictionaryRef d = NULL; UInt32 csz = sizeof(d);
        if (getData(id, &ca, 0, NULL, &csz, &d) == 0 && d && CFGetTypeID(d) == CFDictionaryGetTypeID()) {
            CFDataRef xml = CFPropertyListCreateData(NULL, d, kCFPropertyListXMLFormat_v1_0, 0, NULL);
            if (xml) {
                CFIndex len = CFDataGetLength(xml);
                const char *ptr = (const char *)CFDataGetBytePtr(xml);
                for (CFIndex off = 0; off < len && off < 900; off += 150) {
                    CFIndex chunk = len - off;
                    if (chunk > 150) chunk = 150;
                    char tmp[160];
                    memcpy(tmp, ptr + off, (size_t)chunk);
                    tmp[chunk] = 0;
                    for (CFIndex j = 0; j < chunk; ++j) if (tmp[j] == '\n' || tmp[j] == '\r' || tmp[j] == '\t') tmp[j] = ' ';
                    snprintf(line, sizeof(line), "acom[%s:%u] %s", tag, (unsigned)id, tmp);
                    halLog(line);
                }
                CFRelease(xml);
            }
            CFRelease(d);
        }
    }
}
static void rewriteAcom(AudioObjectID id, const char *tag,
                        OSStatus (*getData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *),
                        OSStatus (*setData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32, const void *),
                        OSStatus (*isSet)(AudioObjectID, const AudioObjectPropertyAddress *, Boolean *)) {
    char line[192];
    AudioObjectPropertyAddress ca = {'acom', kAudioObjectPropertyScopeGlobal, 0};
    Boolean settable = false;
    OSStatus ir = isSet ? isSet(id, &ca, &settable) : -1;
    CFDictionaryRef orig = NULL;
    UInt32 csz = sizeof(orig);
    OSStatus gr = getData(id, &ca, 0, NULL, &csz, &orig);
    snprintf(line, sizeof(line), "acomSet[%s:%u] isSet=%d(%d) get=%d orig=%p", tag, (unsigned)id, (int)settable, (int)ir, (int)gr, orig);
    halLog(line);
    if (gr != 0 || !orig || CFGetTypeID(orig) != CFDictionaryGetTypeID()) return;
    CFMutableDictionaryRef nd = CFDictionaryCreateMutableCopy(NULL, 0, orig);
    CFDictionarySetValue(nd, CFSTR("master"), CFSTR(kDeviceUID));
    CFArrayRef subOuter = CFDictionaryGetValue(orig, CFSTR("subdevices"));
    CFMutableDictionaryRef sd = NULL;
    if (subOuter && CFGetTypeID(subOuter) == CFArrayGetTypeID() && CFArrayGetCount(subOuter) > 0) {
        CFTypeRef row0 = CFArrayGetValueAtIndex(subOuter, 0);
        if (row0 && CFGetTypeID(row0) == CFArrayGetTypeID() && CFArrayGetCount((CFArrayRef)row0) > 0) {
            CFTypeRef d0 = CFArrayGetValueAtIndex((CFArrayRef)row0, 0);
            if (d0 && CFGetTypeID(d0) == CFDictionaryGetTypeID())
                sd = CFDictionaryCreateMutableCopy(NULL, 0, (CFDictionaryRef)d0);
        }
    }
    if (!sd) sd = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    int one = 1, two = 2;
    CFNumberRef n1 = CFNumberCreate(NULL, kCFNumberIntType, &one);
    CFNumberRef n2 = CFNumberCreate(NULL, kCFNumberIntType, &two);
    CFDictionarySetValue(sd, CFSTR("uid"), CFSTR(kDeviceUID));
    CFDictionarySetValue(sd, CFSTR("name"), CFSTR("Speaker"));
    CFDictionarySetValue(sd, CFSTR("channels-in"), n1);
    CFDictionarySetValue(sd, CFSTR("channels-out"), n2);
    CFRelease(n1);
    CFRelease(n2);
    const void *sPtr = sd;
    CFArrayRef inner = CFArrayCreate(NULL, &sPtr, 1, &kCFTypeArrayCallBacks);
    const void *iPtr = inner;
    CFArrayRef outer = CFArrayCreate(NULL, &iPtr, 1, &kCFTypeArrayCallBacks);
    CFDictionarySetValue(nd, CFSTR("subdevices"), outer);
    CFRelease(sd);
    CFRelease(inner);
    CFRelease(outer);
    CFRelease(orig);
    OSStatus sr = setData ? setData(id, &ca, 0, NULL, sizeof(nd), &nd) : -1;
    CFRelease(nd);
    snprintf(line, sizeof(line), "acomSet[%s:%u] set_rc=%d", tag, (unsigned)id, (int)sr);
    halLog(line);
    // Read back master and first subdevice uid
    CFDictionaryRef rb = NULL;
    csz = sizeof(rb);
    if (getData(id, &ca, 0, NULL, &csz, &rb) == 0 && rb) {
        char mb[64] = "?", ub[64] = "?";
        CFStringRef m = CFDictionaryGetValue(rb, CFSTR("master"));
        if (m && CFGetTypeID(m) == CFStringGetTypeID()) CFStringGetCString(m, mb, sizeof(mb), kCFStringEncodingUTF8);
        CFArrayRef so = CFDictionaryGetValue(rb, CFSTR("subdevices"));
        if (so && CFGetTypeID(so) == CFArrayGetTypeID() && CFArrayGetCount(so) > 0) {
            CFArrayRef r0 = CFArrayGetValueAtIndex(so, 0);
            if (r0 && CFGetTypeID(r0) == CFArrayGetTypeID() && CFArrayGetCount(r0) > 0) {
                CFDictionaryRef d0 = CFArrayGetValueAtIndex(r0, 0);
                if (d0 && CFGetTypeID(d0) == CFDictionaryGetTypeID()) {
                    CFStringRef u = CFDictionaryGetValue(d0, CFSTR("uid"));
                    if (u && CFGetTypeID(u) == CFStringGetTypeID()) CFStringGetCString(u, ub, sizeof(ub), kCFStringEncodingUTF8);
                }
            }
        }
        CFRelease(rb);
        snprintf(line, sizeof(line), "acomRB[%s:%u] master=%s sub0=%s", tag, (unsigned)id, mb, ub);
        halLog(line);
    }
}
static UInt32 gTestPhase;
static OSStatus testIoProc(AudioObjectID dev, const AudioTimeStamp *now,
                           const AudioBufferList *inData, const AudioTimeStamp *inTime,
                           AudioBufferList *outData, const AudioTimeStamp *outTime, void *ctx) {
    (void)dev; (void)now; (void)inData; (void)inTime; (void)outTime; (void)ctx;
    if (!outData) return 0;
    for (UInt32 b = 0; b < outData->mNumberBuffers; ++b) {
        UInt32 ch = outData->mBuffers[b].mNumberChannels;
        UInt32 n = outData->mBuffers[b].mDataByteSize / (sizeof(Float32) * (ch ? ch : 1));
        Float32 *p = (Float32 *)outData->mBuffers[b].mData;
        if (!p) continue;
        for (UInt32 i = 0; i < n; ++i) {
            Float32 s = 0.04f * sinf(2.0f * 3.14159265f * 660.0f * (Float32)gTestPhase / 48000.0f);
            gTestPhase++;
            for (UInt32 c = 0; c < ch; ++c) p[i * ch + c] = s;
        }
    }
    return 0;
}
static void logDirOnce(const char *path) {
    char line[192];
    DIR *d = opendir(path);
    if (!d) { snprintf(line, sizeof(line), "dir %s: fail", path); halLog(line); return; }
    unsigned n = 0;
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        if (e->d_name[0] == '.') continue;
        snprintf(line, sizeof(line), "dir[%u] %s/%s", n++, path, e->d_name);
        halLog(line);
    }
    closedir(d);
    snprintf(line, sizeof(line), "dir %s total=%u", path, n);
    halLog(line);
}
static void logCFVal(const char *prefix, CFTypeRef val) {
    char line[192];
    if (!val) { snprintf(line, sizeof(line), "%s=(nil)", prefix); halLog(line); return; }
    if (CFGetTypeID(val) == CFStringGetTypeID()) {
        char buf[140] = "";
        CFStringGetCString((CFStringRef)val, buf, sizeof(buf), kCFStringEncodingUTF8);
        snprintf(line, sizeof(line), "%s='%s'", prefix, buf);
        halLog(line);
        return;
    }
    CFDataRef xml = CFPropertyListCreateData(NULL, val, kCFPropertyListXMLFormat_v1_0, 0, NULL);
    if (xml) {
        CFIndex len = CFDataGetLength(xml);
        const char *ptr = (const char *)CFDataGetBytePtr(xml);
        for (CFIndex off = 0; off < len && off < 900; off += 140) {
            CFIndex chunk = len - off; if (chunk > 140) chunk = 140;
            char tmp[150]; memcpy(tmp, ptr + off, (size_t)chunk); tmp[chunk] = 0;
            for (CFIndex j = 0; j < chunk; ++j) if (tmp[j] == '\n' || tmp[j] == '\r' || tmp[j] == '\t') tmp[j] = ' ';
            snprintf(line, sizeof(line), "%s %s", prefix, tmp);
            halLog(line);
        }
        CFRelease(xml);
    } else {
        CFStringRef desc = CFCopyDescription(val);
        char buf[140] = "";
        if (desc) { CFStringGetCString(desc, buf, sizeof(buf), kCFStringEncodingUTF8); CFRelease(desc); }
        snprintf(line, sizeof(line), "%s=%s", prefix, buf);
        halLog(line);
    }
}
static void logSmallFile(const char *path) {
    char line[192];
    FILE *f = fopen(path, "rb");
    if (!f) return;
    char buf[1024];
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = 0;
    for (size_t i = 0; i < n; ++i) if (buf[i] == '\n' || buf[i] == '\r' || buf[i] == '\t') buf[i] = ' ';
    snprintf(line, sizeof(line), "FILE %s (%zuB):", path, n);
    halLog(line);
    for (size_t off = 0; off < n && off < 600; off += 150) {
        size_t chunk = n - off; if (chunk > 150) chunk = 150;
        char tmp[160]; memcpy(tmp, buf + off, chunk); tmp[chunk] = 0;
        snprintf(line, sizeof(line), "F> %s", tmp);
        halLog(line);
    }
}
static void dumpSubDir(const char *path, int depth) {
    if (depth > 3) return;
    DIR *d = opendir(path);
    if (!d) return;
    struct dirent *e;
    char line[192];
    unsigned count = 0;
    while ((e = readdir(d)) != NULL && count < 40) {
        if (e->d_name[0] == '.') continue;
        char full[256];
        snprintf(full, sizeof(full), "%s/%s", path, e->d_name);
        count++;
        snprintf(line, sizeof(line), "VAFILE %s", full);
        halLog(line);
        if (e->d_type == DT_DIR) dumpSubDir(full, depth + 1);
    }
    closedir(d);
}
static void scanCstrings(const char *tag, const struct mach_header *mh, const char *const *needles, unsigned nNeedles, unsigned maxOut) {
    if (!mh || mh->magic != MH_MAGIC_64) return;
    const struct mach_header_64 *h = (const struct mach_header_64 *)mh;
    const uint8_t *p = (const uint8_t *)(h + 1);
    const struct segment_command_64 *text = NULL;
    const struct section_64 *cs = NULL;
    for (uint32_t i = 0; i < h->ncmds; ++i) {
        const struct load_command *lc = (const struct load_command *)p;
        if (lc->cmd == LC_SEGMENT_64) {
            const struct segment_command_64 *seg = (const struct segment_command_64 *)p;
            if (!strcmp(seg->segname, "__TEXT")) text = seg;
            const struct section_64 *s = (const struct section_64 *)(seg + 1);
            for (uint32_t j = 0; j < seg->nsects; ++j, ++s) {
                if (!strcmp(s->segname, "__TEXT") && !strcmp(s->sectname, "__cstring")) cs = s;
            }
        }
        p += lc->cmdsize;
    }
    char line[192];
    if (!text || !cs) {
        snprintf(line, sizeof(line), "STR[%s] missing text=%p cs=%p", tag, text, cs);
        halLog(line);
        return;
    }
    // Slide = runtime header address - link-time __TEXT vmaddr
    uintptr_t slide = (uintptr_t)mh - (uintptr_t)text->vmaddr;
    const char *start = (const char *)(slide + cs->addr);
    const char *end = start + cs->size;
    unsigned emitted = 0;
    snprintf(line, sizeof(line), "STR[%s] size=%llu slide=0x%lx", tag, (unsigned long long)cs->size, (unsigned long)slide);
    halLog(line);
    for (const char *cur = start; cur < end && emitted < maxOut; ) {
        size_t len = strnlen(cur, (size_t)(end - cur));
        if (len >= 4 && len <= 160) {
            for (unsigned k = 0; k < nNeedles; ++k) {
                if (strstr(cur, needles[k])) {
                    snprintf(line, sizeof(line), "S[%s] %.165s", tag, cur);
                    halLog(line);
                    emitted++;
                    break;
                }
            }
        }
        cur += len + 1;
    }
    snprintf(line, sizeof(line), "STR[%s] emitted=%u", tag, emitted);
    halLog(line);
}
static void dumpStringsAround(const char *tag, const struct mach_header *mh, const char *anchor, size_t before, size_t after, unsigned maxOut) {
    if (!mh || mh->magic != MH_MAGIC_64) return;
    const struct mach_header_64 *h = (const struct mach_header_64 *)mh;
    const uint8_t *p = (const uint8_t *)(h + 1);
    const struct segment_command_64 *text = NULL;
    const struct section_64 *cs = NULL;
    for (uint32_t i = 0; i < h->ncmds; ++i) {
        const struct load_command *lc = (const struct load_command *)p;
        if (lc->cmd == LC_SEGMENT_64) {
            const struct segment_command_64 *seg = (const struct segment_command_64 *)p;
            if (!strcmp(seg->segname, "__TEXT")) text = seg;
            const struct section_64 *s = (const struct section_64 *)(seg + 1);
            for (uint32_t j = 0; j < seg->nsects; ++j, ++s) {
                if (!strcmp(s->segname, "__TEXT") && !strcmp(s->sectname, "__cstring")) cs = s;
            }
        }
        p += lc->cmdsize;
    }
    if (!text || !cs) return;
    uintptr_t slide = (uintptr_t)mh - (uintptr_t)text->vmaddr;
    const char *start = (const char *)(slide + cs->addr);
    const char *end = start + cs->size;
    char line[192];
    const char *hit = NULL;
    for (const char *cur = start; cur < end; ) {
        size_t len = strnlen(cur, (size_t)(end - cur));
        if (strstr(cur, anchor)) { hit = cur; break; }
        cur += len + 1;
    }
    if (!hit) { snprintf(line, sizeof(line), "AROUND[%s] '%s' NOT FOUND", tag, anchor); halLog(line); return; }
    const char *w0 = (hit > start + before) ? (hit - before) : start;
    const char *w1 = (hit + after < end) ? (hit + after) : end;
    while (w0 > start && w0[-1] != 0) w0--;
    unsigned emitted = 0;
    snprintf(line, sizeof(line), "AROUND[%s] '%s' off=0x%lx", tag, anchor, (unsigned long)(hit - start));
    halLog(line);
    for (const char *cur = w0; cur < w1 && emitted < maxOut; ) {
        size_t len = strnlen(cur, (size_t)(w1 - cur));
        if (len >= 2) {
            snprintf(line, sizeof(line), "A[%s] %.165s", tag, cur);
            halLog(line);
            emitted++;
        }
        cur += len + 1;
    }
}
static int safeRead(uintptr_t addr, void *dst, size_t n) {
    vm_size_t got = 0;
    return vm_read_overwrite(mach_task_self(), (vm_address_t)addr, (vm_size_t)n, (vm_address_t)dst, &got) == KERN_SUCCESS && got == n;
}
static void probeVirtualAudioHDM(OSStatus (*getData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *),
                                 OSStatus (*getSize)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *),
                                 OSStatus (*isSet)(AudioObjectID, const AudioObjectPropertyAddress *, Boolean *)) {
    char line[192];
    uintptr_t vaBase = 0;
    uint32_t cnt = _dyld_image_count();
    for (uint32_t i = 0; i < cnt; ++i) {
        const char *name = _dyld_get_image_name(i);
        if (name && strstr(name, "VirtualAudio.plugin/VirtualAudio")) {
            vaBase = (uintptr_t)_dyld_get_image_header(i);
            break;
        }
    }
    if (!vaBase) { halLog("HDM: VirtualAudio image not found"); return; }
    uintptr_t hdmQueue = 0, listPrev = 0, listNext = 0, listSize = 0, serCtx = 0;
    uint32_t filter = 0xffffffffu;
    AudioObjectPropertyAddress physAddr = {0, 0, 0};
    int okQ = safeRead(vaBase + 0x752c60u, &hdmQueue, sizeof(hdmQueue));
    int okF = safeRead(vaBase + 0x752d28u, &filter, sizeof(filter));
    int okL = safeRead(vaBase + 0x752d10u, &listPrev, sizeof(listPrev)) &&
              safeRead(vaBase + 0x752d18u, &listNext, sizeof(listNext)) &&
              safeRead(vaBase + 0x752d20u, &listSize, sizeof(listSize));
    int okS = safeRead(vaBase + 0x755ec8u, &serCtx, sizeof(serCtx));
    int okP = safeRead(vaBase + 0x754060u, &physAddr, sizeof(physAddr));
    snprintf(line, sizeof(line), "HDM base=0x%lx q=0x%lx(%d) filter=%u(%d) serCtx=0x%lx(%d)",
             (unsigned long)vaBase, (unsigned long)hdmQueue, okQ, (unsigned)filter, okF, (unsigned long)serCtx, okS);
    halLog(line);
    snprintf(line, sizeof(line), "HDM list ok=%d size=%lu prev=0x%lx next=0x%lx sentinel=0x%lx",
             okL, (unsigned long)listSize, (unsigned long)listPrev, (unsigned long)listNext, (unsigned long)(vaBase + 0x752d10u));
    halLog(line);
    if (okL && listNext && listNext != vaBase + 0x752d10u) {
        uintptr_t cur = listNext, sentinel = vaBase + 0x752d10u;
        for (unsigned i = 0; i < 16 && cur && cur != sentinel; ++i) {
            uintptr_t next = 0, dev = 0;
            if (!safeRead(cur + 0x08u, &next, sizeof(next)) || !safeRead(cur + 0x10u, &dev, sizeof(dev))) break;
            uint32_t objId = 0;
            safeRead(dev + 0x1cu, &objId, sizeof(objId));
            snprintf(line, sizeof(line), "HDM[%u] node=0x%lx dev=0x%lx w1c=%u", i, (unsigned long)cur, (unsigned long)dev, (unsigned)objId);
            halLog(line);
            if (next == cur) break;
            cur = next;
        }
    }
    if (okP) {
        UInt32 sel = physAddr.mSelector, sc = physAddr.mScope;
        snprintf(line, sizeof(line), "HDM physAddr='%c%c%c%c'(0x%08x) sc='%c%c%c%c' el=%u",
                 (char)(sel >> 24), (char)(sel >> 16), (char)(sel >> 8), (char)sel, (unsigned)sel,
                 (char)(sc >> 24), (char)(sc >> 16), (char)(sc >> 8), (char)sc, (unsigned)physAddr.mElement);
        halLog(line);
        UInt32 psz = 0;
        OSStatus sr = getSize ? getSize(1, &physAddr, 0, NULL, &psz) : -1;
        AudioObjectID ids[32];
        UInt32 rsz = psz > sizeof(ids) ? (UInt32)sizeof(ids) : psz;
        OSStatus gr = (sr == 0 && rsz >= 4) ? getData(1, &physAddr, 0, NULL, &rsz, ids) : sr;
        unsigned pos = (unsigned)snprintf(line, sizeof(line), "HDM physList sz=%u(%d) gr=%d:", (unsigned)psz, (int)sr, (int)gr);
        if (gr == 0) {
            for (unsigned i = 0; i < rsz / 4 && pos + 8 < sizeof(line); ++i)
                pos += (unsigned)snprintf(line + pos, sizeof(line) - pos, " %u", (unsigned)ids[i]);
        }
        halLog(line);
    }
    // Check 'srzl' on VirtualAudio plugin object
    for (AudioObjectID id = 2; id <= 128; ++id) {
        AudioObjectPropertyAddress pa = {'clas', kAudioObjectPropertyScopeGlobal, 0};
        UInt32 cls = 0, sz = 4;
        if (getData(id, &pa, 0, NULL, &sz, &cls) != 0 || cls != 'aplg') continue;
        char piid[64];
        getCFStrProp(getData, id, 'piid', piid, sizeof(piid));
        if (strcmp(piid, "com.apple.audio.CoreAudio.VirtualAudio") == 0) {
            AudioObjectPropertyAddress sa = {'srzl', kAudioObjectPropertyScopeGlobal, 0};
            Boolean settable = false;
            OSStatus ir = isSet ? isSet(id, &sa, &settable) : -1;
            UInt32 ssz = 0;
            OSStatus gr = getSize ? getSize(id, &sa, 0, NULL, &ssz) : -1;
            snprintf(line, sizeof(line), "VA[%u] 'srzl' isSet=%d(%d) size=%u(%d)",
                     (unsigned)id, (int)settable, (int)ir, (unsigned)ssz, (int)gr);
            halLog(line);
            break;
        }
    }
    // Unused helper guards
    (void)dumpStringsAround;
    (void)scanCstrings;
    (void)logDirOnce;
    (void)logSmallFile;
    (void)dumpSubDir;
    (void)logCFVal;
}
static void *halAuditThread(void *arg) {
    (void)arg;
    sleep(12);
    char line[192];
    logDirOnce("/System/Library/Audio/Plug-Ins/HAL");
    logDirOnce("/Library/Audio/Plug-Ins/HAL");
    OSStatus (*getData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *) =
        dlsym(RTLD_DEFAULT, "AudioObjectGetPropertyData");
    OSStatus (*getSize)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *) =
        dlsym(RTLD_DEFAULT, "AudioObjectGetPropertyDataSize");
    OSStatus (*setData)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32, const void *) =
        dlsym(RTLD_DEFAULT, "AudioObjectSetPropertyData");
    OSStatus (*isSet)(AudioObjectID, const AudioObjectPropertyAddress *, Boolean *) =
        dlsym(RTLD_DEFAULT, "AudioObjectIsPropertySettable");
    if (!getData || !getSize) {
        snprintf(line, sizeof(line), "audit HAL API missing gd=%p gs=%p", getData, getSize);
        halLog(line);
        return NULL;
    }
    probeVirtualAudioHDM(getData, getSize, isSet);
    dumpDefaults("pre", getData);
    AudioObjectID pubIds[16]; unsigned pubN = 0;
    AudioObjectPropertyAddress da = {'dev#', kAudioObjectPropertyScopeGlobal, 0};
    UInt32 lsz = 0;
    if (getSize(1, &da, 0, NULL, &lsz) == 0 && lsz >= 4) {
        UInt32 rsz = lsz > sizeof(pubIds) ? (UInt32)sizeof(pubIds) : lsz;
        if (getData(1, &da, 0, NULL, &rsz, pubIds) == 0) {
            pubN = rsz / 4;
            unsigned pos = (unsigned)snprintf(line, sizeof(line), "dev# (%u):", pubN);
            for (unsigned i = 0; i < pubN && pos + 8 < sizeof(line); ++i)
                pos += (unsigned)snprintf(line + pos, sizeof(line) - pos, " %u", (unsigned)pubIds[i]);
            halLog(line);
        }
    }
    for (AudioObjectID id = 2; id <= 128; ++id) {
        AudioObjectPropertyAddress pa = {'clas', kAudioObjectPropertyScopeGlobal, 0};
        UInt32 cls = 0, sz = 4;
        if (getData(id, &pa, 0, NULL, &sz, &cls) != 0) continue;
        char ubuf[48], nbuf[48];
        getCFStrProp(getData, id, 'uid ', ubuf, sizeof(ubuf));
        getCFStrProp(getData, id, 'lnam', nbuf, sizeof(nbuf));
        int isPub = 0;
        for (unsigned i = 0; i < pubN; ++i) if (pubIds[i] == id) isPub = 1;
        if (cls == 'aplg') {
            char piid[64];
            getCFStrProp(getData, id, 'piid', piid, sizeof(piid));
            snprintf(line, sizeof(line), "plg[%u] piid=%s", (unsigned)id, piid);
            halLog(line);
        } else if (cls == 'adev' || cls == 'aagg' || isPub) {
            UInt32 ownr = 0, tran = 0;
            pa.mSelector = 'stdv'; sz = 4; getData(id, &pa, 0, NULL, &sz, &ownr);
            pa.mSelector = 'tran'; sz = 4; getData(id, &pa, 0, NULL, &sz, &tran);
            char cc[5], tc[5];
            for (int b = 0; b < 4; ++b) {
                unsigned char ch = (unsigned char)(cls >> (24 - 8 * b));
                cc[b] = (ch >= 32 && ch < 127) ? (char)ch : '.';
                unsigned char th = (unsigned char)(tran >> (24 - 8 * b));
                tc[b] = (th >= 32 && th < 127) ? (char)th : '.';
            }
            cc[4] = 0; tc[4] = 0;
            snprintf(line, sizeof(line), "obj[%u] '%s' pub=%d own=%u '%s' uid=%s name=%s",
                     (unsigned)id, cc, isPub, (unsigned)ownr, tc, ubuf, nbuf);
            halLog(line);
        }
    }
    // Unused helper guard
    (void)rewriteAcom;
    (void)dumpDevProps;
    (void)testIoProc;
    (void)gTestPhase;
    (void)setData;
    (void)isSet;
    halLog("audit done (no override)");
    return NULL;
}
static void startHalAudit(void) {
    pthread_t th;
    if (pthread_create(&th, NULL, halAuditThread, NULL) == 0) pthread_detach(th);
}
static void logLoadedAudioImages(void) {
    uint32_t count = _dyld_image_count();
    char line[192];
    for (uint32_t i = 0; i < count; ++i) {
        const char *name = _dyld_get_image_name(i);
        if (!name) continue;
        if (strstr(name, "VirtualAudio") || strstr(name, "ShengAudio") || strstr(name, "Plug-Ins/HAL") ||
            strstr(name, "AudioSession") || strstr(name, "MediaExperience")) {
            snprintf(line, sizeof(line), "img[%u]=%.170s", i, name);
            halLog(line);
        }
    }
}

// CoreAudio's host clock frequency is a constant of 24 MHz (Apple's timer) that its IO clock and IO thread read directly; this board's timer
// runs at 19.2 MHz, so the audio server's IO cycles came 25 % late (i546), and each recording fell silent from about 1.0 to 1.8 s until its
// clock caught up (i548 to i551; gone with the constant set, i552). AudioGetHostClockFrequency loads it with adrp and ldr d0: the address
// is taken from those two instructions and the service sets the constant (on the shared page it cannot be written from here).
static void setHostClock(void) {
    ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
    // dlsym signs the pointer for an arm64e caller: the code is read through the stripped address and called through the signed one
    // (an arm64 build sees the signature bits only in an arm64e server, and neither reads nor calls through them).
    void *const signed_symbol = dlsym(RTLD_DEFAULT, "AudioGetHostClockFrequency");
#if __has_feature(ptrauth_calls)
    const uintptr_t symbol = (uintptr_t)ptrauth_strip(signed_symbol, ptrauth_key_function_pointer);
    Float64 (*frequency)(void) = (Float64 (*)(void))signed_symbol;
#else
    const uintptr_t symbol = (uintptr_t)signed_symbol & (((uintptr_t)1 << 47) - 1);
    Float64 (*frequency)(void) = (Float64 (*)(void))symbol;
#endif
    if (!symbol) {diag->host_clock_result = -1; return;}
    const uint32_t *code = (const uint32_t *)symbol, adrp = code[0], ldr = code[1];
    if ((adrp & 0x9f000000u) != 0x90000000u || (ldr & 0xffc00000u) != 0xfd400000u || ((ldr >> 5) & 31) != (adrp & 31)) {
        diag->host_clock_result = -1;
        return;
    }
    int64_t page = (int64_t)(((adrp >> 5) & 0x7ffffu) << 2 | ((adrp >> 29) & 3u));
    if (page & (1 << 20)) page -= 1 << 21;
    const uint64_t address = ((uintptr_t)code & ~(uintptr_t)0xfff) + (uint64_t)(page << 12) + ((ldr >> 10) & 0xfffu) * 8;
    const kern_return_t r = IOConnectCallScalarMethod(gConnect, ShengAudioSetHostClock, &address, 1, NULL, NULL);
    diag->host_clock_result = r;
    diag->host_clock = (uint32_t)frequency();
}

// ---- Helpers ---------------------------------------------------------------------------------------------------------------------
static AudioStreamBasicDescription format(UInt32 channels) {
    AudioStreamBasicDescription f = {0};
    f.mSampleRate = kRate;
    f.mFormatID = kAudioFormatLinearPCM;
    f.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagsNativeEndian | kAudioFormatFlagIsPacked;
    f.mBytesPerPacket = 4 * channels; f.mFramesPerPacket = 1; f.mBytesPerFrame = 4 * channels;
    f.mChannelsPerFrame = channels; f.mBitsPerChannel = 32;
    return f;
}
#define REPLY(type, value) do { if (inDataSize < sizeof(type)) return kAudioHardwareBadPropertySizeError; *(type *)outData = (value); *outDataSize = sizeof(type); return 0; } while (0)
#define REPLY_STR(text) REPLY(CFStringRef, CFSTR(text))
static UInt32 latencyFrames(void) {return gControl ? gControl->lead_frames : 2 * SHENG_AUDIO_PERIOD_FRAMES;}

// ---- IUnknown --------------------------------------------------------------------------------------------------------------------
static HRESULT QueryInterface(void *self, REFIID uuid, LPVOID *out);
static ULONG AddRef(void *self) {(void)self; return atomic_fetch_add(&gRefs, 1) + 1;}
static ULONG Release(void *self) {(void)self; UInt32 r = atomic_load(&gRefs); if (r) r = atomic_fetch_sub(&gRefs, 1) - 1; return r;}

// Connects at once, so the service sees the audio server load the plug-in; a failure here is retried at the first StartIO.
static OSStatus Initialize(AudioServerPlugInDriverRef d, AudioServerPlugInHostRef host) {
    (void)d;
    gHost = host;
    pthread_mutex_lock(&gLock);
    const int connected = connectService();
    pthread_mutex_unlock(&gLock);
    os_log_error(OS_LOG_DEFAULT, "ShengAudio: loaded, service %{public}s", connected ? "not connected" : "connected");
    if (gControl) {
        ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
        diag->loads += 1;
        diag->volume_milli = (UInt32)(gVolume * 1000.0f);
        char msg[128];
        UInt32 t = transportType();
        snprintf(msg, sizeof(msg), "init ok tran='%c%c%c%c'(%u) host=%p",
                 (char)(t >> 24), (char)(t >> 16), (char)(t >> 8), (char)t, gControl->reserved0, host);
        halLog(msg);
        logLoadedAudioImages();
        startHalAudit();
    }
    return 0;
}
static OSStatus CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc, const AudioServerPlugInClientInfo *c, AudioObjectID *o) {(void)d; (void)desc; (void)c; (void)o; halLog("CreateDevice"); return kAudioHardwareUnsupportedOperationError;}
static OSStatus DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID o) {(void)d; (void)o; halLog("DestroyDevice"); return kAudioHardwareUnsupportedOperationError;}
static OSStatus AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o, const AudioServerPlugInClientInfo *c) {
    (void)d;
    char msg[128];
    snprintf(msg, sizeof(msg), "AddDeviceClient obj=%u cid=%u pid=%d", o, c ? c->mClientID : 0, c ? c->mProcessID : -1);
    halLog(msg);
    return 0;
}
static OSStatus RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o, const AudioServerPlugInClientInfo *c) {
    (void)d;
    char msg[128];
    snprintf(msg, sizeof(msg), "RemoveDeviceClient obj=%u cid=%u pid=%d", o, c ? c->mClientID : 0, c ? c->mProcessID : -1);
    halLog(msg);
    return 0;
}
static OSStatus PerformDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID o, UInt64 a, void *i) {(void)d; (void)o; (void)a; (void)i; return 0;}
static OSStatus AbortDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID o, UInt64 a, void *i) {(void)d; (void)o; (void)a; (void)i; return 0;}

// ---- Properties ------------------------------------------------------------------------------------------------------------------
static Boolean HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a);
static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                    UInt32 qs, const void *q, UInt32 *size);
static OSStatus GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 inDataSize, UInt32 *outDataSize, void *outData);

static void trace(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 kind, OSStatus r) {
    if (!gControl) return;
    ShengAudioTrace *tr = (ShengAudioTrace *)((uint8_t *)gControl + SHENG_AUDIO_TRACE_OFFSET);
    const UInt32 info = (UInt32)o << 24 | (a->mScope >> 24) << 16 | kind | (r ? 2u : 0u);
    const UInt32 n = tr->count < SHENG_AUDIO_TRACE_SLOTS ? tr->count : SHENG_AUDIO_TRACE_SLOTS;
    for (UInt32 i = 0; i < n; ++i) if (tr->entry[i][0] == a->mSelector && tr->entry[i][1] == info) return;
    if (n < SHENG_AUDIO_TRACE_SLOTS) {tr->entry[n][0] = a->mSelector; tr->entry[n][1] = info; tr->count = n + 1;}
}

static OSStatus IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, Boolean *out) {
    (void)d; (void)pid;
    *out = (o == kVolume && (a->mSelector == kAudioLevelControlPropertyScalarValue || a->mSelector == kAudioLevelControlPropertyDecibelValue)) ||
           ((o == kOutStream || o == kInStream) && (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat ||
                                                     a->mSelector == kAudioStreamPropertyIsActive)) ||
           (o == kDevice && (a->mSelector == kAudioDevicePropertyNominalSampleRate || a->mSelector == 'exsm'));
    return HasProperty(d, o, pid, a) ? 0 : kAudioHardwareUnknownPropertyError;
}

// The output volume spans kMinDb..0 dB on a squared curve over the scalar (loud in the middle, fine steps near the bottom); scalar 0
// mutes. The audio server maps its user volume onto this range: a -96 dB floor made a third of full volume -56 dB (i532), a linear
// -40 dB range still -26 dB (i533, quiet); now it is -16 dB.
static const Float32 kMinDb = -36.0f;
static Float32 toDb(Float32 scalar) {const Float32 r = 1.0f - (scalar < 0 ? 0 : scalar > 1 ? 1 : scalar); return kMinDb * r * r;}
static Float32 toScalar(Float32 db) {return db <= kMinDb ? 0.0f : db >= 0 ? 1.0f : 1.0f - sqrtf(db / kMinDb);}
static Float32 gain(void) {return gVolume <= 0.0f ? 0.0f : powf(10.0f, toDb(gVolume) / 20.0f);}

static OSStatus setProperty(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 size, const void *data) {
    if (o == kVolume && size >= sizeof(Float32)) {
        Float32 v = *(const Float32 *)data;
        if (a->mSelector == kAudioLevelControlPropertyDecibelValue) v = toScalar(v);
        else if (a->mSelector != kAudioLevelControlPropertyScalarValue) return kAudioHardwareUnknownPropertyError;
        gVolume = v < 0 ? 0 : v > 1 ? 1 : v;
        if (gControl) {
            ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
            diag->volume_milli = (UInt32)(gVolume * 1000.0f);
            diag->volume_sets += 1;
        }
        AudioObjectPropertyAddress changed[2] = {{kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                                                 {kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain}};
        gHost->PropertiesChanged(gHost, kVolume, 2, changed);
        return 0;
    }
    if ((o == kOutStream || o == kInStream) && (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat)) {
        const AudioStreamBasicDescription *f = data;
        return size >= sizeof *f && f->mSampleRate == kRate && f->mChannelsPerFrame == (o == kOutStream ? 2u : 1u) ? 0 : kAudioDeviceUnsupportedFormatError;
    }
    if (o == kDevice && a->mSelector == kAudioDevicePropertyNominalSampleRate)
        return size >= sizeof(Float64) && *(const Float64 *)data == kRate ? 0 : kAudioDeviceUnsupportedFormatError;
    if (o == kDevice && a->mSelector == 'exsm' && size >= sizeof(UInt32)) {
        gExsm = *(const UInt32 *)data;
        char emsg[64];
        snprintf(emsg, sizeof(emsg), "SetProp exsm=%u", (unsigned)gExsm);
        halLog(emsg);
        return 0;
    }
    // The audio server turns streams it does not use off and on (i530); both streams stay running, so this only acknowledges it.
    if ((o == kOutStream || o == kInStream) && a->mSelector == kAudioStreamPropertyIsActive) return size >= sizeof(UInt32) ? 0 : kAudioHardwareBadPropertySizeError;
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 size, const void *data) {
    (void)d; (void)pid; (void)qs; (void)q;
    const OSStatus r = setProperty(o, a, size, data);
    char msg[192];
    UInt32 v = a->mSelector, sc = a->mScope;
    Dl_info di = {0};
    void *ra = __builtin_return_address(0);
    const char *img = (dladdr(ra, &di) && di.dli_fname) ? strrchr(di.dli_fname, '/') : NULL;
    snprintf(msg, sizeof(msg), "SetProp obj=%u '%c%c%c%c' sc='%c' sz=%u rc=%d from=%s+0x%lx",
             o, (char)(v >> 24), (char)(v >> 16), (char)(v >> 8), (char)v, (char)(sc >> 24), size, (int)r,
             img ? img + 1 : "?", (unsigned long)(di.dli_fbase ? (uintptr_t)ra - (uintptr_t)di.dli_fbase : 0));
    halLog(msg);
    trace(o, a, 1, r);
    return r;
}

static Boolean HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a) {
    UInt32 size = 0;
    return GetPropertyDataSize(d, o, pid, a, 0, NULL, &size) == 0;
}

static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                    UInt32 qs, const void *q, UInt32 *size) {
    UInt8 scratch[1024];
    UInt32 written = 0;
    OSStatus r = GetPropertyData(d, o, pid, a, qs, q, sizeof scratch, &written, scratch);
    if (r == 0) *size = written;
    return r;
}

static UInt32 objects(AudioObjectID o, AudioObjectPropertyScope scope, AudioObjectID *list) {
    UInt32 n = 0;
    if (o == kPlugIn) list[n++] = kDevice;
    else if (o == kDevice) {
        if (scope != kAudioObjectPropertyScopeInput) list[n++] = kOutStream;
        if (scope != kAudioObjectPropertyScopeOutput) list[n++] = kInStream;
        if (scope != kAudioObjectPropertyScopeInput) list[n++] = kVolume;
    }
    return n;
}

static OSStatus propertyData(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 inDataSize,
                             UInt32 *outDataSize, void *outData) {
    const AudioObjectPropertySelector s = a->mSelector;
    // Lists every object answers, empty here: custom properties ('cust'), and on the plug-in its boxes and clock devices. The audio
    // server's device manager reads them for each new device and drops a device whose answer is an unknown-property error (i525).
    if (o <= kVolume && (s == kAudioObjectPropertyCustomPropertyInfoList || ((s == kAudioPlugInPropertyBoxList ||
        s == kAudioPlugInPropertyClockDeviceList) && o == kPlugIn) || ((s == 'taps') && (o == kOutStream || o == kInStream)))) {
        *outDataSize = 0;
        return 0;
    }
    switch (o) {
    case kPlugIn:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioPlugInClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kAudioObjectUnknown);
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyDeviceList: {
            if (inDataSize < sizeof(AudioObjectID)) {*outDataSize = 0; return 0;}
            ((AudioObjectID *)outData)[0] = kDevice; *outDataSize = sizeof(AudioObjectID); return 0;
        }
        case kAudioPlugInPropertyTranslateUIDToDevice: {
            CFStringRef uid = qs >= sizeof(CFStringRef) ? *(const CFStringRef *)q : NULL;
            REPLY(AudioObjectID, uid && CFStringCompare(uid, CFSTR(kDeviceUID), 0) == kCFCompareEqualTo ? kDevice : kAudioObjectUnknown);
        }
        case kAudioPlugInPropertyResourceBundle: REPLY_STR("");
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kDevice:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioDeviceClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kPlugIn);
        case kAudioObjectPropertyName: REPLY_STR("Speaker");
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioDevicePropertyDeviceUID: REPLY_STR(kDeviceUID);
        case kAudioDevicePropertyModelUID: REPLY_STR(kModelUID);
        case kAudioObjectPropertyModelName: REPLY_STR("Speaker");
        case kAudioObjectPropertySerialNumber: REPLY_STR("0001");
        case kAudioObjectPropertyFirmwareVersion: REPLY_STR("1.0");
        case kAudioObjectPropertyIdentify: REPLY(UInt32, 0);
        // Private device properties the audio server reads for each new device (i526: 'accs' and 'auto' were its last unanswered ones).
        case 'accs': REPLY(UInt32, 0);
        case 'auto': REPLY(UInt32, 0);
        // Private device properties queried by iOS 27.0.1 (24A446) audiomxd (nm-v37-r2 diag=3).
        case 'siso': REPLY(UInt32, 0);
        case 'exsm': REPLY(UInt32, gExsm);
        case 'drte': REPLY(UInt32, 0);
        case 'dsOr': REPLY(UInt32, 0);
        case kAudioObjectPropertyElementName: REPLY_STR("");
        case kAudioDevicePropertyConfigurationApplication: REPLY_STR("com.apple.Preferences");
        // Thunderbolt: the audio server's routing layer makes a device of this transport a driver device with one output and one input
        // port of its own. Built-in devices are only used through Apple's port descriptions, and a USB device must carry a USB location
        // ('lcID') that the HAL does not take from a plug-in (i529).
        case kAudioDevicePropertyTransportType: REPLY(UInt32, transportType());
        case kAudioDevicePropertyRelatedDevices: REPLY(AudioObjectID, kDevice);
        case kAudioDevicePropertyClockDomain: REPLY(UInt32, 0);
        case kAudioDevicePropertyDeviceIsAlive: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceIsRunning: REPLY(UInt32, gIoUsers > 0);
        case kAudioDevicePropertyDeviceCanBeDefaultDevice: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice: REPLY(UInt32, 1);
        case kAudioDevicePropertyLatency: REPLY(UInt32, latencyFrames());
        // The service takes a period lead_frames before it plays (its own queue and the DSP's); the service measures and publishes it, so
        // the audio server writes each frame at least that early.
        case kAudioDevicePropertySafetyOffset: REPLY(UInt32, latencyFrames() + 2 * SHENG_AUDIO_PERIOD_FRAMES);
        case kAudioDevicePropertyNominalSampleRate: REPLY(Float64, kRate);
        case kAudioDevicePropertyAvailableNominalSampleRates: REPLY(AudioValueRange, ((AudioValueRange){kRate, kRate}));
        case kAudioDevicePropertyIsHidden: REPLY(UInt32, 0);
        case kAudioDevicePropertyZeroTimeStampPeriod: REPLY(UInt32, kZeroPeriod);
        case kAudioDevicePropertyClockIsStable: REPLY(UInt32, 1);
        // Raw: the zero time stamps are exact (one host clock), so smoothing only delays the audio server's view of them.
        case kAudioDevicePropertyClockAlgorithm: REPLY(UInt32, kAudioDeviceClockAlgorithmRaw);
        case kAudioDevicePropertyPreferredChannelsForStereo: {
            if (inDataSize < 2 * sizeof(UInt32)) return kAudioHardwareBadPropertySizeError;
            ((UInt32 *)outData)[0] = 1; ((UInt32 *)outData)[1] = a->mScope == kAudioObjectPropertyScopeInput ? 1 : 2;
            *outDataSize = 2 * sizeof(UInt32); return 0;
        }
        case kAudioDevicePropertyPreferredChannelLayout: {
            const UInt32 channels = a->mScope == kAudioObjectPropertyScopeInput ? 1 : 2;
            const UInt32 bytes = (UInt32)(offsetof(AudioChannelLayout, mChannelDescriptions) + channels * sizeof(AudioChannelDescription));
            if (inDataSize < bytes) return kAudioHardwareBadPropertySizeError;
            AudioChannelLayout *l = outData;
            memset(l, 0, bytes);
            l->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
            l->mNumberChannelDescriptions = channels;
            l->mChannelDescriptions[0].mChannelLabel = channels == 1 ? kAudioChannelLabel_Mono : kAudioChannelLabel_Left;
            if (channels == 2) l->mChannelDescriptions[1].mChannelLabel = kAudioChannelLabel_Right;
            *outDataSize = bytes; return 0;
        }
        case kAudioObjectPropertyOwnedObjects:
        case kAudioDevicePropertyStreams:
        case kAudioObjectPropertyControlList: {
            AudioObjectID list[3];
            UInt32 n = objects(kDevice, a->mScope, list), out = 0;
            for (UInt32 i = 0; i < n; ++i) {
                if (s == kAudioDevicePropertyStreams && list[i] == kVolume) continue;
                if (s == kAudioObjectPropertyControlList && list[i] != kVolume) continue;
                if ((out + 1) * sizeof(AudioObjectID) > inDataSize) break;
                ((AudioObjectID *)outData)[out++] = list[i];
            }
            *outDataSize = out * (UInt32)sizeof(AudioObjectID); return 0;
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kOutStream:
    case kInStream: {
        const UInt32 channels = o == kOutStream ? 2 : 1;
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioStreamClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyName: if (o == kOutStream) REPLY_STR("Speaker"); REPLY_STR("Microphone");
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioStreamPropertyIsActive: REPLY(UInt32, 1);
        case kAudioStreamPropertyDirection: REPLY(UInt32, o == kInStream);
        case kAudioStreamPropertyTerminalType: REPLY(UInt32, o == kOutStream ? kAudioStreamTerminalTypeSpeaker : kAudioStreamTerminalTypeMicrophone);
        case kAudioStreamPropertyStartingChannel: REPLY(UInt32, 1);
        case kAudioStreamPropertyLatency: REPLY(UInt32, 0);
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat: REPLY(AudioStreamBasicDescription, format(channels));
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats: {
            AudioStreamRangedDescription r = {format(channels), {kRate, kRate}};
            REPLY(AudioStreamRangedDescription, r);
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    case kVolume:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioLevelControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioVolumeControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyName: REPLY_STR("Volume");
        case kAudioObjectPropertyOwnedObjects: *outDataSize = 0; return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioLevelControlPropertyScalarValue: REPLY(Float32, gVolume);
        case kAudioLevelControlPropertyDecibelValue: REPLY(Float32, toDb(gVolume));
        case kAudioLevelControlPropertyDecibelRange: REPLY(AudioValueRange, ((AudioValueRange){kMinDb, 0.0}));
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = toDb(*(Float32 *)outData); *outDataSize = sizeof(Float32); return 0;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = toScalar(*(Float32 *)outData); *outDataSize = sizeof(Float32); return 0;
        default: return kAudioHardwareUnknownPropertyError;
        }
    default:
        return kAudioHardwareBadObjectError;
    }
}

// Every property the audio server asks for and the plug-in does not answer is logged once (object, selector, scope), so a client that
// drops the device after an unknown-property error names what it wanted.
static OSStatus GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs,
                                const void *q, UInt32 inDataSize, UInt32 *outDataSize, void *outData) {
    (void)d;
    const OSStatus r = propertyData(o, a, qs, q, inDataSize, outDataSize, outData);
    trace(o, a, 0, r);
    if (r == kAudioHardwareUnknownPropertyError) {
        static UInt64 seen[128];
        static atomic_uint count;
        const UInt64 key = (UInt64)o << 56 ^ (UInt64)a->mSelector << 24 ^ a->mScope;
        unsigned n = atomic_load(&count);
        for (unsigned i = 0; i < n && i < 128; ++i) if (seen[i] == key) return r;
        n = atomic_fetch_add(&count, 1);
        if (n < 128) seen[n] = key;
        const UInt32 v = a->mSelector, sc = a->mScope;
        if (gControl && n < SHENG_AUDIO_DIAG_SLOTS) {
            ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
            diag->selector[n] = v;
            diag->where[n] = (UInt32)o << 24 | (sc >> 24);
            diag->count = n + 1;
        }
        os_log_error(OS_LOG_DEFAULT, "ShengAudio: unknown property object %u selector '%c%c%c%c' scope '%c%c%c%c' element %u pid %d", o,
               (char)(v >> 24), (char)(v >> 16), (char)(v >> 8), (char)v, (char)(sc >> 24), (char)(sc >> 16), (char)(sc >> 8), (char)sc,
               a->mElement, pid);
    }
    return r;
}

// ---- The audio server's view of the device ---------------------------------------------------------------------------------------
// The routing layer of the audio server (VirtualAudio.plugin, in the same process) drops the device after a 'who?' error that never
// reaches this plug-in (i528). Its HAL calls and C++ throws are rebound here through its symbol pointers: every failing call (object,
// selector, scope, status) and every throw (the thrower's offset in the image, the exception's first word) is logged once and added to the
// trace with kind 4 (call) or 8 (throw, the offset in place of the selector).
#include <dlfcn.h>
#include <mach/mach.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mach-o/nlist.h>
#include <sys/mman.h>
static OSStatus (*gRealGet)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *);
static OSStatus (*gRealGetSize)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *);
static Boolean (*gRealHas)(AudioObjectID, const AudioObjectPropertyAddress *);
static void (*gRealThrow)(void *, void *, void (*)(void *));
static uintptr_t gVaBase;

static void noteCall(AudioObjectID o, const AudioObjectPropertyAddress *a, OSStatus r, const char *what) {
    const AudioObjectPropertyAddress t = {a->mSelector, a->mScope, 0};
    if (!gControl) return;
    ShengAudioTrace *tr = (ShengAudioTrace *)((uint8_t *)gControl + SHENG_AUDIO_TRACE_OFFSET);
    const UInt32 before = tr->count;
    trace(o & 0xff, &t, 4, r ? r : 1);
    if (tr->count == before) return;
    const UInt32 v = a->mSelector, sc = a->mScope;
    os_log_error(OS_LOG_DEFAULT, "ShengAudio: va %{public}s object %u '%c%c%c%c' scope '%c%c%c%c' element %u status %d", what, o,
                 (char)(v >> 24), (char)(v >> 16), (char)(v >> 8), (char)v, (char)(sc >> 24), (char)(sc >> 16), (char)(sc >> 8), (char)sc,
                 a->mElement, (int)r);
}
static OSStatus hookGet(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 *size, void *data) {
    const OSStatus r = gRealGet(o, a, qs, q, size, data);
    if (r && o) noteCall(o, a, r, "get");
    return r;
}
static OSStatus hookGetSize(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 *size) {
    const OSStatus r = gRealGetSize(o, a, qs, q, size);
    if (r && o) noteCall(o, a, r, "size");
    return r;
}
static Boolean hookHas(AudioObjectID o, const AudioObjectPropertyAddress *a) {
    const Boolean r = gRealHas(o, a);
    if (!r && o) noteCall(o, a, 0, "has");
    return r;
}
static void hookThrow(void *thrown, void *type, void (*destroy)(void *)) {
    const uintptr_t at = (uintptr_t)__builtin_return_address(0) - gVaBase;
    const UInt32 first = thrown ? *(const UInt32 *)thrown : 0;
    const char *name = type ? ((const char *const *)type)[1] : "";
    if (gControl) {
        const AudioObjectPropertyAddress t = {(UInt32)at, kAudioObjectPropertyScopeGlobal, 0};
        trace(0, &t, 8, (OSStatus)(first | 1));
    }
    os_log_error(OS_LOG_DEFAULT, "ShengAudio: va throw at 0x%lx type %{public}s first 0x%08x", (unsigned long)at, name, first);
    __attribute__((musttail)) return gRealThrow(thrown, type, destroy);
}

// Rebinds the named imports of one image: its non-lazy and lazy symbol pointer sections, through the indirect symbol table.
static void rebind(const struct mach_header_64 *h, intptr_t slide) {
    const struct load_command *lc = (const void *)(h + 1);
    const struct segment_command_64 *linkedit = NULL;
    const struct symtab_command *symtab = NULL;
    const struct dysymtab_command *dysymtab = NULL;
    for (uint32_t i = 0; i < h->ncmds; ++i, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
        if (lc->cmd == LC_SEGMENT_64 && !strcmp(((const struct segment_command_64 *)lc)->segname, SEG_LINKEDIT)) linkedit = (const void *)lc;
        else if (lc->cmd == LC_SYMTAB) symtab = (const void *)lc;
        else if (lc->cmd == LC_DYSYMTAB) dysymtab = (const void *)lc;
    }
    if (!linkedit || !symtab || !dysymtab) return;
    const uintptr_t base = (uintptr_t)slide + linkedit->vmaddr - linkedit->fileoff;
    const struct nlist_64 *syms = (const void *)(base + symtab->symoff);
    const char *strs = (const char *)(base + symtab->stroff);
    const uint32_t *indirect = (const void *)(base + dysymtab->indirectsymoff);
    static const char *const names[] = {"_AudioObjectGetPropertyData", "_AudioObjectGetPropertyDataSize", "_AudioObjectHasProperty", "___cxa_throw"};
    void *const hooks[] = {(void *)hookGet, (void *)hookGetSize, (void *)hookHas, (void *)hookThrow};
    void **const reals[] = {(void **)&gRealGet, (void **)&gRealGetSize, (void **)&gRealHas, (void **)&gRealThrow};
    lc = (const void *)(h + 1);
    for (uint32_t i = 0; i < h->ncmds; ++i, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
        if (lc->cmd != LC_SEGMENT_64) continue;
        const struct segment_command_64 *seg = (const void *)lc;
        const struct section_64 *sect = (const void *)(seg + 1);
        for (uint32_t s = 0; s < seg->nsects; ++s, ++sect) {
            const uint32_t type = sect->flags & SECTION_TYPE;
            if (type != S_NON_LAZY_SYMBOL_POINTERS && type != S_LAZY_SYMBOL_POINTERS) continue;
            void **slots = (void **)((uintptr_t)slide + sect->addr);
            for (uint64_t k = 0; k < sect->size / sizeof(void *); ++k) {
                const uint32_t index = indirect[sect->reserved1 + k];
                if (index & (INDIRECT_SYMBOL_ABS | INDIRECT_SYMBOL_LOCAL)) continue;
                const char *name = strs + syms[index].n_un.n_strx;
                for (unsigned n = 0; n < 4; ++n) {
                    if (strcmp(name, names[n]) || slots[k] == hooks[n]) continue;
                    const uintptr_t page = (uintptr_t)&slots[k] & ~(uintptr_t)(getpagesize() - 1);
                    if (mprotect((void *)page, (size_t)getpagesize(), PROT_READ | PROT_WRITE) &&
                        vm_protect(mach_task_self(), page, (vm_size_t)getpagesize(), false, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY)) {
                        os_log_error(OS_LOG_DEFAULT, "ShengAudio: va rebind %{public}s failed", name);
                        continue;
                    }
                    if (!*reals[n]) *reals[n] = slots[k];
                    slots[k] = hooks[n];
                    os_log_error(OS_LOG_DEFAULT, "ShengAudio: va rebind %{public}s", name);
                }
            }
        }
    }
}
__attribute__((unused)) static void imageAdded(const struct mach_header *h, intptr_t slide) {
    Dl_info info;
    if (h->magic != MH_MAGIC_64 || !dladdr(h, &info) || !info.dli_fname || !strstr(info.dli_fname, "VirtualAudio.plugin/")) return;
    gVaBase = (uintptr_t)h;
    rebind((const struct mach_header_64 *)h, slide);
}
// arm64e (iPadOS 27's server): the symbol pointers are authenticated with their slot address, so a plain rebind faults; the trace is off.
#if !__has_feature(ptrauth_calls)
__attribute__((constructor)) static void watchAudioServer(void) {_dyld_register_func_for_add_image(imageAdded);}
#endif

// ---- IO ----------------------------------------------------------------------------------------------------------------------------
static OSStatus StartIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client) {
    (void)d; (void)client;
    char msg[128];
    snprintf(msg, sizeof(msg), "StartIO obj=%u client=%u users=%u", o, client, gIoUsers);
    halLog(msg);
    if (o != kDevice) return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&gLock);
    OSStatus r = 0;
    if (gIoUsers == 0) {
        if (connectService()) r = kAudioHardwareNotRunningError;
        else if (!gControl) r = kAudioHardwareNotRunningError;
        else {
            setHostClock();   // again: the shared page may have been read back from disk since
            if (call(ShengAudioStartOutput) != KERN_SUCCESS) r = kAudioHardwareNotRunningError;
            else {
                call(ShengAudioStartInput);
                const uint64_t host = mach_absolute_time(), anchor = gControl->out_anchor_host;
                gZeroOrigin = host > anchor ? (uint64_t)((Float64)(host - anchor) / gHostTicksPerFrame) : 0;
                gZeroSeed++;
            }
        }
    }
    if (!r) gIoUsers++;
    pthread_mutex_unlock(&gLock);
    return r;
}
static OSStatus StopIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client) {
    (void)d; (void)client;
    char msg[128];
    snprintf(msg, sizeof(msg), "StopIO obj=%u client=%u users=%u", o, client, gIoUsers);
    halLog(msg);
    if (o != kDevice) return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&gLock);
    if (gIoUsers && --gIoUsers == 0) {call(ShengAudioStopOutput); call(ShengAudioStopInput);}
    pthread_mutex_unlock(&gLock);
    return 0;
}
static OSStatus GetZeroTimeStamp(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, Float64 *sampleTime, UInt64 *hostTime, UInt64 *seed) {
    (void)d; (void)o; (void)client;
    if (!gControl) return kAudioHardwareNotRunningError;
    uint32_t seq;
    uint64_t anchor;
    do {seq = gControl->out_seq; anchor = gControl->out_anchor_host;} while ((seq & 1) || seq != gControl->out_seq);
    const uint64_t now = mach_absolute_time();
    const Float64 period = gHostTicksPerFrame * kZeroPeriod;
    const uint64_t origin = anchor + (uint64_t)((Float64)gZeroOrigin * gHostTicksPerFrame);
    const uint64_t wraps = now > origin ? (uint64_t)((Float64)(now - origin) / period) : 0;
    *sampleTime = (Float64)(gZeroOrigin + wraps * kZeroPeriod);
    *hostTime = origin + (uint64_t)((Float64)wraps * period);
    *seed = 1 + seq / 2 + gZeroSeed;
    return 0;
}
static OSStatus WillDoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, Boolean *will, Boolean *inPlace) {
    (void)d; (void)o; (void)client;
    *will = op == kAudioServerPlugInIOOperationWriteMix || op == kAudioServerPlugInIOOperationReadInput;
    *inPlace = true;
    return 0;
}
static OSStatus BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info) {
    (void)d; (void)o; (void)client; (void)op; (void)frames; (void)info; return 0;
}
// Records how the audio server schedules its IO thread (i545: 98 gaps of more than 160 ms between IO cycles).
static void noteThread(ShengAudioDiag *diag) {
    const thread_act_t self = mach_thread_self();
    thread_extended_info_data_t info;
    mach_msg_type_number_t count = THREAD_EXTENDED_INFO_COUNT;
    if (thread_info(self, THREAD_EXTENDED_INFO, (thread_info_t)&info, &count) == KERN_SUCCESS) {
        diag->io_pri = info.pth_curpri;
        diag->io_base = info.pth_priority;
        diag->io_policy = info.pth_policy;
        if (!diag->io_pri_min || info.pth_curpri < diag->io_pri_min) diag->io_pri_min = info.pth_curpri;
    }
    thread_time_constraint_policy_data_t tc;
    count = THREAD_TIME_CONSTRAINT_POLICY_COUNT;
    boolean_t def = false;
    if (thread_policy_get(self, THREAD_TIME_CONSTRAINT_POLICY, (thread_policy_t)&tc, &count, &def) == KERN_SUCCESS) {
        diag->io_tc = def ? 0 : 1;
        diag->io_period = tc.period;
        diag->io_computation = tc.computation;
        diag->io_constraint = tc.constraint;
    } else diag->io_tc = -1;
    mach_port_deallocate(mach_task_self(), self);
}
static inline int16_t toS16(Float32 v) {v *= 32767.0f; return (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : v);}
static OSStatus DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, AudioObjectID stream, UInt32 client, UInt32 op, UInt32 frames,
                              const AudioServerPlugInIOCycleInfo *info, void *main, void *secondary) {
    (void)d; (void)o; (void)client; (void)secondary;
    if (!gControl) return 0;
    // The play position now, on the timeline GetZeroTimeStamp gives the audio server.
    const uint64_t host = mach_absolute_time(), anchor = gControl->out_anchor_host;
    const int64_t nowFrames = host > anchor ? (int64_t)((Float64)(host - anchor) / gHostTicksPerFrame) : 0;
    ShengAudioDiag *diag = (ShengAudioDiag *)((uint8_t *)gControl + SHENG_AUDIO_DIAG_OFFSET);
    if (op == kAudioServerPlugInIOOperationWriteMix && stream == kOutStream) {
        const int32_t ahead = (int32_t)((int64_t)info->mOutputTime.mSampleTime - nowFrames);
        // Where the audio server places now, against the timeline.
        const int32_t skew = (int32_t)((int64_t)info->mCurrentTime.mSampleTime - nowFrames);
        if (!diag->writes || skew < diag->skew_min) diag->skew_min = skew;
        if (!diag->writes || skew > diag->skew_max) diag->skew_max = skew;
        if (!diag->writes || ahead < diag->ahead_min) diag->ahead_min = ahead;
        if (!diag->writes || ahead > diag->ahead_max) diag->ahead_max = ahead;
        diag->io_frames = frames;
        if (diag->writes % 256 == 0) noteThread(diag);
        diag->writes += 1;
        const Float32 *src = main;
        uint64_t t = (uint64_t)info->mOutputTime.mSampleTime;
        const Float32 g = gain();
        Float32 peak = 0;
        for (UInt32 i = 0; i < 2 * frames; ++i) {const Float32 v = fabsf(src[i]); if (v > peak) peak = v;}
        const UInt32 p = (UInt32)(fminf(peak, 1.0f) * 32767.0f);
        if (p > diag->mix_peak) diag->mix_peak = p;
        // The audio server runs more than one IO context on the device (i539: 65291 writes of 1024 frames in a 600 s run, 2.3 times the
        // frames that played), each with its own mix. Each is added to what the ring holds, so a context writing silence does not replace
        // another one's sound; the service clears every period it takes.
        if (diag->last_host) {
            const Float64 ms = (Float64)(host - diag->last_host) / gHostTicksPerFrame / (kRate / 1000.0);
            diag->interval[ms < 15 ? 0 : ms < 25 ? 1 : ms < 40 ? 2 : ms < 80 ? 3 : ms < 160 ? 4 : 5] += 1;
            if (ms < 160 && t > diag->last_end) {diag->gaps += 1; diag->gap_frames += (uint32_t)(t - diag->last_end);}
        }
        diag->last_host = host;
        diag->last_end = t + frames;
        diag->frames_total += frames;
        const uint64_t written = gControl->out_written;
        if (t < written) {
            diag->overlaps += 1;
            if (written - t > diag->overlap_max) diag->overlap_max = (uint32_t)(written - t);
        }
        for (UInt32 i = 0; i < frames; ++i, ++t) {
            int16_t *dst = gOut + 2 * (t % SHENG_AUDIO_RING_FRAMES);
            dst[0] = toS16(dst[0] / 32767.0f + src[2 * i] * g);
            dst[1] = toS16(dst[1] / 32767.0f + src[2 * i + 1] * g);
        }
        if (t > gControl->out_written) gControl->out_written = t;
        gControl->out_written_host = host;
    } else if (op == kAudioServerPlugInIOOperationReadInput && stream == kInStream) {
        // Frames the service has not captured yet read as silence, not as what the ring held one turn earlier; such reads are counted.
        const int32_t behind = (int32_t)(nowFrames - (int64_t)info->mInputTime.mSampleTime);
        if (!diag->behind_max || behind < diag->behind_min) diag->behind_min = behind;
        if (behind > diag->behind_max) diag->behind_max = behind;
        Float32 *dst = main;
        uint64_t t = (uint64_t)info->mInputTime.mSampleTime;
        const uint64_t written = gControl->in_written;
        if (t + frames > written) diag->in_misses += 1;
        for (UInt32 i = 0; i < frames; ++i, ++t) dst[i] = t < written ? gIn[t % SHENG_AUDIO_RING_FRAMES] / 32768.0f : 0.0f;
    }
    return 0;
}
static OSStatus EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client, UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info) {
    (void)d; (void)o; (void)client; (void)op; (void)frames; (void)info; return 0;
}

static AudioServerPlugInDriverInterface gInterface = {
    NULL, QueryInterface, AddRef, Release, Initialize, CreateDevice, DestroyDevice, AddDeviceClient, RemoveDeviceClient,
    PerformDeviceConfigurationChange, AbortDeviceConfigurationChange, HasProperty, IsPropertySettable, GetPropertyDataSize,
    GetPropertyData, SetPropertyData, StartIO, StopIO, GetZeroTimeStamp, WillDoIOOperation, BeginIOOperation, DoIOOperation, EndIOOperation};
static AudioServerPlugInDriverInterface *gInterfacePtr = &gInterface;

static HRESULT QueryInterface(void *self, REFIID uuid, LPVOID *out) {
    CFUUIDRef requested = CFUUIDCreateFromUUIDBytes(NULL, uuid);
    HRESULT r = E_NOINTERFACE;
    if (CFEqual(requested, IUnknownUUID) || CFEqual(requested, kAudioServerPlugInDriverInterfaceUUID)) {
        AddRef(self);
        *out = &gInterfacePtr;
        r = S_OK;
    }
    CFRelease(requested);
    return r;
}

__attribute__((visibility("default"))) void *ShengAudio_Create(CFAllocatorRef allocator, CFUUIDRef type) {
    (void)allocator;
    if (!CFEqual(type, kAudioServerPlugInTypeUUID)) return NULL;
    if (!gHostTicksPerFrame) {
        mach_timebase_info_data_t tb;
        mach_timebase_info(&tb);
        gHostTicksPerFrame = 1e9 / kRate * tb.denom / tb.numer;
    }
    return &gInterfacePtr;
}
