// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * K60 AppleARMBacklight stub for iOS 27.
 *
 * CoreBrightness looks for a registry service carrying backlight-control and
 * answering IOObjectConformsTo("AppleARMBacklight").  On this board the 27
 * display path is GopFramebuffer + IOMobileFramebufferLegacy and nothing
 * publishes a backlight service: SpringBoard's BLS transitions never finish
 * and its watchdogs abort SpringBoard in a respring loop.
 *
 * This only supplies the service identity and a display-parameter range.  It
 * does not touch the panel (the GOP presenter keeps doing the updates) and is
 * gated by boot-arg k60_backlight_stub=1.  Brightness requests are accepted
 * and logged.
 */
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>

extern "C" void k60_applebacklight_stub_start(void);

class K60AppleBacklightStub final : public IOService
{
    OSDeclareDefaultStructors(K60AppleBacklightStub)

public:
    static void startStub(void);
    virtual IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;

private:
    static const OSMetaClass *gAppleClass;
    static bool gImpersonating;
    static uint32_t gPublished;
    uint32_t fRequests = 0;

    bool impersonate(void);
    void publishProperties(void);
};

const OSMetaClass *K60AppleBacklightStub::gAppleClass = nullptr;
bool K60AppleBacklightStub::gImpersonating = false;
uint32_t K60AppleBacklightStub::gPublished = 0;

/*
 * The 27 kernel already carries AppleARMPlatform's AppleARMBacklight class, so
 * the class name here must stay unique (a duplicate name panics at
 * registration).  After impersonate(), getMetaClass() answers the prelinked
 * AppleARMBacklight metaclass, which is what CoreBrightness's
 * IOObjectConformsTo and the sandbox walk.
 */
K60AppleBacklightStub::MetaClass K60AppleBacklightStub::gMetaClass;
const OSMetaClass * const K60AppleBacklightStub::metaClass =
    &K60AppleBacklightStub::gMetaClass;
const OSMetaClass * const K60AppleBacklightStub::superClass =
    &IOService::gMetaClass;

K60AppleBacklightStub::K60AppleBacklightStub(const OSMetaClass *meta)
    : IOService(meta)
{
}

K60AppleBacklightStub::~K60AppleBacklightStub()
{
}

const OSMetaClass *
K60AppleBacklightStub::getMetaClass() const
{
    if (__atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass != nullptr) {
        return gAppleClass;
    }
    return &gMetaClass;
}

OSMetaClassConstructorInit(K60AppleBacklightStub, IOService, )
OSDefineDefaultStructors(K60AppleBacklightStub, IOService)

bool
K60AppleBacklightStub::impersonate(void)
{
    if (gAppleClass == nullptr) {
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");

        if (name != nullptr) {
            gAppleClass = OSMetaClass::getMetaClassWithName(name);
            name->release();
        }
    }
    if (gAppleClass == nullptr) {
        return false;
    }
    __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
    return true;
}

void
K60AppleBacklightStub::publishProperties(void)
{
    OSDictionary *brightness = OSDictionary::withCapacity(3);
    OSDictionary *milliNits = OSDictionary::withCapacity(3);
    OSDictionary *parameters = OSDictionary::withCapacity(2);

    if (brightness != nullptr) {
        static const struct {
            const char *key;
            uint32_t value;
        } levels[] = {
            { "min", 0 },
            { "max", 2047 },
            { "value", 2047 },
        };

        for (unsigned int i = 0; i < sizeof(levels) / sizeof(levels[0]); i++) {
            OSNumber *n = OSNumber::withNumber(levels[i].value, 32);

            if (n != nullptr) {
                brightness->setObject(levels[i].key, n);
                n->release();
            }
        }
    }
    if (milliNits != nullptr) {
        static const struct {
            const char *key;
            uint32_t value;
        } nits[] = {
            { "min", 2000 },
            { "max", 500000 },
            { "value", 500000 },
        };

        for (unsigned int i = 0; i < sizeof(nits) / sizeof(nits[0]); i++) {
            OSNumber *n = OSNumber::withNumber(nits[i].value, 32);

            if (n != nullptr) {
                milliNits->setObject(nits[i].key, n);
                n->release();
            }
        }
    }
    if (parameters != nullptr) {
        if (brightness != nullptr) {
            parameters->setObject("brightness", brightness);
        }
        if (milliNits != nullptr) {
            parameters->setObject("BrightnessMilliNits", milliNits);
        }
        setProperty("IODisplayParameters", parameters);
    }

    /*
     * iPadOS 27 CoreBrightness reads the marketing table, the product
     * luminances and the six-key calibration dictionary while it builds the
     * display container; missing values crash backboardd in CoreBrightness.
     * The numbers only scale the slider (the panel luminance was not
     * measured).  The panel itself remains under the GOP presenter.
     */
    {
        const int32_t marketing[3] = {
            (int32_t)(2U << 16), (int32_t)(140U << 16), (int32_t)(500U << 16),
        };

        if (OSData *data = OSData::withBytes(marketing, sizeof(marketing))) {
            setProperty("backlight-marketing-table", data);
            data->release();
        }
    }
    {
        const int32_t maxFixed = (int32_t)(500U << 16);

        if (OSData *data = OSData::withBytes(&maxFixed, sizeof(maxFixed))) {
            setProperty("LmaxProduct", data);
            data->release();
        }
    }
    {
        static const struct {
            const char *key;
            uint32_t nits;
        } products[] = {
            { "LminProduct", 2 },
            { "LmidProduct", 140 },
        };

        for (unsigned int i = 0; i < sizeof(products) / sizeof(products[0]); i++) {
            if (OSNumber *n = OSNumber::withNumber(products[i].nits, 32)) {
                setProperty(products[i].key, n);
                n->release();
            }
        }
    }
    {
        OSDictionary *cal = OSDictionary::withCapacity(6);

        if (cal != nullptr) {
            static const struct {
                const char *key;
                uint32_t nits;
            } fields[] = {
                { "lMinProduct", 2 },
                { "lMidProduct", 140 },
                { "lMaxProduct", 500 },
                { "lMinPanel", 2 },
                { "lMidPanel", 140 },
                { "lMaxPanel", 500 },
            };

            for (unsigned int i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
                OSNumber *n = OSNumber::withNumber((uint64_t)fields[i].nits << 16, 32);

                if (n != nullptr) {
                    cal->setObject(fields[i].key, n);
                    n->release();
                }
            }
            setProperty("backlight-calibration-parameters", cal);
            cal->release();
        }
    }
    {
        const uint8_t force = 1;

        if (OSData *data = OSData::withBytes(&force, sizeof(force))) {
            setProperty("force-brightness-control", data);
            data->release();
        }
    }

    setProperty("backlight-control", kOSBooleanTrue);
    setProperty("NativeSandboxGrantProcess", "backboardd,WindowServer,corebrightnessd");

    OSSafeReleaseNULL(parameters);
    OSSafeReleaseNULL(milliNits);
    OSSafeReleaseNULL(brightness);
}

IOReturn
K60AppleBacklightStub::setProperties(OSObject *properties)
{
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    OSNumber *nits;
    OSNumber *brightness;
    OSNumber *fade;

    if (dict == nullptr) {
        return kIOReturnBadArgument;
    }
    nits = OSDynamicCast(OSNumber, dict->getObject("brightness-nits"));
    brightness = OSDynamicCast(OSNumber, dict->getObject("brightness"));
    fade = OSDynamicCast(OSNumber, dict->getObject("FadePeriod"));

    if (fRequests < 24) {
        printf("K60-ARMBL: request #%u brightness=%u nits=0x%x fade=0x%x\n",
               (unsigned)(fRequests + 1),
               brightness != nullptr ? brightness->unsigned32BitValue() : 0U,
               nits != nullptr ? nits->unsigned32BitValue() : 0U,
               fade != nullptr ? fade->unsigned32BitValue() : 0U);
    }
    fRequests++;
    return kIOReturnSuccess;
}

void
K60AppleBacklightStub::startStub(void)
{
    uint32_t enable = 0;
    K60AppleBacklightStub *svc;
    IOService *provider;

    if (!PE_parse_boot_argn("k60_backlight_stub", &enable, sizeof(enable)) || enable == 0) {
        return;
    }
    if (gPublished != 0) {
        return;
    }

    svc = OSTypeAlloc(K60AppleBacklightStub);
    if (svc == nullptr) {
        printf("K60-ARMBL: allocation failed\n");
        return;
    }
    if (!svc->init()) {
        printf("K60-ARMBL: init failed\n");
        svc->release();
        return;
    }
    if (!svc->impersonate()) {
        printf("K60-ARMBL: AppleARMBacklight metaclass not found\n");
        svc->release();
        return;
    }
    provider = IOService::getPlatform();
    if (provider == nullptr || !svc->attach(provider)) {
        printf("K60-ARMBL: attach failed provider=%p\n", provider);
        svc->release();
        return;
    }
    svc->publishProperties();
    svc->registerService();
    gPublished = 1;
    printf("K60-ARMBL: published class=AppleARMBacklight backlight-control=1 level=0..2047 nits=2..500\n");
    svc->release();
}

extern "C" void
k60_applebacklight_stub_start(void)
{
    K60AppleBacklightStub::startStub();
}
