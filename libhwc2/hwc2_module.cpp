/*
 * Copyright (C) 2026 The LineageOS Project
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * hwc2_module.cpp — hwc2-native hwcomposer module for kminilte.
 *
 * device lifecycle, dispatch, hotplug, layer lifecycle, validate/present
 * with overlay assignment, bandwidth solver and dynamic recomposition.
 */

#define LOG_TAG "hwc2_exynos3470"
#define LOG_NDEBUG 0   /* ALOGV toggleable at runtime via log.tag */

#include <errno.h>
#include <string.h>
#include <unistd.h>
#include <log/log.h>
#include <hardware/hardware.h>
#include <system/graphics.h>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <linux/fb.h>
#include <hardware/gralloc.h>
#include <cutils/properties.h>
#include <algorithm>

#include "hwc2_device.h"
#include "hwc2_scanout.h"
#include "s3c_fb_kernel_abi.h"
#include "hwc2_fimc.h"
#include "gralloc_priv.h"
#include "exynos_format.h"

using exynos::Device;
using exynos::Display;
using exynos::LayerState;

/* log convention: ALOGI for init/lifecycle, ALOGD for validate
 * decisions (once per composition change), ALOGV for
 * frame-level details (per-frame), ALOGW/E for problem cases.
 * runtime filter: setprop log.tag.hwc2_exynos3470 VERBOSE|DEBUG */

/* gralloc format as readable string for logs */
static const char* fmtName(int fmt)
{
    switch (fmt) {
    case HAL_PIXEL_FORMAT_RGBA_8888: return "RGBA8888";
    case HAL_PIXEL_FORMAT_RGBX_8888: return "RGBX8888";
    case HAL_PIXEL_FORMAT_RGB_565:   return "RGB565";
    case HAL_PIXEL_FORMAT_BGRA_8888: return "BGRA8888";
    case HAL_PIXEL_FORMAT_RGB_888:   return "RGB888";
    case 0x101: return "YV12?";   /* hal_pixel_format_yv12 numerisch */
    case 0x105: return "NV12M";
    case 0x107: return "NV12MT";
    default: return "?";
    }
}

/* ------------------------------------------------------------------ */
/* hilfen                                                              */
/* ------------------------------------------------------------------ */

static inline Device* DEV(hwc2_device_t* d) { return Device::from(d); }

static Display* getDisplay(Device* dev, hwc2_display_t id)
{
    if (dev != nullptr && id == dev->primary.id)
        return &dev->primary;
    return nullptr;
}

/* ------------------------------------------------------------------ */
/* device-level                                                        */
/* ------------------------------------------------------------------ */

static void hwc2_getCapabilities(hwc2_device_t*, uint32_t* outCount,
        int32_t* outCapabilities)
{
    /* no hwc2 capabilities (no sideband/skip-init) — empty list */
    if (outCapabilities == nullptr)
        *outCount = 0;
    else
        *outCount = 0;
}

/* ------------------------------------------------------------------ */
/* display-config / attribute                                          */
/* ------------------------------------------------------------------ */

static int32_t hwc2_getDisplayType(hwc2_device_t* dev, hwc2_display_t id, int32_t* outType)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    *outType = d->type;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getDisplayAttribute(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t, int32_t attribute, int32_t* outValue)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    switch (attribute) {
    case HWC2_ATTRIBUTE_WIDTH:       *outValue = d->xres; break;
    case HWC2_ATTRIBUTE_HEIGHT:      *outValue = d->yres; break;
    case HWC2_ATTRIBUTE_VSYNC_PERIOD:*outValue = d->vsyncPeriod; break;
    case HWC2_ATTRIBUTE_DPI_X:       *outValue = -1; break;
    case HWC2_ATTRIBUTE_DPI_Y:       *outValue = -1; break;
    default: return HWC2_ERROR_BAD_PARAMETER;
    }
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getDisplayConfigs(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t* outNumConfigs, hwc2_config_t* outConfigs)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    if (outConfigs == nullptr) {
        *outNumConfigs = 1;
        return HWC2_ERROR_NONE;
    }
    if (*outNumConfigs < 1)
        return HWC2_ERROR_BAD_PARAMETER;
    outConfigs[0] = 0;
    *outNumConfigs = 1;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getActiveConfig(hwc2_device_t* dev, hwc2_display_t id, hwc2_config_t* outConfig)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    *outConfig = 0;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setActiveConfig(hwc2_device_t* dev, hwc2_display_t id, hwc2_config_t)
{
    if (!getDisplay(DEV(dev), id)) return HWC2_ERROR_BAD_DISPLAY;
    return HWC2_ERROR_NONE;   /* single config — always ok */
}

/* ------------------------------------------------------------------ */
/* power / vsync                                                       */
/* ------------------------------------------------------------------ */

static int32_t hwc2_setPowerMode(hwc2_device_t* dev, hwc2_display_t id, int32_t mode)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    if (d->hardwareInit) {
        bool blank = (mode == HWC2_POWER_MODE_OFF);
        /* stock behaviour: blank ioctl only, do NOT clear the scanout
         * after unblank — otherwise the display stays black until SF
         * frame liefert */
        exynos::displaySetBlank(d, blank);
    }
    d->powerMode = mode;
    ALOGI("setPowerMode(%d)", mode);
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setVsyncEnabled(hwc2_device_t* dev, hwc2_display_t id, int32_t enabled)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    d->vsyncEnabled = (enabled == HWC2_VSYNC_ENABLE);
    /* without S3CFB_SET_VSYNC_INT the fimd vsync irq stays off
     * -> no sysfs event -> SF "Faking VSYNC" (~1 fps) */
    ALOGV("setVsyncEnabled(%d)", enabled);
    if (d->fbFd >= 0) {
        uint32_t val = d->vsyncEnabled ? 1 : 0;
        if (ioctl(d->fbFd, S3CFB_SET_VSYNC_INT, &val) < 0)
            ALOGE("S3CFB_SET_VSYNC_INT(%u) failed: %s", val, strerror(errno));
    }
    return HWC2_ERROR_NONE;
}

/* ------------------------------------------------------------------ */
/* layer-lifecycle                                                     */
/* ------------------------------------------------------------------ */

static int32_t hwc2_createLayer(hwc2_device_t* dev, hwc2_display_t id, hwc2_layer_t* outLayer)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    static hwc2_layer_t nextId = 1;
    hwc2_layer_t lid = nextId++;
    d->layers.emplace(lid, LayerState{});
    *outLayer = lid;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_destroyLayer(hwc2_device_t* dev, hwc2_display_t id, hwc2_layer_t layer)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    auto it = d->layers.find(layer);
    if (it == d->layers.end()) return HWC2_ERROR_BAD_LAYER;
    if (it->second.acquireFenceFd >= 0)
        close(it->second.acquireFenceFd);   /* fence fd belongs to hwc */
    if (it->second.lastAcquireFenceFd >= 0)
        close(it->second.lastAcquireFenceFd);
    d->layers.erase(it);
    return HWC2_ERROR_NONE;
}

/* ------------------------------------------------------------------ */
/* layer setters — mechanical, persistent state                       */
/* ------------------------------------------------------------------ */

#define LAYER_OR_ERR(dev, id, lid) \
    Display* dsp = getDisplay(DEV(dev), id); \
    if (!dsp) return HWC2_ERROR_BAD_DISPLAY; \
    auto lit = dsp->layers.find(lid); \
    if (lit == dsp->layers.end()) return HWC2_ERROR_BAD_LAYER; \
    LayerState& L = lit->second;

static int32_t hwc2_setLayerBuffer(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, buffer_handle_t buffer, int32_t acquireFenceFd)
{
    LAYER_OR_ERR(dev, id, lid)
    L.buffer = buffer;
    L.acquireFenceFd = acquireFenceFd;
    if (acquireFenceFd >= 0) {
        if (L.lastAcquireFenceFd >= 0)
            close(L.lastAcquireFenceFd);
        L.lastAcquireFenceFd = dup(acquireFenceFd);
    }
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerCompositionType(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, int32_t type)
{
    LAYER_OR_ERR(dev, id, lid)
    L.compositionType = (hwc2_composition_t)type;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerDisplayFrame(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, hwc_rect_t frame)
{
    LAYER_OR_ERR(dev, id, lid)
    L.displayFrame = frame;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerSourceCrop(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, hwc_frect_t crop)
{
    LAYER_OR_ERR(dev, id, lid)
    L.sourceCrop = crop;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerPlaneAlpha(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, float alpha)
{
    LAYER_OR_ERR(dev, id, lid)
    L.planeAlpha = alpha;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerBlendMode(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, int32_t mode)
{
    LAYER_OR_ERR(dev, id, lid)
    L.blending = (hwc2_blend_mode_t)mode;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerTransform(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, int32_t transform)
{
    LAYER_OR_ERR(dev, id, lid)
    L.transform = transform;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerZOrder(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, uint32_t z)
{
    LAYER_OR_ERR(dev, id, lid)
    L.zOrder = z;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerColor(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, hwc_color_t color)
{
    LAYER_OR_ERR(dev, id, lid)
    L.color = color;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerDataspace(hwc2_device_t* dev, hwc2_display_t id,
        hwc2_layer_t lid, int32_t dataspace)
{
    LAYER_OR_ERR(dev, id, lid)
    L.dataspace = dataspace;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setLayerSurfaceDamage(hwc2_device_t*, hwc2_display_t,
        hwc2_layer_t, hwc_region_t)
{
    return HWC2_ERROR_NONE;   /* damage-tracking vorerst ignoriert */
}

static int32_t hwc2_setLayerVisibleRegion(hwc2_device_t*, hwc2_display_t,
        hwc2_layer_t, hwc_region_t)
{
    return HWC2_ERROR_NONE;   /* visible region: clipped in scanout —
                                 TODO account for sourceCrop clipping */
}

static int32_t hwc2_setLayerSidebandStream(hwc2_device_t*, hwc2_display_t,
        hwc2_layer_t, const native_handle_t*)
{
    return HWC2_ERROR_UNSUPPORTED;   /* no sideband support */
}

/* ------------------------------------------------------------------ */
/* the device's FIMC pipe — owned by Device, globally reachable here
 * for the static validate helpers. set in hwc2_open. */
namespace exynos { class FimcPipe; }
static exynos::FimcPipe* gFimcPipe = nullptr;

/* composition: validate/accept/present                              */
/* ------------------------------------------------------------------ */

static int32_t hwc2_setClientTarget(hwc2_device_t* dev, hwc2_display_t id,
        buffer_handle_t target, int32_t acquireFenceFd, int32_t, hwc_region_t)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    d->clientTarget = target;
    d->clientTargetFence = acquireFenceFd;
    return HWC2_ERROR_NONE;
}


/* ------------------------------------------------------------------ */
/* validate: z-ordering, eligibility, sandwich, window budget        */
/* ------------------------------------------------------------------ */

/* integer crop? direct scanout cannot do fractional offsets */
static bool cropIsInteger(const hwc_frect_t& c)
{
    return (c.left == (float)(int)c.left) && (c.top == (float)(int)c.top)
        && (c.right == (float)(int)c.right) && (c.bottom == (float)(int)c.bottom);
}

/* minimum visibility — applies to direct scanout AND the fimc path
 * (hardware constraint of the decon, not of the transform path) */
static bool layerVisibleEnough(const LayerState& L, int xres, int yres)
{
    const private_handle_t* ph = reinterpret_cast<const private_handle_t*>(L.buffer);
    int visL = L.displayFrame.left < 0 ? 0 : L.displayFrame.left;
    int visR = L.displayFrame.right > xres ? xres : L.displayFrame.right;
    int visW = visR - visL;
    if (visW <= 0)
        return false;
    /* byte semantics: 128 bytes minimum — for FIMC the dst buffer
     * is always 32bpp, so conservatively assume 4bpp here */
    int bpp = (ph && ph->format == HAL_PIXEL_FORMAT_RGB_565) ? 2 : 4;
    return visW * bpp >= 128;
}

/* eligibility for direct scanout without GSC — the conservative rule
 * set (rotation/scaling/yuv would need the GSC path and are
 * deliberately client-side here) */
static bool layerEligibleForOverlay(const LayerState& L, int xres, int yres,
        bool isBottom, const char** why)
{
    if (L.buffer == nullptr)
        { *why = "nobuf"; return false; }
    const private_handle_t* ph = reinterpret_cast<const private_handle_t*>(L.buffer);

    /* planeAlpha == 0 → never overlay (the scanout config maps alpha 0
     * to plane_alpha 255 — the layer would blit fully opaque).
     * bottom layer with planeAlpha != 1.0 → never overlay (win0 cannot
     * blend in hardware; the case is rejected generally rather than
     * only for win0, because window positions vary). */
    if (L.planeAlpha <= 0.0f)
        { *why = "alpha0"; return false; }
    if (isBottom && L.planeAlpha < 1.0f)
        { *why = "alpha0bottom"; return false; }

    /* format: only RGBA/RGBX/BGRA8888 + RGB565 (decon formats) */
    if (ph->format != HAL_PIXEL_FORMAT_RGBA_8888 &&
        ph->format != HAL_PIXEL_FORMAT_RGBX_8888 &&
        ph->format != HAL_PIXEL_FORMAT_BGRA_8888 &&
        ph->format != HAL_PIXEL_FORMAT_RGB_565)
        { *why = "fmt"; return false; }

    /* no rotation — that would need the GSC */
    if (L.transform != 0)
        { *why = "transform"; return false; }

    /* integer crop + no scaling (no scaler in the direct path) */
    if (!cropIsInteger(L.sourceCrop))
        { *why = "crop"; return false; }
    int cropW = (int)(L.sourceCrop.right - L.sourceCrop.left);
    int cropH = (int)(L.sourceCrop.bottom - L.sourceCrop.top);
    int frameW = L.displayFrame.right - L.displayFrame.left;
    int frameH = L.displayFrame.bottom - L.displayFrame.top;
    if (cropW != frameW || cropH != frameH)
        { *why = "scaled"; return false; }

    /* visible width after clipping >= 32 pixels at 32bpp (128 bytes —
     * hardware minimum, expressed in bytes). we compute
     * in pixels with bpp conversion */
    int visL = L.displayFrame.left < 0 ? 0 : L.displayFrame.left;
    int visR = L.displayFrame.right > xres ? xres : L.displayFrame.right;
    int visW = visR - visL;
    if (visW <= 0)
        { *why = "invisible"; return false; }
    int bpp = (ph->format == HAL_PIXEL_FORMAT_RGB_565) ? 2 : 4;
    if (visW * bpp < 128)
        { *why = "narrow"; return false; }

    /* RGB565: even x edges (hardware alignment) */
    if (ph->format == HAL_PIXEL_FORMAT_RGB_565) {
        if ((visL & 1) || (visW & 1))
            { *why = "odd565"; return false; }
    }

    /* color layers (SOLID_COLOR) and cursor are not in here —
     * compositionType COLOR is handled separately */
    if (L.compositionType == HWC2_COMPOSITION_SOLID_COLOR ||
        L.compositionType == HWC2_COMPOSITION_CURSOR)
        { *why = "colorlayer"; return false; }

    return true;
}

/* --- runtime switches (blob parity / feature isolation) ---
 * debug.hwc2.blobmode=1     : master — blob-faithful behaviour overall
 *                             (bwmodel=blob + all own extras off)
 * debug.hwc2.bwmodel=blob   : the blob's bandwidth solver instead of flat budget
 * debug.hwc2.no_static=1    : static-content path off
 * debug.hwc2.no_idskip=1    : identical-config ioctl skip off
 * debug.hwc2.no_dynrecomp=1 : dynamic recomposition (gles<8fps) off */
static bool propIs(const char* name, const char* val)
{
    char pv[PROPERTY_VALUE_MAX];
    property_get(name, pv, "");
    return strcmp(pv, val) == 0;
}
static bool blobModeOn()        { return propIs("debug.hwc2.blobmode", "1"); }
static bool bwModelBlob()       { return blobModeOn() || propIs("debug.hwc2.bwmodel", "blob"); }
static bool staticDisabled()    { return blobModeOn() || propIs("debug.hwc2.no_static", "1"); }
static bool dynRecompDisabled() { return blobModeOn() || propIs("debug.hwc2.no_dynrecomp", "1"); }

/* --- bandwidth solver, 1:1 port of the blob ---
 * model:
 * - windows in TWO bandwidth slots: {0,4}->slot A, {1,2,3}->slot B,
 *   budget 0x3e8000 px each.
 * - windows in the same slot must NOT overlap; touching edges
 *   already counts as overlap.
 * - window quota 5; the client target occupies a window at the
 *   z position of the lowest client layer and contributes a
 *   fullscreen rect + fullscreen pixels to its slot.
 * - pixels per layer = displayFrame area clipped to the screen.
 * - demote => complete solver restart (window positions shift);
 *   monotonically falling device count => terminates.
 * - global budget frameBwOverlay: sum of accepted dst areas
 *   + 1x fullscreen once fb is needed; > 0x1388000 px => demote
 *   below the fb block backwards, then above the fb block forwards. */
static const int32_t BW_SLOT_TABLE[5] = {0, 1, 1, 1, 0};
static const uint32_t BW_SLOT_BUDGET  = 0x3e8000;   /* 4096000 px */
static const int64_t  BW_TOTAL_BUDGET = 0x1388000;  /* 20480000 px */

static int32_t requiredPixels(const hwc_rect_t& f, int32_t xres, int32_t yres)
{
    int32_t w = f.right - f.left;
    int32_t h = f.bottom - f.top;
    if (f.left < 0)   w += f.left;
    if (f.right > xres) w -= (f.right - xres);
    if (f.top < 0)    h += f.top;
    if (f.bottom > yres) h -= (f.bottom - yres);
    return w * h;
}

/* strict rect test: touching edges count as overlap */
static bool rectsOverlap(const int32_t a[4], const int32_t b[4])
{
    if (a[0] > b[2]) return false;
    if (a[2] < b[0]) return false;
    if (a[1] > b[3]) return false;
    return a[3] >= b[1];
}

static int64_t dstArea(const LayerState& L)
{
    return (int64_t)(L.displayFrame.right - L.displayFrame.left) *
           (L.displayFrame.bottom - L.displayFrame.top);
}

static void blobBandwidthSolver(Display* d)
{
    const int32_t xres = d->xres, yres = d->yres;
    const size_t n = d->zOrdered.size();
    const uint32_t fullPx = (uint32_t)(xres * yres);

    for (int guard = 0; guard < 24; guard++) {
        int32_t slotRects[2][8][4];
        int slotCount[2] = {0, 0};
        uint32_t slotPixels[2] = {0, 0};

        /* fb block: position of the lowest/highest client layer */
        int firstFbPos = -1, lastFbPos = -1;
        for (size_t i = 0; i < n; i++) {
            if (d->layers[d->zOrdered[i]].offeredType == HWC2_COMPOSITION_CLIENT) {
                if (firstFbPos < 0) firstFbPos = (int)i;
                lastFbPos = (int)i;
            }
        }
        const bool fbNeeded = firstFbPos >= 0;

        int quota = 5;
        int devBelowFb = 0;
        if (fbNeeded) {
            /* all layers below firstFb are non-client by definition;
             * the fb window position = count of device layers below */
            for (int i = 0; i < firstFbPos; i++)
                if (d->layers[d->zOrdered[i]].offeredType == HWC2_COMPOSITION_DEVICE)
                    devBelowFb++;
            const int fbWinPos = devBelowFb;
            const int fbSlot = BW_SLOT_TABLE[fbWinPos > 4 ? 4 : fbWinPos];
            slotPixels[fbSlot] += fullPx;
            const int32_t fbRect[4] = {0, 0, xres - 1, yres - 1};
            memcpy(slotRects[fbSlot][slotCount[fbSlot]++], fbRect, sizeof(fbRect));
            quota--;
        }

        bool demoteHappened = false;
        int accepted = 0;
        for (size_t i = 0; i < n && !demoteHappened; i++) {
            LayerState& L = d->layers[d->zOrdered[i]];
            if (L.offeredType != HWC2_COMPOSITION_DEVICE)
                continue;

            /* window-position: gezaehlte device-layer, fb-window ueberspringen */
            int winIdx = accepted;
            if (fbNeeded && accepted >= devBelowFb)
                winIdx = accepted + 1;
            const int slot = BW_SLOT_TABLE[winIdx > 4 ? 4 : winIdx];
            const int32_t pixels = requiredPixels(L.displayFrame, xres, yres);

            bool accept = quota > 0 && winIdx <= 4 &&
                    (uint32_t)(pixels + slotPixels[slot]) <= BW_SLOT_BUDGET;
            const int32_t rect[4] = { L.displayFrame.left, L.displayFrame.top,
                    L.displayFrame.right - 1, L.displayFrame.bottom - 1 };
            if (accept) {
                for (int k = 0; k < slotCount[slot] && accept; k++)
                    if (rectsOverlap(rect, slotRects[slot][k]))
                        accept = false;   /* overlap in slot => demote */
            }
            if (accept || L.mustDevice) {
                /* mustDevice (drm-tiled): cannot be demoted — still
                 * gets positioned (blob: drm protection) so the model's
                 * window sequence matches the real scanout */
                if (slotCount[slot] < 8) {
                    memcpy(slotRects[slot][slotCount[slot]], rect, sizeof(rect));
                    slotCount[slot]++;
                }
                slotPixels[slot] += pixels;
                quota--;
                accepted++;
                continue;
            }
            ALOGV("validate: blob-bw demote layer %llu (win%d slot%d px=%d slotPx=%u quota=%d)",
                    (unsigned long long)d->zOrdered[i], winIdx, slot,
                    pixels, slotPixels[slot], quota);
            L.offeredType = HWC2_COMPOSITION_CLIENT;
            L.needsFimc = false;
            demoteHappened = true;
        }

        /* handleTotalBandwidthOverload: globales frame-budget */
        {
            int64_t frameBw = fbNeeded ? (int64_t)fullPx : 0;
            for (hwc2_layer_t lid : d->zOrdered)
                if (d->layers[lid].offeredType == HWC2_COMPOSITION_DEVICE)
                    frameBw += dstArea(d->layers[lid]);
            d->bwTotalKpx = (uint32_t)(frameBw / 1000);
            if (frameBw > BW_TOTAL_BUDGET - 1) {
                if (!fbNeeded) {
                    /* no fb yet: demote all overlays from the bottom,
                     * add one fullscreen to the budget */
                    bool fbAdded = false;
                    for (size_t i = 0; i < n && frameBw > BW_TOTAL_BUDGET - 1; i++) {
                        LayerState& L = d->layers[d->zOrdered[i]];
                        if (L.offeredType != HWC2_COMPOSITION_DEVICE || L.mustDevice)
                            continue;
                        L.offeredType = HWC2_COMPOSITION_CLIENT;
                        L.needsFimc = false;
                        demoteHappened = true;
                        if (!fbAdded) { frameBw += fullPx; fbAdded = true; }
                    }
                } else {
                    /* demote below the fb block, backwards */
                    for (int i = firstFbPos - 1; i >= 0 && frameBw > BW_TOTAL_BUDGET - 1; i--) {
                        LayerState& L = d->layers[d->zOrdered[i]];
                        if (L.offeredType != HWC2_COMPOSITION_DEVICE || L.mustDevice)
                            continue;
                        L.offeredType = HWC2_COMPOSITION_CLIENT;
                        L.needsFimc = false;
                        demoteHappened = true;
                        frameBw -= dstArea(L);
                    }
                    /* demote above the fb block, forwards */
                    for (int i = lastFbPos + 1; i < (int)n && frameBw > BW_TOTAL_BUDGET - 1; i++) {
                        LayerState& L = d->layers[d->zOrdered[i]];
                        if (L.offeredType != HWC2_COMPOSITION_DEVICE || L.mustDevice)
                            continue;
                        L.offeredType = HWC2_COMPOSITION_CLIENT;
                        L.needsFimc = false;
                        demoteHappened = true;
                        frameBw -= dstArea(L);
                    }
                }
            }
        }

        if (!demoteHappened) {
            ALOGV("validate: blob-bw ok — total=%lld px", (long long)d->bwTotalKpx * 1000);
            return;
        }
        /* solver restart: window positions have shifted */
    }
}

/* one complete sandwich pass: demotes all device layers that lie
 * STRICTLY between the lowest and highest client layer in z.
 * returns: true if at least one layer was demoted.
 * a single pass suffices: demoted layers were inside the range by
 * definition, min/max of the client z values do not change → after
 * that no device layer exists in the interval anymore. */
static bool sandwichPass(Display* d)
{
    bool anyClient = false;
    int64_t clientMinZ = INT64_MAX, clientMaxZ = INT64_MIN;
    for (hwc2_layer_t lid : d->zOrdered) {
        LayerState& L = d->layers[lid];
        if (L.offeredType == HWC2_COMPOSITION_CLIENT) {
            anyClient = true;
            clientMinZ = std::min(clientMinZ, (int64_t)L.zOrder);
            clientMaxZ = std::max(clientMaxZ, (int64_t)L.zOrder);
        }
    }
    if (!anyClient)
        return false;
    bool demoted = false;
    for (hwc2_layer_t lid : d->zOrdered) {
        LayerState& L = d->layers[lid];
        if (L.offeredType == HWC2_COMPOSITION_DEVICE && !L.mustDevice &&
            L.zOrder > clientMinZ && L.zOrder < clientMaxZ) {
            ALOGV("validate: sandwich-demote layer %llu z=%u",
                    (unsigned long long)lid, L.zOrder);
            L.offeredType = HWC2_COMPOSITION_CLIENT;
            L.needsFimc = false;
            demoted = true;
        }
    }
    return demoted;
}

/* reset the static path completely — needed in all validate paths
 * that bypass the static management (forceclient, compMode==GLES):
 * otherwise the present path would keep scanning the OLD
 * staticSavedFd after previously active static instead of the
 * freshly composed clientTarget (stale-frame ping-pong = flicker).
 * the fingerprint must also be dropped: if the hwc mode comes back
 * and the client stack is unchanged, static would reactivate in the
 * FIRST frame — with a staticSavedFd showing the picture from
 * BEFORE the gles phase. the re-arming (2 frames) forces fresh
 * client scanouts that update staticSavedConfig/staticSavedFd. */
static void staticReset(Display* d)
{
    if (d->staticState == Display::STATIC_ACTIVE && d->staticFramesActive > 0)
        ALOGD("static: released after %d frames (mode/forceclient reset)",
                d->staticFramesActive);
    d->staticState = Display::STATIC_INACTIVE;
    d->staticFramesActive = 0;
    d->staticClientHandles.clear();
    d->staticGeometryHash = 0;
    for (auto& kv : d->layers) kv.second.virtualOverlay = false;
}

static void validateComposition(Display* d)
{
    /* recomp-gate bookkeeping first and in EVERY path (including the
     * early exits) — otherwise the counters go stale in gles mode and
     * the vsync-thread evaluation works on corpses. blob-analog:
     * frameBwPx = area sum of all layers with buffer, videoLayerCount
     * = layers with a non-rgb format. */
    {
        uint64_t bwPx = 0;
        int videoCount = 0;
        for (auto& kv : d->layers) {
            LayerState& L = kv.second;
            if (L.buffer == nullptr)
                continue;
            const private_handle_t* ph =
                    reinterpret_cast<const private_handle_t*>(L.buffer);
            int64_t area = (int64_t)(L.displayFrame.right - L.displayFrame.left) *
                           (L.displayFrame.bottom - L.displayFrame.top);
            if (area > 0)
                bwPx += (uint64_t)area;
            bool rgb = (ph->format == HAL_PIXEL_FORMAT_RGBA_8888 ||
                        ph->format == HAL_PIXEL_FORMAT_RGBX_8888 ||
                        ph->format == HAL_PIXEL_FORMAT_BGRA_8888 ||
                        ph->format == HAL_PIXEL_FORMAT_RGB_565 ||
                        ph->format == HAL_PIXEL_FORMAT_RGB_888);
            if (!rgb)
                videoCount++;
        }
        d->frameBwPx = (uint32_t)(bwPx > UINT32_MAX ? UINT32_MAX : bwPx);
        d->videoLayerCount = videoCount;
    }

    /* debug: force full client composition */
    {
        char pv[PROPERTY_VALUE_MAX];
        property_get("debug.hwc2.forceclient", pv, "0");
        if (pv[0] == '1') {
            staticReset(d);
            d->zOrdered.clear();
            for (auto& kv : d->layers) {
                d->zOrdered.push_back(kv.first);
                kv.second.offeredType = HWC2_COMPOSITION_CLIENT;
                kv.second.assignedWindow = -1;
                kv.second.needsFimc = false;
                kv.second.scanoutBuffer = nullptr;
            }
            std::sort(d->zOrdered.begin(), d->zOrdered.end(),
                    [&](hwc2_layer_t a, hwc2_layer_t b) {
                        return d->layers[a].zOrder < d->layers[b].zOrder;
                    });
            return;
        }
    }
    /* dynamic recomp: in GLES mode mark everything client — SF
     * composes via GPU, only the client target goes to win0.
     * isolation switch no_dynrecomp/blobmode: the mode is ignored */
    if (d->compMode == 1 && !dynRecompDisabled()) {
        staticReset(d);
        d->zOrdered.clear();
        for (auto& kv : d->layers) {
            d->zOrdered.push_back(kv.first);
            kv.second.offeredType = HWC2_COMPOSITION_CLIENT;
            kv.second.assignedWindow = -1;
            kv.second.needsFimc = false;
            kv.second.scanoutBuffer = nullptr;
        }
        std::sort(d->zOrdered.begin(), d->zOrdered.end(),
                [&](hwc2_layer_t a, hwc2_layer_t b) {
                    return d->layers[a].zOrder < d->layers[b].zOrder;
                });
        return;
    }
    /* 1. z-ordering */
    d->zOrdered.clear();
    for (auto& kv : d->layers)
        d->zOrdered.push_back(kv.first);
    std::sort(d->zOrdered.begin(), d->zOrdered.end(),
            [&](hwc2_layer_t a, hwc2_layer_t b) {
                return d->layers[a].zOrder < d->layers[b].zOrder;
            });

    /* 2. initial eligibility -> offer device, else client.
     * order: direct scanout first (cheapest path), then
     * FIMC transform (rotation/scaling/YUV), else client. */
    Device* dev = nullptr;   /* fimc availability — set from validate */
    for (size_t zpos = 0; zpos < d->zOrdered.size(); zpos++) {
        hwc2_layer_t lid = d->zOrdered[zpos];
        LayerState& L = d->layers[lid];
        L.needsFimc = false;
        L.scanoutBuffer = nullptr;
        if (L.fimcDstFenceFd >= 0) { close(L.fimcDstFenceFd); L.fimcDstFenceFd = -1; }
        if (L.fimcSrcReleaseFd >= 0) { close(L.fimcSrcReleaseFd); L.fimcSrcReleaseFd = -1; }
        const char* why = nullptr;
        bool ok = layerEligibleForOverlay(L, d->xres, d->yres, zpos == 0, &why);
        if (!ok)
            ALOGV("validate: layer %llu ineligible: %s (fmt=0x%x tr=%d "
                    "crop=[%.1f,%.1f %.1fx%.1f] frame=[%d,%d %dx%d])",
                    (unsigned long long)lid, why ? why : "?",
                    L.buffer ? ((const private_handle_t*)L.buffer)->format : 0,
                    L.transform, L.sourceCrop.left, L.sourceCrop.top,
                    L.sourceCrop.right - L.sourceCrop.left,
                    L.sourceCrop.bottom - L.sourceCrop.top,
                    L.displayFrame.left, L.displayFrame.top,
                    L.displayFrame.right - L.displayFrame.left,
                    L.displayFrame.bottom - L.displayFrame.top);
        if (!ok && gFimcPipe != nullptr) {
            const private_handle_t* ph = L.buffer
                ? reinterpret_cast<const private_handle_t*>(L.buffer) : nullptr;
            if (ph && exynos::FimcPipe::needsTransform(L, ph) && layerVisibleEnough(L, d->xres, d->yres)) {
                ok = true;
                L.needsFimc = true;
            }
        }
        {
            const private_handle_t* ph = L.buffer
                ? reinterpret_cast<const private_handle_t*>(L.buffer) : nullptr;
            L.mustDevice = ok && ph &&
                    ph->format == HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP_M_TILED;
        }
        /* night light / daltonizer: SF applies the display color
         * matrix only when the frame has no device composition at
         * all — force everything client. exception: formats the GPU
         * cannot read (mfc-tiled video) stay on device, the matrix
         * simply does not reach them (same as on stock). */
        if (d->colorTransformActive && !L.mustDevice) {
            ok = false;
            L.needsFimc = false;
            L.scanoutBuffer = nullptr;
        }
        L.offeredType = ok ? HWC2_COMPOSITION_DEVICE : HWC2_COMPOSITION_CLIENT;
        L.assignedWindow = -1;
    }
    (void)dev;

    /* 3. sandwich rule + window budget, iterate until stable.
     * the client target sits at the z position of the lowest client
     * layer; device layers BETWEEN client layers would break the
     * z order (the target flattens all client layers) -> demote. */
    for (int iter = 0; iter < 4; iter++) {
        bool stable = !sandwichPass(d);

        /* budget: device-windows + 1 client-window <= 5 */
        bool anyClient = false;
        int devCount = 0;
        for (hwc2_layer_t lid : d->zOrdered) {
            if (d->layers[lid].offeredType == HWC2_COMPOSITION_DEVICE)
                devCount++;
            else if (d->layers[lid].offeredType == HWC2_COMPOSITION_CLIENT)
                anyClient = true;
        }
        int budget = 5 - (anyClient ? 1 : 0);
        while (devCount > budget) {
            /* demote: the largest device layer by area first
             * (bandwidth heuristic — sacrifice the most expensive
             * overlays first) */
            hwc2_layer_t victim = 0;
            int64_t victimArea = -1;
            for (hwc2_layer_t lid : d->zOrdered) {
                LayerState& L = d->layers[lid];
                if (L.offeredType != HWC2_COMPOSITION_DEVICE || L.mustDevice) continue;
                int64_t area = (int64_t)(L.displayFrame.right - L.displayFrame.left) *
                               (L.displayFrame.bottom - L.displayFrame.top);
                if (area > victimArea) {
                    victimArea = area;
                    victim = lid;
                }
            }
            if (victimArea < 0) break;
            ALOGV("validate: budget-demote layer %llu (area %lld)",
                    (unsigned long long)victim, (long long)victimArea);
            d->layers[victim].offeredType = HWC2_COMPOSITION_CLIENT;
            devCount--;
            stable = false;
        }

        if (stable) break;
    }

    /* 3b. bandwidth budget — two models, runtime selectable:
     *  "flat" (default): hwc2 cost model, budget persist.hwc2.bwbudget
     *  "blob" (debug.hwc2.bwmodel=blob / blobmode=1): 1:1 port of the
     *         blob solver (2 slots, overlap ban, 20Mpx total budget) */
    if (bwModelBlob()) {
        blobBandwidthSolver(d);
    } else {
        char propVal[PROPERTY_VALUE_MAX];
        property_get("persist.hwc2.bwbudget", propVal, "2800");
        uint32_t bwBudget = (uint32_t)atoi(propVal);
        bool anyClientBw = false;
        for (hwc2_layer_t lid : d->zOrdered)
            if (d->layers[lid].offeredType == HWC2_COMPOSITION_CLIENT)
                anyClientBw = true;

        for (;;) {
            uint32_t total = anyClientBw
                    ? (uint32_t)((d->xres * d->yres) / 1000) : 0;
            for (hwc2_layer_t lid : d->zOrdered) {
                LayerState& L = d->layers[lid];
                if (L.offeredType != HWC2_COMPOSITION_DEVICE) continue;
                uint32_t area = (uint32_t)(((int64_t)(L.displayFrame.right - L.displayFrame.left) *
                        (L.displayFrame.bottom - L.displayFrame.top)) / 1000);
                /* stock counts each overlay window plainly (+= area)
                 * — scanout load, not memory bus. */
                L.bwCostKpx = area;
                total += L.bwCostKpx;
            }
            d->bwTotalKpx = total;
            if (total <= bwBudget) break;
            /* demote most expensive device layer; loop ends without one */
            hwc2_layer_t victim = 0;
            uint32_t victimCost = 0;
            for (hwc2_layer_t lid : d->zOrdered) {
                LayerState& L = d->layers[lid];
                if (L.offeredType == HWC2_COMPOSITION_DEVICE && !L.mustDevice &&
                        L.bwCostKpx >= victimCost) {
                    victimCost = L.bwCostKpx;
                    victim = lid;
                }
            }
            if (victimCost == 0) break;
            ALOGV("validate: bw-demote layer %llu (cost %u Kpx, total %u > budget %u)",
                    (unsigned long long)victim, victimCost, total, bwBudget);
            LayerState& L = d->layers[victim];
            L.offeredType = HWC2_COMPOSITION_CLIENT;
            L.needsFimc = false;
            anyClientBw = true;
        }
        ALOGV("validate: bandwidth total=%u Kpx/frame budget=%u", d->bwTotalKpx, bwBudget);
    }

    /* 3d. sandwich follow-up after the bandwidth demotes — the blob
     * re-runs in determineBandwidthSupport immediately after EVERY
     * demote (0x400 sandwich bits in the same pass). demotes widen the
     * client z range and can enclose device layers that were outside
     * before (e.g. D(z1) D(z2) C(z3) with bw-demote of D(z1):
     * client range becomes [1,3] and encloses D(z2)). without the
     * follow-up such a layer would break the client target's z order
     * via window scanout. bandwidth- and window-budget-wise the
     * follow-up is always safe (demotes only reduce). */
    sandwichPass(d);

    /* 3c. static-content path (stock concept, hwc2-native).
     * if the client stack does not change across consecutive frames
     * (same handles + geometry), SF needs to compose nothing new:
     * all client layers are offered as DEVICE (virtual overlays —
     * get NO windows), and the client window keeps scanning the OLD
     * target buffer (saved config, persistent fd dup). the GPU goes
     * completely to sleep in static phases (reading, homescreen,
     * video-ui).
     *
     * activation conditions v1:
     *  - client layers exist (otherwise nothing to gain)
     *  - client target is the Z-topmost element (all device layers
     *    below it) — covers video-under-ui and pure-static;
     *    overlays above the client (pip) are a v1 gap
     *  - fingerprint identical to previous validate (2 frames latency)
     *  - saved config present */
    if (staticDisabled()) {
        /* isolation switch: static path off (blobmode/no_static) —
         * reset stale state so the scanout does not fall back to
         * saved configs */
        d->staticState = Display::STATIC_INACTIVE;
        d->staticFramesActive = 0;
        for (auto& kv : d->layers) kv.second.virtualOverlay = false;
    } else {
        /* fingerprint of the client layers. completeness is
         * SAFETY-relevant here: whatever is not in the hash can
         * silently change under static-active → stale picture.
         * therefore now also: crop right/bottom (were forgotten),
         * color rgba (solid-color layers have no buffer!) and a
         * null-buffer marker so solid-color layers do not slip
         * through the handle comparison with handle 0. */
        std::vector<uint64_t> handles;
        uint64_t hash = 1469598103934665603ULL;   /* fnv-1a */
        auto mix = [&](uint64_t v) {
            hash ^= v; hash *= 1099511628211ULL;
        };
        int64_t clientMinZs = INT64_MAX, devMaxZs = INT64_MIN;
        int clientCount = 0, devCountS = 0;
        for (hwc2_layer_t lid : d->zOrdered) {
            LayerState& L = d->layers[lid];
            if (L.offeredType == HWC2_COMPOSITION_CLIENT) {
                clientCount++;
                clientMinZs = std::min(clientMinZs, (int64_t)L.zOrder);
                const private_handle_t* ph = L.buffer
                        ? reinterpret_cast<const private_handle_t*>(L.buffer) : nullptr;
                uint64_t h = ph ? (uint64_t)(uintptr_t)ph : 0xdead0000ULL;
                handles.push_back(h);
                mix(h);
                mix((uint64_t)(uint32_t)L.displayFrame.left << 32 | (uint32_t)L.displayFrame.top);
                mix((uint64_t)(uint32_t)L.displayFrame.right << 32 | (uint32_t)L.displayFrame.bottom);
                mix((uint64_t)L.transform << 32 | (uint32_t)L.zOrder);
                mix((uint64_t)(uint32_t)(L.sourceCrop.left * 16.f) << 32 |
                        (uint32_t)(L.sourceCrop.top * 16.f));
                mix((uint64_t)(uint32_t)(L.sourceCrop.right * 16.f) << 32 |
                        (uint32_t)(L.sourceCrop.bottom * 16.f));
                mix((uint64_t)(uint32_t)(L.planeAlpha * 255.f) << 8 | (uint32_t)L.blending);
                mix((uint64_t)L.color.r << 24 | (uint64_t)L.color.g << 16 |
                        (uint64_t)L.color.b << 8 | (uint64_t)L.color.a);
            } else if (L.offeredType == HWC2_COMPOSITION_DEVICE) {
                devCountS++;
                devMaxZs = std::max(devMaxZs, (int64_t)L.zOrder);
            }
        }

        bool fingerprintSame = (clientCount > 0) &&
                (handles == d->staticClientHandles) &&
                (hash == d->staticGeometryHash);
        /* blob-faithful (skipStaticLayers, step 5): static only with
         * at least one real overlay (devCountS >= 1). that is not just
         * blob formalism but semantics: static content produces NO
         * frames on its own — only an active overlay (video!) or an
         * animation drives the frame loop against which the gpu
         * saving pays off at all. pure-client "static" is in truth an
         * idle screen without frames. */
        bool clientTopmost = (clientCount > 0) && (devCountS >= 1) &&
                (clientMinZs > devMaxZs);

        /* virtualOverlay marker always fresh */
        for (auto& kv : d->layers) kv.second.virtualOverlay = false;

        if (!clientTopmost || !fingerprintSame || !d->staticSavedValid) {
            /* static off/recording: store new fingerprint */
            d->staticClientHandles = handles;
            d->staticGeometryHash = hash;
            if (d->staticState == Display::STATIC_ACTIVE) {
                ALOGD("static: released after %d frames", d->staticFramesActive);
                d->staticFramesActive = 0;
            }
            d->staticState = clientTopmost ? Display::STATIC_ARMED
                                           : Display::STATIC_INACTIVE;
        } else {
            /* active: all client layers -> device (virtual overlay) */
            d->staticState = Display::STATIC_ACTIVE;
            for (hwc2_layer_t lid : d->zOrdered) {
                LayerState& L = d->layers[lid];
                if (L.offeredType == HWC2_COMPOSITION_CLIENT) {
                    L.offeredType = HWC2_COMPOSITION_DEVICE;
                    L.virtualOverlay = true;
                }
            }
            if (d->staticFramesActive == 0)
                ALOGD("static: active (%d client layers virtualized, %d overlays)",
                        clientCount, devCountS);
            d->staticFramesActive++;
        }
    }

    /* 4. window-zuweisung in z-reihenfolge (unterster device-layer = win 0) */
    int win = 0;
    bool clientSeen = false;
    int clientWin = -1;
    for (hwc2_layer_t lid : d->zOrdered) {
        LayerState& L = d->layers[lid];
        if (L.offeredType == HWC2_COMPOSITION_CLIENT && !clientSeen) {
            clientSeen = true;
            clientWin = win++;
        }
        if (L.offeredType == HWC2_COMPOSITION_DEVICE && !L.virtualOverlay)
            L.assignedWindow = win++;
    }

    for (hwc2_layer_t lid : d->zOrdered) {
        LayerState& L = d->layers[lid];
        const private_handle_t* ph = L.buffer
            ? reinterpret_cast<const private_handle_t*>(L.buffer) : nullptr;
        ALOGV("validate: layer %llu z=%u [%d,%d %dx%d] fmt=%s tr=%d -> %s win=%d",
                (unsigned long long)lid, L.zOrder,
                L.displayFrame.left, L.displayFrame.top,
                L.displayFrame.right - L.displayFrame.left,
                L.displayFrame.bottom - L.displayFrame.top,
                ph ? fmtName(ph->format) : "(null)", L.transform,
                L.offeredType == HWC2_COMPOSITION_DEVICE ? "DEVICE" : "client",
                L.assignedWindow);
    }
    if (clientWin >= 0)
        ALOGV("validate: client-target -> window %d", clientWin);
}

static int32_t hwc2_validateDisplay(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t* outNumTypes, uint32_t* outNumRequests)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;

    validateComposition(d);
    uint32_t changed = 0;
    for (auto& kv : d->layers) {
        if (kv.second.compositionType != kv.second.offeredType)
            changed++;
    }
    *outNumTypes = changed;
    *outNumRequests = 0;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getChangedCompositionTypes(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t* outNumElements, hwc2_layer_t* outLayers, int32_t* outTypes)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    uint32_t count = 0;
    for (auto& kv : d->layers) {
        if (kv.second.compositionType != kv.second.offeredType) {
            if (outLayers && count < *outNumElements) {
                outLayers[count] = kv.first;
                outTypes[count] = kv.second.offeredType;
            }
            count++;
        }
    }
    if (outLayers == nullptr) {
        *outNumElements = count;
        return HWC2_ERROR_NONE;
    }
    int32_t ret = (count > *outNumElements) ? HWC2_ERROR_BAD_PARAMETER : HWC2_ERROR_NONE;
    *outNumElements = count < *outNumElements ? count : *outNumElements;
    return ret;
}

static int32_t hwc2_acceptDisplayChanges(hwc2_device_t* dev, hwc2_display_t id)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    for (auto& kv : d->layers)
        kv.second.compositionType = kv.second.offeredType;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_presentDisplay(hwc2_device_t* dev, hwc2_display_t id, int32_t* outPresentFence)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    /* dynamic-recomp fps counter: only count frames AFTER the window
     * start. the vsync thread moves fpsWindowStart into the future on
     * a mode switch (quench) — the invalidate burst the switch itself
     * triggers would otherwise artificially inflate the measured fps
     * (oscillator feedback). */
    struct timespec tq;
    clock_gettime(CLOCK_MONOTONIC, &tq);
    int64_t frameNowNs = tq.tv_sec * 1000000000LL + tq.tv_nsec;
    if (frameNowNs >= d->fpsWindowStart.load())
        d->windowFrameCount++;

    /* FIMC transforms run before scanout. on error the layer is
     * dropped (window freed), not scanned: better a missing layer than
     * wrong colours/offsets. */
    if (gFimcPipe != nullptr) {
        for (hwc2_layer_t lid : d->zOrdered) {
            LayerState& L = d->layers[lid];
            if (!L.needsFimc || L.assignedWindow < 0)
                continue;
            /* v2 async: no userspace wait — the acquire fence goes to
             * the kernel via dup; the completion fence becomes the
             * scanout window fence directly (hardware chaining) */
            L.scanoutBuffer = gFimcPipe->transformAsync(L, L.acquireFenceFd,
                    &L.fimcDstFenceFd, &L.fimcSrcReleaseFd);
            if (L.scanoutBuffer == nullptr) {
                ALOGE("present: fimc transform failed, dropping layer %llu",
                        (unsigned long long)lid);
                L.assignedWindow = -1;
            }
        }
    }

    int32_t ret = exynos::displayPresentScanout(d, outPresentFence);

    /* report retire fence to dst pool — slot reuse waits on it */
    if (gFimcPipe != nullptr && d->lastRetireFence >= 0) {
        std::vector<buffer_handle_t> scanned;
        for (hwc2_layer_t lid : d->zOrdered) {
            LayerState& L = d->layers[lid];
            if (L.scanoutBuffer != nullptr) {
                scanned.push_back(L.scanoutBuffer);
                L.scanoutBuffer = nullptr;   /* frame-ende: ergebnis verfaellt */
            }
        }
        if (!scanned.empty())
            gFimcPipe->noteFrameRetired(scanned, d->lastRetireFence);
    }

    /* acquire fences are consumed (as dups in the ioctl) — close */
    for (auto& kv : d->layers) {
        if (kv.second.acquireFenceFd >= 0) {
            close(kv.second.acquireFenceFd);
            kv.second.acquireFenceFd = -1;
        }
    }
    if (d->clientTargetFence >= 0) {
        close(d->clientTargetFence);
        d->clientTargetFence = -1;
    }
    return ret;
}

static int32_t hwc2_getReleaseFences(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t* outNumElements, hwc2_layer_t* outLayers, int32_t* outFenceFds)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;

    /* two-call protocol (HwcHal::presentDisplay): the first call has
     * outLayers==nullptr and only queries the count. it must have NO
     * side effects — the old implementation lacked this early return,
     * so *outNumElements (0!) stayed unchanged and SF never received
     * a single release fence: every device buffer was handed back
     * immediately while the decon was still scanning it (flicker on
     * fast redraws). incidentally the count call also closed
     * fimcSrcReleaseFd early. */
    uint32_t count = 0;
    for (auto& kv : d->layers)
        if (kv.second.compositionType == HWC2_COMPOSITION_DEVICE)
            count++;

    if (outLayers == nullptr || outFenceFds == nullptr) {
        *outNumElements = count;
        return HWC2_ERROR_NONE;
    }

    uint32_t written = 0;
    for (auto& kv : d->layers) {
        if (kv.second.compositionType != HWC2_COMPOSITION_DEVICE)
            continue;
        if (written >= *outNumElements) {
            /* array too small (should not happen) — emit nothing,
             * but do not leak a possible fimc fence */
            if (kv.second.fimcSrcReleaseFd >= 0) {
                close(kv.second.fimcSrcReleaseFd);
                kv.second.fimcSrcReleaseFd = -1;
            }
            continue;
        }
        LayerState& L = kv.second;
        outLayers[written] = kv.first;
        if (L.fimcSrcReleaseFd >= 0) {
            /* fimc-transformed layer: the src completion fence is the
             * more precise release (signals when the FIMC has fully
             * READ the buffer — typically before frame end). ownership
             * goes to SF. */
            outFenceFds[written] = L.fimcSrcReleaseFd;
            L.fimcSrcReleaseFd = -1;
        } else if (L.virtualOverlay) {
            /* static path: the buffer is never scanned (its picture
             * lives in the stale client target) — blob-faithful
             * acquire passthrough (handleStaticLayers: releaseFenceFd
             * = acquireFenceFd): the slot's last delivered acquire
             * fence signals as soon as the producer finished writing
             * (long done), scanout waiting is unnecessary. */
            outFenceFds[written] = (L.lastAcquireFenceFd >= 0)
                    ? dup(L.lastAcquireFenceFd) : -1;
        } else {
            /* adapter-faithful (DeferredFence in HWC2On1Adapter):
             * release fence = fence N-1 — signals at the latch of
             * config N = when the buffer of N-1 leaves scanout. */
            outFenceFds[written] = (d->releaseFenceQ[0] >= 0)
                    ? dup(d->releaseFenceQ[0]) : -1;
        }
        written++;
    }
    *outNumElements = written;
    if (d->lastRetireFence >= 0) {
        close(d->lastRetireFence);
        d->lastRetireFence = -1;
    }
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getDisplayRequests(hwc2_device_t*, hwc2_display_t, int32_t*,
        uint32_t*, hwc2_layer_t*, int32_t*)
{
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getClientTargetSupport(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t, uint32_t, int32_t, int32_t)
{
    if (!getDisplay(DEV(dev), id)) return HWC2_ERROR_BAD_DISPLAY;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getMaxVirtualDisplayCount(hwc2_device_t*)
{
    return 1;   /* virtual display for screenshots — TODO implement */
}

static int32_t hwc2_createVirtualDisplay(hwc2_device_t*, uint32_t, uint32_t,
        int32_t*, hwc2_display_t*)
{
    return HWC2_ERROR_UNSUPPORTED;   /* TODO */
}

static int32_t hwc2_destroyVirtualDisplay(hwc2_device_t*, hwc2_display_t)
{
    return HWC2_ERROR_UNSUPPORTED;
}

static int32_t hwc2_getColorModes(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t* outNumModes, int32_t* outModes)
{
    if (!getDisplay(DEV(dev), id)) return HWC2_ERROR_BAD_DISPLAY;
    if (outModes == nullptr) {
        *outNumModes = 1;
        return HWC2_ERROR_NONE;
    }
    outModes[0] = HAL_COLOR_MODE_NATIVE;
    *outNumModes = 1;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setColorMode(hwc2_device_t* dev, hwc2_display_t id, int32_t)
{
    if (!getDisplay(DEV(dev), id)) return HWC2_ERROR_BAD_DISPLAY;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setColorTransform(hwc2_device_t* dev, hwc2_display_t id,
        const float* matrix, int32_t hint)
{
    Display* d = getDisplay(DEV(dev), id);
    if (!d) return HWC2_ERROR_BAD_DISPLAY;
    /* the decon has no programmable color matrix — we cannot apply
     * the transform in hardware. accepting the call and flagging the
     * state makes validate force full client composition while the
     * transform is active, so SF applies the matrix itself (it only
     * does so when no device-composed layer exists in the frame).
     * returning UNSUPPORTED here produced exactly the night-light
     * bug: the matrix landed only in frames that happened to be
     * fully client-composed anyway -> "mostly off, flickers". */
    bool identity = (hint == HAL_COLOR_TRANSFORM_IDENTITY) || (matrix == nullptr);
    if (!identity) {
        static const float kIdent[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
        identity = !memcmp(matrix, kIdent, sizeof(kIdent));
    }
    if (d->colorTransformActive != !identity)
        ALOGD("colortransform: %s", identity ? "off (identity)" : "active");
    d->colorTransformActive = !identity;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setCursorPosition(hwc2_device_t*, hwc2_display_t,
        hwc2_layer_t, int32_t, int32_t)
{
    return HWC2_ERROR_UNSUPPORTED;
}

static int32_t hwc2_getDisplayName(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t* outSize, char* outName)
{
    if (!getDisplay(DEV(dev), id)) return HWC2_ERROR_BAD_DISPLAY;
    static const char name[] = "exynos3470";
    if (outName == nullptr) {
        *outSize = sizeof(name) - 1;
        return HWC2_ERROR_NONE;
    }
    uint32_t n = *outSize < sizeof(name) - 1 ? *outSize : sizeof(name) - 1;
    memcpy(outName, name, n);
    *outSize = n;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getDozeSupport(hwc2_device_t* dev, hwc2_display_t id, int32_t* outSupport)
{
    if (!getDisplay(DEV(dev), id)) return HWC2_ERROR_BAD_DISPLAY;
    *outSupport = 0;   /* no doze/ambient mode on the 3470 panel */
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_getHdrCapabilities(hwc2_device_t* dev, hwc2_display_t id,
        uint32_t* outNumTypes, int32_t* /*outTypes*/, float* outMaxLuminance,
        float* outMaxAverageLuminance, float* outMinLuminance)
{
    if (!getDisplay(DEV(dev), id)) return HWC2_ERROR_BAD_DISPLAY;
    *outNumTypes = 0;   /* no hdr */
    if (outMaxLuminance) *outMaxLuminance = 0.f;
    if (outMaxAverageLuminance) *outMaxAverageLuminance = 0.f;
    if (outMinLuminance) *outMinLuminance = 0.f;
    return HWC2_ERROR_NONE;
}

static int32_t hwc2_setOutputBuffer(hwc2_device_t*, hwc2_display_t,
        buffer_handle_t, int32_t)
{
    /* virtual displays only — not implemented yet */
    return HWC2_ERROR_UNSUPPORTED;
}

static void hwc2_dump(hwc2_device_t*, uint32_t* outSize, char* outBuffer)
{
    static const char info[] = "hwc2 exynos3470 (skelett)\n";
    if (outBuffer == nullptr) {
        *outSize = sizeof(info);
        return;
    }
    uint32_t len = sizeof(info) < *outSize ? sizeof(info) : *outSize;
    memcpy(outBuffer, info, len);
    *outSize = len;
}

/* callbacks: hotplug/vsync/refresh */
static void hwc2_registerCallback(hwc2_device_t* dev, int32_t descriptor,
        hwc2_callback_data_t data, hwc2_function_pointer_t fn)
{
    Device* d = DEV(dev);
    switch (descriptor) {
    case HWC2_CALLBACK_HOTPLUG:
        d->hotplugData = data;
        d->hotplugFn = reinterpret_cast<HWC2_PFN_HOTPLUG>(fn);
        if (fn != nullptr) {
            /* kontrakt: primaer-display meldet sich sofort */
            auto cb = reinterpret_cast<HWC2_PFN_HOTPLUG>(fn);
            cb(data, d->primary.id, HWC2_CONNECTION_CONNECTED);
        }
        break;
    case HWC2_CALLBACK_VSYNC:
        d->vsyncData = data;
        d->vsyncFn = reinterpret_cast<HWC2_PFN_VSYNC>(fn);
        break;
    case HWC2_CALLBACK_REFRESH:
        d->refreshData = data;
        d->refreshFn = reinterpret_cast<HWC2_PFN_REFRESH>(fn);
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ */
/* getFunction-dispatch                                                */
/* ------------------------------------------------------------------ */

static hwc2_function_pointer_t hwc2_getFunction(hwc2_device_t*, int32_t descriptor)
{
    switch (descriptor) {
    case HWC2_FUNCTION_ACCEPT_DISPLAY_CHANGES:     return (hwc2_function_pointer_t)hwc2_acceptDisplayChanges;
    case HWC2_FUNCTION_CREATE_LAYER:               return (hwc2_function_pointer_t)hwc2_createLayer;
    case HWC2_FUNCTION_CREATE_VIRTUAL_DISPLAY:     return (hwc2_function_pointer_t)hwc2_createVirtualDisplay;
    case HWC2_FUNCTION_DESTROY_LAYER:              return (hwc2_function_pointer_t)hwc2_destroyLayer;
    case HWC2_FUNCTION_DESTROY_VIRTUAL_DISPLAY:    return (hwc2_function_pointer_t)hwc2_destroyVirtualDisplay;
    case HWC2_FUNCTION_GET_DOZE_SUPPORT:         return (hwc2_function_pointer_t)hwc2_getDozeSupport;
    case HWC2_FUNCTION_GET_DISPLAY_NAME:         return (hwc2_function_pointer_t)hwc2_getDisplayName;
    case HWC2_FUNCTION_GET_HDR_CAPABILITIES:     return (hwc2_function_pointer_t)hwc2_getHdrCapabilities;
    case HWC2_FUNCTION_SET_OUTPUT_BUFFER:        return (hwc2_function_pointer_t)hwc2_setOutputBuffer;
    case HWC2_FUNCTION_DUMP:                       return (hwc2_function_pointer_t)hwc2_dump;
    case HWC2_FUNCTION_GET_ACTIVE_CONFIG:          return (hwc2_function_pointer_t)hwc2_getActiveConfig;
    case HWC2_FUNCTION_GET_CHANGED_COMPOSITION_TYPES: return (hwc2_function_pointer_t)hwc2_getChangedCompositionTypes;
    case HWC2_FUNCTION_GET_CLIENT_TARGET_SUPPORT:  return (hwc2_function_pointer_t)hwc2_getClientTargetSupport;
    case HWC2_FUNCTION_GET_COLOR_MODES:            return (hwc2_function_pointer_t)hwc2_getColorModes;
    case HWC2_FUNCTION_GET_DISPLAY_ATTRIBUTE:      return (hwc2_function_pointer_t)hwc2_getDisplayAttribute;
    case HWC2_FUNCTION_GET_DISPLAY_REQUESTS:      return (hwc2_function_pointer_t)hwc2_getDisplayRequests;
    case HWC2_FUNCTION_GET_DISPLAY_CONFIGS:        return (hwc2_function_pointer_t)hwc2_getDisplayConfigs;
    case HWC2_FUNCTION_GET_DISPLAY_TYPE:           return (hwc2_function_pointer_t)hwc2_getDisplayType;
    case HWC2_FUNCTION_GET_MAX_VIRTUAL_DISPLAY_COUNT: return (hwc2_function_pointer_t)hwc2_getMaxVirtualDisplayCount;
    case HWC2_FUNCTION_GET_RELEASE_FENCES:         return (hwc2_function_pointer_t)hwc2_getReleaseFences;
    case HWC2_FUNCTION_PRESENT_DISPLAY:            return (hwc2_function_pointer_t)hwc2_presentDisplay;
    case HWC2_FUNCTION_REGISTER_CALLBACK:          return (hwc2_function_pointer_t)hwc2_registerCallback;
    case HWC2_FUNCTION_SET_ACTIVE_CONFIG:          return (hwc2_function_pointer_t)hwc2_setActiveConfig;
    case HWC2_FUNCTION_SET_CLIENT_TARGET:          return (hwc2_function_pointer_t)hwc2_setClientTarget;
    case HWC2_FUNCTION_SET_COLOR_MODE:             return (hwc2_function_pointer_t)hwc2_setColorMode;
    case HWC2_FUNCTION_SET_COLOR_TRANSFORM:        return (hwc2_function_pointer_t)hwc2_setColorTransform;
    case HWC2_FUNCTION_SET_CURSOR_POSITION:        return (hwc2_function_pointer_t)hwc2_setCursorPosition;
    case HWC2_FUNCTION_SET_LAYER_BLEND_MODE:       return (hwc2_function_pointer_t)hwc2_setLayerBlendMode;
    case HWC2_FUNCTION_SET_LAYER_BUFFER:           return (hwc2_function_pointer_t)hwc2_setLayerBuffer;
    case HWC2_FUNCTION_SET_LAYER_COLOR:            return (hwc2_function_pointer_t)hwc2_setLayerColor;
    case HWC2_FUNCTION_SET_LAYER_COMPOSITION_TYPE: return (hwc2_function_pointer_t)hwc2_setLayerCompositionType;
    case HWC2_FUNCTION_SET_LAYER_DATASPACE:        return (hwc2_function_pointer_t)hwc2_setLayerDataspace;
    case HWC2_FUNCTION_SET_LAYER_DISPLAY_FRAME:    return (hwc2_function_pointer_t)hwc2_setLayerDisplayFrame;
    case HWC2_FUNCTION_SET_LAYER_PLANE_ALPHA:      return (hwc2_function_pointer_t)hwc2_setLayerPlaneAlpha;
    case HWC2_FUNCTION_SET_LAYER_SIDEBAND_STREAM:  return (hwc2_function_pointer_t)hwc2_setLayerSidebandStream;
    case HWC2_FUNCTION_SET_LAYER_SOURCE_CROP:      return (hwc2_function_pointer_t)hwc2_setLayerSourceCrop;
    case HWC2_FUNCTION_SET_LAYER_SURFACE_DAMAGE:   return (hwc2_function_pointer_t)hwc2_setLayerSurfaceDamage;
    case HWC2_FUNCTION_SET_LAYER_TRANSFORM:        return (hwc2_function_pointer_t)hwc2_setLayerTransform;
    case HWC2_FUNCTION_SET_LAYER_VISIBLE_REGION:   return (hwc2_function_pointer_t)hwc2_setLayerVisibleRegion;
    case HWC2_FUNCTION_SET_LAYER_Z_ORDER:          return (hwc2_function_pointer_t)hwc2_setLayerZOrder;
    case HWC2_FUNCTION_SET_POWER_MODE:             return (hwc2_function_pointer_t)hwc2_setPowerMode;
    case HWC2_FUNCTION_SET_VSYNC_ENABLED:          return (hwc2_function_pointer_t)hwc2_setVsyncEnabled;
    case HWC2_FUNCTION_VALIDATE_DISPLAY:           return (hwc2_function_pointer_t)hwc2_validateDisplay;
    default:
        return nullptr;
    }
}


/* ------------------------------------------------------------------ */
/* vsync thread — sysfs POLLPRI, but with path probing instead of    */
/* a hardcoded exynos4-fb.0 (the path may differ on the 3470 —        */
/* fb0/device/vsync resolves through the symlink to the real        */
/* platform device)                                                  */
/* ------------------------------------------------------------------ */

static int openVsyncSysfs()
{
    static const char* candidates[] = {
        "/sys/class/graphics/fb0/device/vsync",
        "/sys/devices/platform/exynos-sysmmu.10/exynos4-fb.0/vsync",
        nullptr,
    };
    for (int i = 0; candidates[i]; i++) {
        int fd = open(candidates[i], O_RDONLY);
        if (fd >= 0) {
            ALOGI("vsync sysfs: %s", candidates[i]);
            return fd;
        }
    }
    ALOGE("no vsync sysfs attribute found");
    return -1;
}

static void* vsyncThreadMain(void* data)
{
    Device* dev = reinterpret_cast<Device*>(data);
    Display* d = &dev->primary;

    char buf[4096];
    if (read(d->fbFd >= 0 ? dev->vsyncSysfsFd : -1, buf, sizeof(buf)) < 0) {
        /* initial read — failure is not fatal (some drivers only
         * deliver data on the first event) */
        ALOGW("initial vsync read failed: %s", strerror(errno));
    }

    struct pollfd pfd;
    pfd.fd = dev->vsyncSysfsFd;
    pfd.events = POLLPRI;

    while (dev->vsyncThreadRun) {
        /* dynamic-recomp fps evaluation: 250ms window, 8fps threshold;
         * only the switch TO gles triggers a refresh (the switch back
         * takes effect on the next validate anyway). must run before
         * the continue paths — without vsync-int only timeouts arrive,
         * which is exactly when fps is low. */
        struct timespec nw;
        clock_gettime(CLOCK_MONOTONIC, &nw);
        int64_t nowNs = nw.tv_sec * 1000000000LL + nw.tv_nsec;
        if (d->fpsWindowStart == 0) {
            d->fpsWindowStart = nowNs;
            d->compMode = 0;
        } else {
            /* gates, blob behaviour:
             * - video layer active → never GLES: overlay scanout of
             *   video is the energy win par excellence.
             * - frameBwPx <= 1 fullscreen → never GLES: the scanout
             *   is cheap anyway, the mode would have no energy
             *   benefit.
             * only with high overlay traffic WITHOUT video is the
             * fps evaluation run at all. with closed gates the window
             * is kept fresh so that a later opening situation starts
             * with a clean measurement instead of a stale dt
             * (blob bug: window restart took the last frame
             * timestamp → noisy fps). */
            bool videoActive = d->videoLayerCount > 0;
            bool bwHigh = d->frameBwPx > (uint32_t)(d->xres * d->yres);

            if (videoActive || !bwHigh) {
                if (d->compMode == 1 && !dynRecompDisabled()) {
                    d->compMode = 2;
                    ALOGI("[DYNAMIC_RECOMP] GLES_2_HWC by %s",
                            videoActive ? "video layer" : "BW check");
                }
                d->fpsWindowStart = nowNs;
                d->windowFrameCount = 0;
            } else {
            /* 1s window instead of blob 250ms: with sparse frames a
             * 250ms window has +-4fps quantization noise — exactly
             * half the threshold distance. with a 1s window +-1fps.
             * the mode switch is not a latency-critical path, the
             * additional reaction time costs nothing. */
            int64_t dt = nowNs - d->fpsWindowStart.load();
            if (dt >= 1000000000LL) {
                double secs = 1000000000.0 / (double)dt;
                uint32_t fps = (uint32_t)(d->windowFrameCount * secs + 0.5);
                d->windowFrameCount = 0;
                d->fpsWindowStart = nowNs;
                /* hysteresis 8/12 instead of blob 8/8 + anti-oscillator:
                 * on a switch the window jumps into the future by the
                 * quench time — frames of the self-triggered
                 * invalidate burst are not counted (see
                 * presentDisplay). the fps-triggered switch BACK to
                 * HWC additionally needs 2s minimum dwell time in
                 * GLES mode: a short tap (an avalanche of frames on
                 * waking the UI) should not immediately tear down the
                 * idle end state again — GLES mode is the
                 * energetically best state for a static picture
                 * (exactly ONE scanned fullscreen window, GPU
                 * sleeps), while HWC+static keeps scanning N
                 * windows. */
                if (fps < 8 && !dynRecompDisabled()) {
                    if (d->compMode != 1) {
                        d->compMode = 1;
                        d->lastSwitchNs = nowNs;
                        d->fpsWindowStart = nowNs + 750000000LL;
                        ALOGI("[DYNAMIC_RECOMP] HWC_2_GLES by low FPS(%u)", fps);
                        if (dev->refreshFn != nullptr)
                            dev->refreshFn(dev->refreshData, d->id);
                    }
                } else if (fps >= 12 && d->compMode == 1 &&
                        nowNs - d->lastSwitchNs >= 2000000000LL) {
                    d->compMode = 2;
                    d->lastSwitchNs = nowNs;
                    d->fpsWindowStart = nowNs + 500000000LL;
                    ALOGI("[DYNAMIC_RECOMP] GLES_2_HWC by high FPS(%u)", fps);
                }
            }
            }
        }

        int ret = poll(&pfd, 1, 250);
        if (ret < 0) {
            if (errno == EINTR) continue;
            ALOGE("vsync poll error: %s", strerror(errno));
            break;
        }
        if (ret == 0) continue;   /* timeout — re-check flag */

        lseek(dev->vsyncSysfsFd, 0, SEEK_SET);
        ssize_t len = read(dev->vsyncSysfsFd, buf, sizeof(buf) - 1);
        if (len <= 0) continue;
        buf[len] = 0;

        /* sysfs returns the timestamp as a decimal number (ns) — the
         * format is driver dependent; "VSYNC=12345678" or bare */
        int64_t timestamp = 0;
        const char* eq = strchr(buf, '=');
        timestamp = strtoll(eq ? eq + 1 : buf, nullptr, 10);
        if (timestamp <= 0) {
            /* fallback: monotonic — better a wrong phase than none */
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            timestamp = ts.tv_sec * 1000000000LL + ts.tv_nsec;
        }

        if (d->vsyncEnabled && dev->vsyncFn != nullptr)
            dev->vsyncFn(dev->vsyncData, d->id, timestamp);

    }
    return nullptr;
}

/* ------------------------------------------------------------------ */
/* module boilerplate                                                  */
/* ------------------------------------------------------------------ */

/* the vendor hwcomposer instantiates ExynosIPService in-process
 * (getExynosIPService() + createServiceLocked()). libMali looks up
 * "Exynos.IPService" on the first tiled-buffer readback — without
 * registration getService blocks 5s per attempt. No headers in tree
 * -> minimal declaration. */
namespace android {
class ExynosIPService {
public:
    static ExynosIPService* getExynosIPService();
    int createServiceLocked();
};
}

static void registerExynosIPService()
{
    android::ExynosIPService* svc = android::ExynosIPService::getExynosIPService();
    if (svc == nullptr) {
        ALOGW("ExynosIPService::getExynosIPService() lieferte null");
        return;
    }
    int err = svc->createServiceLocked();
    if (err < 0)
        ALOGW("ExynosIPService-Registrierung fehlgeschlagen: %d", err);
    else
        ALOGI("Exynos.IPService registriert (in-process)");
}

static int exynos3470_close(hw_device_t* device)
{
    if (device != nullptr) {
        Device* dev = Device::from(reinterpret_cast<hwc2_device_t*>(device));
        dev->vsyncThreadRun = false;
        if (dev->vsyncThread)
            pthread_join(dev->vsyncThread, nullptr);
        if (dev->vsyncSysfsFd >= 0)
            close(dev->vsyncSysfsFd);
        if (dev->primary.fbFd >= 0)
            close(dev->primary.fbFd);
        if (dev->fimcPipe) {
            dev->fimcPipe->shutdown();
            delete dev->fimcPipe;
            gFimcPipe = nullptr;
        }
        delete dev;
    }
    return 0;
}

static int exynos3470_open(const hw_module_t*, const char* name, hw_device_t** outDevice)
{
    if (strcmp(name, HWC_HARDWARE_COMPOSER) != 0)
        return -EINVAL;

    Device* dev = new Device();
    memset(&dev->base, 0, sizeof(dev->base));
    dev->base.common.tag = HARDWARE_DEVICE_TAG;
    /* NOTE: version major 2 -> HwcLoader detects native hwc2, no adapter! */
    dev->base.common.version = 0x02000000;
    dev->base.common.close = exynos3470_close;
    dev->base.getCapabilities = hwc2_getCapabilities;
    dev->base.getFunction = hwc2_getFunction;

    dev->primary.id = 0;
    dev->primary.type = HWC2_DISPLAY_TYPE_PHYSICAL;
    dev->primary.xres = 720;
    dev->primary.yres = 1280;
    dev->primary.vsyncPeriod = 1000000000 / 60;

    if (exynos::displayInitHardware(&dev->primary) == 0)
        dev->primary.hardwareInit = true;
    else
        ALOGE("display hardware init failed — continuing in fallback");

    /* FIMC transform path — stays disabled on failure and
     * transformed layers go over the GPU (correct degradation) */
    dev->fimcPipe = new exynos::FimcPipe();
    if (!dev->fimcPipe->init()) {
        ALOGW("fimc pipe unavailable — rotation/scaling/YUV via GPU");
        delete dev->fimcPipe;
        dev->fimcPipe = nullptr;
    }
    gFimcPipe = dev->fimcPipe;

    /* vsync thread — driven by sysfs events */
    dev->vsyncSysfsFd = openVsyncSysfs();
    if (dev->vsyncSysfsFd >= 0) {
        dev->vsyncThreadRun = true;
        if (pthread_create(&dev->vsyncThread, nullptr, vsyncThreadMain, dev) != 0) {
            ALOGE("vsync thread start failed: %s", strerror(errno));
            dev->vsyncThreadRun = false;
            dev->vsyncThread = 0;
        }
    } else {
        ALOGW("no vsync sysfs — SF runs without hardware vsync events");
    }

    registerExynosIPService();

    ALOGI("hwc2 exynos3470 module opened");
    *outDevice = reinterpret_cast<hw_device_t*>(dev);
    return 0;
}

static struct hw_module_methods_t exynos3470_methods = {
    .open = exynos3470_open,
};

extern "C" hw_module_t HAL_MODULE_INFO_SYM = {
    .tag = HARDWARE_MODULE_TAG,
    .version_major = 2,
    .version_minor = 1,
    .id = HWC_HARDWARE_MODULE_ID,
    .name = "exynos3470 hwc2 composer",
    .author = "kminilte",
    .methods = &exynos3470_methods,
    .dso = nullptr,
    .reserved = {0},
};
