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
 * hwc2_scanout.cpp — scanout machinery, hwc2-native structure.
 *
 * modelled on the stock composer behaviour:
 *  - formatToBpp/halFormatToS3CFormat/halBlendingToS3CBlending tables
 *  - configureHandle offset/clipping math
 *  - decon window-map quirk (4 overlays -> logical 3 on physical 4)
 *  - window-0 blending forced NONE
 *  - fence contract: config fence fds are closed after the ioctl;
 *    win_data.fence is the frame retire fence
 *
 * deliberately NOT adopted (hwc2 improvements):
 *  - fb_window sentinel 6/1 -> explicit model
 *  - halBlendingToS3CBlending default 3 (stock quirk) -> NONE
 *  - no mutation of layer state inside scanout
 */

#define LOG_TAG "hwc2_exynos3470"
#define LOG_NDEBUG 0   /* ALOGV switchable at runtime via log.tag */

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <unistd.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sync/sync.h>
#include <linux/fb.h>
#include <log/log.h>
#include <time.h>
#include <hardware/gralloc.h>
#include <cutils/properties.h>

#include "hwc2_scanout.h"
#include "s3c_fb_kernel_abi.h"
#include "gralloc_priv.h"

namespace exynos {

/* --- format tables --- */

static uint8_t formatToBpp(int format)
{
    switch (format) {
    case HAL_PIXEL_FORMAT_RGBA_8888:
    case HAL_PIXEL_FORMAT_RGBX_8888:
    case HAL_PIXEL_FORMAT_BGRA_8888:
        return 32;
    case HAL_PIXEL_FORMAT_RGB_565:
        return 16;
    default:
        return 0;
    }
}

/* hal 1->RGBA8888(0) 2->RGBX8888(1) 4->RGB565(3) 5->BGRA8888(4).
 * RGB888(3) and everything else -> MAX (invalid -> no overlay). */
static int halFormatToS3CFormat(int halFormat)
{
    static const uint8_t table[6] = { 0, 0, 1, 6, 3, 4 };
    if ((uint32_t)(halFormat - 1) < 5)
        return table[halFormat];
    return S3C_FB_PIXEL_FORMAT_MAX;
}

static enum s3c_fb_blending blendingToS3C(hwc2_blend_mode_t blending)
{
    /* hwc2 constants are numerically identical to the hwc1 values
     * (NONE=0x100 is internally 1... — we map explicitly) */
    switch (blending) {
    case HWC2_BLEND_MODE_NONE:     return S3C_FB_BLENDING_NONE;
    case HWC2_BLEND_MODE_PREMULTIPLIED:  return S3C_FB_BLENDING_PREMULT;
    case HWC2_BLEND_MODE_COVERAGE: return S3C_FB_BLENDING_COVERAGE;
    default:                       return S3C_FB_BLENDING_NONE;
    }
}

/* decon hardware quirk: with exactly 4 overlay windows, logical 3
 * is mapped to physical 4 (win3/win4 capabilities in fimd/decon) */
static int deconWinMap(int logical, int totalOverlayWins)
{
    if (totalOverlayWins == 4 && logical == 3)
        return 4;
    return logical;
}

/* --- display init --- */

int displayInitHardware(Display* d)
{
    d->fbFd = open("/dev/graphics/fb0", O_RDWR);
    if (d->fbFd < 0) {
        ALOGE("open fb0 failed: %s", strerror(errno));
        return -errno;
    }
    struct fb_var_screeninfo info;
    if (ioctl(d->fbFd, FBIOGET_VSCREENINFO, &info) < 0) {
        ALOGE("FBIOGET_VSCREENINFO failed: %s", strerror(errno));
        close(d->fbFd);
        d->fbFd = -1;
        return -errno;
    }
    d->xres = info.xres;
    d->yres = info.yres;
    int refresh = 60;
    if (info.pixclock) {
        /* hz = 1e12/(pixclock*xres_total*yres_total) */
        uint64_t denom = (uint64_t)info.pixclock *
                (info.xres + info.left_margin + info.right_margin + info.hsync_len) *
                (info.yres + info.upper_margin + info.lower_margin + info.vsync_len);
        if (denom)
            refresh = (int)(1000000000000ULL / denom);
    }
    if (refresh <= 0) refresh = 60;
    d->vsyncPeriod = 1000000000 / refresh;
    ALOGI("display: %dx%d @%dHz, vsync period %d ns", d->xres, d->yres,
            refresh, d->vsyncPeriod);
    return 0;
}

int displaySetBlank(Display* d, bool blank)
{
    if (d->fbFd < 0) return -EBADF;
    int ret = ioctl(d->fbFd, FBIOBLANK, blank ? FB_BLANK_POWERDOWN : FB_BLANK_UNBLANK);
    if (ret < 0) {
        ALOGE("%sblank ioctl failed: %s", blank ? "" : "un", strerror(errno));
        return -errno;
    }
    /* blank/unblank can reset the kernel window state —
     * the next frame must be programmed fresh */
    d->lastWinConfigValid = false;
    if (d->lastKernelFence >= 0) {
        close(d->lastKernelFence);
        d->lastKernelFence = -1;
    }
    return 0;
}

int displayClearScanout(Display* d)
{
    if (d->fbFd < 0) return -EBADF;
    s3c_fb_win_config_data win_data;
    memset(&win_data, 0, sizeof(win_data));
    /* frame-level config-dump: verbose (per-frame-spam, runtime-filter) */
    for (size_t i = 0; i < S3C_FB_MAX_WIN; i++) {
        s3c_fb_win_config& c = win_data.config[i];
        if (c.state == s3c_fb_win_config::S3C_FB_WIN_STATE_BUFFER)
            ALOGV("scanout win%zu: buf fd=%d [%d,%d %ux%u] off=%u stride=%u fmt=%d blend=%d alpha=%d fence=%d",
                    i, c.fd, c.x, c.y, c.w, c.h, c.offset, c.stride,
                    (int)c.format, (int)c.blending, c.plane_alpha, c.fence_fd);
        else if (c.state != s3c_fb_win_config::S3C_FB_WIN_STATE_DISABLED)
            ALOGV("scanout win%zu: state=%d color=0x%x", i, (int)c.state, c.color);
    }

    int ret = ioctl(d->fbFd, S3CFB_WIN_CONFIG, &win_data);
    if (ret < 0) {
        ALOGE("clear-scanout ioctl failed: %s", strerror(errno));
        return -1;
    }
    /* kernel state was just reset completely — the dirty
     * comparison must not trust the old config */
    d->lastWinConfigValid = false;
    if (d->lastKernelFence >= 0) {
        close(d->lastKernelFence);
        d->lastKernelFence = -1;
    }
    return win_data.fence;
}

/* --- window configuration ---
 *
 * byte offset = ((crop.top * stride + crop.left) * bpp) >> 3
 * clipping left/top: w/h reduced + offset adjusted;
 * right/bottom: only w/h reduced. crop floats truncated.
 */
static void configureWindowFromBuffer(buffer_handle_t handle,
        const hwc_frect_t& sourceCrop, const hwc_rect_t& displayFrame,
        hwc2_blend_mode_t blending, float planeAlpha, int fenceFd,
        int xres, int yres, s3c_fb_win_config& cfg)
{
    const private_handle_t* ph = reinterpret_cast<const private_handle_t*>(handle);
    uint32_t w = displayFrame.right - displayFrame.left;
    uint32_t h = displayFrame.bottom - displayFrame.top;
    uint8_t bpp = formatToBpp(ph->format);
    uint32_t x, y;

    uint32_t offset = ((uint32_t)((uint32_t)sourceCrop.top * ph->stride
                        + (uint32_t)sourceCrop.left) * bpp) >> 3;

    if (displayFrame.left < 0) {
        uint32_t crop = -displayFrame.left;
        x = 0;
        w -= crop;
        offset += (uint32_t)(crop * bpp) >> 3;
    } else {
        x = displayFrame.left;
    }
    if (displayFrame.right > xres)
        w -= displayFrame.right - xres;

    if (displayFrame.top < 0) {
        uint32_t crop = -displayFrame.top;
        y = 0;
        h -= crop;
        offset += (uint32_t)(bpp * ph->stride * crop) >> 3;
    } else {
        y = displayFrame.top;
    }
    if (displayFrame.bottom > yres)
        h -= displayFrame.bottom - yres;

    cfg.state  = s3c_fb_win_config::S3C_FB_WIN_STATE_BUFFER;
    cfg.fd     = ph->fd;
    cfg.x      = x;
    cfg.y      = y;
    cfg.w      = w;
    cfg.h      = h;
    cfg.offset = offset;
    cfg.stride = (ph->stride * bpp) / 8;
    cfg.format = (enum s3c_fb_pixel_format)halFormatToS3CFormat(ph->format);
    cfg.blending = blendingToS3C(blending);
    cfg.fence_fd = fenceFd;
    cfg.plane_alpha = 255;
    int alpha = (int)(planeAlpha * 255.0f + 0.5f);
    if (alpha > 0 && alpha < 255)
        cfg.plane_alpha = alpha;
}

/* --- present: scanout of the validated frame ---
 *
 * z model: zOrdered holds all layers z-sorted; assignedWindow >= 0
 * marks device scanout. the client target gets the window at the
 * z position of the lowest client layer (validate guarantees: no
 * device layers between client layers — sandwich rule).
 */
int32_t displayPresentScanout(Display* d, int32_t* outPresentFence)
{
    if (d->fbFd < 0) {
        *outPresentFence = -1;
        return HWC2_ERROR_NO_RESOURCES;
    }

    s3c_fb_win_config_data win_data;
    memset(win_data.config, 0, sizeof(win_data.config));
    for (size_t i = 0; i < S3C_FB_MAX_WIN; i++)
        win_data.config[i].fence_fd = -1;

    /* number of occupied windows for the decon map quirk */
    int totalWins = 0;
    bool clientPlaced = false;
    /* whether the client window is needed at all depends on the
     * ACCEPTED composition types — NOT on the clientTarget pointer!
     * it stays non-null after client frames (SF does not call
     * setClientTarget in pure device frames anymore) and would
     * otherwise artificially inflate totalWins: with exactly 4 device
     * layers totalWins wrongly became 5, so the decon-winmap quirk
     * (4 overlays → logical 3 onto physical 4) no longer applied and
     * the topmost window landed wrong. */
    bool anyClientComposed = false;
    for (hwc2_layer_t lid : d->zOrdered) {
        if (d->layers[lid].compositionType == HWC2_COMPOSITION_CLIENT) {
            anyClientComposed = true;
            break;
        }
    }
    /* in static mode we need the client window even when SF delivers
     * no target (all device) — the stale buffer replaces it */
    bool clientWindowNeeded = (anyClientComposed && d->clientTarget != nullptr) ||
            (d->staticState == Display::STATIC_ACTIVE && d->staticSavedValid);
    for (hwc2_layer_t lid : d->zOrdered) {
        LayerState& L = d->layers[lid];
        if (L.assignedWindow >= 0) totalWins++;
        else if (!clientPlaced && clientWindowNeeded &&
                 (L.assignedWindow < 0)) {
            totalWins++;          /* client-target-window */
            clientPlaced = true;
        }
    }
    if (!clientPlaced && clientWindowNeeded)
        totalWins++;

    int winLogical = 0;
    clientPlaced = false;
    /* buffer source per physical window — for the dirty comparison
     * against fd recycling (same fd number, different dmabuf) */
    const void* winBuffers[S3C_FB_MAX_WIN] = { nullptr, nullptr,
                                               nullptr, nullptr, nullptr };
    for (hwc2_layer_t lid : d->zOrdered) {
        LayerState& L = d->layers[lid];

        bool useClientTargetHere =
            (L.assignedWindow < 0) && !clientPlaced && clientWindowNeeded;

        if (L.assignedWindow >= 0) {
            int phys = deconWinMap(winLogical, totalWins);
            int fenceDup;
            if (L.scanoutBuffer != nullptr && L.fimcDstFenceFd >= 0) {
                /* async fimc: the transformation's completion fence is
                 * the window fence — the decon waits on the fimc in
                 * hardware. ownership handed over (closed post-ioctl) */
                fenceDup = L.fimcDstFenceFd;
                L.fimcDstFenceFd = -1;
            } else {
                /* blob-faithful: on -1 pass the slot's last delivered
                 * acquire fence through again (the hwc1 path delivers
                 * it every frame, the kernel waits accordingly) */
                int32_t srcFd = (L.acquireFenceFd >= 0)
                        ? L.acquireFenceFd : L.lastAcquireFenceFd;
                fenceDup = (srcFd >= 0) ? dup(srcFd) : -1;
            }
            if (L.scanoutBuffer != nullptr) {
                /* FIMC-transformed: dst buffer is frame-sized, crop
                 * identity — the displayFrame clipping below applies
                 * unchanged (offsets into the dst buffer) */
                hwc_frect_t identityCrop = { 0.f, 0.f,
                        (float)(L.displayFrame.right - L.displayFrame.left),
                        (float)(L.displayFrame.bottom - L.displayFrame.top) };
                configureWindowFromBuffer(L.scanoutBuffer, identityCrop,
                        L.displayFrame, L.blending, L.planeAlpha, fenceDup,
                        d->xres, d->yres, win_data.config[phys]);
            } else {
                configureWindowFromBuffer(L.buffer, L.sourceCrop, L.displayFrame,
                        L.blending, L.planeAlpha, fenceDup,
                        d->xres, d->yres, win_data.config[phys]);
            }
            winBuffers[phys] = (L.scanoutBuffer != nullptr)
                    ? (const void*)L.scanoutBuffer : (const void*)L.buffer;
            winLogical++;
        } else if (useClientTargetHere) {
            int phys = deconWinMap(winLogical, totalWins);
            if (d->staticState == Display::STATIC_ACTIVE && d->staticSavedValid) {
                /* static mode: the OLD client target keeps being scanned —
                 * the content of the virtualized layers is already in it.
                 * the saved config is taken 1:1, but with the persistent
                 * fd dup (the original fd could have been recycled since)
                 * and without a fence: there is nothing new to wait on.
                 * the kernel additionally holds the dmabuf reference. */
                memcpy(&win_data.config[phys], d->staticSavedConfig,
                        sizeof(s3c_fb_win_config));
                win_data.config[phys].fd = d->staticSavedFd;
                win_data.config[phys].fence_fd = -1;
                winBuffers[phys] = (const void*)(uintptr_t)1;  /* stale-sentinel */
                ALOGV("scanout win%d: STATIC stale fd=%d", phys, d->staticSavedFd);
            } else {
                hwc_frect_t fullCrop = { 0.f, 0.f, (float)d->xres, (float)d->yres };
                hwc_rect_t fullFrame = { 0, 0, d->xres, d->yres };
                int fenceDup = (d->clientTargetFence >= 0) ? dup(d->clientTargetFence) : -1;
                configureWindowFromBuffer(d->clientTarget, fullCrop, fullFrame,
                        HWC2_BLEND_MODE_PREMULTIPLIED, 1.0f, fenceDup,
                        d->xres, d->yres, win_data.config[phys]);
                /* save config for the static path — dup fd persistently.
                 * v1 restriction: only fullscreen configs (client target
                 * is always fullscreen, therefore a trivial criterion) */
                if (d->staticSavedFd >= 0)
                    close(d->staticSavedFd);
                d->staticSavedFd = dup(win_data.config[phys].fd);
                memcpy(d->staticSavedConfig, &win_data.config[phys],
                        sizeof(s3c_fb_win_config));
                d->staticSavedWindow = phys;
                d->staticSavedValid = (d->staticSavedFd >= 0);
                winBuffers[phys] = (const void*)d->clientTarget;
            }
            clientPlaced = true;
            winLogical++;
        }
    }
    /* client target after all layers — only emitted when client
     * layers exist; without them the target is not needed at all. */

    /* hardware constraint: window 0 cannot alpha-blend */
    if (win_data.config[0].blending != S3C_FB_BLENDING_NONE &&
        win_data.config[0].state == s3c_fb_win_config::S3C_FB_WIN_STATE_BUFFER)
        win_data.config[0].blending = S3C_FB_BLENDING_NONE;

    /* frame-level config dump: verbose (runtime-filtered).
     * sig=1 -> acquire fence already signaled at ioctl (buffer done);
     * sig=0 -> kernel waits on it (USE_SYNC); sig=-1 -> no fence.
     * dt = ms since last scanout. */
    static struct timespec sLastScanout = {0, 0};
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long dtMs = (sLastScanout.tv_sec != 0)
            ? (now.tv_sec - sLastScanout.tv_sec) * 1000
              + (now.tv_nsec - sLastScanout.tv_nsec) / 1000000
            : -1;
    sLastScanout = now;

    /* diagnostics: is the retire fence of the PREVIOUS frame already
     * signalled at the commit of this frame? yes → kernel signals at
     * the latch of N; no → it hangs on the next commit (N+1 model). */
    if (d->dbgRetireFd >= 0) {
        struct pollfd pfd = { d->dbgRetireFd, POLLPRI | POLLIN, 0 };
        int sig = poll(&pfd, 1, 0);
        ALOGV("retirefence diag fd=%d prev-frame fence %s (ago_ms=%ld)",
                d->dbgRetireFd,
                sig > 0 ? "SIGNALED" : (sig == 0 ? "pending" : "ERR"),
                (long)(((int64_t)now.tv_sec * 1000000000LL + now.tv_nsec
                        - d->dbgRetireCommitNs) / 1000000));
    }

    bool anyFencePending = false;
    for (size_t i = 0; i < S3C_FB_MAX_WIN; i++) {
        s3c_fb_win_config& c = win_data.config[i];
        if (c.state == s3c_fb_win_config::S3C_FB_WIN_STATE_BUFFER) {
            int sig = -1;
            if (c.fence_fd >= 0) {
                struct pollfd pfd = { c.fence_fd, POLLPRI, 0 };
                sig = (poll(&pfd, 1, 0) > 0) ? 1 : 0;
                if (sig == 0)
                    anyFencePending = true;
            }
            ALOGV("scanout win%zu: buf fd=%d [%d,%d %ux%u] off=%u stride=%u fmt=%d blend=%d alpha=%d fence=%d sig=%d dt=%ld",
                    i, c.fd, c.x, c.y, c.w, c.h, c.offset, c.stride,
                    (int)c.format, (int)c.blending, c.plane_alpha,
                    c.fence_fd, sig, dtMs);
        } else if (c.state != s3c_fb_win_config::S3C_FB_WIN_STATE_DISABLED)
            ALOGV("scanout win%zu: state=%d color=0x%x", i, (int)c.state, c.color);
    }

    /* dirty path: compare the effective win_data against the last
     * programmed one — fence_fds are newly created per frame and are
     * irrelevant for the comparison (kernel waits or not, the visible
     * effect is identical). identical → skip the ioctl: the kernel
     * keeps scanning the existing config. that is the hwc2 equivalent
     * of the blob behaviour (there the ioctl rate stays low on static
     * content instead of ticking at a fixed 60/s).
     *
     * SAFETY CONDITION (further below): the skip is only allowed when
     * not a single window fence is pending — see there. */
    /* isolation switch: debug.hwc2.no_idskip=1 / blobmode=1 — the
     * skip is our own optimization, the blob ioctls every frame */
    bool identical = d->lastWinConfigValid;
    if (identical) {
        char pv[PROPERTY_VALUE_MAX];
        property_get("debug.hwc2.blobmode", pv, "0");
        if (pv[0] == '1') identical = false;
        else {
            property_get("debug.hwc2.no_idskip", pv, "0");
            if (pv[0] == '1') identical = false;
        }
    }
    if (identical) {
        for (size_t i = 0; i < S3C_FB_MAX_WIN && identical; i++) {
            const s3c_fb_win_config& a = win_data.config[i];
            const s3c_fb_win_config& b =
                *reinterpret_cast<const s3c_fb_win_config*>(
                    d->lastWinConfig + i * sizeof(s3c_fb_win_config));
            identical = a.state == b.state && a.fd == b.fd
                    && a.offset == b.offset && a.stride == b.stride
                    && a.format == b.format && a.blending == b.blending
                    && a.plane_alpha == b.plane_alpha
                    && a.x == b.x && a.y == b.y && a.w == b.w && a.h == b.h
                    /* fd-recycling guard: same fd number can be a
                     * different dmabuf — buffer pointer must match */
                    && winBuffers[i] == d->lastWinBuffers[i];
        }
    }
    /* safety condition: a config-identical frame with an UNSIGNALLED
     * acquire fence means: the producer is rewriting the buffer right
     * now (e.g. in-place redraw of the same slot) — the kernel must
     * get this fence via ioctl, otherwise the decon scans the
     * half-finished content (flicker). the old code simply closed the
     * fence dups unused in the skip → the wait semantics got lost.
     * with correct release fences (getReleaseFences fix) such frames
     * are rare, but when they occur the skip must be dropped. */
    if (identical && anyFencePending) {
        identical = false;
        ALOGV("scanout: idskip suppressed — pending acquire fence");
    }
    if (identical) {
        /* config fence fds were dupped for the kernel — since no
         * ioctl consumes them, close here */
        for (size_t i = 0; i < S3C_FB_MAX_WIN; i++) {
            if (win_data.config[i].fence_fd != -1)
                close(win_data.config[i].fence_fd);
        }
        for (hwc2_layer_t lid : d->zOrdered) {
            LayerState& L = d->layers[lid];
            if (L.assignedWindow >= 0)
                L.assignedWindow = -2;   /* release via getReleaseFences */
        }
        /* release fences = dup of the persistent kernel fence of the
         * last real ioctl (lastRetireFence was already consumed by
         * getReleaseFences of the previous frame) */
        d->lastRetireFence = (d->lastKernelFence >= 0)
                ? dup(d->lastKernelFence) : -1;
        /* present fence: -1, NOT prevKernelFence! the kernel fence
         * only signals at the NEXT commit — for skipped frames there
         * is none → it would never signal and SF would wait forever
         * (deadlock, missed frames). nothing was presented, so the
         * client target is free immediately. */
        *outPresentFence = -1;
        ALOGV("scanout: skipped identical win_data (dt=%ld)", dtMs);
        return HWC2_ERROR_NONE;
    }

    int ret = ioctl(d->fbFd, S3CFB_WIN_CONFIG, &win_data);

    /* contract: config fence fds are always closed after the ioctl —
     * the kernel holds its own references */
    for (size_t i = 0; i < S3C_FB_MAX_WIN; i++) {
        if (win_data.config[i].fence_fd != -1)
            close(win_data.config[i].fence_fd);
    }

    if (ret < 0) {
        ALOGE("S3CFB_WIN_CONFIG failed: %s", strerror(errno));
        int clr = displayClearScanout(d);
        *outPresentFence = d->prevKernelFence;
        d->prevKernelFence = clr;
        return HWC2_ERROR_NO_RESOURCES;
    }

    /* retire fence: release fences of the device layers are dups of it */
    int retireFence = win_data.fence;

    /* save dirty-path state: normalized configs (fence_fd=-1)
     * + buffer sources + persistent kernel fence dup */
    for (size_t i = 0; i < S3C_FB_MAX_WIN; i++) {
        s3c_fb_win_config norm = win_data.config[i];
        norm.fence_fd = -1;
        memcpy(d->lastWinConfig + i * sizeof(s3c_fb_win_config),
               &norm, sizeof(s3c_fb_win_config));
        d->lastWinBuffers[i] = winBuffers[i];
    }
    d->lastWinConfigValid = true;
    if (d->lastKernelFence >= 0)
        close(d->lastKernelFence);
    d->lastKernelFence = (retireFence >= 0) ? dup(retireFence) : -1;

    for (hwc2_layer_t lid : d->zOrdered) {
        LayerState& L = d->layers[lid];
        if (L.assignedWindow >= 0) {
            L.assignedWindow = -2;   /* marker: release-fence in getReleaseFences */
        }
    }
    /* remember the retire fence on the display for getReleaseFences */
    d->lastRetireFence = retireFence;

    /* deferred release queue — adapter-faithful (HWC2On1Adapter::
     * DeferredFence, 2-entry queue): the release fence of frame N
     * applies to the buffer of frame N-1. kernel fence N only signals
     * at the latch of the NEXT config (s3c-fb timeline inc after apply
     * in the worker) — exactly right as release for the previous
     * buffer. do NOT report our own frame's fence as release: it would
     * only free SF at the next commit → deadlock (empirically
     * verified: 1 commit, pt pending, black). */
    if (d->releaseFenceQ[0] >= 0)
        close(d->releaseFenceQ[0]);
    d->releaseFenceQ[0] = d->releaseFenceQ[1];
    d->releaseFenceQ[1] = (retireFence >= 0) ? dup(retireFence) : -1;

    /* diagnostics fd for the signal-timing check (n+1-present reads fdinfo) */
    if (d->dbgRetireFd >= 0)
        close(d->dbgRetireFd);
    d->dbgRetireFd = (retireFence >= 0) ? dup(retireFence) : -1;
    d->dbgRetireCommitNs = now.tv_sec * 1000000000LL + now.tv_nsec;

    /* present fence = kernel fence of the previous frame
     * (retire->present shift, see Display::prevKernelFence —
     * adapter-identical: DeferredFence returns fence N-1 as the
     * present fence of frame N). first frame: -1 */
    *outPresentFence = d->prevKernelFence;
    d->prevKernelFence = (retireFence >= 0) ? dup(retireFence) : -1;
    return HWC2_ERROR_NONE;
}

} /* namespace exynos */
