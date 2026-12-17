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
 * hwc2_fimc.cpp — FIMC transform path, implementation.
 * see hwc2_fimc.h for the design.
 */

#define LOG_TAG "hwc2_exynos3470"
#define LOG_NDEBUG 0

#include <errno.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <log/log.h>
#include <sync/sync.h>
#include <hardware/gralloc.h>
#include <hardware/hwcomposer_defs.h>

#include "hwc2_fimc.h"
#include "exynos_fimc.h"
#include "exynos_format.h"

/* v4l2 fourcc constants inlined — the mapping table from
 * libexynosutils (exynos_format_v4l2.c, apache-licensed) is mirrored
 * here so the vendor module needs no variant dependency on the
 * system-mk module. source of values: linux/videodev2.h. */
#ifndef V4L2_PIX_FMT_RGB32
#define v4l2cc(a,b,c,d) ((a) | ((b)<<8) | ((c)<<16) | ((d)<<24))
#define V4L2_PIX_FMT_RGB32    v4l2cc('R','G','B','4')
#define V4L2_PIX_FMT_BGR32    v4l2cc('B','G','R','4')
#define V4L2_PIX_FMT_RGB24    v4l2cc('R','G','B','3')
#define V4L2_PIX_FMT_RGB565   v4l2cc('R','G','B','P')
#define V4L2_PIX_FMT_YVU420M  v4l2cc('Y','V','U','M')   /* exynos-erweiterung, videodev2_exynos_media.h */
#define V4L2_PIX_FMT_YUV420M  v4l2cc('Y','M','1','2')
#define V4L2_PIX_FMT_YVU420   v4l2cc('Y','V','1','2')
#define V4L2_PIX_FMT_YUV420   v4l2cc('Y','U','1','2')
#define V4L2_PIX_FMT_NV16     v4l2cc('N','V','1','6')
#define V4L2_PIX_FMT_NV12     v4l2cc('N','V','1','2')
#define V4L2_PIX_FMT_NV12M    v4l2cc('N','M','1','2')
#define V4L2_PIX_FMT_NV21     v4l2cc('N','V','2','1')
#define V4L2_PIX_FMT_NV21M    v4l2cc('N','M','2','1')
#define V4L2_PIX_FMT_NV12MT   v4l2cc('T','M','1','2')   /* mfc 64x32-tiled, kernel videodev2.h */
#endif

/* mirrored mapping table from libexynosutils/exynos_format_v4l2.c —
 * only the formats relevant for the transform path */
static int halFormatToV4l2Pix(int halFormat)
{
    switch (halFormat) {
    case HAL_PIXEL_FORMAT_RGBA_8888:
    case HAL_PIXEL_FORMAT_RGBX_8888:
        return V4L2_PIX_FMT_RGB32;
    case HAL_PIXEL_FORMAT_RGB_888:
        return V4L2_PIX_FMT_RGB24;
    case HAL_PIXEL_FORMAT_RGB_565:
        return V4L2_PIX_FMT_RGB565;
    case HAL_PIXEL_FORMAT_BGRA_8888:
        return V4L2_PIX_FMT_BGR32;
    case HAL_PIXEL_FORMAT_EXYNOS_YV12_M:
        return V4L2_PIX_FMT_YVU420M;
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_P_M:
        return V4L2_PIX_FMT_YUV420M;
    case HAL_PIXEL_FORMAT_YV12:
        return V4L2_PIX_FMT_YVU420;
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_P:
        return V4L2_PIX_FMT_YUV420;
    case HAL_PIXEL_FORMAT_YCbCr_422_SP:
        return V4L2_PIX_FMT_NV16;
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP:
        return V4L2_PIX_FMT_NV12;
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP_M:
        return V4L2_PIX_FMT_NV12M;
    case HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP_M:
        return V4L2_PIX_FMT_NV21M;
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP_M_TILED:
        return V4L2_PIX_FMT_NV12MT;
    default:
        return -1;
    }
}

#ifndef ALIGN
#define ALIGN(x, a)  (((x) + (a) - 1) & ~((a) - 1))
#endif

namespace exynos {

/* --- format/transform helpers --- */

/* input formats FIMC can process according to the mapping table +
 * kernel format list (libexynosutils HAL_PIXEL_FORMAT_2_V4L2_PIX
 * coverage) */
static bool fimcInputFormatSupported(int halFormat)
{
    switch (halFormat) {
    case HAL_PIXEL_FORMAT_RGBA_8888:
    case HAL_PIXEL_FORMAT_RGBX_8888:
    case HAL_PIXEL_FORMAT_BGRA_8888:
    case HAL_PIXEL_FORMAT_RGB_565:
    case HAL_PIXEL_FORMAT_RGB_888:
    case HAL_PIXEL_FORMAT_YV12:
    case HAL_PIXEL_FORMAT_EXYNOS_YV12_M:
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_P:
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_P_M:
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP:
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP_M:
    case HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP_M:
    case HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP_M_TILED:
        return true;
    default:
        return false;
    }
    /* NV12MT-tiled (mfc decoder output, 0x107): the GPU path (mali
     * SmartBuffer) was tested 2026-12-14: EGL image works (chromaSize
     * fix), BUT composition takes ~5s/frame (kernel fence wait
     * 1s+4s in s3c_fd_fence_wait) — unusable. Hence the FIMC
     * double-pass. The GPU path is equally slow (the stock composer
     * has the same problem). The fimc double-pass stays as fallback,
     * wired correctly with the rotation/narrowRgb fixes should it be
     * re-enabled later. Note: corruption seen during testing was
     * pipeline-independent — not a transform-chain bug.
     *
     * for later re-activation (double-pass): pass 1 detiles, pass 2
     * rotates+scales. two earlier bugs are fixed: 1. set_rotation
     * AFTER set_dst_format (rotation is lazily committed inside the
     * format calls — it was never active -> squash), 2. rotation was
     * passed as 11th parameter of set_dst_format (which is actually
     * NARROW-RGB/CSC-range -> colour corruption). */
}

/* hwc2 transform -> fimc rotation/flip. pure rotations and pure
 * flips in v1; combinations (rot+flip, values 5/6) are rejected —
 * the composition order is hardware-specific. */
static bool mapTransform(int32_t transform, int* rotation, int* flipH, int* flipV)
{
    *rotation = 0;
    *flipH = 0;
    *flipV = 0;
    switch (transform) {
    case 0:
        return true;
    case HWC_TRANSFORM_FLIP_H:
        *flipH = 1;
        return true;
    case HWC_TRANSFORM_FLIP_V:
        *flipV = 1;
        return true;
    case HWC_TRANSFORM_ROT_180:
        *rotation = 180;
        return true;
    case HWC_TRANSFORM_ROT_90:
        *rotation = 90;
        return true;
    case HWC_TRANSFORM_ROT_270:
        *rotation = 270;
        return true;
    default:
        return false;   /* rot+flip combos: client-side in v1 */
    }
}

/* validate-time eligibility for the FIMC path */
bool FimcPipe::canTransform(const LayerState& L, const private_handle_t* ph)
{
    if (L.buffer == nullptr || ph == nullptr)
        return false;
    if (!fimcInputFormatSupported(ph->format))
        return false;
    if (L.compositionType == HWC2_COMPOSITION_SOLID_COLOR ||
        L.compositionType == HWC2_COMPOSITION_CURSOR)
        return false;

    int rotation, flipH, flipV;
    if (!mapTransform(L.transform, &rotation, &flipH, &flipV))
        return false;

    /* crop checking: no integrality and no parity requirement on
     * the crop floats — rounding is to-nearest, offsets are aligned
     * UP via alignUp and w/h compensated. odd crops (e.g. 426px)
     * work — the kernel clamps the crop itself (fimc_m2m_try_crop). */
    const hwc_frect_t& c = L.sourceCrop;
    int cropL = (int)lroundf(c.left), cropT = (int)lroundf(c.top);
    int cropW = (int)lroundf(c.right - c.left);
    int cropH = (int)lroundf(c.bottom - c.top);
    int frameW = L.displayFrame.right - L.displayFrame.left;
    int frameH = L.displayFrame.bottom - L.displayFrame.top;

    /* GSC/FIMC cannot alpha-blend — anything but NONE is
     * unsupported. */
    if (L.blending != HWC2_BLEND_MODE_NONE)
        return false;

    /* dimension limit: YUV formats only 0x7ff (2047!), RGB
     * family 0x12c0 (4800). applies to crop and frame dims. */
    bool srcRgb = (ph->format == HAL_PIXEL_FORMAT_RGBA_8888 ||
                   ph->format == HAL_PIXEL_FORMAT_RGBX_8888 ||
                   ph->format == HAL_PIXEL_FORMAT_BGRA_8888 ||
                   ph->format == HAL_PIXEL_FORMAT_RGB_565 ||
                   ph->format == HAL_PIXEL_FORMAT_RGB_888);
    const int maxDim = srcRgb ? 4800 : 2047;
    if (cropW > maxDim || cropH > maxDim ||
        frameW > maxDim || frameH > maxDim)
        return false;

    /* crop inside the buffer */
    if (cropL < 0 || cropT < 0 || cropL + cropW > ph->width ||
        cropT + cropH > ph->height)
        return false;

    /* minimum dims: cropW >= 0x40, cropH >= 0x20 unrotated, swapped
     * at rot90/270. rate limits (m2m): downscale <16x, upscale <=8x. */
    bool rot90 = (L.transform & HWC_TRANSFORM_ROT_90) != 0;
    if (cropW < (rot90 ? 0x20 : 0x40) || cropH < (rot90 ? 0x40 : 0x20) ||
        frameW < 16 || frameH < 16)
        return false;
    if (cropW >= frameW * 16 || cropH >= frameH * 16 ||
        frameW > cropW * 8 || frameH > cropH * 8)
        return false;

    return true;
}

/* does the layer need the transform? (mirror of the scanout rules:
 * everything not directly scannable but transformable) */
bool FimcPipe::needsTransform(const LayerState& L, const private_handle_t* ph)
{
    if (!canTransform(L, ph))
        return false;

    bool rgbFormat = (ph->format == HAL_PIXEL_FORMAT_RGBA_8888 ||
                      ph->format == HAL_PIXEL_FORMAT_RGBX_8888 ||
                      ph->format == HAL_PIXEL_FORMAT_BGRA_8888 ||
                      ph->format == HAL_PIXEL_FORMAT_RGB_565);
    int cropW = (int)(L.sourceCrop.right - L.sourceCrop.left);
    int cropH = (int)(L.sourceCrop.bottom - L.sourceCrop.top);
    int frameW = L.displayFrame.right - L.displayFrame.left;
    int frameH = L.displayFrame.bottom - L.displayFrame.top;
    bool scaled = (cropW != frameW || cropH != frameH);

    /* only non-RGB goes to the M2M path — RGB rotation/scaling is
     * done by the GPU. also avoids dst realloc per frame during
     * animations with constantly changing size.
     * (RGB-via-FIMC was tested 2026-12-15: dst format mix
     * RGBA->BGRA + colour/flicker artefacts -> fix first, then
     * re-enable) */
    (void)scaled;
    return !rgbFormat;
}

/* --- init/shutdown --- */

bool FimcPipe::init()
{
    /* open gralloc (legacy module — same interface the camera uses) */
    const hw_module_t* mod = nullptr;
    if (hw_get_module(GRALLOC_HARDWARE_MODULE_ID, &mod) != 0 || mod == nullptr) {
        ALOGE("fimc: gralloc module not found");
        return false;
    }
    mGrallocModule = reinterpret_cast<const gralloc_module_t*>(mod);
    if (gralloc_open(mod, &mAlloc) != 0) {
        ALOGE("fimc: gralloc_open failed");
        return false;
    }

    /* fimc exclusive on node 3 (video29) — the camera uses 0/1/2,
     * so no conflict. fallback: scan downwards, then generic. */
    mFimc = exynos_fimc_create_exclusive(3, FIMC_M2M_MODE, 0, 0);
    mNode = 3;
    if (!mFimc) {
        ALOGW("fimc: node 3 exclusive failed, scanning 2/1/0");
        for (int n = 2; n >= 0 && !mFimc; n--) {
            mFimc = exynos_fimc_create_exclusive(n, FIMC_M2M_MODE, 0, 0);
            mNode = n;
        }
    }
    if (!mFimc) {
        ALOGW("fimc: all exclusive nodes busy, trying shared create");
        mFimc = exynos_fimc_create();
        mNode = -1;
    }
    if (!mFimc) {
        ALOGE("fimc: no instance available — transform path disabled");
        gralloc_close(mAlloc);
        mAlloc = nullptr;
        return false;
    }
    ALOGI("fimc: instance ready (node %d%s)", mNode,
            mNode < 0 ? ", shared" : ", exclusive");
    return true;
}

void FimcPipe::shutdown()
{
    for (int i = 0; i < 3; i++)
        freeSlot(mSlots[i]);
    if (mFimc) {
        exynos_fimc_destroy(mFimc);
        mFimc = nullptr;
    }
    if (mAlloc) {
        gralloc_close(mAlloc);
        mAlloc = nullptr;
    }
}

/* --- dst slot pool --- */

void FimcPipe::freeSlot(Slot& s)
{
    if (s.handle && mAlloc) {
        mAlloc->free(mAlloc, s.handle);
        s.handle = nullptr;
    }
    if (s.retireFenceFd >= 0) {
        close(s.retireFenceFd);
        s.retireFenceFd = -1;
    }
    s.width = s.height = s.format = 0;
}

/* find/create a slot with matching config. reuse safety: the slot
 * may still be read by the scanout of an older frame — we wait on
 * the registered retire fence before the buffer is rewritten
 * (fence-exact instead of thread-delayed). */
FimcPipe::Slot* FimcPipe::acquireSlotInternal(Slot* slots, int& next, int w, int h, int format)
{
    /* prefer a matching slot */
    for (int i = 0; i < 3; i++) {
        Slot& s = slots[i];
        if (s.handle && s.width == w && s.height == h && s.format == format)
            return &s;
    }
    /* else rotate: take the next slot, realloc if needed */
    Slot& s = slots[next];
    next = (next + 1) % 3;

    if (s.retireFenceFd >= 0) {
        /* wait for the previous user's scanout — short, it is almost
         * always long signaled (3 frames deep) */
        int ret = sync_wait(s.retireFenceFd, 100);
        if (ret < 0)
            ALOGW("fimc: retire-fence wait timed out, reusing anyway");
        close(s.retireFenceFd);
        s.retireFenceFd = -1;
    }

    if (!s.handle || s.width != w || s.height != h || s.format != format) {
        if (s.handle) {
            ALOGD("fimc: realloc dst slot %dx%d fmt=0x%x -> %dx%d fmt=0x%x",
                    s.width, s.height, s.format, w, h, format);
            mAlloc->free(mAlloc, s.handle);
            s.handle = nullptr;
        }
        int usage = GRALLOC_USAGE_HW_COMPOSER | GRALLOC_USAGE_HW_FB |
                    GRALLOC_USAGE_SW_READ_NEVER | GRALLOC_USAGE_SW_WRITE_NEVER;
        int stride = 0;
        int ret = mAlloc->alloc(mAlloc, w, h, format, usage,
                                &s.handle, &stride);
        if (ret != 0 || !s.handle) {
            ALOGE("fimc: gralloc alloc %dx%d fmt=0x%x failed: %d",
                    w, h, format, ret);
            return nullptr;
        }
        s.width = w;
        s.height = h;
        s.format = format;
        ALOGD("fimc: dst slot alloc %dx%d fmt=0x%x stride=%d",
                w, h, format, stride);
    }
    return &s;
}

FimcPipe::Slot* FimcPipe::acquireSlot(int w, int h, int format)
{
    return acquireSlotInternal(mSlots, mNextSlot, w, h, format);
}

FimcPipe::Slot* FimcPipe::acquireMidSlot(int w, int h, int format)
{
    return acquireSlotInternal(mMidSlots, mNextMidSlot, w, h, format);
}

void FimcPipe::noteFrameRetired(const std::vector<buffer_handle_t>& scannedHandles,
        int retireFenceFd)
{
    if (retireFenceFd < 0)
        return;
    for (buffer_handle_t h : scannedHandles) {
        for (int i = 0; i < 3; i++) {
            Slot& s = mSlots[i];
            if (s.handle == h && s.retireFenceFd < 0) {
                s.retireFenceFd = dup(retireFenceFd);
                break;
            }
        }
    }
}

/* --- transformation --- */

buffer_handle_t FimcPipe::transformAsync(const LayerState& L, int acquireFenceFd,
        int32_t* outDstFenceFd, int32_t* outSrcReleaseFd)
{
    *outDstFenceFd = -1;
    *outSrcReleaseFd = -1;
    if (!mFimc) {
        /* lazy recreate after engine_err (create when the engine
         * handle is null) */
        if (mNode >= 0)
            mFimc = exynos_fimc_create_exclusive(mNode, FIMC_M2M_MODE, 0, 0);
        if (!mFimc)
            mFimc = exynos_fimc_create();
        if (!mFimc)
            return nullptr;
        ALOGI("fimc: instance recreated (node %d)", mNode);
    }
    const private_handle_t* srcPh = reinterpret_cast<const private_handle_t*>(L.buffer);

    int frameW = L.displayFrame.right - L.displayFrame.left;
    int frameH = L.displayFrame.bottom - L.displayFrame.top;
    /* dst format is forced to BGRA_8888 (-> V4L2_PIX_FMT_BGR32)!
     * reason (kernel fimc-core.c): the s5p fimc driver does not know
     * V4L2_PIX_FMT_RGB32 — requesting RGB32 makes fimc_find_format
     * silently fall back to table index 0 = RGB565 (16bpp!)
     * -> 2x horizontal squash + wrong colours. */
    int dstFormat = HAL_PIXEL_FORMAT_BGRA_8888;

    int rotation, flipH, flipV;
    mapTransform(L.transform, &rotation, &flipH, &flipV);   /* eligibility filtered */

    /* dst geometry: w/h = displayFrame dims UNSWAPPED, even at
     * rotation 90/270! the kernel-internal rotator swap
     * (fimc_set_scaler_info) does the mapping; userspace supplies the
     * final frame geometry. */
    int bufW = frameW;
    int bufH = frameH;

    /* crop conversion: round-to-nearest (not truncation!), x/y
     * right-aligned via alignUp (YUV: x-align 2) and w/h shrink by
     * the offset — the visible area stays correctly positioned */
    int cropLr = (int)lroundf(L.sourceCrop.left);
    int cropTr = (int)lroundf(L.sourceCrop.top);
    int cropWr = (int)lroundf(L.sourceCrop.right - L.sourceCrop.left);
    int cropHr = (int)lroundf(L.sourceCrop.bottom - L.sourceCrop.top);
    bool cropSrcRgb = (srcPh->format == HAL_PIXEL_FORMAT_RGBA_8888 ||
                       srcPh->format == HAL_PIXEL_FORMAT_RGBX_8888 ||
                       srcPh->format == HAL_PIXEL_FORMAT_BGRA_8888 ||
                       srcPh->format == HAL_PIXEL_FORMAT_RGB_565);
    int cropL = ALIGN(cropLr, cropSrcRgb ? 1 : 2);  /* srcXOffsetAlign */
    int cropT = cropTr;                              /* y-align 1 (our formats) */
    int cropW = cropLr - cropL + cropWr;
    int cropH = cropTr + cropHr - cropT;

    /* duplicate-skip: identical layer handle + no configuration
     * change -> the engine is skipped ENTIRELY and the previously
     * filled dst buffer is simply scanned again. the acquire fence is
     * NOT consumed (caller closes it); out fences stay -1 — SF treats
     * the layer as immediately releasable, the scanout needs no wait
     * (content stable, write long done). slot validity is checked:
     * if the slot was reallocated meanwhile the saved handle is stale
     * -> no skip. */
    bool tiled = (srcPh->format == HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP_M_TILED);
    if (L.buffer == mLastLayerHandle && mLastDstHandle != nullptr &&
            cropL == mLastCropL && cropT == mLastCropT &&
            cropW == mLastCropW && cropH == mLastCropH &&
            frameW == mLastFrameW && frameH == mLastFrameH &&
            L.transform == (int32_t)mLastTransform && tiled == mLastTiled) {
        for (int i = 0; i < 3; i++) {
            if (mSlots[i].handle == mLastDstHandle) {
                ALOGV("fimc: duplicate-skip — reuse dst %p", mLastDstHandle);
                return mLastDstHandle;
            }
        }
        mLastDstHandle = nullptr;   /* slot was reallocated */
        mLastLayerHandle = nullptr;
    }

    Slot* slot = acquireSlot(bufW, bufH, dstFormat);
    if (!slot)
        return nullptr;
    const private_handle_t* dstPh =
        reinterpret_cast<const private_handle_t*>(slot->handle);

    /* fw/fh semantics: the v4l2 format dims describe the FULL
     * buffer geometry — gralloc stride/vstride — the crop selects the
     * visible image. critical for NV12MT-tiled: the MFC writes tiles
     * in raster pitch=ALIGN(w,128) — configuring width narrower makes
     * the FIMC read every tile line shifted by the remainder.
     *
     * fh for TILED sources is NOT vstride! the MFC lays out tile rows
     * for height ALIGN(h,32) (23 rows for 720p) while gralloc vstride
     * is ALIGN(h,64) (768 → 24 rows). with fh=768 the FIMC anchors the
     * LAST tile row at the end of the 24-row grid (offset 23*pitch =
     * the unwritten slack after MFC's data) → the bottom 16 px of the
     * detiled output contain stale data → left edge stripe after rot90.
     * (root cause of the long-standing video playback stripe; verified
     * via dmabuf dumps: mid rows 704-719 stale, rows 0-703 + all chroma
     * exact.) */
    int srcFw = (srcPh->stride  > 0) ? srcPh->stride  : ALIGN(srcPh->width,  FIMC_IMG_ALIGN_WIDTH);
    int srcFh = tiled ? ALIGN(srcPh->height, 32)
                      : ((srcPh->vstride > 0) ? srcPh->vstride
                                              : ALIGN(srcPh->height, FIMC_IMG_ALIGN_HEIGHT));
    int dstFw = (dstPh->stride  > 0) ? dstPh->stride  : ALIGN(bufW, FIMC_IMG_ALIGN_WIDTH);
    int dstFh = (dstPh->vstride > 0) ? dstPh->vstride : ALIGN(bufH, FIMC_IMG_ALIGN_HEIGHT);

    uint32_t srcPix = halFormatToV4l2Pix(srcPh->format);
    uint32_t dstPix = halFormatToV4l2Pix(dstFormat);
    /* narrowRgb = !isFormatRgb(source format) */
    const bool srcRgb = (srcPh->format == HAL_PIXEL_FORMAT_RGBA_8888 ||
                         srcPh->format == HAL_PIXEL_FORMAT_RGBX_8888 ||
                         srcPh->format == HAL_PIXEL_FORMAT_BGRA_8888 ||
                         srcPh->format == HAL_PIXEL_FORMAT_RGB_565 ||
                         srcPh->format == HAL_PIXEL_FORMAT_RGB_888);

    /* double-pass decision: tiled sources (NV12MT) need TWO passes —
     * pass 1 detiles unscaled into a linear NV12M intermediate, pass 2
     * rotates and scales from the linear image. the FIMC cannot rotate
     * tiled input in one pass (single pass yields the squashed,
     * mis-coloured image). */

    /* config-change caching for the SINGLE pass: the fimc lib sets
     * the dirty flag on EVERY set_format call, and s_fmt on an
     * already-streaming queue fails in the kernel with EBUSY —
     * set_format is therefore only called on changed configuration.
     * in double-pass the configs alternate per pass anyway — there
     * stop+config+run is issued per pass. */
    static int sSrcFw = -1, sSrcFh = -1, sSrcCropW = -1, sSrcCropH = -1,
               sSrcCropL = -1, sSrcCropT = -1;
    static uint32_t sSrcFmt = 0;
    static int sDstFw = -1, sDstFh = -1, sDstW = -1, sDstH = -1, sDstRot = -1;
    static uint32_t sDstFmt = 0;

    /* the config goes through exynos_fimc_config_exclusive
     * (rotation+src+dst format inside, lazy dirty flags). */
    exynos_mpp_img srcImg, dstImg;
    memset(&srcImg, 0, sizeof(srcImg));
    memset(&dstImg, 0, sizeof(dstImg));

    srcImg.x = cropL;
    srcImg.y = cropT;
    srcImg.w = cropW;
    srcImg.h = cropH;
    srcImg.fw = srcFw;
    srcImg.fh = srcFh;
    srcImg.format = srcPh->format;
    /* fd1/fd2 — SWAPPED for YCrCb formats (cr before cb) */
    bool srcYCrCb = (srcPh->format == HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP_M ||
                     srcPh->format == HAL_PIXEL_FORMAT_EXYNOS_YCrCb_420_SP_M);
    srcImg.fd[0] = srcPh->fd;
    srcImg.fd[1] = (srcPh->fd1 >= 0) ? (srcYCrCb ? srcPh->fd2 : srcPh->fd1) : srcPh->fd;
    srcImg.fd[2] = (srcPh->fd2 >= 0) ? (srcYCrCb ? srcPh->fd1 : srcPh->fd2) : srcPh->fd;
    srcImg.acquireFenceFd = (acquireFenceFd >= 0) ? dup(acquireFenceFd) : -1;
    srcImg.releaseFenceFd = -1;
    srcImg.memoryType = FIMC_MEMORY_DMABUF;

    dstImg.x = 0;
    dstImg.y = 0;
    dstImg.w = frameW;
    dstImg.h = frameH;
    dstImg.fw = dstFw;
    dstImg.fh = dstFh;
    dstImg.format = dstFormat;
    dstImg.fd[0] = dstPh->fd;
    dstImg.fd[1] = dstPh->fd;
    dstImg.fd[2] = dstPh->fd;
    dstImg.rot = L.transform;
    dstImg.narrowRgb = srcRgb ? 0 : 1;
    dstImg.acquireFenceFd = -1;
    dstImg.releaseFenceFd = -1;
    dstImg.memoryType = FIMC_MEMORY_DMABUF;

    int ret = 0;

    if (!tiled) {
        /* single pass: linear source — rotate+scale directly.
         * stop+setCSC+config only on REconfigure — s_fmt on an
         * already-streaming queue fails in the kernel with EBUSY
         * (dirty flag -> lazy s_fmt in run). */
        bool reconfig =
            srcFw != sSrcFw || srcFh != sSrcFh || cropW != sSrcCropW ||
            cropH != sSrcCropH || cropL != sSrcCropL || cropT != sSrcCropT ||
            srcPix != sSrcFmt ||
            dstFw != sDstFw || dstFh != sDstFh || frameW != sDstW ||
            frameH != sDstH || rotation != sDstRot || dstPix != sDstFmt ||
            flipH || flipV;
        if (reconfig) {
            exynos_fimc_stop_exclusive(mFimc);
            /* csc: (0, narrowRgb ? 0 : 1, 1) */
            exynos_fimc_set_csc_property(mFimc, 0, srcRgb ? 1 : 0, 1);
            if (exynos_fimc_config_exclusive(mFimc, &srcImg, &dstImg) < 0)
                goto engine_err;
            sSrcFw = srcFw; sSrcFh = srcFh; sSrcCropW = cropW; sSrcCropH = cropH;
            sSrcCropL = cropL; sSrcCropT = cropT; sSrcFmt = srcPix;
            sDstFw = dstFw; sDstFh = dstFh; sDstW = frameW; sDstH = frameH;
            sDstRot = rotation; sDstFmt = dstPix;
        }

        ALOGV("fimc: submit single src %dx%d (stride %d vstride %d) crop=%d,%d %dx%d fmt=0x%x -> dst %dx%d (fw %d fh %d) rot=%d",
                srcPh->width, srcPh->height, srcPh->stride, srcPh->vstride,
                cropL, cropT, cropW, cropH,
                srcPh->format, frameW, frameH, dstFw, dstFh, rotation);

        ret = exynos_fimc_run_exclusive(mFimc, &srcImg, &dstImg);
        if (ret != 0) {
            ALOGE("fimc: run_exclusive failed (%d) — frame content missing", ret);
            goto engine_err;
        }
    } else {
        /* double-pass: tiled -> linear -> rot+scale
         *
         * pass 1: src(tiled) -> mid(linear NV12M), UNSCALED (crop dims),
         *         rotation 0 — pure detiling.
         * pass 2: mid -> dst(RGBX), rotation+scaling to the frame dims.
         *
         * per pass: stop -> config -> run. the stop makes the reconfig
         * legal (queue not busy) — the configs alternate per pass so
         * caching does not apply here.
         *
         * fence chain: the mid write completion of pass 1 becomes the
         * acquire fence of the mid buffer in pass 2 — the kernel
         * serializes the passes in hardware. */

        /* invalidate the single-pass cache — the double-pass configs
         * altered the hw configuration */
        sSrcFw = -1; sDstFw = -1;

        int midFormat = HAL_PIXEL_FORMAT_EXYNOS_YCbCr_420_SP_M;  /* NV12M linear */
        Slot* midSlot = acquireMidSlot(cropW, cropH, midFormat);
        if (!midSlot) {
            ALOGE("fimc: mid-slot alloc failed");
            if (srcImg.acquireFenceFd >= 0) close(srcImg.acquireFenceFd);
            goto engine_err;
        }
        const private_handle_t* midPh =
            reinterpret_cast<const private_handle_t*>(midSlot->handle);
        int midFw = (midPh->stride  > 0) ? midPh->stride  : ALIGN(cropW, FIMC_IMG_ALIGN_WIDTH);
        int midFh = (midPh->vstride > 0) ? midPh->vstride : ALIGN(cropH, FIMC_IMG_ALIGN_HEIGHT);

        exynos_mpp_img midOut, midIn;
        memset(&midOut, 0, sizeof(midOut));
        memset(&midIn, 0, sizeof(midIn));

        /* midOut = pass-1 target: UNSCALED, x=y=0, w/h = crop dims,
         * format NV12M, narrowRgb from the source format. fw/fh come
         * from the gralloc handle. */
        midOut.x = 0; midOut.y = 0;
        midOut.w = cropW; midOut.h = cropH;
        midOut.fw = midFw; midOut.fh = midFh;
        midOut.format = midFormat;
        midOut.fd[0] = midPh->fd;
        midOut.fd[1] = (midPh->fd1 >= 0) ? midPh->fd1 : midPh->fd;
        midOut.fd[2] = (midPh->fd2 >= 0) ? midPh->fd2 : midPh->fd;
        midOut.rot = 0;
        midOut.narrowRgb = srcRgb ? 0 : 1;
        midOut.acquireFenceFd = -1;
        midOut.releaseFenceFd = -1;
        midOut.memoryType = FIMC_MEMORY_DMABUF;

        /* pass 1: detile — stop -> setCSC -> config -> run */
        exynos_fimc_stop_exclusive(mFimc);
        exynos_fimc_set_csc_property(mFimc, 0, midOut.narrowRgb ? 0 : 1, 1);
        if (exynos_fimc_config_exclusive(mFimc, &srcImg, &midOut) < 0)
            goto engine_err;

        ALOGV("fimc: pass1 detile src %dx%d (stride %d vstride %d) tiled -> mid %dx%d linear (fw %d fh %d)",
                srcPh->width, srcPh->height, srcPh->stride, srcPh->vstride,
                cropW, cropH, midFw, midFh);

        ret = exynos_fimc_run_exclusive(mFimc, &srcImg, &midOut);
        if (ret != 0) {
            ALOGE("fimc: pass1 run failed (%d)", ret);
            goto engine_err;
        }
        /* srcImg.releaseFenceFd = source read completion -> final
         * SF release fence. midOut.releaseFenceFd = mid write
         * completion -> acquire input of pass 2. */

        /* pass 2: rotate+scale */
        midIn = midOut;
        midIn.acquireFenceFd = midOut.releaseFenceFd;   /* kernel fence chain */
        midOut.releaseFenceFd = -1;                     /* ownership transferred */
        midIn.releaseFenceFd = -1;

        exynos_fimc_stop_exclusive(mFimc);
        exynos_fimc_set_csc_property(mFimc, 0, dstImg.narrowRgb ? 0 : 1, 1);
        if (exynos_fimc_config_exclusive(mFimc, &midIn, &dstImg) < 0)
            goto engine_err;

        ALOGV("fimc: pass2 rot+scale mid %dx%d -> dst %dx%d (fw %d fh %d) rot=%d",
                cropW, cropH, frameW, frameH, dstFw, dstFh, rotation);

        ret = exynos_fimc_run_exclusive(mFimc, &midIn, &dstImg);
        if (ret != 0) {
            ALOGE("fimc: pass2 run failed (%d)", ret);
            goto engine_err;
        }
        /* midIn.releaseFenceFd = mid read completion of pass 2 —
         * reuse guard for the mid slot */
        if (midSlot->retireFenceFd >= 0)
            close(midSlot->retireFenceFd);
        midSlot->retireFenceFd = midIn.releaseFenceFd;
    }

    /* collect completion fences — they belong to us now:
     * dstImg.releaseFenceFd -> scanout window fence (decon waits
     * itself); srcImg.releaseFenceFd -> release fence for SF */
    *outDstFenceFd = dstImg.releaseFenceFd;
    *outSrcReleaseFd = srcImg.releaseFenceFd;
    ALOGV("fimc: submitted — dstFence=%d srcRelease=%d",
            *outDstFenceFd, *outSrcReleaseFd);

    /* remember the duplicate-skip key — only set after a successful
     * run so a failed attempt cannot wrongly skip the next frame */
    mLastLayerHandle = L.buffer;
    mLastDstHandle = slot->handle;
    mLastCropL = cropL; mLastCropT = cropT;
    mLastCropW = cropW; mLastCropH = cropH;
    mLastFrameW = frameW; mLastFrameH = frameH;
    mLastTransform = L.transform;
    mLastTiled = tiled;
    return slot->handle;

engine_err:
    /* on engine error: destroy + handle=nullptr — the next frame
     * creates a fresh instance. a wedged handle (e.g. EBUSY from an
     * in-flight buffer) would otherwise fail EVERY following s_fmt
     * -> permanently black picture. also invalidate the duplicate-skip
     * key — the last successful content must not count as current. */
    ALOGE("fimc: engine error — destroying instance, recreating next frame");
    if (srcImg.acquireFenceFd >= 0) close(srcImg.acquireFenceFd);
    if (mFimc) {
        exynos_fimc_destroy(mFimc);
        mFimc = nullptr;
    }
    sSrcFw = -1; sDstFw = -1;   /* config-cache invalidieren */
    mLastLayerHandle = nullptr;
    mLastDstHandle = nullptr;
    return nullptr;
}

} /* namespace exynos */
