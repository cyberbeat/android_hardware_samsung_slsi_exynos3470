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
 * hwc2_fimc.h — FIMC transform path for the hwc2 module.
 *
 * Purpose: rotation/scaling/YUV into an intermediate RGB buffer that
 * is then scanned like a normal RGB layer. Replaces the GSC path of
 * the stock composer (the 3470 has no GSC — FIMC0-3 is the only
 * suitable hardware).
 *
 * design:
 *  - v1: synchronous exynos_fimc_convert() in the present path with a
 *    userspace sync_wait on the acquire fence. Correct, but adds
 *    latency inside the frame.
 *  - dst pool: 3 rotating gralloc buffer slots, release-fence tracking
 *    instead of a buffer-free thread.
 *  - node strategy: exclusive node 3 (video29) — the camera uses
 *    0/1/2, so display transforms run parallel to the camera.
 *
 * constraints (kernel-verified, s5p-fimc exynos4 variants):
 *  - downscale max 64:1 per axis, upscale ratio-free
 *  - min 16px input/output
 *  - crop offsets hor_offs_align=2 (kernel rounds silently otherwise!)
 *  - rotation 90/180/270 + flips (input+output rotator present)
 */
#ifndef EXYNOS3470_HWC2_FIMC_H
#define EXYNOS3470_HWC2_FIMC_H

#include "hwc2_device.h"
#include "gralloc_priv.h"

namespace exynos {

/* exynos_mpp_img — FIMC m2m image struct:
 * NOTE: fw/fh are the FULL buffer geometry (gralloc
 * stride/vstride), w/h the visible crop. */
struct exynos_mpp_img {
    uint32_t x;              /* crop offset (aligned) */
    uint32_t y;
    uint32_t w;              /* crop width (visible) */
    uint32_t h;              /* crop height */
    uint32_t fw;             /* v4l2 format width = stride */
    uint32_t fh;             /* v4l2 format height = vstride */
    uint32_t format;         /* HAL format (config maps internally) */
    int32_t  fd[3];          /* dmabuf fds */
    uint32_t rot;            /* hwc transform bitmask (dst) */
    uint32_t cacheable;
    uint32_t drmMode;
    uint32_t narrowRgb;      /* !isFormatRgb(src) (dst) */
    int32_t  acquireFenceFd; /* input — consumed by the engine */
    int32_t  releaseFenceFd; /* output — completion-fence */
    int32_t  memoryType;     /* (4 = DMABUF) */
};

class FimcPipe {
public:
    /* opens gralloc + creates a fimc instance (exclusive node 3,
     * fallback scan). returns false when no fimc is available —
     * callers then demote transformed layers to client. */
    bool init();
    void shutdown();

    /* validate-time eligibility: can this layer go through FIMC?
     * static — checks format/transform/scaling/alignment against
     * kernel constraints. */
    static bool canTransform(const LayerState& L, const private_handle_t* ph);

    /* does the layer need a transform at all (not directly
     * scannable, but FIMC could)? */
    static bool needsTransform(const LayerState& L, const private_handle_t* ph);

    /* present-time: submits the transform ASYNC (v2).
     * the acquire fence is handed to the kernel via dup in
     * src_img.acquireFenceFd (USE_SYNC — hardware waits itself, no
     * userspace blocking). on success:
     *   return = dst slot handle (frame-sized, identity crop)
     *   *outDstFenceFd = transform completion fence — owned by the
     *     caller, usable DIRECTLY as the scanout window fence
     *     (decon waits on the fimc in hardware)
     *   *outSrcReleaseFd = source buffer completion fence — signals
     *     once the FIMC finished reading; the precise release fence
     *     for SF.
     * both out fds may be -1 when the lib provided none.
     * returns nullptr on error. */
    buffer_handle_t transformAsync(const LayerState& L, int acquireFenceFd,
            int32_t* outDstFenceFd, int32_t* outSrcReleaseFd);

    /* registers the frame retire fence on the scanned slots so a
     * slot is only reused after the fence signals. called once per
     * present; the fd is duped internally. */
    void noteFrameRetired(const std::vector<buffer_handle_t>& scannedHandles,
            int retireFenceFd);

private:
    struct Slot {
        buffer_handle_t handle = nullptr;
        int width = 0, height = 0, format = 0;
        int retireFenceFd = -1;   /* dup of the frame retire fence */
    };
    Slot mSlots[3];
    int mNextSlot = 0;
    /* double-pass: tiled sources are DETILED in a first pass
     * (unscaled, tiled -> linear NV12M), only rotated+scaled in the
     * second pass — single-pass rotation on tiled input produces the
     * squashed/mis-coloured output. the mid buffers need own slots. */
    Slot mMidSlots[3];
    int mNextMidSlot = 0;
    void* mFimc = nullptr;
    struct alloc_device_t* mAlloc = nullptr;
    const struct gralloc_module_t* mGrallocModule = nullptr;
    int mNode = -1;

    /* duplicate-skip: same layer handle + no reconfig -> skip the
     * engine entirely; the previously filled dst buffer is scanned
     * again. key = handle + all geometry/transform params of the last
     * successful run. */
    buffer_handle_t mLastLayerHandle = nullptr;
    buffer_handle_t mLastDstHandle = nullptr;
    int mLastCropL = -1, mLastCropT = -1, mLastCropW = -1, mLastCropH = -1;
    int mLastFrameW = -1, mLastFrameH = -1;
    uint32_t mLastTransform = 0;
    bool mLastTiled = false;

    Slot* acquireSlotInternal(Slot* slots, int& next, int w, int h, int format);
    Slot* acquireSlot(int w, int h, int format);
    Slot* acquireMidSlot(int w, int h, int format);
    void freeSlot(Slot& s);
};

} /* namespace exynos */

#endif
