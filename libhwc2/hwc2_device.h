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
 * hwc2_device.h — hwc2-native module for kminilte (exynos 3470).
 *
 * The scanout machinery models the stock composer behaviour; the
 * composition model is hwc2-native.
 *
 * state model: layers are persistent — SF sets properties via the
 * individual setters, validateDisplay() evaluates the composition,
 * presentDisplay() scans out. no mutation like in hwc1.
 */
#ifndef EXYNOS3470_HWC2_DEVICE_H
#define EXYNOS3470_HWC2_DEVICE_H

#include <hardware/hwcomposer2.h>
#include <vector>
#include <unordered_map>
#include <atomic>
#include <pthread.h>

namespace exynos {

class FimcPipe;

struct LayerState {
    /* persistent layer state — mirrors the hwc2 setters */
    buffer_handle_t buffer = nullptr;
    int32_t  acquireFenceFd = -1;
    int32_t  lastAcquireFenceFd = -1;   /* blob-faithful fence passing:
     * the hwc1 path receives, per layer and frame, the most recently
     * delivered acquire fence of the slot (even for unchanged
     * buffers). we store a dup here and pass it through again when
     * acquireFenceFd==-1 — the kernel then waits like under the blob
     * (commit phase relative to the TE transfer). */
    hwc2_composition_t compositionType = HWC2_COMPOSITION_CLIENT;
    hwc_rect_t  displayFrame = {0, 0, 0, 0};
    hwc_frect_t sourceCrop = {0.f, 0.f, 0.f, 0.f};
    float    planeAlpha = 1.0f;
    hwc2_blend_mode_t blending = HWC2_BLEND_MODE_NONE;
    int32_t  transform = 0;
    uint32_t zOrder = 0;
    hwc_color_t color = {0, 0, 0, 255};
    int32_t  dataspace = 0;

    /* validate result: what we offer to SF */
    hwc2_composition_t offeredType = HWC2_COMPOSITION_CLIENT;
    /* window assignment after solver (-1 = unassigned) */
    int      assignedWindow = -1;

    /* FIMC transform path: validate sets needsFimc, present fills
     * scanoutBuffer with the converted dst slot (frame-sized,
     * identity crop). scanout uses scanoutBuffer instead of buffer
     * when set. */
    bool     needsFimc = false;
    buffer_handle_t scanoutBuffer = nullptr;
    /* async fimc fences (v2): dst-completion becomes the scanout
     * window fence, src-completion the release fence for SF. Owned by
     * the layer state, closed after consumption. */
    int32_t  fimcDstFenceFd = -1;
    int32_t  fimcSrcReleaseFd = -1;

    /* static path: layer acts as a virtual overlay — offered but
     * gets NO window (its image lives in the stale client target of
     * the fb window). */
    bool     virtualOverlay = false;
    /* GPU cannot read this format (mfc-tiled) — must never be
     * client-composed; forced overlay like stock's force-overlay YUV. */
    bool     mustDevice = false;
    /* solver cost (bandwidth model, units: kilopixels/frame) */
    uint32_t bwCostKpx = 0;
};

class Display {
public:
    hwc2_display_t id;
    int32_t  type = HWC2_DISPLAY_TYPE_PHYSICAL;
    /* atomic: written in the SF thread (setVsyncEnabled), read in
     * the vsync thread */
    std::atomic<bool> vsyncEnabled{false};
    int32_t  powerMode = HWC2_POWER_MODE_OFF;

    int      xres = 0, yres = 0;
    int      vsyncPeriod = 0;
    int      fbFd = -1;

    std::unordered_map<hwc2_layer_t, LayerState> layers;
    /* z-order sorted layer list per validate cycle */
    std::vector<hwc2_layer_t> zOrdered;

    /* client target (SF gpu composition) */
    buffer_handle_t clientTarget = nullptr;
    int32_t  clientTargetFence = -1;

    /* frame state */
    int      lastRetireFence = -1;   /* retire fence of last present */
    /* deferred release-fence queue — adapter-faithful (HWC2On1Adapter::
     * DeferredFence is a 2-entry queue, add() pushes fence N and
     * returns fence N-1): the release fence of frame N applies to the
     * buffer of the PREVIOUS frame. the kernel fence of frame M
     * only signals at the latch of the next config (s3c-fb timeline
     * inc in the update worker) — fence N-1 is therefore the correct
     * "buffer of N-1 replaced" point in time. queue:
     * [0]=fence N-1 (delivered), [1]=fence N (next). */
    int      releaseFenceQ[2] = { -1, -1 };
    int      prevKernelFence = -1;
    /* kernel fence of the PREVIOUS frame — exactly right as the
     * hwc2 present fence of frame N (adapter deferred semantics:
     * hwc2-present = "composition is being displayed" = latch of
     * config N = signal of fence N-1). reporting our own fence as
     * present fence deadlocks: it only signals at the NEXT commit,
     * which never comes because of the SF wait (verified
     * empirically). */
    bool     hardwareInit = false;

    /* dynamic recomposition: 1s fps window; fps<8 switches to
     * GLES mode (all layers client-composed by SF -> single window);
     * fps>=12 switches back to HWC — HYSTERESIS instead of a simple
     * threshold that would flip in every window near fps 8
     * (oscillator).
     *
     * anti-oscillator (goes beyond the blob, energy motivated —
     * every switch forces a gpu composition burst, permanent
     * flapping is energetically WORSE than any stable state):
     * - quench: on a mode switch fpsWindowStart is moved into the
     *   future; frames before the window start do not count. the
     *   invalidate burst the switch itself triggers therefore never
     *   lands in the measurement — it reflects the NATURAL frame
     *   rate.
     * - dwell: fps-triggered GLES->HWC switch back at the earliest
     *   2s after entry (the video/bw gates stay immediate, they are
     *   structural not noisy signals).
     * frames counted in presentDisplay, evaluated in vsync thread.
     * atomics: compMode is written in the vsync thread and read in
     * the SF thread (validate), windowFrameCount/fpsWindowStart in
     * both directions — without atomic the compiler may
     * cache/reorder (int64 reads are not atomic on arm32,
     * tearing!). */
    std::atomic<int> compMode{0};      /* 0=init, 1=gles, 2=hwc */
    std::atomic<int64_t> fpsWindowStart{0};   /* ns, CLOCK_MONOTONIC */
    std::atomic<int> windowFrameCount{0};
    int64_t  lastSwitchNs = 0;   /* vsync thread only: time of the
                                  * last fps-triggered mode switch
                                  * (dwell) */

    /* recomp gates, written in validateComposition (SF thread),
     * read in the vsync thread — blob-analog:
     * frameBwPx = sum of the displayFrame areas of all layers with
     *   buffer. the fps evaluation
     *   only runs when frameBwPx > xres*yres (more than a
     *   full-screen of traffic — only then does the gles mode pay
     *   off energetically).
     * videoLayerCount = layers with a non-rgb format (yuv). with
     *   video the blob forces HWC: overlay scanout of video is the
     *   energy win par excellence, gpu composition of yuv would be
     *   twice as expensive (conversion + scanout). */
    std::atomic<uint32_t> frameBwPx{0};
    std::atomic<int> videoLayerCount{0};

    /* static-content path (stock-composer concept, hwc2-native here).
     * state machine: inactive -> armed (client layer handles saved)
     * -> active (stale scanout, SF composes nothing) */
    enum StaticState { STATIC_INACTIVE = 0, STATIC_ARMED, STATIC_ACTIVE };
    int      staticState = STATIC_INACTIVE;
    /* fingerprint of the client stack: handles + geometry hash of
     * the client layers of the last validate */
    std::vector<uint64_t> staticClientHandles;
    uint64_t staticGeometryHash = 0;
    /* saved fb window config of the last frame with a real client
     * scanout — reused by the static-active scanout.
     * raw bytes of s3c_fb_win_config (0x30, kernel abi). */
    uint8_t  staticSavedConfig[0x30];
    bool     staticSavedValid = false;
    int      staticSavedWindow = -1;   /* physical window of config */
    int      staticSavedFd = -1;       /* persistent dup of target fd —
                                        * survives SF buffer recycling,
                                        * kernel-dup in ioctl per frame */
    int      staticFramesActive = 0;   /* diagnostics counter */
    uint32_t bwTotalKpx = 0;           /* last validate: scanout load */

    /* dirty path (blob skipStaticLayers equivalent, one step
     * cheaper): if the frame's effective win_data is identical to the
     * last programmed one — apart from the per-frame fence_fds —
     * the S3CFB_WIN_CONFIG ioctl is skipped entirely. the kernel
     * keeps scanning the existing config; release/present fences
     * are served from lastKernelFence/prevKernelFence.
     * lastWinConfig: normalized raw bytes of the 5 configs (0xf0),
     * fence_fd of each slot zeroed to -1 (per-frame, comparison
     * fodder). */
    uint8_t  lastWinConfig[0xf0];
    bool     lastWinConfigValid = false;
    /* buffer source per window of the last real ioctl — protection
     * against fd recycling (same fd number, different dmabuf →
     * config byte-identical, content different) */
    const void* lastWinBuffers[5] = { nullptr, nullptr, nullptr,
                                      nullptr, nullptr };
    int      lastKernelFence = -1;     /* persistent dup of the last
                                        * kernel retire fence —
                                        * survives getReleaseFences
                                        * (which consumes
                                        * lastRetireFence) */

    /* diagnostics: retire fence of the last frame held open +
     * commit time — at the next present /proc/self/fdinfo is read
     * → measures the real signal time of the kernel fence */
    int      dbgRetireFd = -1;
    int64_t  dbgRetireCommitNs = 0;

    /* display color transform (night light / daltonizer), set by SF
     * via setColorTransform. we cannot apply the matrix in hardware,
     * and SF only applies it to the client target when the frame
     * contains NO device-composed layer at all — so while active,
     * validate must force everything (except formats the GPU cannot
     * read) to client composition. */
    bool     colorTransformActive = false;
};

struct Device {
    hwc2_device_t base;
    Display       primary;
    /* callbacks */
    /* vsync-thread */
    int          vsyncSysfsFd = -1;
    bool         vsyncThreadRun = false;
    pthread_t    vsyncThread;

    /* FIMC transform path — null when no instance is available */
    FimcPipe*    fimcPipe = nullptr;

    hwc2_callback_data_t hotplugData = nullptr;
    hwc2_callback_data_t vsyncData = nullptr;
    hwc2_callback_data_t refreshData = nullptr;
    HWC2_PFN_HOTPLUG  hotplugFn = nullptr;
    HWC2_PFN_VSYNC    vsyncFn = nullptr;
    HWC2_PFN_REFRESH  refreshFn = nullptr;

    static Device* from(hwc2_device_t* d) { return reinterpret_cast<Device*>(d); }
};

} /* namespace exynos */

#endif
