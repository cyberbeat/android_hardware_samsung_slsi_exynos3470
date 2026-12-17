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
 * hwc2_scanout.h — decon scanout + display init for the hwc2 module.
 * The ioctl ABI and clipping/offset math follow the stock composer
 * behaviour; the structure here is hwc2-native.
 */
#ifndef EXYNOS3470_HWC2_SCANOUT_H
#define EXYNOS3470_HWC2_SCANOUT_H

#include "hwc2_device.h"

namespace exynos {

/* opens fb0, reads resolution/vsync period into d->primary.
 * returns 0 or -errno. */
int displayInitHardware(Display* d);

/* FBIOBLANK according to powerMode. */
int displaySetBlank(Display* d, bool blank);

/* scans out the validated frame: device layers + client target.
 * outPresentFence = frame retire fence; per-layer release fences are
 * stored in LayerState.
 * returns HWC2_ERROR_*. */
int32_t displayPresentScanout(Display* d, int32_t* outPresentFence);

/* clears all windows (blank config). */
int displayClearScanout(Display* d);

} /* namespace exynos */
#endif
