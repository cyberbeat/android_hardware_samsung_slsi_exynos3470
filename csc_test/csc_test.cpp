/*
 * csc_test — standalone libcsc/FIMC scaler diagnostic.
 * Args: srcW srcH cropX cropY cropW cropH dstW dstH [node] [outname]
 * Pattern: luma = src-column ramp, U/V = row index.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/mman.h>
#include <log/log.h>
#include <ion.h>
#include <csc.h>

#define HAL_FMT_YUYV 0x14

int main(int argc, char **argv)
{
    int srcW = 3264, srcH = 2448;
    int cx = 0, cy = 306, cw = 3264, ch = 1836;
    int dstW = 1920, dstH = 1080;
    int node = 3;
    const char *out = "/data/misc/cameraserver/csc_dst.raw";

    if (argc >= 8) {
        srcW = atoi(argv[1]); srcH = atoi(argv[2]);
        cx = atoi(argv[3]); cy = atoi(argv[4]);
        cw = atoi(argv[5]); ch = atoi(argv[6]);
        dstW = atoi(argv[7]);
        if (argc >= 9) dstH = atoi(argv[8]);
        if (argc >= 10) node = atoi(argv[9]);
        if (argc >= 11) out = argv[10];
    }
    /* src dims aligned to 16 like G800FFimcScaler */
    int srcWA = (srcW + 0xf) & ~0xf;
    int srcHA = (srcH + 0xf) & ~0xf;
    ALOGE("csc_test: src %dx%d (aligned %dx%d) crop %d,%d %dx%d -> dst %dx%d node %d",
          srcW, srcH, srcWA, srcHA, cx, cy, cw, ch, dstW, dstH, node);

    ion_client client = ion_client_create();
    if (client < 0) { ALOGE("ion_client_create failed"); return 1; }

    size_t srcSize = (size_t)srcWA * srcHA * 2;
    size_t dstSize = (size_t)dstW * dstH * 2;
    ion_buffer srcBuf = ion_alloc(client, srcSize, 4096, (1 << 5), 0);
    ion_buffer dstBuf = ion_alloc(client, dstSize, 4096, (1 << 5), 0);
    if (srcBuf < 0 || dstBuf < 0) { ALOGE("ion_alloc failed"); return 1; }

    uint8_t *src = (uint8_t *)ion_map(srcBuf, srcSize, 0);
    uint8_t *dst = (uint8_t *)ion_map(dstBuf, dstSize, 0);
    if (!src || !dst || src == MAP_FAILED || dst == MAP_FAILED) {
        ALOGE("ion_map failed"); return 1;
    }

    for (int y = 0; y < srcHA; y++) {
        uint8_t *row = src + (size_t)y * srcWA * 2;
        for (int x = 0; x < srcWA; x += 2) {
            uint8_t *p = row + x * 2;
            p[0] = (uint8_t)((x * 255) / (srcWA - 1));
            p[1] = (uint8_t)(y & 0xff);
            p[2] = (uint8_t)(((x + 1) * 255) / (srcWA - 1));
            p[3] = (uint8_t)((y >> 8) & 0xff);
        }
    }
    memset(dst, 0xAB, dstSize);

    void *h = csc_init(CSC_METHOD_HW);
    if (!h) { ALOGE("csc_init failed"); return 1; }
    if (csc_set_hw_property(h, CSC_HW_PROPERTY_FIXED_NODE, node) != CSC_ErrorNone) {
        ALOGE("csc_set_hw_property failed"); return 1;
    }
    CSC_ERRORCODE ret = csc_set_src_format(h, srcWA, srcHA,
                                         cx, cy, cw, ch, HAL_FMT_YUYV, 0);
    if (ret != CSC_ErrorNone) { ALOGE("csc_set_src_format failed: %d", ret); return 1; }
    ret = csc_set_dst_format(h, dstW, dstH, 0, 0, dstW, dstH, HAL_FMT_YUYV, 0);
    if (ret != CSC_ErrorNone) { ALOGE("csc_set_dst_format failed: %d", ret); return 1; }

    void *srcPlanes[CSC_MAX_PLANES] = { (void *)(intptr_t)srcBuf, NULL, NULL };
    void *dstPlanes[CSC_MAX_PLANES] = { (void *)(intptr_t)dstBuf, NULL, NULL };
    ret = csc_set_src_buffer(h, srcPlanes, CSC_MEMORY_DMABUF);
    if (ret != CSC_ErrorNone) { ALOGE("csc_set_src_buffer failed: %d", ret); return 1; }
    ret = csc_set_dst_buffer(h, dstPlanes, CSC_MEMORY_DMABUF);
    if (ret != CSC_ErrorNone) { ALOGE("csc_set_dst_buffer failed: %d", ret); return 1; }

    ret = csc_convert_with_rotation(h, 0, 0, 0);
    ALOGE("csc_convert_with_rotation -> %d", ret);
    csc_deinit(h);

    FILE *f = fopen(out, "wb");
    if (f) { fwrite(dst, 1, dstSize, f); fclose(f); ALOGE("dumped %s", out); }

    ion_unmap(dst, dstSize);
    ion_unmap(src, srcSize);
    ion_free(dstBuf);
    ion_free(srcBuf);
    ion_client_destroy(client);
    return 0;
}
