/*
 * s3c_fb_kernel_abi.h — local copy of the kernel ABI from
 * kernel/samsung/kminilte/include/linux/s3c-fb.h
 *
 * Rationale: the kernel header is not exported to userspace uapi; the
 * structures are ioctl ABI and must never change kernel-side (that
 * would break existing binaries). Copied 1:1 and verified against the
 * kernel header: S3C_FB_MAX_WIN=5, struct sizes consistent
 * (win_config 0x30, data 0xf4, ioctl 0x40f446d1).
 */
#ifndef S3C_FB_KERNEL_ABI_H
#define S3C_FB_KERNEL_ABI_H

#include <linux/types.h>
#include <sys/ioctl.h>

enum s3c_fb_pixel_format {
    S3C_FB_PIXEL_FORMAT_RGBA_8888 = 0,
    S3C_FB_PIXEL_FORMAT_RGBX_8888 = 1,
    S3C_FB_PIXEL_FORMAT_RGBA_5551 = 2,
    S3C_FB_PIXEL_FORMAT_RGB_565   = 3,
    S3C_FB_PIXEL_FORMAT_BGRA_8888 = 4,
    S3C_FB_PIXEL_FORMAT_BGRX_8888 = 5,
    S3C_FB_PIXEL_FORMAT_MAX       = 6,
};

enum s3c_fb_blending {
    S3C_FB_BLENDING_NONE     = 0,
    S3C_FB_BLENDING_PREMULT  = 1,
    S3C_FB_BLENDING_COVERAGE = 2,
    S3C_FB_BLENDING_MAX      = 3,
};

struct s3c_fb_win_config {
    enum {
        S3C_FB_WIN_STATE_DISABLED = 0,
        S3C_FB_WIN_STATE_COLOR,
        S3C_FB_WIN_STATE_BUFFER,
    } state;

    union {
        __u32 color;
        struct {
            int                     fd;
            __u32                   offset;
            __u32                   stride;
            enum s3c_fb_pixel_format format;
            enum s3c_fb_blending     blending;
            int                     fence_fd;
            int                     plane_alpha;
        };
    };

    int     x;
    int     y;
    __u32   w;
    __u32   h;
};

#define S3C_FB_MAX_WIN (5)

struct s3c_fb_win_config_data {
    int fence;
    struct s3c_fb_win_config config[S3C_FB_MAX_WIN];
};

#define S3CFB_WIN_POSITION  _IOW('F', 203, unsigned int)
#define S3CFB_SET_VSYNC_INT _IOW('F', 206, __u32)
#define S3CFB_WIN_CONFIG    _IOW('F', 209, struct s3c_fb_win_config_data)
#define S3CFB_WIN_PSR_EXIT  _IOW('F', 210, int)

/* compile-time ABI checks */
typedef char s3c_win_config_size_check[
    (sizeof(struct s3c_fb_win_config) == 0x30) ? 1 : -1];
typedef char s3c_win_config_data_size_check[
    (sizeof(struct s3c_fb_win_config_data) == 0xf4) ? 1 : -1];
typedef char s3c_vsync_int_ioctl_check[
    (S3CFB_SET_VSYNC_INT == 0x400446ce) ? 1 : -1];   /* expected value */

#endif
