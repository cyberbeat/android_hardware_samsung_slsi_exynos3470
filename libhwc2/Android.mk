# HWC2 composer module for kminilte — primary hwcomposer.exynos3.
# mk instead of bp: the exynos3470 tree is mk-based and bp→mk deps
# (libexynosfimc) fail on soong namespaces.

LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)

LOCAL_MODULE := hwcomposer.exynos3
LOCAL_VENDOR_MODULE := true
LOCAL_MODULE_RELATIVE_PATH := hw
LOCAL_MODULE_TAGS := optional

LOCAL_SRC_FILES := \
	hwc2_module.cpp \
	hwc2_scanout.cpp \
	hwc2_fimc.cpp

LOCAL_C_INCLUDES := \
	$(LOCAL_PATH)/../include

LOCAL_SHARED_LIBRARIES := \
	liblog \
	libutils \
	libcutils \
	libhardware \
	libsync \
	libexynosfimc

# ExynosIPService is instantiated at open time; it exists only as a
# file copy (no build module) → link directly against the file
LOCAL_LDFLAGS += \
	$(TOP)/vendor/samsung/kminilte/proprietary/lib/libExynosIPService.so

LOCAL_CFLAGS := -Wno-unused-parameter -Wno-unused-variable

include $(BUILD_SHARED_LIBRARY)
