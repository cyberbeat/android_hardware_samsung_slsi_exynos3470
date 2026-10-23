LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)
LOCAL_MODULE := csc_test
LOCAL_SRC_FILES := csc_test.cpp
LOCAL_C_INCLUDES := $(LOCAL_PATH)/../include
LOCAL_SHARED_LIBRARIES := libion_exynos libcsc liblog
LOCAL_CFLAGS := -Wall
include $(BUILD_EXECUTABLE)
