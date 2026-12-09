# libtpmsnative.so = libusb + librtlsdr + rtl_433، كلها مبنية بالـ NDK داخل التطبيق.
# لا حاجة لتطبيق «RTL-SDR driver» منفصل ولا لصلاحيات root: نفتح الدونجل عبر UsbManager
# ونسلّم رقم الملف (fd) لـ libusb بـ libusb_wrap_sys_device (انظر rtlsdr_android.c).
#
# المصادر تُنزّل مرة واحدة (إصدارات مثبّتة ومتحقق منها بـ SHA-256) إلى android/third_party.
cmake_minimum_required(VERSION 3.18)
project(tpmsnative C)

set(TPMS_THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/../../../../third_party" CACHE PATH "Downloaded native sources")
file(MAKE_DIRECTORY "${TPMS_THIRD_PARTY}")

# عدة ABI تُهيّأ معاً: قفل حتى لا تنزّل نفس الملف مرتين في نفس الوقت
file(LOCK "${TPMS_THIRD_PARTY}/.lock" GUARD FILE TIMEOUT 900)
function(tpms_fetch name url sha256 dir)
  set(dst "${TPMS_THIRD_PARTY}/${dir}")
  if(NOT EXISTS "${dst}/.tpms-ok")
    message(STATUS "Downloading ${url}")
    file(DOWNLOAD "${url}" "${TPMS_THIRD_PARTY}/${name}" EXPECTED_HASH SHA256=${sha256} TLS_VERIFY ON STATUS st)
    list(GET st 0 code)
    if(NOT code EQUAL 0)
      message(FATAL_ERROR "Download failed: ${url} ${st}")
    endif()
    file(REMOVE_RECURSE "${dst}")
    file(ARCHIVE_EXTRACT INPUT "${TPMS_THIRD_PARTY}/${name}" DESTINATION "${TPMS_THIRD_PARTY}")
    file(TOUCH "${dst}/.tpms-ok")
  endif()
endfunction()

tpms_fetch(libusb-1.0.29.tar.bz2
  https://github.com/libusb/libusb/releases/download/v1.0.29/libusb-1.0.29.tar.bz2
  5977fc950f8d1395ccea9bd48c06b3f808fd3c2c961b44b0c2e6e29fc3a70a85 libusb-1.0.29)
tpms_fetch(rtl-sdr-2.0.2.tar.gz
  https://github.com/osmocom/rtl-sdr/archive/refs/tags/v2.0.2.tar.gz
  d69943eb32df742bc38a00ce6615e41250fd57851174e5ff916ec31e9e9e68e9 rtl-sdr-2.0.2)
tpms_fetch(rtl_433-25.12.tar.gz
  https://github.com/merbanan/rtl_433/archive/refs/tags/25.12.tar.gz
  d283ec7a41a02d398e8918b20b65df3bf684cf4478371830662004005dadcdd2 rtl_433-25.12)
file(LOCK "${TPMS_THIRD_PARTY}/.lock" RELEASE)

set(USB  "${TPMS_THIRD_PARTY}/libusb-1.0.29")
set(RTL  "${TPMS_THIRD_PARTY}/rtl-sdr-2.0.2")
set(R433 "${TPMS_THIRD_PARTY}/rtl_433-25.12")

# ===== libusb (LGPL-2.1) — نفس ملفات android/jni/libusb.mk =====
add_library(usb1 STATIC
  ${USB}/libusb/core.c ${USB}/libusb/descriptor.c ${USB}/libusb/hotplug.c ${USB}/libusb/io.c
  ${USB}/libusb/sync.c ${USB}/libusb/strerror.c ${USB}/libusb/os/linux_usbfs.c
  ${USB}/libusb/os/events_posix.c ${USB}/libusb/os/threads_posix.c ${USB}/libusb/os/linux_netlink.c)
target_include_directories(usb1 PRIVATE ${USB}/android ${USB}/libusb ${USB}/libusb/os)
target_include_directories(usb1 PUBLIC ${USB}/libusb)
target_compile_options(usb1 PRIVATE -pthread -w)
target_link_libraries(usb1 PUBLIC log)

# ===== librtlsdr (GPL-2.0+) — بدون تعديل، لكن نداءات فتح libusb تمر عبر rtlsdr_android.c =====
add_library(rtlsdr STATIC
  ${RTL}/src/librtlsdr.c ${RTL}/src/tuner_e4k.c ${RTL}/src/tuner_fc0012.c ${RTL}/src/tuner_fc0013.c
  ${RTL}/src/tuner_fc2580.c ${RTL}/src/tuner_r82xx.c rtlsdr_android.c)
target_include_directories(rtlsdr PUBLIC ${RTL}/include)
target_compile_definitions(rtlsdr PRIVATE rtlsdr_STATIC)
target_compile_options(rtlsdr PRIVATE -w)
set_source_files_properties(${RTL}/src/librtlsdr.c PROPERTIES COMPILE_DEFINITIONS
  "libusb_init=tpms_libusb_init;libusb_get_device_list=tpms_libusb_get_device_list;libusb_open=tpms_libusb_open;libusb_close=tpms_libusb_close;libusb_exit=tpms_libusb_exit")
target_link_libraries(rtlsdr PUBLIC usb1)

# ===== rtl_433 (GPL-2.0+) — كل المفككات كما هي، و main() تُستدعى داخل العملية =====
file(GLOB R433_SRC ${R433}/src/*.c ${R433}/src/devices/*.c)
add_library(r433 STATIC ${R433_SRC} android_compat.c)
target_include_directories(r433 PRIVATE ${R433}/include)
target_compile_definitions(r433 PRIVATE _GNU_SOURCE THREADS RTLSDR GIT_VERSION=25.12)
target_compile_options(r433 PRIVATE -pthread -w -std=gnu99)
set_source_files_properties(${R433}/src/rtl_433.c PROPERTIES COMPILE_DEFINITIONS "main=rtl433_main")
set_source_files_properties(${R433}/src/output_rtltcp.c PROPERTIES COMPILE_OPTIONS "-include;${CMAKE_CURRENT_SOURCE_DIR}/android_compat.h")
target_link_libraries(r433 PUBLIC rtlsdr m)

# ===== JNI =====
add_library(tpmsnative SHARED tpms_jni.c)
target_link_libraries(tpmsnative r433 log)
target_link_options(tpmsnative PRIVATE "-Wl,--gc-sections" "-Wl,--wrap=exit")
