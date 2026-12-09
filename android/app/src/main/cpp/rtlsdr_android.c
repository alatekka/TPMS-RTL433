// فتح دونجل RTL-SDR على أندرويد بدون root.
//
// أندرويد لا يسمح للتطبيق بفتح /dev/bus/usb مباشرة، ولا بتعداد أجهزة USB عبر libusb.
// التطبيق يأخذ إذن الجهاز من UsbManager ويفتحه (UsbDeviceConnection) ثم يمرر رقم الملف
// في متغير البيئة RTLSDR_ANDROID_FD قبل تشغيل rtl_433.
//
// librtlsdr مبنية بدون أي تعديل، لكن نداءاتها libusb_init/get_device_list/open/close/exit تُوجَّه إلى هنا
// (بتعريفات -D في CMakeLists.txt):
//   init  : سياق libusb بلا تعداد، ثم libusb_wrap_sys_device(fd)
//   list  : قائمة الأجهزة = الدونجل المغلّف وحده
//   open  : للجهاز المغلّف نعيد المقبض الجاهز بدل فتح مسار /dev
//   close : لا نغلق المقبض المغلّف (يُغلق مع exit)، و libusb لا يغلق الـ fd لأنه ليس ملكه
//   exit  : نغلق المقبض المغلّف ثم السياق
// بدون RTLSDR_ANDROID_FD يعود كل شيء لسلوك libusb العادي.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <pthread.h>
#include <libusb.h>

#define SLOTS 16
static struct { libusb_context *ctx; libusb_device_handle *h; int opened; } slots[SLOTS];
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;

static int android_fd(void)
{
    const char *s = getenv("RTLSDR_ANDROID_FD");
    return s && *s ? atoi(s) : -1;
}

int tpms_libusb_init(libusb_context **ctx)
{
    int fd = android_fd();
    if (fd < 0)
        return libusb_init(ctx);
    libusb_set_option(NULL, LIBUSB_OPTION_NO_DEVICE_DISCOVERY);
    int r = libusb_init(ctx);
    if (r < 0)
        return r;
    libusb_device_handle *h = NULL;
    r = libusb_wrap_sys_device(*ctx, (intptr_t)fd, &h);
    if (r < 0) {
        // تبقى القائمة فارغة فيطبع rtl_433 "No supported devices found"
        fprintf(stderr, "libusb_wrap_sys_device(fd %d) failed: %s\n", fd, libusb_error_name(r));
        return 0;
    }
    pthread_mutex_lock(&mu);
    for (int i = 0; i < SLOTS; i++)
        if (!slots[i].ctx) { slots[i].ctx = *ctx; slots[i].h = h; slots[i].opened = 0; h = NULL; break; }
    pthread_mutex_unlock(&mu);
    if (h) libusb_close(h);   // لا مكان (لن يحدث عملياً)
    return 0;
}

// libusb لا يضع الجهاز المغلّف في قائمة الأجهزة (linux_usbfs.c: "do not add it to the managed
// device list")، و librtlsdr تبحث عن الدونجل في هذه القائمة. فنعيد قائمة فيها الجهاز المغلّف وحده،
// بنفس شكل قائمة libusb: مصفوفة تنتهي بـ NULL ولكل جهاز مرجع، يحررها libusb_free_device_list(list, 1).
ssize_t tpms_libusb_get_device_list(libusb_context *ctx, libusb_device ***list)
{
    libusb_device *dev = NULL;
    pthread_mutex_lock(&mu);
    for (int i = 0; i < SLOTS; i++)
        if (slots[i].ctx == ctx && slots[i].h) { dev = libusb_get_device(slots[i].h); break; }
    pthread_mutex_unlock(&mu);
    if (!dev)
        return android_fd() < 0 ? libusb_get_device_list(ctx, list) : (*list = calloc(1, sizeof **list)) ? 0 : LIBUSB_ERROR_NO_MEM;
    libusb_device **l = calloc(2, sizeof *l);
    if (!l)
        return LIBUSB_ERROR_NO_MEM;
    l[0] = libusb_ref_device(dev);
    *list = l;
    return 1;
}

int tpms_libusb_open(libusb_device *dev, libusb_device_handle **out)
{
    pthread_mutex_lock(&mu);
    for (int i = 0; i < SLOTS; i++)
        if (slots[i].h && !slots[i].opened && libusb_get_device(slots[i].h) == dev) {
            slots[i].opened = 1;
            *out = slots[i].h;
            pthread_mutex_unlock(&mu);
            return 0;
        }
    pthread_mutex_unlock(&mu);
    return libusb_open(dev, out);
}

void tpms_libusb_close(libusb_device_handle *h)
{
    pthread_mutex_lock(&mu);
    for (int i = 0; i < SLOTS; i++)
        if (slots[i].h == h) { slots[i].opened = 0; pthread_mutex_unlock(&mu); return; }
    pthread_mutex_unlock(&mu);
    libusb_close(h);
}

void tpms_libusb_exit(libusb_context *ctx)
{
    libusb_device_handle *h = NULL;
    pthread_mutex_lock(&mu);
    for (int i = 0; i < SLOTS; i++)
        if (slots[i].ctx == ctx) { h = slots[i].h; slots[i].ctx = NULL; slots[i].h = NULL; slots[i].opened = 0; break; }
    pthread_mutex_unlock(&mu);
    if (h) libusb_close(h);
    libusb_exit(ctx);
}

