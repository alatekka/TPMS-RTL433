// bionic (مكتبة C في أندرويد) لا تحتوي pthread_cancel. rtl_433 يستخدمها فقط لإيقاف خادم
// المخرج rtl_tcp (-F rtl_tcp) الذي لا يستخدمه التطبيق، فيكفي بديل يعيد ENOSYS.
#include <errno.h>
#include <pthread.h>

int tpms_pthread_cancel(pthread_t thread)
{
    (void)thread;
    return ENOSYS;
}
