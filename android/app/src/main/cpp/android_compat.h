// يُضمَّن قسراً في output_rtltcp.c فقط (انظر CMakeLists.txt و android_compat.c)
#pragma once
#include <pthread.h>
int tpms_pthread_cancel(pthread_t thread);
#define pthread_cancel tpms_pthread_cancel
