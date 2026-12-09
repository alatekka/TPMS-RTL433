// تشغيل rtl_433 داخل العملية (عملية ":sdr" المنفصلة، انظر SdrService.kt).
// المخرجات (JSON على stdout والسجل على stderr) تُكتب في ملف يتابعه التطبيق،
// كما يتابع الخادم على سطح المكتب مخرجات rtl_433.exe.
#include <jni.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

int rtl433_main(int argc, char **argv);

JNIEXPORT jint JNICALL
Java_com_alatekka_tpmslive_Native_run(JNIEnv *env, jclass cls, jint fd, jobjectArray args, jstring out)
{
    (void)cls;
    if (fd >= 0) {
        char b[16];
        snprintf(b, sizeof b, "%d", (int)fd);
        setenv("RTLSDR_ANDROID_FD", b, 1);
    }
    const char *path = (*env)->GetStringUTFChars(env, out, NULL);
    int ofd = open(path, O_WRONLY | O_CREAT | O_APPEND, 0600);
    // نعمل داخل مجلد الملف: rtl_433 يقرأ صيغة الملف من كل كلمات المسار، و"data" في /data/user/0/...
    // تعني عنده عينات CU8 خام، فيكتب -W عينات بدل نبضات. لذلك تُمرَّر له أسماء نسبية (pulses.ook).
    char *dir = strdup(path), *slash = strrchr(dir, '/');
    if (slash) { *slash = 0; if (chdir(dir) != 0) perror("chdir"); }
    free(dir);
    (*env)->ReleaseStringUTFChars(env, out, path);
    if (ofd >= 0) {
        dup2(ofd, 1);
        dup2(ofd, 2);
        close(ofd);
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    int n = (*env)->GetArrayLength(env, args);
    char **argv = calloc((size_t)n + 2, sizeof(char *));
    argv[0] = strdup("rtl_433");
    for (int i = 0; i < n; i++) {
        jstring s = (jstring)(*env)->GetObjectArrayElement(env, args, i);
        const char *c = (*env)->GetStringUTFChars(env, s, NULL);
        argv[i + 1] = strdup(c);
        (*env)->ReleaseStringUTFChars(env, s, c);
        (*env)->DeleteLocalRef(env, s);
    }
    int r = rtl433_main(n + 1, argv);
    fflush(stdout);
    fflush(stderr);
    return r;
}

// rtl_433 يستدعي exit() عند انتهائه أو عند الأخطاء. في عملية أندرويد يشغّل exit() معالجات atexit
// الخاصة بـ ART بينما خيوط JIT ما زالت تعمل فتنهار العملية (SIGSEGV). بـ -Wl,--wrap=exit تصبح كل
// نداءات exit في المكتبات هنا هذه الدالة: نكتب الباقي ونخرج مباشرة، ويلاحظ التطبيق انتهاء العملية.
void __wrap_exit(int code)
{
    fflush(stdout);
    fflush(stderr);
    dprintf(2, "rtl_433 exited (%d)\n", code);
    _exit(code);
}
