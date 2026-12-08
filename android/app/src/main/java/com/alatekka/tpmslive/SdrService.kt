package com.alatekka.tpmslive

import android.app.Service
import android.content.Intent
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbManager
import android.os.Binder
import android.os.Build
import android.os.IBinder
import android.os.Process
import java.io.File
import kotlin.concurrent.thread

/** libtpmsnative.so = libusb + librtlsdr + rtl_433 (انظر src/main/cpp). */
object Native {
    init { System.loadLibrary("tpmsnative") }

    /** يشغّل main() الخاص بـ rtl_433 ويعود عند انتهائه. stdout و stderr يُكتبان في [out]. */
    @JvmStatic external fun run(fd: Int, args: Array<String>, out: String): Int
}

/**
 * عملية ":sdr": تشغيل واحد لـ rtl_433 لكل عملية.
 *
 * rtl_433 برنامج سطر أوامر: يستدعي exit() عند الأخطاء ويحتفظ بحالة عامة، فلا يُعاد تشغيله في نفس
 * العملية. لذلك يرتبط به [Engine] (bindService)، وعند فك الارتباط أو انتهاء rtl_433 تنهي هذه
 * العملية نفسها، ويلاحظ Engine موتها (linkToDeath) فيبدأ عملية جديدة — كما يعيد server.mjs
 * تشغيل rtl_433.exe على سطح المكتب.
 */
class SdrService : Service() {
    private var conn: UsbDeviceConnection? = null

    override fun onBind(intent: Intent): IBinder {
        val args = intent.getStringArrayExtra(EXTRA_ARGS) ?: emptyArray()
        val out = intent.getStringExtra(EXTRA_OUT) ?: File(filesDir, "run/out.txt").path
        val dev: UsbDevice? = if (Build.VERSION.SDK_INT >= 33) intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
        else @Suppress("DEPRECATION") intent.getParcelableExtra(UsbManager.EXTRA_DEVICE)

        thread(name = "rtl_433") {
            val code = try {
                var fd = -1
                if (dev != null) {
                    // الإذن لكل التطبيق (نفس UID)، فتفتح هذه العملية الجهاز بنفسها
                    conn = (getSystemService(USB_SERVICE) as UsbManager).openDevice(dev)
                    fd = conn?.fileDescriptor ?: -1
                }
                if (dev != null && fd < 0) {
                    note(out, "ERROR: failed to open USB device ${dev.deviceName} (permission?)")
                    3
                } else Native.run(fd, args, out)
            } catch (t: Throwable) {
                note(out, "ERROR: ${t.message}")
                4
            }
            note(out, "rtl_433 exited ($code)")
            conn?.close()
            Process.killProcess(Process.myPid())
        }
        return Binder()
    }

    // Engine يفك الارتباط ليوقف rtl_433: لا طريقة نظيفة لإيقاف main() من الخارج، فننهي العملية
    override fun onUnbind(intent: Intent?): Boolean {
        conn?.close()
        Process.killProcess(Process.myPid())
        return false
    }

    private fun note(out: String, line: String) {
        try { File(out).appendText("$line\n") } catch (_: Exception) { }
    }

    companion object {
        const val EXTRA_ARGS = "args"
        const val EXTRA_OUT = "out"
    }
}
