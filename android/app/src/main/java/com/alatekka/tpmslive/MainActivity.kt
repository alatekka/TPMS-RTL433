package com.alatekka.tpmslive

import android.Manifest
import android.annotation.SuppressLint
import android.app.Activity
import android.content.Intent
import android.content.pm.ApplicationInfo
import android.content.pm.PackageManager
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Bundle
import android.print.PrintAttributes
import android.print.PrintManager
import android.view.WindowInsets
import android.webkit.JavascriptInterface
import android.webkit.WebResourceRequest
import android.webkit.WebView
import android.webkit.WebViewClient
import android.widget.FrameLayout
import androidx.core.content.FileProvider
import org.json.JSONObject
import java.io.File

/**
 * الواجهة: نفس صفحة tools/tpms-live/index.html (معدّلة للهاتف) داخل WebView.
 * بدل HTTP و Server-Sent Events تتصل الصفحة بـ [Engine] عبر الكائن Android (انظر Bridge).
 */
class MainActivity : Activity() {
    private lateinit var web: WebView
    private lateinit var engine: Engine
    private var printView: WebView? = null
    private val updater by lazy { Updater(this) { listener("update", it) } }

    private val listener: (String, String) -> Unit = { type, data ->
        runOnUiThread { if (!isDestroyed) web.evaluateJavascript("window.__ev&&__ev(${JSONObject.quote(type)},${JSONObject.quote(data)})", null) }
    }

    @SuppressLint("SetJavaScriptEnabled")
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        engine = Engine.get(this)
        if (Build.VERSION.SDK_INT >= 33 && checkSelfPermission(Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED)
            requestPermissions(arrayOf(Manifest.permission.POST_NOTIFICATIONS), 1)
        TpmsService.start(this)

        WebView.setWebContentsDebuggingEnabled((applicationInfo.flags and ApplicationInfo.FLAG_DEBUGGABLE) != 0)
        web = WebView(this).apply {
            setBackgroundColor(0xFF0B0F14.toInt())
            settings.javaScriptEnabled = true
            settings.domStorageEnabled = true
            settings.allowFileAccess = false
            addJavascriptInterface(Bridge(), "Android")
            // روابط alatekka.com و GitHub تُفتح في المتصفح، لا داخل التطبيق
            webViewClient = object : WebViewClient() {
                override fun shouldOverrideUrlLoading(view: WebView, req: WebResourceRequest): Boolean {
                    val u = req.url
                    if (u.scheme == "http" || u.scheme == "https") {
                        try { startActivity(Intent(Intent.ACTION_VIEW, u)) } catch (_: Exception) { }
                        return true
                    }
                    return false
                }
            }
        }
        // أندرويد 15 يرسم خلف أشرطة النظام: نترك مسافتها
        val root = FrameLayout(this).apply {
            setBackgroundColor(0xFF121821.toInt())
            addView(web)
            setOnApplyWindowInsetsListener { v, ins ->
                if (Build.VERSION.SDK_INT >= 30) {
                    val b = ins.getInsets(WindowInsets.Type.systemBars() or WindowInsets.Type.displayCutout())
                    v.setPadding(b.left, b.top, b.right, b.bottom)
                } else @Suppress("DEPRECATION") v.setPadding(ins.systemWindowInsetLeft, ins.systemWindowInsetTop, ins.systemWindowInsetRight, ins.systemWindowInsetBottom)
                ins
            }
        }
        setContentView(root)
        web.loadUrl("file:///android_asset/index.html")
        handleUsbIntent(intent)
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        setIntent(intent)
        handleUsbIntent(intent)
    }

    // فُتح التطبيق بتوصيل الدونجل: أندرويد منح الإذن للجهاز، فلنبدأ
    private fun handleUsbIntent(i: Intent?) {
        if (i?.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) { TpmsService.start(this); engine.usbChanged(askAgain = true) }
    }

    override fun onDestroy() {
        engine.detach(listener)
        web.destroy()
        super.onDestroy()
    }

    /** يُستدعى من JavaScript (على خيط WebView، لا خيط الواجهة). */
    inner class Bridge {
        /** بديل fetch: نفس مسارات server.mjs. */
        @JavascriptInterface
        fun request(method: String, path: String, body: String?): String {
            if (path == "/config") runOnUiThread { TpmsService.start(this@MainActivity) }
            return engine.request(method, path, body)
        }

        /** بديل EventSource: يبدأ البث ويعيد السجل الحالي (history). */
        @JavascriptInterface
        fun subscribe(): String = engine.subscribe(listener)

        /** زر USB: تشغيل الخدمة وطلب الإذن من جديد. */
        @JavascriptInterface
        fun usb() = runOnUiThread { TpmsService.start(this@MainActivity); engine.usbChanged(askAgain = true) }

        /** إيقاف الاستقبال (الخدمة) أو تشغيله. */
        @JavascriptInterface
        fun power(on: Boolean) = runOnUiThread {
            if (on) TpmsService.start(this@MainActivity)
            else startService(Intent(this@MainActivity, TpmsService::class.java).setAction(TpmsService.ACTION_STOP))
        }

        /** تصدير ملف (CSV، نبضات .ook، تقرير HTML) عبر قائمة المشاركة. */
        @JavascriptInterface
        fun save(name: String, text: String, mime: String) {
            val dir = File(cacheDir, "share").apply { mkdirs() }
            val f = File(dir, name.replace(Regex("[^\\w.\\-]"), "_"))
            f.writeText(text)
            val uri = FileProvider.getUriForFile(this@MainActivity, "$packageName.files", f)
            val send = Intent(Intent.ACTION_SEND).setType(mime).putExtra(Intent.EXTRA_STREAM, uri)
                .putExtra(Intent.EXTRA_SUBJECT, f.name).addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
            runOnUiThread { startActivity(Intent.createChooser(send, f.name)) }
        }

        /** رقم إصدار التطبيق. */
        @JavascriptInterface
        fun version(): String = updater.current()

        /** هل تحدّث هذه النسخة نفسها من GitHub؟ (لا في نسخة Google Play) */
        @JavascriptInterface
        fun selfUpdate(): Boolean = BuildConfig.SELF_UPDATE

        /** التحقق من تحديث على GitHub (silent: لا حدث إلا إن وُجد إصدار أحدث). يومياً مرة تلقائياً. */
        @JavascriptInterface
        fun checkUpdate(silent: Boolean) {
            if (!BuildConfig.SELF_UPDATE) return
            val p = getSharedPreferences("tpms", MODE_PRIVATE)
            if (silent && System.currentTimeMillis() - p.getLong("updCheck", 0) < 24 * 3600_000L) return
            p.edit().putLong("updCheck", System.currentTimeMillis()).apply()
            updater.check(silent)
        }

        @JavascriptInterface
        fun installUpdate() { if (BuildConfig.SELF_UPDATE) runOnUiThread { updater.install() } }

        /** طباعة التقرير أو حفظه PDF. */
        @JavascriptInterface
        fun print(html: String) = runOnUiThread {
            val w = WebView(this@MainActivity)
            w.webViewClient = object : WebViewClient() {
                override fun onPageFinished(view: WebView, url: String?) {
                    val pm = getSystemService(PrintManager::class.java)
                    pm.print("TPMS report", view.createPrintDocumentAdapter("tpms-report"), PrintAttributes.Builder().build())
                }
            }
            printView = w
            w.loadDataWithBaseURL(null, html, "text/html", "utf-8", null)
        }
    }
}
