package com.alatekka.tpmslive

import android.app.Activity
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageInstaller
import android.net.Uri
import android.os.Build
import android.provider.Settings
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.net.HttpURLConnection
import java.net.URL
import kotlin.concurrent.thread

/**
 * التحديث عبر GitHub: آخر إصدار في github.com/alatekka/TPMS-RTL433/releases فيه الملف tpms-live.apk.
 * يقارن رقم الإصدار (من الوسم v1.2.3 أو android-v1.2.3) برقم التطبيق، ثم ينزّل الـ APK ويثبّته عبر
 * PackageInstaller (أندرويد يطلب موافقة المستخدم، و«السماح بالتثبيت من هذا المصدر» أول مرة).
 * ملاحظة: أندرويد يقبل التحديث فقط إذا كان موقّعاً بنفس مفتاح النسخة المثبّتة.
 */
class Updater(private val act: Activity, private val emit: (String) -> Unit) {
    companion object {
        const val REPO = "alatekka/TPMS-RTL433"
        const val ASSET = "tpms-live.apk"
        private const val ACTION_DONE = "com.alatekka.tpmslive.INSTALL_DONE"
    }

    private var apkUrl: String? = null
    private var latest: String? = null

    fun current(): String = try { act.packageManager.getPackageInfo(act.packageName, 0).versionName ?: "0" } catch (_: Exception) { "0" }

    /** يبحث عن إصدار أحدث. النتيجة كحدث "update": {state, current, latest, notes, url}. */
    fun check(silent: Boolean) = thread(name = "update-check") {
        try {
            val c = URL("https://api.github.com/repos/$REPO/releases?per_page=15").openConnection() as HttpURLConnection
            c.setRequestProperty("Accept", "application/vnd.github+json")
            c.connectTimeout = 15000; c.readTimeout = 20000
            val arr = JSONArray(c.inputStream.bufferedReader().use { it.readText() })
            var best: JSONObject? = null; var bestV = ""; var url: String? = null
            for (i in 0 until arr.length()) {
                val r = arr.getJSONObject(i)
                if (r.optBoolean("draft") || r.optBoolean("prerelease")) continue
                val assets = r.optJSONArray("assets") ?: continue
                val a = (0 until assets.length()).map { assets.getJSONObject(it) }.firstOrNull { it.optString("name") == ASSET } ?: continue
                val v = r.optString("tag_name").removePrefix("android-").removePrefix("v")
                if (best == null || newer(v, bestV)) { best = r; bestV = v; url = a.optString("browser_download_url") }
            }
            val cur = current()
            val o = JSONObject().put("current", cur)
            if (best == null) o.put("state", "none")
            else {
                latest = bestV; apkUrl = url
                o.put("latest", bestV).put("notes", best.optString("body").take(1500)).put("page", best.optString("html_url"))
                o.put("state", if (newer(bestV, cur)) "available" else "uptodate")
            }
            if (!silent || o.optString("state") == "available") emit(o.toString())
        } catch (e: Exception) {
            if (!silent) emit(JSONObject().put("state", "error").put("error", e.message ?: e.toString()).put("current", current()).toString())
        }
    }

    /** ينزّل الـ APK ويبدأ التثبيت. */
    fun install() {
        val url = apkUrl ?: return
        if (Build.VERSION.SDK_INT >= 26 && !act.packageManager.canRequestPackageInstalls()) {
            emit(JSONObject().put("state", "permission").toString())
            act.startActivity(Intent(Settings.ACTION_MANAGE_UNKNOWN_APP_SOURCES, Uri.parse("package:${act.packageName}")))
            return
        }
        thread(name = "update-download") {
            try {
                val f = File(act.cacheDir, "update/$ASSET").apply { parentFile?.mkdirs() }
                var u = URL(url)
                var c: HttpURLConnection
                var hops = 0
                while (true) {                     // GitHub يحوّل إلى خادم الملفات
                    c = u.openConnection() as HttpURLConnection
                    c.instanceFollowRedirects = true; c.connectTimeout = 15000; c.readTimeout = 30000
                    val code = c.responseCode
                    if (code in 300..399 && hops++ < 5) { u = URL(u, c.getHeaderField("Location")); continue }
                    if (code != 200) throw Exception("HTTP $code")
                    break
                }
                val total = c.contentLengthLong
                var done = 0L; var lastPct = -1
                c.inputStream.use { inp -> f.outputStream().use { out ->
                    val buf = ByteArray(64 * 1024)
                    while (true) {
                        val n = inp.read(buf); if (n < 0) break
                        out.write(buf, 0, n); done += n
                        val pct = if (total > 0) (done * 100 / total).toInt() else -1
                        if (pct != lastPct && pct % 5 == 0) { lastPct = pct; emit(JSONObject().put("state", "downloading").put("pct", pct).toString()) }
                    }
                } }
                emit(JSONObject().put("state", "installing").toString())
                installApk(f)
            } catch (e: Exception) {
                emit(JSONObject().put("state", "error").put("error", e.message ?: e.toString()).put("current", current()).toString())
            }
        }
    }

    private fun installApk(f: File) {
        val pi = act.packageManager.packageInstaller
        val params = PackageInstaller.SessionParams(PackageInstaller.SessionParams.MODE_FULL_INSTALL)
        params.setAppPackageName(act.packageName)
        val id = pi.createSession(params)
        pi.openSession(id).use { s ->
            s.openWrite(ASSET, 0, f.length()).use { out -> f.inputStream().use { it.copyTo(out) }; s.fsync(out) }
            // نتيجة التثبيت: أندرويد يطلب موافقة المستخدم (STATUS_PENDING_USER_ACTION)
            val r = object : BroadcastReceiver() {
                override fun onReceive(c: Context, i: Intent) {
                    val st = i.getIntExtra(PackageInstaller.EXTRA_STATUS, -999)
                    // النتيجة النهائية (نجاح أو فشل): لم نعد نحتاج المستقبِل
                    if (st != PackageInstaller.STATUS_PENDING_USER_ACTION) try { c.unregisterReceiver(this) } catch (_: Exception) { }
                    when (st) {
                        PackageInstaller.STATUS_PENDING_USER_ACTION -> {
                            @Suppress("DEPRECATION") val confirm = i.getParcelableExtra<Intent>(Intent.EXTRA_INTENT)
                            confirm?.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)?.let { act.startActivity(it) }
                        }
                        PackageInstaller.STATUS_SUCCESS -> emit(JSONObject().put("state", "installed").toString())
                        else -> {
                            val msg = i.getStringExtra(PackageInstaller.EXTRA_STATUS_MESSAGE) ?: "status $st"
                            val hint = if (st == PackageInstaller.STATUS_FAILURE_CONFLICT || st == PackageInstaller.STATUS_FAILURE_INCOMPATIBLE)
                                " — النسخة الجديدة موقّعة بمفتاح مختلف: احذف التطبيق ثم ثبّتها" else ""
                            emit(JSONObject().put("state", "error").put("error", msg + hint).put("current", current()).toString())
                        }
                    }
                }
            }
            val filter = IntentFilter(ACTION_DONE)
            if (Build.VERSION.SDK_INT >= 33) act.applicationContext.registerReceiver(r, filter, Context.RECEIVER_NOT_EXPORTED)
            else act.applicationContext.registerReceiver(r, filter)
            val flags = PendingIntent.FLAG_UPDATE_CURRENT or (if (Build.VERSION.SDK_INT >= 31) PendingIntent.FLAG_MUTABLE else 0)
            val done = PendingIntent.getBroadcast(act, 7, Intent(ACTION_DONE).setPackage(act.packageName), flags)
            s.commit(done.intentSender)
        }
    }

    /** مقارنة أرقام الإصدار 1.2.10 > 1.2.9 */
    private fun newer(a: String, b: String): Boolean {
        val x = a.split('.', '-').map { it.toIntOrNull() ?: 0 }
        val y = b.split('.', '-').map { it.toIntOrNull() ?: 0 }
        for (i in 0 until maxOf(x.size, y.size)) {
            val d = x.getOrElse(i) { 0 } - y.getOrElse(i) { 0 }
            if (d != 0) return d > 0
        }
        return false
    }
}
