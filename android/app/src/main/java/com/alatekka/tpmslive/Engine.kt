package com.alatekka.tpmslive

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.ServiceConnection
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.os.IBinder
import android.os.Looper
import android.os.RemoteException
import org.json.JSONArray
import org.json.JSONObject
import java.io.ByteArrayOutputStream
import java.io.File
import java.io.RandomAccessFile
import java.nio.charset.Charset
import java.time.LocalDate
import java.util.concurrent.FutureTask
import java.util.concurrent.TimeUnit
import kotlin.math.abs

/**
 * نقل مباشر لـ tools/tpms-live/server.mjs إلى أندرويد:
 * - يشغّل rtl_433 (في عملية SdrService) ويقرأ مخرجاته: إطارات JSON، ومستوى الإشارة والضجيج، والتردد.
 * - يتابع ملف النبضات (-W) ويربط كل حزمة بإطارها؛ الحزمة الكبيرة التي لم يفكها أحد = «إشارة مجهولة».
 * - سجلات يومية، وإطارات مثبّتة (pins.json)، وإعدادات محفوظة.
 * - الواجهة (assets/index.html) تتصل به كما تتصل بالخادم: نفس الأحداث ونفس المسارات.
 * كل الحالة تُعدَّل على خيط واحد ([h]).
 */
class Engine private constructor(private val app: Context) {

    companion object {
        // كل مفككات TPMS في rtl_433 25.12 (من: rtl_433 -R help | grep TPMS)
        val TPMS_IDS = intArrayOf(59, 60, 82, 88, 89, 90, 95, 110, 123, 140, 156, 168, 180, 186, 201, 203, 208, 212, 225, 226, 241, 248, 252, 257, 275)
        val FREQS = listOf("433.92M", "434.2M", "433.8M", "315M")
        val POS = listOf("", "FL", "FR", "RL", "RR", "SP")
        const val VID = 0x0BDA
        val PIDS = setOf(0x2832, 0x2838)
        const val PULSE_MAX = 40L * 1024 * 1024     // بعده يُعاد تشغيل rtl_433 ليبدأ الملف من الصفر
        const val OUT_MAX = 20L * 1024 * 1024
        private const val ACTION_PERM = "com.alatekka.tpmslive.USB_PERMISSION"

        @Volatile private var inst: Engine? = null
        fun get(ctx: Context): Engine = inst ?: synchronized(this) { inst ?: Engine(ctx.applicationContext).also { inst = it } }
    }

    private val th = HandlerThread("engine").apply { start() }
    private val h = Handler(th.looper)
    private val usbm = app.getSystemService(Context.USB_SERVICE) as UsbManager
    private val prefs = app.getSharedPreferences("tpms", Context.MODE_PRIVATE)

    private val logDir = File(app.filesDir, "logs").apply { mkdirs() }
    private val runDir = File(app.filesDir, "run").apply { mkdirs() }
    private val outFile = File(runDir, "out.txt")
    private val pulseFile = File(runDir, "pulses.ook")
    private val pinsFile = File(app.filesDir, "pins.json")

    // ===== الإعدادات =====
    private var freq = "433.92M"
    private var scan = listOf<String>()
    private var hop = 20
    private var rate = "1000k"
    private var gain = "auto"
    private var all = false
    private var minPulses = 20

    // ===== الحالة =====
    private var running = false
    private var device = ""
    private var tuner = ""
    private var error = ""
    private var tuned = ""
    private var noise: Double? = null
    private var level: Double? = null
    private var nFrames = 0
    private var nPackets = 0
    private var nUnknown = 0
    private var usb = "none"            // none | noperm | ok

    private val recent = ArrayDeque<JSONObject>()       // آخر الإطارات لمن يفتح الواجهة لاحقاً
    private val unknowns = ArrayDeque<JSONObject>()     // آخر الإشارات المجهولة
    private var pins = JSONObject()

    @Volatile private var listener: ((String, String) -> Unit)? = null
    /** يُستدعى بعد كل تغيّر في الحالة (لتحديث الإشعار). */
    @Volatile var onStatus: ((running: Boolean, tuned: String, frames: Int, unknown: Int, usb: String) -> Unit)? = null

    private var active = false           // الخدمة تريد التشغيل
    private var conn: ServiceConnection? = null
    private var runGen = 0
    private var deadGen = 0
    private var connectedGen = 0
    private var startedAt = 0L
    private var afterStop: (() -> Unit)? = null
    private var asked = false            // طلبنا إذن USB لهذا التوصيل
    private val startR = Runnable { start() }

    init {
        loadCfg()
        pins = try { JSONObject(pinsFile.readText()) } catch (_: Exception) { JSONObject() }
    }

    // ===================================================================================
    // واجهة عامة (تُستدعى من الخدمة والواجهة)
    // ===================================================================================

    fun activate() = h.post {
        if (active) return@post
        active = true
        registerReceivers()
        h.removeCallbacks(tick); h.post(tick)
        h.removeCallbacks(tunedTick); h.post(tunedTick)
        start()
    }

    fun deactivate() = h.post {
        active = false
        h.removeCallbacks(startR)
        stopSdr(null)
        pubStatus()
    }

    /**
     * يبدأ البث للواجهة ويعيد السجل الحالي (مثل /events في server.mjs). السجل يُعاد مباشرة
     * (قد يكون كبيراً بسبب النبضات) وفي نفس الخطوة، فلا يضيع إطار ولا يتكرر.
     */
    fun subscribe(l: (String, String) -> Unit): String = onEngine {
        listener = l
        l("status", statusJson())
        l("pins", pins.toString())
        JSONObject().put("frames", JSONArray(recent.toList())).put("unknowns", JSONArray(unknowns.toList())).toString()
    }

    fun detach(l: (String, String) -> Unit) = h.post { if (listener === l) listener = null }

    /** يعيد المحاولة: بعد توصيل الدونجل أو منح الإذن أو ضغط زر USB في الواجهة. */
    fun usbChanged(askAgain: Boolean = false) = h.post {
        if (askAgain) asked = false
        if (active && conn == null) { h.removeCallbacks(startR); start() }
    }

    /** نفس مسارات HTTP في server.mjs. يعيد {"status":..,"body":".."}. */
    fun request(method: String, path: String, body: String?): String = onEngine {
        val (code, out) = try { route(method, path, body) } catch (e: Exception) { 500 to JSONObject().put("error", e.message).toString() }
        JSONObject().put("status", code).put("body", out).toString()
    }

    // ===================================================================================
    // تشغيل rtl_433
    // ===================================================================================

    private fun args(): List<String> {
        val a = mutableListOf<String>()
        val freqs = if (scan.size > 1) scan else listOf(freq)
        for (f in freqs) a += listOf("-f", f)
        if (freqs.size > 1) a += listOf("-H", hop.toString())
        // ملاحظة: -M time:unix:usec يجعل rtl_433 25.12 ينهار (على ويندوز على الأقل)
        a += listOf("-s", rate, "-F", "json", "-F", "log", "-M", "level", "-M", "protocol", "-M", "noise:1", "-W", pulseFile.name)   // نسبي: انظر tpms_jni.c
        if (gain != "auto") a += listOf("-g", gain)
        if (!all) for (id in TPMS_IDS) a += listOf("-R", id.toString())
        return a
    }

    private fun findDevice(): UsbDevice? = usbm.deviceList.values.firstOrNull { it.vendorId == VID && it.productId in PIDS }

    /**
     * للاختبار بدون دونجل (نسخة debug فقط): ملف عينات IQ في files/test/ مثل test_433.92M_1000k.cu8
     * يقرأه rtl_433 بـ -r بدل الجهاز، ثم يُعاد تلقائياً عند انتهائه. انظر android/README.md.
     */
    private fun testInput(): File? =
        if ((app.applicationInfo.flags and android.content.pm.ApplicationInfo.FLAG_DEBUGGABLE) == 0) null
        else File(app.filesDir, "test").listFiles()?.firstOrNull { it.name.endsWith(".cu8") }

    private fun start() {
        if (!active || conn != null) return
        val test = testInput()
        val dev = if (test != null) null else findDevice()
        if (test != null) {
            device = "ملف اختبار · test file: ${test.name}"
        } else if (dev == null) {
            usb = "none"; device = ""; tuner = ""; asked = false
            error = "وصّل دونجل RTL-SDR عبر USB OTG · Plug in the RTL-SDR dongle"
            pubStatus(); return
        } else if (!usbm.hasPermission(dev)) {
            usb = "noperm"
            error = "اسمح للتطبيق باستخدام الدونجل · Allow USB access"
            pubStatus()
            if (!asked) { asked = true; askPermission(dev) }
            return
        }
        usb = "ok"; error = ""; startedAt = System.currentTimeMillis()
        runDir.mkdirs(); pulseFile.delete()
        // مخرجات التشغيل السابق تبقى في out.prev.txt لتشخيص سبب توقفه
        File(runDir, "out.prev.txt").let { it.delete(); outFile.renameTo(it) }
        outTail.reset(); pulseTail.reset(); pkt = null
        val gen = ++runGen
        val a = args() + (if (test != null) listOf("-r", test.path) else emptyList())
        val intent = Intent(app, SdrService::class.java)
            .putExtra(SdrService.EXTRA_ARGS, a.toTypedArray())
            .putExtra(SdrService.EXTRA_OUT, outFile.path)
        if (dev != null) intent.putExtra(UsbManager.EXTRA_DEVICE, dev)
        val c = object : ServiceConnection {
            override fun onServiceConnected(name: ComponentName?, b: IBinder?) {
                h.post {
                    if (gen != runGen) return@post
                    connectedGen = gen
                    try { b?.linkToDeath({ h.post { onDeath(gen) } }, 0) } catch (_: RemoteException) { onDeath(gen) }
                }
            }
            override fun onServiceDisconnected(name: ComponentName?) { h.post { onDeath(gen) } }
        }
        conn = c
        if (!app.bindService(intent, c, Context.BIND_AUTO_CREATE or Context.BIND_IMPORTANT)) {
            conn = null; error = "تعذّر تشغيل rtl_433"; pubStatus(); return
        }
        running = true
        pubStatus()
        // بعض أنظمة الشركات (مثل تابلت Spreadtrum/MTK بأندرويد 12) قد تترك تشغيل عملية :sdr معلّقاً
        // إلى الأبد إن طُلب والشاشة تنطفئ. إن لم تتصل خلال 10 ثوانٍ: نلغي ونحاول من جديد.
        h.postDelayed({
            if (conn === c && runGen == gen && connectedGen != gen) {
                broadcast("log", "\"لم تبدأ عملية rtl_433 — إعادة المحاولة · sdr process did not start, retrying\"")
                try { app.unbindService(c) } catch (_: Exception) { }
                deadGen = gen; runGen++; conn = null; running = false; pubStatus()
                h.removeCallbacks(startR); h.postDelayed(startR, 1000)
            }
        }, 10_000)
    }

    /** انتهت عملية rtl_433 (انتهى، انهار، أو أوقفناه). */
    private fun onDeath(gen: Int) {
        if (gen != runGen || deadGen == gen) return
        deadGen = gen
        outTail.poll(); pulseTail.poll()        // آخر الأسطر قبل الموت
        try {   // لسجل النظام (adb logcat -s TPMS): آخر ما كتبه rtl_433 غير JSON
            outFile.readLines().filter { !it.startsWith("{") }.takeLast(12).forEach { android.util.Log.i("TPMS", it) }
        } catch (_: Exception) { }
        conn?.let { try { app.unbindService(it) } catch (_: Exception) { } }
        conn = null; running = false
        pubStatus()
        val then = afterStop; afterStop = null
        if (then != null) { then(); return }
        if (!active) return
        val quick = System.currentTimeMillis() - startedAt < 5000      // أبطأ إذا كان ينهار فور بدئه
        broadcast("log", "\"rtl_433 توقف — إعادة التشغيل\"")
        h.removeCallbacks(startR)
        h.postDelayed(startR, if (quick) 3000 else 500)
    }

    private fun stopSdr(then: (() -> Unit)?) {
        val c = conn ?: run { then?.invoke(); return }
        afterStop = then
        try { app.unbindService(c) } catch (_: Exception) { }      // SdrService ينهي عمليته عند فك الارتباط
        val gen = runGen
        h.postDelayed({
            if (conn === c && runGen == gen) {    // لم نرَ موت العملية: نكمل على أي حال
                deadGen = gen; runGen++; conn = null; running = false; pubStatus()
                afterStop?.let { afterStop = null; it() }
            }
        }, 3000)
    }

    private fun restart() {
        h.removeCallbacks(startR)
        if (conn == null) { start(); return }
        stopSdr { h.postDelayed(startR, 800) }
    }

    // ===================================================================================
    // USB
    // ===================================================================================

    private fun askPermission(dev: UsbDevice) {
        val flags = PendingIntent.FLAG_UPDATE_CURRENT or (if (Build.VERSION.SDK_INT >= 31) PendingIntent.FLAG_MUTABLE else 0)
        val pi = PendingIntent.getBroadcast(app, 0, Intent(ACTION_PERM).setPackage(app.packageName), flags)
        usbm.requestPermission(dev, pi)
    }

    private var receivers = false
    private fun registerReceivers() {
        if (receivers) return
        receivers = true
        val usbR = object : BroadcastReceiver() {
            override fun onReceive(c: Context, i: Intent) {
                when (i.action) {
                    UsbManager.ACTION_USB_DEVICE_ATTACHED -> usbChanged(askAgain = true)
                    UsbManager.ACTION_USB_DEVICE_DETACHED -> h.post {
                        if (findDevice() != null) return@post
                        asked = false
                        broadcast("log", "\"فُصل الدونجل · Dongle unplugged\"")
                        if (conn != null) stopSdr(null) else start()
                    }
                }
            }
        }
        val permR = object : BroadcastReceiver() {
            override fun onReceive(c: Context, i: Intent) {
                val ok = i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                h.post {
                    if (!ok) { error = "رُفض إذن USB — اضغط «USB» للمحاولة مجدداً · USB permission denied"; pubStatus() }
                    else if (active && conn == null) start()
                }
            }
        }
        val f = IntentFilter().apply { addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED); addAction(UsbManager.ACTION_USB_DEVICE_DETACHED) }
        if (Build.VERSION.SDK_INT >= 33) {
            app.registerReceiver(usbR, f, Context.RECEIVER_EXPORTED)
            app.registerReceiver(permR, IntentFilter(ACTION_PERM), Context.RECEIVER_NOT_EXPORTED)
        } else {
            app.registerReceiver(usbR, f)
            app.registerReceiver(permR, IntentFilter(ACTION_PERM))
        }
    }

    // ===================================================================================
    // مخرجات rtl_433
    // ===================================================================================

    private fun onFrame(j: JSONObject) {
        val now = System.currentTimeMillis()
        j.put("_rx", now)
        nFrames++
        val pk = matchPacket(j)
        if (pk != null) { j.put("_pk", pk.n); pk.decoded = true; j.put("_pulses", pulsesOf(pk)) }
        recent.addLast(j); if (recent.size > 1000) recent.removeFirst()
        log(day() + ".jsonl", j)
        broadcast("frame", j.toString())
        notifyStatus()
    }

    private val ansi = Regex("\u001b\\[[0-9;]*m")
    private val reLevel = Regex("Current (?:signal|noise) level (-?[\\d.]+) dB, estimated noise (-?[\\d.]+) dB")
    private val reTuned = Regex("Tuned to ([\\d.]+)\\s*MHz", RegexOption.IGNORE_CASE)
    private val reDevice = Regex("Using device \\d+: (.+)$")
    private val reTuner = Regex("Found (.+) tuner")
    private val reError = Regex("ERROR|failed|No supported devices", RegexOption.IGNORE_CASE)

    private fun onLine(raw: String) {
        val line = raw.replace(ansi, "").trim()
        if (line.isEmpty()) return
        if (line.startsWith("{")) { try { onFrame(JSONObject(line)) } catch (_: Exception) { }; return }
        // رسائل نصية من -F log: مستوى الإشارة والضجيج كل ثانية، والتردد، والجهاز، والأخطاء
        reLevel.find(line)?.let { m ->
            level = m.groupValues[1].toDoubleOrNull(); noise = m.groupValues[2].toDoubleOrNull()
            broadcast("level", JSONObject().put("t", System.currentTimeMillis()).put("level", level).put("noise", noise).toString())
            return
        }
        reTuned.find(line)?.let { tuned = it.groupValues[1]; pubStatus(); broadcast("log", JSONObject.quote(line)); return }
        reDevice.find(line)?.let { device = it.groupValues[1]; pubStatus(); return }
        reTuner.find(line)?.let { tuner = it.groupValues[1]; return }
        if (reError.containsMatchIn(line)) { error = line; pubStatus() }
        broadcast("log", JSONObject.quote(line))
    }

    // ===== نبضات الحزم (ملف ook يكتبه rtl_433) =====
    // كل حزمة: ;received <وقت> ثم ;fsk|;ook N pulses ثم ;freq1 ;freq2 ;rssi ;snr ;noise ثم أزواج "نبضة فجوة" بالميكروثانية ثم ;end
    private class Packet(val received: String) {
        var mod: String? = null
        var count = 0
        var freq1: Double? = null
        var freq2: Double? = null
        var rssi: Double? = null
        var snr: Double? = null
        var noise: Double? = null
        val d = ArrayList<Int>()
        var n = 0
        var t = 0L
        var decoded = false
    }

    private var pkt: Packet? = null
    private var pktN = 0
    private val packets = ArrayDeque<Packet>()          // آخر الحزم الكبيرة (للربط مع الإطارات)
    private val reMod = Regex("^;(fsk|ook) (\\d+) pulses")
    private val reMeta = Regex("^;(freq1|freq2|rssi|snr|noise) (-?[\\d.]+)")
    private val ws = Regex("\\s+")

    private fun pulseLine(l: String) {
        if (l.isEmpty()) return
        if (l.startsWith(";received")) { pkt = Packet(l.substring(9).trim()); return }
        val p = pkt ?: return
        reMod.find(l)?.let { p.mod = it.groupValues[1].uppercase(); p.count = it.groupValues[2].toInt(); return }
        reMeta.find(l)?.let { m ->
            val v = m.groupValues[2].toDoubleOrNull()
            when (m.groupValues[1]) { "freq1" -> p.freq1 = v; "freq2" -> p.freq2 = v; "rssi" -> p.rssi = v; "snr" -> p.snr = v; "noise" -> p.noise = v }
            return
        }
        if (l == ";end") { onPacket(p); pkt = null; return }
        if (l[0] == ';') return
        val parts = l.split(ws)
        val pv = parts[0].toDoubleOrNull() ?: return
        if (p.d.size < 4000) { p.d.add(pv.toInt()); p.d.add(parts.getOrNull(1)?.toDoubleOrNull()?.toInt() ?: 0) }
    }

    private fun onPacket(p: Packet) {
        nPackets++
        if (p.count < minPulses) return                       // نبضات ضجيج قصيرة
        // ضجيج الموالف: نبضات كثيرة لكن قصيرة جداً (وسيط المدد أقل من 20 µs)
        val ds = p.d.filter { it > 0 }.sorted()
        if (ds.isEmpty() || ds[ds.size / 2] < 20) return
        p.n = ++pktN; p.t = System.currentTimeMillis(); p.decoded = false
        p.freq1 = p.freq1?.let { it / 1e6 }
        p.freq2 = p.freq2?.let { it / 1e6 }
        // إطار مفكوك وصل قبل أن تُكتب الحزمة في الملف
        for (f in recent.toList().takeLast(20)) if (!f.has("_pk") && near(f, p)) {
            f.put("_pk", p.n); val pu = pulsesOf(p); f.put("_pulses", pu); p.decoded = true
            broadcast("link", JSONObject().put("rx", f.optLong("_rx")).put("model", f.opt("model")).put("id", f.opt("id")).put("pk", p.n).put("pulses", pu).toString())
        }
        packets.addLast(p); if (packets.size > 300) packets.removeFirst()
        // ننتظر قليلاً: إن لم يفكها أي مفكك فهي مجهولة
        h.postDelayed({
            if (p.decoded) return@postDelayed
            nUnknown++
            val u = JSONObject().put("n", p.n).put("t", p.t).put("received", p.received).put("mod", p.mod).put("count", p.count)
                .put("freq1", p.freq1).put("freq2", p.freq2).put("rssi", p.rssi).put("snr", p.snr).put("noise", p.noise).put("d", JSONArray(p.d))
            unknowns.addLast(u); if (unknowns.size > 200) unknowns.removeFirst()
            log("unknown-" + day() + ".jsonl", u)
            broadcast("unknown", u.toString())
            notifyStatus()
        }, 2500)
    }

    private fun pulsesOf(p: Packet) = JSONObject().put("mod", p.mod).put("count", p.count).put("d", JSONArray(p.d))

    // الإطار والحزمة نفس الإشارة: نفس التردد تقريباً وخلال ثوانٍ
    private fun near(f: JSONObject, p: Packet): Boolean {
        if (abs(f.optLong("_rx", 0) - p.t) > 4000) return false
        val ff = f.optDouble("freq1", Double.NaN)
        val pf = p.freq1 ?: return true
        if (ff.isNaN()) return true
        return abs(ff - pf) < 0.003
    }

    private fun matchPacket(f: JSONObject): Packet? {
        for (p in packets.reversed()) if (!p.decoded && near(f, p)) return p
        for (p in packets.reversed()) if (near(f, p)) return p      // نفس الحزمة فكها مفككان
        return null
    }

    /** يتابع ملفاً يكتبه rtl_433 ويقرأ ما أُضيف إليه سطراً سطراً. */
    private inner class Tail(val f: File, val cs: Charset, val onLine: (String) -> Unit) {
        var pos = 0L
        val buf = ByteArrayOutputStream()
        fun reset() { pos = 0; buf.reset() }
        fun poll() {
            if (!f.exists()) return
            val size = f.length()
            if (size < pos) reset()                    // ملف جديد
            if (size == pos) return
            val len = minOf(size - pos, 4L * 1024 * 1024).toInt()
            val b = ByteArray(len)
            try { RandomAccessFile(f, "r").use { it.seek(pos); it.readFully(b) } } catch (_: Exception) { return }
            pos += len
            for (x in b) {
                if (x == '\n'.code.toByte()) { onLine(String(buf.toByteArray(), cs).trim()); buf.reset() } else buf.write(x.toInt())
            }
        }
    }

    private val outTail = Tail(outFile, Charsets.UTF_8) { onLine(it) }
    private val pulseTail = Tail(pulseFile, Charsets.ISO_8859_1) { pulseLine(it) }

    private val tick = object : Runnable {
        override fun run() {
            outTail.poll()
            pulseTail.poll()
            if (conn != null && (pulseFile.length() > PULSE_MAX || outFile.length() > OUT_MAX)) {
                broadcast("log", "\"ملف النبضات كبر — إعادة تشغيل rtl_433\""); restart()
            }
            if (active) h.postDelayed(this, 300)
        }
    }

    // التردد الحالي: rtl_433 لا يطبع عند التنقل، فنحسبه من جدول المسح (يبدأ بأول تردد عند التشغيل)
    private val tunedTick = object : Runnable {
        override fun run() {
            if (running) {
                val freqs = if (scan.size > 1) scan else listOf(freq)
                val f = freqs[(((System.currentTimeMillis() - startedAt) / 1000 / hop) % freqs.size).toInt()].removeSuffix("M")
                if (f != tuned) { tuned = f; pubStatus() }
            }
            if (active) h.postDelayed(this, 1000)
        }
    }

    // ===================================================================================
    // الحالة والبث
    // ===================================================================================

    private fun broadcast(type: String, data: String) { listener?.invoke(type, data) }

    private fun cfgJson() = JSONObject().put("freq", freq).put("scan", JSONArray(scan)).put("hop", hop).put("rate", rate)
        .put("gain", gain).put("all", all).put("minPulses", minPulses)

    private fun statusJson(): String = JSONObject()
        .put("running", running).put("device", device).put("tuner", tuner).put("error", error).put("tuned", tuned)
        .put("noise", noise ?: JSONObject.NULL).put("level", level ?: JSONObject.NULL)
        .put("frames", nFrames).put("packets", nPackets).put("unknown", nUnknown).put("serial", JSONObject.NULL)
        .put("usb", usb).put("active", active).put("cfg", cfgJson()).toString()

    private fun pubStatus() { broadcast("status", statusJson()); notifyStatus() }
    private fun notifyStatus() { onStatus?.invoke(running, tuned, nFrames, nUnknown, usb) }

    private fun day() = LocalDate.now().toString()     // YYYY-MM-DD بالتوقيت المحلي
    private fun log(name: String, o: JSONObject) { try { File(logDir, name).appendText(o.toString() + "\n") } catch (_: Exception) { } }

    // ===================================================================================
    // المسارات (كما في server.mjs)
    // ===================================================================================

    private val reLog = Regex("^(?:(unknown|esp)-)?(\\d{4}-\\d{2}-\\d{2})\\.jsonl$")

    private fun route(method: String, path: String, body: String?): Pair<Int, String> {
        val b = if (method == "POST") (try { JSONObject(body ?: "{}") } catch (_: Exception) { return 400 to "{\"error\":\"bad json\"}" }) else null
        when {
            path == "/config" && b != null -> {
                b.optString("freq").takeIf { it in FREQS }?.let { freq = it }
                b.optJSONArray("scan")?.let { a -> scan = (0 until a.length()).map { a.optString(it) }.filter { it in FREQS }.take(4) }
                b.optInt("hop", -1).takeIf { it in 5..600 }?.let { hop = it }
                b.optString("rate").takeIf { it in listOf("250k", "1000k", "1024k") }?.let { rate = it }
                val g = b.opt("gain")?.toString()
                if (g == "auto" || (g != null && Regex("^\\d{1,2}(\\.\\d)?$").matches(g) && g.toDouble() <= 50)) gain = g!!
                if (b.opt("all") is Boolean) all = b.getBoolean("all")
                b.optInt("minPulses", -1).takeIf { it in 8..500 }?.let { minPulses = it }
                saveCfg()
                restart()
                return 200 to cfgJson().toString()
            }
            path == "/pins" && b != null -> {
                val model = b.optString("model").take(60); val id = b.opt("id")?.toString()?.take(40) ?: ""
                if (model.isEmpty() || id.isEmpty()) return 400 to "{\"error\":\"model and id required\"}"
                val k = "$model/$id"
                if (b.optBoolean("remove")) pins.remove(k)
                else {
                    val old = pins.optJSONObject(k)
                    val pos = b.optString("pos").takeIf { b.has("pos") && it in POS } ?: old?.optString("pos") ?: ""
                    pins.put(k, JSONObject().put("model", model).put("id", id)
                        .put("name", (if (b.has("name")) b.optString("name") else old?.optString("name") ?: "").take(40))
                        .put("pos", pos).put("added", old?.optLong("added") ?: System.currentTimeMillis()))
                }
                try { pinsFile.writeText(pins.toString(1)) } catch (_: Exception) { }
                broadcast("pins", pins.toString())
                return 200 to pins.toString()
            }
            path == "/logs" -> return 200 to listLogs().toString()
            path.startsWith("/logs/") -> {
                val name = path.removePrefix("/logs/")
                val f = File(logDir, name)
                if (!reLog.matches(name) || !f.exists()) return 404 to ""
                return 200 to f.readText()
            }
            path == "/ports" -> return 200 to "[]"         // مقارنة ESP32 غير متاحة على أندرويد
            path == "/serial" -> return 200 to "null"
        }
        return 404 to ""
    }

    private fun listLogs(): JSONArray {
        val days = sortedMapOf<String, JSONObject>(reverseOrder())
        for (f in logDir.listFiles().orEmpty()) {
            val m = reLog.matchEntire(f.name) ?: continue
            val d = days.getOrPut(m.groupValues[2]) { JSONObject().put("day", m.groupValues[2]).put("frames", 0).put("unknown", 0).put("esp", 0) }
            val n = try { f.readBytes().count { it == '\n'.code.toByte() } } catch (_: Exception) { 0 }
            d.put(m.groupValues[1].ifEmpty { "frames" }, n)
        }
        return JSONArray(days.values.toList())
    }

    private fun loadCfg() {
        try {
            val c = JSONObject(prefs.getString("cfg", null) ?: return)
            c.optString("freq").takeIf { it in FREQS }?.let { freq = it }
            c.optJSONArray("scan")?.let { a -> scan = (0 until a.length()).map { a.optString(it) }.filter { it in FREQS } }
            hop = c.optInt("hop", hop); rate = c.optString("rate", rate); gain = c.optString("gain", gain)
            all = c.optBoolean("all", all); minPulses = c.optInt("minPulses", minPulses)
        } catch (_: Exception) { }
    }

    private fun saveCfg() = prefs.edit().putString("cfg", cfgJson().toString()).apply()

    private fun <T> onEngine(block: () -> T): T {
        if (Looper.myLooper() == th.looper) return block()
        val t = FutureTask(block)
        h.post(t)
        return t.get(15, TimeUnit.SECONDS)
    }
}
