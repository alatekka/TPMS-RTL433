package com.alatekka.tpmslive

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.os.Build
import android.os.IBinder
import android.os.PowerManager

/**
 * خدمة في المقدمة تُبقي [Engine] يعمل والشاشة مغلقة أو التطبيق في الخلفية:
 * الاستقبال والسجلات اليومية تستمر حتى يضغط المستخدم «إيقاف» في الإشعار.
 */
class TpmsService : Service() {
    private var wake: PowerManager.WakeLock? = null
    private var lastText = ""

    override fun onCreate() {
        super.onCreate()
        val nm = getSystemService(NotificationManager::class.java)
        nm.createNotificationChannel(NotificationChannel(CHANNEL, getString(R.string.channel), NotificationManager.IMPORTANCE_LOW))
        val n = build(getString(R.string.waiting_usb))
        if (Build.VERSION.SDK_INT >= 29) startForeground(ID, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE)
        else startForeground(ID, n)
        wake = (getSystemService(Context.POWER_SERVICE) as PowerManager)
            .newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "tpmslive:rx").apply { setReferenceCounted(false); acquire() }

        val engine = Engine.get(this)
        engine.onStatus = { running, tuned, frames, unknown, usb ->
            val text = when {
                running -> getString(R.string.listening, tuned.ifEmpty { "…" }) + " · " + getString(R.string.counts, frames, unknown)
                usb == "none" -> getString(R.string.waiting_usb)
                else -> getString(R.string.stopped)
            }
            if (text != lastText) { lastText = text; nm.notify(ID, build(text)) }
        }
        engine.activate()
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent?.action == ACTION_STOP) {
            stopForeground(STOP_FOREGROUND_REMOVE)
            stopSelf()
        }
        return START_NOT_STICKY
    }

    override fun onDestroy() {
        Engine.get(this).let { it.onStatus = null; it.deactivate() }
        wake?.release()
        super.onDestroy()
    }

    override fun onBind(intent: Intent?): IBinder? = null

    private fun build(text: String): Notification {
        val open = PendingIntent.getActivity(this, 0, Intent(this, MainActivity::class.java), PendingIntent.FLAG_IMMUTABLE)
        val stop = PendingIntent.getService(this, 1, Intent(this, TpmsService::class.java).setAction(ACTION_STOP), PendingIntent.FLAG_IMMUTABLE)
        return Notification.Builder(this, CHANNEL)
            .setSmallIcon(R.drawable.ic_tire)
            .setContentTitle(getString(R.string.app_name))
            .setContentText(text)
            .setSubText("alatekka.com")
            .setContentIntent(open)
            .setOngoing(true)
            .setOnlyAlertOnce(true)
            .addAction(Notification.Action.Builder(null, getString(R.string.stop), stop).build())
            .build()
    }

    companion object {
        private const val CHANNEL = "rx"
        private const val ID = 1
        const val ACTION_STOP = "stop"

        fun start(ctx: Context) {
            ctx.startForegroundService(Intent(ctx, TpmsService::class.java))
        }
    }
}
