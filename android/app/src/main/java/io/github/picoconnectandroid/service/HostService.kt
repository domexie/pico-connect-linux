package io.github.picoconnectandroid.service

import android.app.Activity
import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.PackageManager
import android.content.pm.ServiceInfo
import android.hardware.display.DisplayManager
import android.media.projection.MediaProjection
import android.media.projection.MediaProjectionManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.os.IBinder
import android.util.DisplayMetrics
import android.view.Display
import io.github.picoconnectandroid.R
import io.github.picoconnectandroid.media.AudioStreamer
import io.github.picoconnectandroid.media.EncoderSettings
import io.github.picoconnectandroid.media.ScreenStreamer
import io.github.picoconnectandroid.net.Discovery
import io.github.picoconnectandroid.net.PeerConnection
import io.github.picoconnectandroid.session.HostConfig
import io.github.picoconnectandroid.session.PeerSession
import io.github.picoconnectandroid.session.SessionHost
import io.github.picoconnectandroid.session.SessionScheduler
import io.github.picoconnectandroid.ui.MainActivity
import pico.proto.connect.DisplayInfo
import pico.proto.connect.DisplayType
import pico.proto.connect.InputDeviceEvent
import pico.proto.connect.Resolution
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.SocketException
import java.util.concurrent.CopyOnWriteArrayList

/**
 * Foreground service that acts as the "PC" for PICO Connect: it advertises the phone on the LAN,
 * accepts / dials headsets, mirrors the screen when a headset asks for it, and forwards the
 * captured keyboard & mouse to the headset.
 */
class HostService : Service(), SessionHost {

    override lateinit var config: HostConfig
        private set

    private val sessionThread = HandlerThread("pico-session").apply { start() }
    private val handler = Handler(sessionThread.looper)
    private val scheduler = object : SessionScheduler {
        override fun post(r: Runnable) { handler.post(r) }
        override fun postDelayed(r: Runnable, delayMs: Long) { handler.postDelayed(r, delayMs) }
    }
    private val sessions = CopyOnWriteArrayList<PeerSession>()
    private val dialing = HashSet<String>()

    private var server: ServerSocket? = null
    private var discovery: Discovery? = null
    private var projection: MediaProjection? = null
    private var screen: ScreenStreamer? = null
    private var audio: AudioStreamer? = null
    private var videoOwner: PeerSession? = null
    private var audioOwner: PeerSession? = null
    private var started = false

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent?.action == ACTION_STOP) {
            stopSelf()
            return START_NOT_STICKY
        }
        if (started) return START_NOT_STICKY
        started = true
        config = HostConfig.load(this)

        val resultCode = intent?.getIntExtra(EXTRA_RESULT_CODE, Activity.RESULT_CANCELED) ?: Activity.RESULT_CANCELED
        @Suppress("DEPRECATION")
        val data: Intent? = intent?.getParcelableExtra(EXTRA_RESULT_DATA)
        val withProjection = resultCode == Activity.RESULT_OK && data != null

        var type = ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE
        if (withProjection) type = type or ServiceInfo.FOREGROUND_SERVICE_TYPE_MEDIA_PROJECTION
        startForeground(NOTIFICATION_ID, buildNotification(), type)

        if (withProjection) {
            val mpm = getSystemService(MediaProjectionManager::class.java)
            projection = mpm.getMediaProjection(resultCode, data!!)?.also { mp ->
                mp.registerCallback(object : MediaProjection.Callback() {
                    override fun onStop() {
                        handler.post {
                            log("Screen capture ended by the system")
                            videoOwner = null; audioOwner = null
                            screen?.release(); screen = null
                            audio?.stop(); audio = null
                            projection = null
                            publish()
                        }
                    }
                }, handler)
                screen = ScreenStreamer(mp, screenMetrics().densityDpi, ::log)
                if (config.audio && checkSelfPermission(android.Manifest.permission.RECORD_AUDIO) == PackageManager.PERMISSION_GRANTED) {
                    audio = AudioStreamer(mp, ::log)
                } else if (config.audio) {
                    log("Microphone permission missing: phone audio will not be streamed")
                }
            }
        } else {
            log("Screen capture not granted: keyboard & mouse sharing only")
        }

        startServer()
        startDiscovery()
        instance = this
        log("Service started as \"${config.deviceName}\"")
        publish()
        return START_NOT_STICKY
    }

    override fun onDestroy() {
        instance = null
        HostState.log("Service stopped")
        discovery?.stop()
        try { server?.close() } catch (_: Exception) {}
        sessions.forEach { it.close() }
        sessions.clear()
        handler.post {
            screen?.release(); screen = null
            audio?.stop(); audio = null
            projection?.stop(); projection = null
        }
        sessionThread.quitSafely()
        HostState.update(HostSnapshot())
        super.onDestroy()
    }

    // ---------------------------------------------------------------- networking

    private fun startServer() {
        val ss = try {
            ServerSocket().apply { reuseAddress = true; bind(InetSocketAddress(config.tcpPort)) }
        } catch (e: Exception) {
            log("Port ${config.tcpPort} busy (${e.message}), using a random port")
            ServerSocket(0)
        }
        server = ss
        config = config.copy(tcpPort = ss.localPort)
        Thread({
            while (!ss.isClosed) {
                try {
                    val s = ss.accept()
                    val conn = PeerConnection.accepted(s)
                    log("Headset connected to us: ${conn.peerAddr}")
                    addSession(conn, dialed = false)
                } catch (e: SocketException) {
                    break
                } catch (e: Exception) {
                    log("Accept failed: ${e.message}")
                }
            }
        }, "pico-accept").start()
        log("Listening on TCP ${ss.localPort}")
    }

    private fun startDiscovery() {
        discovery = Discovery(this, config.serviceId, config.tcpPort, { id, addr, method ->
            dial(id, addr, method)
        }, ::log).also { it.start() }
    }

    private fun dial(serviceId: String, addr: InetSocketAddress, method: String) {
        val ip = addr.address.hostAddress ?: return
        synchronized(dialing) {
            if (ip in dialing) return
            if (sessions.any { it.peerAddr.substringBeforeLast(':') == ip }) return
            dialing += ip
        }
        Thread({
            try {
                val conn = PeerConnection.dial(addr)
                log("Found headset $serviceId at $addr via $method")
                addSession(conn, dialed = true)
            } catch (e: Exception) {
                Thread.sleep(3000)
            } finally {
                synchronized(dialing) { dialing -= ip }
            }
        }, "pico-dial").start()
    }

    private fun addSession(conn: PeerConnection, dialed: Boolean) {
        val s = PeerSession(conn, this, scheduler, dialed)
        sessions += s
        s.start()
        publish()
    }

    // ---------------------------------------------------------------- SessionHost

    override fun log(msg: String) = HostState.log(msg)

    override fun stateChanged() {
        sessions.removeAll { it.isClosed }
        publish()
    }

    private fun publish() {
        val list = sessions.filter { it.peerConnected || it.appConnected }.map {
            HeadsetView(
                name = it.hmdName(),
                addr = it.peerAddr,
                connected = it.appConnected,
                streaming = it.streaming?.let { s -> "${s.width}x${s.height}@${s.fps} ${s.codec}" },
                pchRequested = it.pchRequested,
                pchActive = it.pchActive,
            )
        }
        HostState.update(HostSnapshot(
            running = true,
            port = config.tcpPort,
            deviceName = config.deviceName,
            screenCapture = screen != null,
            headsets = list,
        ))
    }

    private fun screenMetrics(): DisplayMetrics {
        val d = getSystemService(DisplayManager::class.java).getDisplay(Display.DEFAULT_DISPLAY)
        val m = DisplayMetrics()
        @Suppress("DEPRECATION")
        d.getRealMetrics(m)
        return m
    }

    override fun displayInfo(): DisplayInfo {
        val m = screenMetrics()
        val d = getSystemService(DisplayManager::class.java).getDisplay(Display.DEFAULT_DISPLAY)
        val hz = d.refreshRate.toInt().coerceAtLeast(30).coerceAtMost(config.fps.coerceAtLeast(15))
        val res = Resolution.newBuilder().setWidth(m.widthPixels.toFloat()).setHeight(m.heightPixels.toFloat()).setScale(1.0).build()
        return DisplayInfo.newBuilder()
            .setDisplayId("1")
            .setDisplayType(DisplayType.kDisplayTypePhysical)
            .setDisplayName(config.deviceName)
            .setRefreshRateKhz(hz * 1000)
            .setMainDisplay(true)
            .setConnected(true)
            .setCapturable(screen != null)
            .setOriginX(0f).setOriginY(0f)
            .setCurrentResolution(res)
            .addResolutionList(res)
            .setRotationClockwiseDegree(0)
            .build()
    }

    override fun canStream(): Boolean = screen != null

    override fun planVideo(width: Int, height: Int, fps: Int, bitrateKbps: Int): EncoderSettings {
        val s = screen ?: throw IllegalStateException("screen capture not granted")
        return s.plan(EncoderSettings(width, height, fps, bitrateKbps, config.codec))
    }

    override fun startVideo(owner: PeerSession, settings: EncoderSettings, onFrame: (ByteArray, Boolean) -> Unit): EncoderSettings {
        val s = screen ?: throw IllegalStateException("screen capture not granted")
        videoOwner = owner
        return s.start(settings) { au, key, _ -> onFrame(au, key) }
    }

    override fun stopVideo(owner: PeerSession) {
        if (videoOwner === owner) {
            screen?.stop()
            videoOwner = null
        }
    }

    override fun requestKeyframe(owner: PeerSession) {
        if (videoOwner === owner) screen?.requestKeyframe()
    }

    override fun startAudio(owner: PeerSession, onChunk: (ByteArray) -> Unit) {
        val a = audio ?: return
        a.stop()
        audioOwner = owner
        a.start(onChunk)
    }

    override fun stopAudio(owner: PeerSession) {
        if (audioOwner === owner) {
            audio?.stop()
            audioOwner = null
        }
    }

    override fun inputCaptured(): Boolean = HostState.inputCaptured

    // ---------------------------------------------------------------- input from the activity

    fun onCaptureChanged() {
        handler.post { sessions.forEach { it.syncPch() } }
    }

    fun sendInput(ev: InputDeviceEvent) {
        handler.post { sessions.forEach { if (it.appConnected) it.sendInput(ev) } }
    }

    // ---------------------------------------------------------------- notification

    private fun buildNotification(): Notification {
        val nm = getSystemService(NotificationManager::class.java)
        nm.createNotificationChannel(NotificationChannel(CHANNEL, getString(R.string.notif_channel), NotificationManager.IMPORTANCE_LOW))
        val open = PendingIntent.getActivity(this, 0, Intent(this, MainActivity::class.java), PendingIntent.FLAG_IMMUTABLE)
        val stop = PendingIntent.getService(this, 1, Intent(this, HostService::class.java).setAction(ACTION_STOP), PendingIntent.FLAG_IMMUTABLE)
        return Notification.Builder(this, CHANNEL)
            .setSmallIcon(R.drawable.ic_stat)
            .setContentTitle(getString(R.string.app_name))
            .setContentText(getString(R.string.notif_text))
            .setContentIntent(open)
            .addAction(Notification.Action.Builder(null, getString(R.string.stop), stop).build())
            .setOngoing(true)
            .build()
    }

    companion object {
        const val EXTRA_RESULT_CODE = "result_code"
        const val EXTRA_RESULT_DATA = "result_data"
        const val ACTION_STOP = "io.github.picoconnectandroid.STOP"
        private const val CHANNEL = "host"
        private const val NOTIFICATION_ID = 1

        @Volatile var instance: HostService? = null
            private set

        fun start(ctx: Context, resultCode: Int, data: Intent?) {
            val i = Intent(ctx, HostService::class.java)
                .putExtra(EXTRA_RESULT_CODE, resultCode)
                .putExtra(EXTRA_RESULT_DATA, data)
            ctx.startForegroundService(i)
        }

        fun stop(ctx: Context) {
            ctx.startService(Intent(ctx, HostService::class.java).setAction(ACTION_STOP))
        }
    }
}
