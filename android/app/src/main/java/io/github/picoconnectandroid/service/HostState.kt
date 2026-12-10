package io.github.picoconnectandroid.service

import android.os.Handler
import android.os.Looper
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.CopyOnWriteArrayList

/** Snapshot of the service for the UI. */
data class HeadsetView(
    val name: String,
    val addr: String,
    val connected: Boolean,
    val streaming: String?,
    val pchRequested: Boolean,
    val pchActive: Boolean,
)

data class HostSnapshot(
    val running: Boolean = false,
    val port: Int = 0,
    val deviceName: String = "",
    val screenCapture: Boolean = false,
    val headsets: List<HeadsetView> = emptyList(),
)

/** Process-wide state shared between [HostService] and the activity. */
object HostState {
    private val main = Handler(Looper.getMainLooper())
    private val listeners = CopyOnWriteArrayList<() -> Unit>()
    private val logLines = ArrayDeque<String>()
    private val fmt = SimpleDateFormat("HH:mm:ss", Locale.US)

    @Volatile var snapshot = HostSnapshot()
        private set

    /** Set by the activity: the app is in front and holds pointer capture. */
    @Volatile var inputCaptured = false

    fun update(s: HostSnapshot) {
        snapshot = s
        notifyListeners()
    }

    fun log(msg: String) {
        android.util.Log.i("PicoConnect", msg)
        synchronized(logLines) {
            logLines.addLast("${fmt.format(Date())}  $msg")
            while (logLines.size > 300) logLines.removeFirst()
        }
        notifyListeners()
    }

    fun logText(): String = synchronized(logLines) { logLines.joinToString("\n") }

    fun addListener(l: () -> Unit) { listeners += l }
    fun removeListener(l: () -> Unit) { listeners -= l }

    private var pending = false
    private fun notifyListeners() {
        synchronized(this) { if (pending) return; pending = true }
        main.post {
            synchronized(this) { pending = false }
            listeners.forEach { it() }
        }
    }
}
