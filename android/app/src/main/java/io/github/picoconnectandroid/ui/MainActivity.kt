package io.github.picoconnectandroid.ui

import android.Manifest
import android.content.pm.PackageManager
import android.media.projection.MediaProjectionConfig
import android.media.projection.MediaProjectionManager
import android.os.Build
import android.os.Bundle
import android.view.KeyEvent
import android.view.MotionEvent
import android.widget.Button
import android.widget.CheckBox
import android.widget.EditText
import android.widget.RadioButton
import android.widget.TextView
import android.widget.Toast
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import io.github.picoconnectandroid.R
import io.github.picoconnectandroid.input.InputTranslator
import io.github.picoconnectandroid.input.PchInputSink
import io.github.picoconnectandroid.media.ScreenStreamer
import io.github.picoconnectandroid.media.VideoCodec
import io.github.picoconnectandroid.service.HostService
import io.github.picoconnectandroid.service.HostState
import io.github.picoconnectandroid.session.HostConfig
import io.github.picoconnectandroid.session.PeerSession

/**
 * Main screen. While the app is in front and a headset is connected, the mouse is captured
 * (`View.requestPointerCapture`) and every key goes through [dispatchKeyEvent], so both control
 * the headset instead of the phone. Ctrl+Alt+Esc hands them back; clicking the capture area or
 * returning to the app takes them again.
 */
class MainActivity : AppCompatActivity() {

    private lateinit var status: TextView
    private lateinit var headsets: TextView
    private lateinit var logView: TextView
    private lateinit var captureArea: TextView
    private lateinit var startStop: Button
    private lateinit var name: EditText
    private lateinit var h265: RadioButton
    private lateinit var h264: RadioButton
    private lateinit var fps: EditText
    private lateinit var bitrate: EditText
    private lateinit var audio: CheckBox
    private lateinit var sensitivity: EditText
    private lateinit var scroll: EditText

    /** The user released capture with Ctrl+Alt+Esc; don't grab it back until they click. */
    private var userReleased = false
    private var resumed = false

    private val sink = object : PchInputSink {
        override fun mouseMove(dx: Int, dy: Int) = send(PeerSession.mouseMove(dx, dy))
        override fun mouseButton(button: Int, down: Boolean) = send(PeerSession.mouseButton(button, down))
        override fun wheel(h: Int, v: Int) = send(PeerSession.wheel(h, v))
        override fun key(evdev: Int, down: Boolean) = send(PeerSession.key(evdev, down))
        private fun send(ev: pico.proto.connect.InputDeviceEvent) { HostService.instance?.sendInput(ev) }
    }

    private val translator = InputTranslator(sink) {
        userReleased = true
        captureArea.releasePointerCapture()
        Toast.makeText(this, R.string.released_toast, Toast.LENGTH_SHORT).show()
    }

    private val stateListener: () -> Unit = { render() }

    private val projectionLauncher = registerForActivityResult(ActivityResultContracts.StartActivityForResult()) { r ->
        HostService.start(this, r.resultCode, r.data)
    }

    private val permissionLauncher = registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) {
        requestProjection()
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        status = findViewById(R.id.status)
        headsets = findViewById(R.id.headsets)
        logView = findViewById(R.id.log)
        captureArea = findViewById(R.id.capture_area)
        startStop = findViewById(R.id.start_stop)
        name = findViewById(R.id.device_name)
        h265 = findViewById(R.id.codec_h265)
        h264 = findViewById(R.id.codec_h264)
        fps = findViewById(R.id.fps)
        bitrate = findViewById(R.id.bitrate)
        audio = findViewById(R.id.audio)
        sensitivity = findViewById(R.id.sensitivity)
        scroll = findViewById(R.id.scroll_speed)

        loadSettings()
        startStop.setOnClickListener {
            if (HostState.snapshot.running) HostService.stop(this) else startService()
        }
        findViewById<Button>(R.id.save).setOnClickListener { saveSettings() }

        captureArea.setOnCapturedPointerListener { _, e -> translator.onCapturedPointer(e) }
        captureArea.setOnClickListener {
            userReleased = false
            tryCapture()
        }
        // A mouse click on the area while not captured also grabs the mouse.
        captureArea.setOnGenericMotionListener { _, e ->
            if (e.actionMasked == MotionEvent.ACTION_BUTTON_PRESS && !captureArea.hasPointerCapture()) {
                userReleased = false
                tryCapture()
                true
            } else false
        }
    }

    override fun onResume() {
        super.onResume()
        resumed = true
        HostState.addListener(stateListener)
        render()
    }

    override fun onPause() {
        resumed = false
        HostState.removeListener(stateListener)
        captureArea.releasePointerCapture()
        setCaptured(false)
        super.onPause()
    }

    override fun onWindowFocusChanged(hasFocus: Boolean) {
        super.onWindowFocusChanged(hasFocus)
        if (hasFocus) tryCapture()
    }

    override fun onPointerCaptureChanged(hasCapture: Boolean) {
        super.onPointerCaptureChanged(hasCapture)
        setCaptured(hasCapture)
    }

    /** Every key goes to the headset while captured (except keys Android reserves, like Home). */
    override fun dispatchKeyEvent(event: KeyEvent): Boolean {
        if (HostState.inputCaptured) return translator.onKey(event)
        return super.dispatchKeyEvent(event)
    }

    private fun anyHeadsetConnected() = HostState.snapshot.headsets.any { it.connected }

    private fun tryCapture() {
        if (!resumed || userReleased || !hasWindowFocus() || !anyHeadsetConnected()) return
        if (captureArea.hasPointerCapture()) return
        captureArea.isFocusable = true
        captureArea.isFocusableInTouchMode = true
        captureArea.requestFocus()
        captureArea.requestPointerCapture()
    }

    private fun setCaptured(captured: Boolean) {
        if (HostState.inputCaptured == captured) return
        if (!captured) translator.releaseAll()
        HostState.inputCaptured = captured
        HostService.instance?.onCaptureChanged()
        render()
    }

    private fun render() {
        val s = HostState.snapshot
        status.text = if (s.running) {
            getString(R.string.status_running, s.deviceName, s.port,
                getString(if (s.screenCapture) R.string.screen_on else R.string.screen_off))
        } else getString(R.string.status_stopped)
        startStop.setText(if (s.running) R.string.stop else R.string.start)
        headsets.text = if (s.headsets.isEmpty()) getString(R.string.no_headsets) else s.headsets.joinToString("\n") { h ->
            buildString {
                append(h.name).append("  ").append(h.addr)
                append("  ").append(getString(if (h.connected) R.string.hs_connected else R.string.hs_listed))
                h.streaming?.let { append("\n   ").append(getString(R.string.hs_streaming, it)) }
                if (h.pchActive) append("\n   ").append(getString(R.string.hs_pch_active))
                else if (h.pchRequested) append("\n   ").append(getString(R.string.hs_pch_pending))
            }
        }
        captureArea.setText(when {
            HostState.inputCaptured -> R.string.capture_on
            !anyHeadsetConnected() -> R.string.capture_wait
            else -> R.string.capture_off
        })
        captureArea.isActivated = HostState.inputCaptured
        logView.text = HostState.logText()
        if (!HostState.inputCaptured) tryCapture()
        if (HostState.inputCaptured && !anyHeadsetConnected()) captureArea.releasePointerCapture()
    }

    // ---------------------------------------------------------------- start / settings

    private fun startService() {
        saveSettings()
        val perms = mutableListOf<String>()
        if (Build.VERSION.SDK_INT >= 33 &&
            checkSelfPermission(Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED
        ) perms += Manifest.permission.POST_NOTIFICATIONS
        if (audio.isChecked && checkSelfPermission(Manifest.permission.RECORD_AUDIO) != PackageManager.PERMISSION_GRANTED) {
            perms += Manifest.permission.RECORD_AUDIO
        }
        if (perms.isEmpty()) requestProjection() else permissionLauncher.launch(perms.toTypedArray())
    }

    private fun requestProjection() {
        val mpm = getSystemService(MediaProjectionManager::class.java)
        val intent = if (Build.VERSION.SDK_INT >= 34) {
            mpm.createScreenCaptureIntent(MediaProjectionConfig.createConfigForDefaultDisplay())
        } else {
            mpm.createScreenCaptureIntent()
        }
        projectionLauncher.launch(intent)
    }

    private fun loadSettings() {
        val c = HostConfig.load(this)
        name.setText(c.deviceName)
        if (c.codec == VideoCodec.H265 && ScreenStreamer.hasEncoder(VideoCodec.H265)) h265.isChecked = true else h264.isChecked = true
        h265.isEnabled = ScreenStreamer.hasEncoder(VideoCodec.H265)
        fps.setText(c.fps.toString())
        bitrate.setText((c.bitrateKbps / 1000).toString())
        audio.isChecked = c.audio
        sensitivity.setText(c.mouseSensitivity.toString())
        scroll.setText(c.scrollSpeed.toString())
        translator.sensitivity = c.mouseSensitivity
        translator.scrollSpeed = c.scrollSpeed
    }

    private fun saveSettings() {
        val sens = sensitivity.text.toString().toFloatOrNull()?.coerceIn(0.1f, 10f) ?: 1f
        val sc = scroll.text.toString().toFloatOrNull()?.coerceIn(0.1f, 10f) ?: 1f
        HostConfig.save(
            this,
            name.text.toString().trim(),
            if (h265.isChecked) VideoCodec.H265 else VideoCodec.H264,
            fps.text.toString().toIntOrNull()?.coerceIn(15, 120) ?: 60,
            (bitrate.text.toString().toIntOrNull()?.coerceIn(2, 100) ?: 20) * 1000,
            audio.isChecked,
            sens,
            sc,
        )
        translator.sensitivity = sens
        translator.scrollSpeed = sc
        Toast.makeText(this, R.string.saved, Toast.LENGTH_SHORT).show()
    }
}
