package io.github.picoconnectandroid.input

import android.view.InputDevice
import android.view.KeyEvent
import android.view.MotionEvent

/** What the headset's `ReverseControlProcessor` receives (`InputDeviceEvent`). */
interface PchInputSink {
    /** Relative mouse motion (`keycode 100`); whole pixels. */
    fun mouseMove(dx: Int, dy: Int)
    /** Mouse button: 0 left, 1 right, 2 middle, 3 back, 4 forward. */
    fun mouseButton(button: Int, down: Boolean)
    /** Wheel notches (`keycode 101`): `h` positive = right, `v` positive = up. */
    fun wheel(h: Int, v: Int)
    /** Keyboard key as a Linux evdev code. */
    fun key(evdev: Int, down: Boolean)
}

/**
 * Turns captured Android pointer events (`View.requestPointerCapture`) and key events into PCH
 * input. Keeps sub-pixel / sub-notch remainders, remembers what is held so everything can be
 * released at once, and watches for the Ctrl+Alt+Esc escape combo.
 */
class InputTranslator(
    private val sink: PchInputSink,
    private val onEscapeCombo: () -> Unit,
) {
    @Volatile var sensitivity = 1.0f
    @Volatile var scrollSpeed = 1.0f
    private var accX = 0f
    private var accY = 0f
    private var accH = 0f
    private var accV = 0f
    private var buttonState = 0
    private var padX = 0f
    private var padY = 0f
    private var padValid = false
    private val heldKeys = HashSet<Int>()
    private val heldButtons = HashSet<Int>()

    fun onCapturedPointer(e: MotionEvent): Boolean {
        when (e.actionMasked) {
            MotionEvent.ACTION_SCROLL -> {
                accV += e.getAxisValue(MotionEvent.AXIS_VSCROLL) * scrollSpeed
                accH += e.getAxisValue(MotionEvent.AXIS_HSCROLL) * scrollSpeed
                val v = accV.toInt()
                val h = accH.toInt()
                if (v != 0 || h != 0) {
                    accV -= v; accH -= h
                    sink.wheel(h, v)
                }
            }
            else -> {
                if (e.isFromSource(InputDevice.SOURCE_TOUCHPAD)) {
                    // Captured touchpads report absolute pad coordinates: turn them into deltas.
                    when (e.actionMasked) {
                        MotionEvent.ACTION_DOWN, MotionEvent.ACTION_POINTER_DOWN,
                        MotionEvent.ACTION_POINTER_UP -> { padX = e.x; padY = e.y; padValid = true }
                        MotionEvent.ACTION_MOVE -> {
                            if (padValid && e.pointerCount == 1) move(e.x - padX, e.y - padY)
                            padX = e.x; padY = e.y; padValid = true
                        }
                        MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> padValid = false
                    }
                } else {
                    var dx = 0f
                    var dy = 0f
                    for (i in 0 until e.historySize) {
                        dx += e.getHistoricalX(i); dy += e.getHistoricalY(i)
                    }
                    dx += e.x; dy += e.y
                    move(dx, dy)
                }
            }
        }
        syncButtons(e.buttonState)
        return true
    }

    private fun move(dx: Float, dy: Float) {
        accX += dx * sensitivity
        accY += dy * sensitivity
        val ix = accX.toInt()
        val iy = accY.toInt()
        if (ix != 0 || iy != 0) {
            accX -= ix; accY -= iy
            sink.mouseMove(ix, iy)
        }
    }

    private fun syncButtons(state: Int) {
        if (state == buttonState) return
        val changed = state xor buttonState
        buttonState = state
        for ((mask, btn) in BUTTONS) {
            if (changed and mask == 0) continue
            val down = state and mask != 0
            if (down) heldButtons += btn else heldButtons -= btn
            sink.mouseButton(btn, down)
        }
    }

    /** Returns true when the event was consumed. */
    fun onKey(e: KeyEvent): Boolean {
        if (e.action == KeyEvent.ACTION_MULTIPLE) return true
        val code = KeyMap.evdevCode(e)
        if (code == 0) return true
        val down = e.action == KeyEvent.ACTION_DOWN
        if (down && e.repeatCount > 0) return true // the headset repeats held keys itself
        if (down && code == KeyMap.KEY_ESC && e.isCtrlPressed && e.isAltPressed) {
            releaseAll()
            onEscapeCombo()
            return true
        }
        if (down) {
            if (!heldKeys.add(code)) return true
        } else if (!heldKeys.remove(code)) {
            return true
        }
        sink.key(code, down)
        return true
    }

    /** Release every held key and button (on capture loss, app switch, or PCH end). */
    fun releaseAll() {
        for (b in heldButtons) sink.mouseButton(b, false)
        for (k in heldKeys) sink.key(k, false)
        heldButtons.clear(); heldKeys.clear()
        buttonState = 0
        accX = 0f; accY = 0f; accH = 0f; accV = 0f
    }

    companion object {
        private val BUTTONS = listOf(
            MotionEvent.BUTTON_PRIMARY to 0,
            MotionEvent.BUTTON_SECONDARY to 1,
            MotionEvent.BUTTON_TERTIARY to 2,
            MotionEvent.BUTTON_BACK to 3,
            MotionEvent.BUTTON_FORWARD to 4,
        )
    }
}
