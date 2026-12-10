package io.github.picoconnectandroid.media

import android.hardware.display.DisplayManager
import android.hardware.display.VirtualDisplay
import android.media.MediaCodec
import android.media.MediaCodecInfo
import android.media.MediaCodecList
import android.media.MediaFormat
import android.media.projection.MediaProjection
import android.os.Bundle
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import android.view.Surface

/** Video codecs PICO Connect understands (values of `VideoCodecConfig.VideoCodecType`). */
enum class VideoCodec(val wire: Int, val mime: String) {
    H264(1, MediaFormat.MIMETYPE_VIDEO_AVC),
    H265(2, MediaFormat.MIMETYPE_VIDEO_HEVC);
}

data class EncoderSettings(
    val width: Int,
    val height: Int,
    val fps: Int,
    val bitrateKbps: Int,
    val codec: VideoCodec,
)

/**
 * Mirrors the Android screen into a hardware video encoder.
 *
 * Android 14+ allows only one `createVirtualDisplay` per [MediaProjection] token, so the virtual
 * display is created once and every new stream swaps in a fresh encoder surface
 * ([VirtualDisplay.setSurface] / [VirtualDisplay.resize]).
 */
class ScreenStreamer(
    private val projection: MediaProjection,
    private val densityDpi: Int,
    private val log: (String) -> Unit,
) {
    /** Receives Annex-B access units; SPS/PPS(/VPS) are prepended to every keyframe. */
    fun interface Sink { fun onAccessUnit(au: ByteArray, keyframe: Boolean, ptsUs: Long) }

    private val thread = HandlerThread("pico-encoder").apply { start() }
    private val handler = Handler(thread.looper)
    private var display: VirtualDisplay? = null
    private var codec: MediaCodec? = null
    private var surface: Surface? = null
    private var csd: ByteArray? = null
    private var generation = 0
    private var lastKeyframeRequest = 0L

    @Volatile var active: EncoderSettings? = null
        private set

    /** Starts (or restarts) encoding; returns the settings actually used. */
    @Synchronized
    fun start(requested: EncoderSettings, sink: Sink): EncoderSettings {
        stopLocked()
        val (codecName, settings) = pickEncoder(requested)
        val c = try {
            configure(codecName, buildFormat(settings, tuned = true), sink)
        } catch (e: Exception) {
            // Some encoders reject the latency/profile hints: retry with the basics only.
            log("Encoder rejected tuned config (${e.message}), retrying with basic config")
            configure(codecName, buildFormat(settings, tuned = false), sink)
        }
        val s = c.createInputSurface()
        c.start()
        codec = c
        surface = s
        attachSurface(s, settings)
        active = settings
        log("Encoder $codecName ${settings.codec} ${settings.width}x${settings.height}@${settings.fps} ${settings.bitrateKbps} kbps")
        return settings
    }

    private fun buildFormat(settings: EncoderSettings, tuned: Boolean): MediaFormat =
        MediaFormat.createVideoFormat(settings.codec.mime, settings.width, settings.height).apply {
            setInteger(MediaFormat.KEY_COLOR_FORMAT, MediaCodecInfo.CodecCapabilities.COLOR_FormatSurface)
            setInteger(MediaFormat.KEY_BIT_RATE, settings.bitrateKbps * 1000)
            setInteger(MediaFormat.KEY_BITRATE_MODE, MediaCodecInfo.EncoderCapabilities.BITRATE_MODE_CBR)
            setInteger(MediaFormat.KEY_FRAME_RATE, settings.fps)
            setInteger(MediaFormat.KEY_I_FRAME_INTERVAL, 2)
            // Keep frames flowing while the screen is static, so the headset never stalls.
            setLong(MediaFormat.KEY_REPEAT_PREVIOUS_FRAME_AFTER, 1_000_000L / 20)
            setInteger(MediaFormat.KEY_MAX_B_FRAMES, 0)
            if (tuned) {
                setFloat(MediaFormat.KEY_MAX_FPS_TO_ENCODER, settings.fps.toFloat())
                setInteger(MediaFormat.KEY_PRIORITY, 0)
                setInteger(MediaFormat.KEY_LATENCY, 1)
                if (settings.codec == VideoCodec.H264) {
                    setInteger(MediaFormat.KEY_PROFILE, MediaCodecInfo.CodecProfileLevel.AVCProfileHigh)
                    setInteger(MediaFormat.KEY_LEVEL, MediaCodecInfo.CodecProfileLevel.AVCLevel52)
                }
            }
        }

    private fun configure(codecName: String, fmt: MediaFormat, sink: Sink): MediaCodec {
        val c = MediaCodec.createByCodecName(codecName)
        val gen = ++generation
        csd = null
        c.setCallback(object : MediaCodec.Callback() {
            override fun onInputBufferAvailable(codec: MediaCodec, index: Int) {}
            override fun onOutputBufferAvailable(codec: MediaCodec, index: Int, info: MediaCodec.BufferInfo) {
                if (gen != generation) return
                try {
                    val buf = codec.getOutputBuffer(index)
                    if (buf != null && info.size > 0) {
                        buf.position(info.offset); buf.limit(info.offset + info.size)
                        val data = ByteArray(info.size).also { buf.get(it) }
                        if (info.flags and MediaCodec.BUFFER_FLAG_CODEC_CONFIG != 0) {
                            csd = data
                        } else {
                            val key = info.flags and MediaCodec.BUFFER_FLAG_KEY_FRAME != 0
                            val cfg = csd
                            val au = if (key && cfg != null && !startsWith(data, cfg)) cfg + data else data
                            sink.onAccessUnit(au, key, info.presentationTimeUs)
                        }
                    }
                    codec.releaseOutputBuffer(index, false)
                } catch (_: IllegalStateException) {
                    // The codec was stopped underneath us.
                }
            }
            override fun onError(codec: MediaCodec, e: MediaCodec.CodecException) {
                log("Encoder error: ${e.diagnosticInfo}")
            }
            override fun onOutputFormatChanged(codec: MediaCodec, format: MediaFormat) {}
        }, handler)
        try {
            c.configure(fmt, null, null, MediaCodec.CONFIGURE_FLAG_ENCODE)
        } catch (e: Exception) {
            c.release()
            throw e
        }
        return c
    }

    private fun attachSurface(s: Surface, settings: EncoderSettings) {
        val vd = display
        if (vd == null) {
            display = projection.createVirtualDisplay(
                "pico-connect-mirror", settings.width, settings.height, densityDpi,
                DisplayManager.VIRTUAL_DISPLAY_FLAG_AUTO_MIRROR, s, null, null,
            )
        } else {
            vd.resize(settings.width, settings.height, densityDpi)
            vd.surface = s
        }
    }

    /** Fit [requested] to the device encoder (size alignment, limits, codec availability). */
    fun plan(requested: EncoderSettings): EncoderSettings = pickEncoder(requested).second

    /** Ask the encoder for an IDR frame (throttled). */
    fun requestKeyframe() {
        val now = SystemClock.elapsedRealtime()
        if (now - lastKeyframeRequest < 200) return
        lastKeyframeRequest = now
        handler.post {
            try {
                codec?.setParameters(Bundle().apply { putInt(MediaCodec.PARAMETER_KEY_REQUEST_SYNC_FRAME, 0) })
            } catch (_: Exception) {}
        }
    }

    @Synchronized
    fun stop() = stopLocked()

    private fun stopLocked() {
        generation++
        display?.surface = null
        codec?.let { c ->
            try { c.stop() } catch (_: Exception) {}
            try { c.release() } catch (_: Exception) {}
        }
        codec = null
        surface?.release()
        surface = null
        active = null
    }

    @Synchronized
    fun release() {
        stopLocked()
        display?.release()
        display = null
        thread.quitSafely()
    }

    private fun pickEncoder(req: EncoderSettings): Pair<String, EncoderSettings> {
        val order = if (req.codec == VideoCodec.H265) listOf(VideoCodec.H265, VideoCodec.H264) else listOf(VideoCodec.H264)
        for (codec in order) {
            val info = findEncoder(codec.mime) ?: continue
            val caps = info.getCapabilitiesForType(codec.mime).videoCapabilities
            var w = req.width
            var h = req.height
            // Scale down (keeping the aspect ratio) until the encoder supports the size.
            var scale = 1.0
            while (scale > 0.2) {
                val aw = alignDown((req.width * scale).toInt(), caps.widthAlignment.coerceAtLeast(2))
                val ah = alignDown((req.height * scale).toInt(), caps.heightAlignment.coerceAtLeast(2))
                if (caps.isSizeSupported(aw, ah)) { w = aw; h = ah; break }
                scale -= 0.05
            }
            val fpsRange = runCatching { caps.getSupportedFrameRatesFor(w, h) }.getOrNull()
            val fps = fpsRange?.let { req.fps.coerceAtMost(it.upper.toInt()) } ?: req.fps
            val br = caps.bitrateRange
            val kbps = (req.bitrateKbps * 1000).coerceIn(br.lower, br.upper) / 1000
            if (codec != req.codec) log("${req.codec} encoder unavailable, using $codec")
            return info.name to EncoderSettings(w, h, fps, kbps, codec)
        }
        throw IllegalStateException("No H.264/H.265 hardware encoder found")
    }

    companion object {
        private fun alignDown(v: Int, a: Int) = (v / a) * a

        private fun startsWith(data: ByteArray, prefix: ByteArray): Boolean {
            if (data.size < prefix.size) return false
            for (i in prefix.indices) if (data[i] != prefix[i]) return false
            return true
        }

        fun findEncoder(mime: String): MediaCodecInfo? {
            val all = MediaCodecList(MediaCodecList.REGULAR_CODECS).codecInfos
                .filter { it.isEncoder && it.supportedTypes.any { t -> t.equals(mime, ignoreCase = true) } }
            return all.firstOrNull { it.isHardwareAccelerated && !it.isSoftwareOnly } ?: all.firstOrNull()
        }

        fun hasEncoder(codec: VideoCodec) = findEncoder(codec.mime) != null
    }
}
