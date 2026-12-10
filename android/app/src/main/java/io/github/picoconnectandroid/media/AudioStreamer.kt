package io.github.picoconnectandroid.media

import android.annotation.SuppressLint
import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioPlaybackCaptureConfiguration
import android.media.AudioRecord
import android.media.projection.MediaProjection
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Captures what Android apps play (AudioPlaybackCapture, needs RECORD_AUDIO) as 48 kHz stereo
 * s16le PCM and delivers it in 10 ms chunks (1920 bytes), the format the headset's speaker
 * stream (`AudioCodecType.kPcm`, `PackageType.kDynamic`) expects.
 */
class AudioStreamer(
    private val projection: MediaProjection,
    private val log: (String) -> Unit,
) {
    private val running = AtomicBoolean(false)
    private var thread: Thread? = null

    @SuppressLint("MissingPermission")
    fun start(sink: (ByteArray) -> Unit) {
        if (!running.compareAndSet(false, true)) return
        val record = try {
            val cfg = AudioPlaybackCaptureConfiguration.Builder(projection)
                .addMatchingUsage(AudioAttributes.USAGE_MEDIA)
                .addMatchingUsage(AudioAttributes.USAGE_GAME)
                .addMatchingUsage(AudioAttributes.USAGE_UNKNOWN)
                .build()
            val fmt = AudioFormat.Builder()
                .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                .setSampleRate(SAMPLE_RATE)
                .setChannelMask(AudioFormat.CHANNEL_IN_STEREO)
                .build()
            val min = AudioRecord.getMinBufferSize(SAMPLE_RATE, AudioFormat.CHANNEL_IN_STEREO, AudioFormat.ENCODING_PCM_16BIT)
            AudioRecord.Builder()
                .setAudioFormat(fmt)
                .setBufferSizeInBytes(maxOf(min, CHUNK_BYTES * 8))
                .setAudioPlaybackCaptureConfig(cfg)
                .build()
        } catch (e: Exception) {
            log("Audio capture unavailable: ${e.message}")
            running.set(false)
            return
        }
        thread = Thread({
            android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_URGENT_AUDIO)
            try {
                record.startRecording()
                log("Audio capture started (48 kHz stereo PCM)")
                while (running.get()) {
                    val chunk = ByteArray(CHUNK_BYTES)
                    var off = 0
                    while (off < CHUNK_BYTES && running.get()) {
                        val n = record.read(chunk, off, CHUNK_BYTES - off)
                        if (n <= 0) break
                        off += n
                    }
                    if (off == CHUNK_BYTES) sink(chunk)
                    else if (off == 0) Thread.sleep(5)
                }
            } catch (e: Exception) {
                log("Audio capture stopped: ${e.message}")
            } finally {
                runCatching { record.stop() }
                record.release()
            }
        }, "pico-audio").apply { start() }
    }

    fun stop() {
        running.set(false)
        thread?.join(500)
        thread = null
    }

    companion object {
        const val SAMPLE_RATE = 48_000
        const val CHANNELS = 2
        const val SAMPLE_DEPTH = 16
        const val CHUNK_BYTES = 1920
    }
}
