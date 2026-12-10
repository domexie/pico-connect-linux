package io.github.picoconnectandroid.media

import java.nio.ByteBuffer

/**
 * Video payload formats of PICO Connect's media channels.
 *
 * `PICODynamicExtensionPacket` (`PackageType.kDynamicExtension`):
 * `[frame_index be32][ext_count u8]{[ext_type be16][ext_len be32][ext_data]}*[Annex-B access unit]`
 *
 * The headset requests a keyframe with the 2-byte control packet `[0xBD, 0x01]` on the video channel.
 */
object MediaPackets {
    private const val EXT_TIME_STATICS = 2
    private const val EXT_CODEC_INFO = 3
    const val CONTROL_MAGIC: Byte = 0xBD.toByte()
    const val CONTROL_REQUEST_KEYFRAME: Byte = 1

    fun dynamicExtension(frameIndex: Int, accessUnit: ByteArray, nowNs: Long, nowMs: Long): ByteArray {
        val buf = ByteBuffer.allocate(5 + (6 + 24) + (6 + 16) + accessUnit.size) // big-endian
        buf.putInt(frameIndex)
        buf.put(2)
        buf.putShort(EXT_TIME_STATICS.toShort()); buf.putInt(24)
        buf.putLong(nowNs); buf.putLong(nowNs); buf.putLong(0)
        buf.putShort(EXT_CODEC_INFO.toShort()); buf.putInt(16)
        buf.putLong(nowMs); buf.putLong(nowMs)
        buf.put(accessUnit)
        return buf.array()
    }

    fun isKeyframeRequest(payload: ByteArray): Boolean =
        payload.size >= 2 && payload[0] == CONTROL_MAGIC && payload[1] == CONTROL_REQUEST_KEYFRAME
}
