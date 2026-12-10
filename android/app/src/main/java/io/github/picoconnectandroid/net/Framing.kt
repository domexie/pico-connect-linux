package io.github.picoconnectandroid.net

import java.io.ByteArrayOutputStream
import java.nio.ByteBuffer

/**
 * Multiplexed transport framing used by PICO Connect over TCP:
 * `[channel: u8][payload_len: be32][payload]`, payloads up to 32 MiB.
 * Channel 0xFE carries the optional 12-byte `PRC1` reconnect hello.
 */
object Framing {
    const val MAX_PACKET_LEN = 0x0200_0000
    const val CHANNEL_RPC_MAIN = 0
    const val CHANNEL_RECONNECT_HELLO = 0xFE
    private val RECONNECT_MAGIC = byteArrayOf('P'.code.toByte(), 'R'.code.toByte(), 'C'.code.toByte(), '1'.code.toByte())

    fun header(channel: Int, len: Int): ByteArray {
        require(len in 0..MAX_PACKET_LEN) { "packet length $len exceeds maximum" }
        return byteArrayOf(
            channel.toByte(),
            (len ushr 24).toByte(), (len ushr 16).toByte(), (len ushr 8).toByte(), len.toByte(),
        )
    }

    fun encode(channel: Int, payload: ByteArray): ByteArray {
        val out = ByteArray(5 + payload.size)
        header(channel, payload.size).copyInto(out)
        payload.copyInto(out, 5)
        return out
    }

    /** 17-byte `PRC1` reconnect hello sent first when dialing a headset. */
    fun reconnectHello(token: Long): ByteArray {
        val buf = ByteBuffer.allocate(17)
        buf.put(CHANNEL_RECONNECT_HELLO.toByte())
        buf.putInt(12)
        buf.put(RECONNECT_MAGIC)
        buf.putLong(token)
        return buf.array()
    }

    fun isReconnectHello(payload: ByteArray): Boolean =
        payload.size == 12 && payload.copyOfRange(0, 4).contentEquals(RECONNECT_MAGIC)
}

data class Packet(val channel: Int, val payload: ByteArray)

/** Incremental decoder for framed packets read from a byte stream. */
class PacketDecoder {
    private val buf = ByteArrayOutputStream(64 * 1024)
    private var data = ByteArray(0)
    private var start = 0
    private var end = 0

    fun push(bytes: ByteArray, off: Int = 0, len: Int = bytes.size) {
        if (end + len > data.size) {
            val live = end - start
            val newCap = maxOf(data.size, live + len, 64 * 1024).let { if (live + len > it / 2) it * 2 else it }
            val n = ByteArray(newCap)
            System.arraycopy(data, start, n, 0, live)
            data = n
            start = 0
            end = live
        }
        System.arraycopy(bytes, off, data, end, len)
        end += len
    }

    /** Returns the next complete packet, or null when more bytes are needed. */
    fun next(): Packet? {
        if (end - start < 5) return null
        val ch = data[start].toInt() and 0xFF
        val len = ((data[start + 1].toInt() and 0xFF) shl 24) or
            ((data[start + 2].toInt() and 0xFF) shl 16) or
            ((data[start + 3].toInt() and 0xFF) shl 8) or
            (data[start + 4].toInt() and 0xFF)
        if (len < 0 || len > Framing.MAX_PACKET_LEN) throw IllegalStateException("packet length $len too large")
        if (end - start < 5 + len) return null
        val payload = data.copyOfRange(start + 5, start + 5 + len)
        start += 5 + len
        if (start == end) { start = 0; end = 0 }
        return Packet(ch, payload)
    }
}
