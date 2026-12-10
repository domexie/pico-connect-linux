package io.github.picoconnectandroid

import io.github.picoconnectandroid.input.KeyMap
import io.github.picoconnectandroid.media.MediaPackets
import io.github.picoconnectandroid.net.Framing
import io.github.picoconnectandroid.net.PacketDecoder
import io.github.picoconnectandroid.net.Rpc
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import pico.proto.rpc.KeepAliveReq
import java.nio.ByteBuffer

class WireFormatTest {
    @Test
    fun framingRoundTripWithPartialReads() {
        val wire = Framing.encode(0, "hello".toByteArray()) + Framing.encode(3, "world123".toByteArray())
        val dec = PacketDecoder()
        val got = mutableListOf<Pair<Int, String>>()
        for (chunk in wire.toList().chunked(2)) {
            dec.push(chunk.toByteArray())
            while (true) {
                val p = dec.next() ?: break
                got += p.channel to String(p.payload)
            }
        }
        assertEquals(listOf(0 to "hello", 3 to "world123"), got)
        assertNull(dec.next())
    }

    @Test
    fun reconnectHelloIs17Bytes() {
        val h = Framing.reconnectHello(0x0123_4567_89AB_CDEFL)
        assertEquals(17, h.size)
        assertEquals(0xFE.toByte(), h[0])
        assertArrayEquals(byteArrayOf(0, 0, 0, 12), h.copyOfRange(1, 5))
        assertArrayEquals("PRC1".toByteArray(), h.copyOfRange(5, 9))
        assertTrue(Framing.isReconnectHello(h.copyOfRange(5, 17)))
    }

    @Test
    fun rpcNotifyRequestResponse() {
        val n = Rpc.encodeNotify(Rpc.COMPATIBLE_PROCESS_SERVICE_EVENT, "abc".toByteArray())
        assertArrayEquals(byteArrayOf(0x27, 0xD4.toByte()), n.copyOfRange(0, 2))
        val dn = Rpc.decode(n) as Rpc.Message.Notify
        assertEquals(2004, dn.cmdId)
        assertEquals("abc", String(dn.body))

        val body = KeepAliveReq.newBuilder().setTimestamp(42).build()
        val r = Rpc.encodeRequest(Rpc.KEEP_ALIVE, 7, body)
        assertEquals(0x30.toByte(), r[0])
        val dr = Rpc.decode(r) as Rpc.Message.Req
        assertEquals(3001, dr.req.cmdId)
        assertEquals(7, dr.req.requestId)
        assertEquals(42, KeepAliveReq.parseFrom(dr.req.body).timestamp)

        val resp = Rpc.encodeResponse(7, 0, body)
        assertEquals(0x40.toByte(), resp[0])
        assertEquals(7, (Rpc.decode(resp) as Rpc.Message.Resp).resp.requestId)
    }

    @Test
    fun dynamicExtensionPacketLayout() {
        val au = byteArrayOf(0, 0, 0, 1, 0x40, 1, 2, 3)
        val pkt = MediaPackets.dynamicExtension(77, au, 1000L, 42L)
        val b = ByteBuffer.wrap(pkt)
        assertEquals(77, b.int)
        assertEquals(2, b.get().toInt())
        assertEquals(2, b.short.toInt()); assertEquals(24, b.int)
        assertEquals(1000L, b.long); assertEquals(1000L, b.long); assertEquals(0L, b.long)
        assertEquals(3, b.short.toInt()); assertEquals(16, b.int)
        assertEquals(42L, b.long); assertEquals(42L, b.long)
        val rest = ByteArray(b.remaining()).also { b.get(it) }
        assertArrayEquals(au, rest)
        assertTrue(MediaPackets.isKeyframeRequest(byteArrayOf(0xBD.toByte(), 1)))
    }

    @Test
    fun keyMapMatchesEvdev() {
        assertEquals(30, KeyMap.fromKeyCode(29))  // KEYCODE_A -> KEY_A
        assertEquals(44, KeyMap.fromKeyCode(54))  // KEYCODE_Z -> KEY_Z
        assertEquals(11, KeyMap.fromKeyCode(7))   // KEYCODE_0 -> KEY_0
        assertEquals(2, KeyMap.fromKeyCode(8))    // KEYCODE_1 -> KEY_1
        assertEquals(1, KeyMap.fromKeyCode(111))  // ESCAPE
        assertEquals(28, KeyMap.fromKeyCode(66))  // ENTER
        assertEquals(88, KeyMap.fromKeyCode(142)) // F12
        assertEquals(125, KeyMap.fromKeyCode(117)) // META_LEFT
    }
}
