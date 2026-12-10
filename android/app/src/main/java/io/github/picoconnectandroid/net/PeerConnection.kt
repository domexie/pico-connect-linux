package io.github.picoconnectandroid.net

import android.util.Log
import java.io.BufferedOutputStream
import java.io.IOException
import java.net.InetSocketAddress
import java.net.Socket
import java.util.ArrayDeque
import java.util.concurrent.atomic.AtomicBoolean

/**
 * One TCP link to a headset. A reader thread decodes frames and hands them to [onPacket]; a writer
 * thread drains a control queue (RPC, events, audio) strictly before a small, lossy video queue,
 * so a congested Wi-Fi link drops stale video frames instead of delaying control messages.
 */
class PeerConnection private constructor(
    private val socket: Socket,
    val peerAddr: String,
) {
    interface Listener {
        fun onPacket(conn: PeerConnection, pkt: Packet)
        fun onClosed(conn: PeerConnection)
    }

    private val lock = Object()
    private val ctrlQueue = ArrayDeque<ByteArray>()
    private val videoQueue = ArrayDeque<Pair<Int, ByteArray>>()
    private var videoQueueBytes = 0L
    private val closed = AtomicBoolean(false)
    private var listener: Listener? = null

    /** Called when queued video was dropped, so the encoder can emit a keyframe. */
    @Volatile var onVideoDropped: (() -> Unit)? = null

    fun start(listener: Listener) {
        this.listener = listener
        Thread({ readLoop() }, "pico-rx-$peerAddr").start()
        Thread({ writeLoop() }, "pico-tx-$peerAddr").apply { priority = Thread.MAX_PRIORITY - 1 }.start()
    }

    val isClosed: Boolean get() = closed.get()

    /** Queue a control/audio packet (never dropped). */
    fun send(channel: Int, payload: ByteArray): Boolean {
        if (closed.get()) return false
        val frame = Framing.encode(channel, payload)
        synchronized(lock) {
            ctrlQueue.addLast(frame)
            lock.notifyAll()
        }
        return true
    }

    /** Queue a video frame; old frames are discarded when the link cannot keep up. */
    fun sendVideo(channel: Int, payload: ByteArray, keyframe: Boolean) {
        if (closed.get()) return
        var dropped = false
        synchronized(lock) {
            if (keyframe && videoQueue.isNotEmpty()) {
                // A keyframe makes every queued frame obsolete.
                videoQueue.clear(); videoQueueBytes = 0
            }
            while (videoQueue.size >= MAX_VIDEO_PACKETS || videoQueueBytes + payload.size > MAX_VIDEO_BYTES) {
                val old = videoQueue.pollFirst() ?: break
                videoQueueBytes -= old.second.size
                dropped = true
            }
            videoQueue.addLast(channel to payload)
            videoQueueBytes += payload.size
            lock.notifyAll()
        }
        if (dropped) onVideoDropped?.invoke()
    }

    fun close() {
        if (!closed.compareAndSet(false, true)) return
        try { socket.close() } catch (_: IOException) {}
        synchronized(lock) { lock.notifyAll() }
        listener?.onClosed(this)
    }

    private fun readLoop() {
        val dec = PacketDecoder()
        val buf = ByteArray(64 * 1024)
        try {
            val input = socket.getInputStream()
            while (!closed.get()) {
                val n = input.read(buf)
                if (n < 0) break
                dec.push(buf, 0, n)
                while (true) {
                    val pkt = dec.next() ?: break
                    if (pkt.channel == Framing.CHANNEL_RECONNECT_HELLO) continue
                    listener?.onPacket(this, pkt)
                }
            }
        } catch (e: Exception) {
            if (!closed.get()) Log.i(TAG, "read from $peerAddr ended: $e")
        }
        close()
    }

    private fun writeLoop() {
        try {
            val out = BufferedOutputStream(socket.getOutputStream(), 256 * 1024)
            while (!closed.get()) {
                var ctrl: ByteArray? = null
                var video: Pair<Int, ByteArray>? = null
                synchronized(lock) {
                    while (!closed.get() && ctrlQueue.isEmpty() && videoQueue.isEmpty()) lock.wait(1000)
                    ctrl = ctrlQueue.pollFirst()
                    if (ctrl == null) {
                        video = videoQueue.pollFirst()
                        video?.let { videoQueueBytes -= it.second.size }
                    }
                }
                ctrl?.let { out.write(it) }
                video?.let { (ch, payload) ->
                    out.write(Framing.header(ch, payload.size))
                    out.write(payload)
                }
                val idle = synchronized(lock) { ctrlQueue.isEmpty() && videoQueue.isEmpty() }
                if (idle) out.flush()
            }
        } catch (e: Exception) {
            if (!closed.get()) Log.i(TAG, "write to $peerAddr ended: $e")
        }
        close()
    }

    companion object {
        private const val TAG = "PeerConnection"
        private const val MAX_VIDEO_PACKETS = 6
        private const val MAX_VIDEO_BYTES = 12L * 1024 * 1024

        private fun configure(s: Socket) {
            s.tcpNoDelay = true
            s.keepAlive = true
            s.sendBufferSize = 4 * 1024 * 1024
            s.receiveBufferSize = 4 * 1024 * 1024
            // DSCP AF41 (Wi-Fi WMM video access category)
            try { s.trafficClass = 34 shl 2 } catch (_: Exception) {}
        }

        /** Wrap a socket accepted by our listener (the headset dialed us). */
        fun accepted(s: Socket): PeerConnection {
            configure(s)
            return PeerConnection(s, "${s.inetAddress.hostAddress}:${s.port}")
        }

        /** Dial a headset; sends the `PRC1` reconnect hello first, like the official PC app. */
        fun dial(addr: InetSocketAddress, timeoutMs: Int = 3000): PeerConnection {
            val s = Socket()
            configure(s)
            s.connect(addr, timeoutMs)
            val token = java.util.UUID.randomUUID().mostSignificantBits.let { if (it == 0L) 1L else it }
            s.getOutputStream().apply { write(Framing.reconnectHello(token)); flush() }
            return PeerConnection(s, "${addr.address.hostAddress}:${addr.port}")
        }
    }
}
