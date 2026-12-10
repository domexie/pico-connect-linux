package io.github.picoconnectandroid

import com.google.protobuf.ByteString
import com.google.protobuf.MessageLite
import io.github.picoconnectandroid.media.EncoderSettings
import io.github.picoconnectandroid.media.VideoCodec
import io.github.picoconnectandroid.net.Framing
import io.github.picoconnectandroid.net.Packet
import io.github.picoconnectandroid.net.PacketDecoder
import io.github.picoconnectandroid.net.PeerConnection
import io.github.picoconnectandroid.net.Rpc
import io.github.picoconnectandroid.session.HostConfig
import io.github.picoconnectandroid.session.PeerSession
import io.github.picoconnectandroid.session.SessionHost
import io.github.picoconnectandroid.session.SessionScheduler
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import pico.proto.connect.ApplyConnectPermissionRequest
import pico.proto.connect.ApplyConnectPermissionResponse
import pico.proto.connect.ConnectToExternalDeviceRequest
import pico.proto.connect.ConnectToExternalDeviceResponse
import pico.proto.connect.DisconnectFromPeerDeviceRequest
import pico.proto.connect.DisconnectFromPeerDeviceResponse
import pico.proto.connect.DisplayInfo
import pico.proto.connect.DisplayStreamingParam
import pico.proto.connect.DisplayType
import pico.proto.connect.InputDeviceEvent
import pico.proto.connect.InputDeviceType
import pico.proto.connect.PCHActiveEvent
import pico.proto.connect.PCHRequestEvent
import pico.proto.connect.PCHWindowMapEvent
import pico.proto.connect.PICOConnectStateType
import pico.proto.connect.ResetConnectPermissionEvent
import pico.proto.connect.Resolution
import pico.proto.connect.SetStreamingSessionParamRequest
import pico.proto.connect.StartDisplayDetectRequest
import pico.proto.connect.StartDisplayDetectResponse
import pico.proto.connect.StartDisplayStreamingRequest
import pico.proto.connect.StartDisplayStreamingResponse
import pico.proto.connect.StopDisplayStreamingRequest
import pico.proto.connect.StopDisplayStreamingResponse
import pico.proto.connect.StreamingContentType
import pico.proto.rpc.AllocateSwitchChannelEvent
import pico.proto.rpc.ClockSyncReq
import pico.proto.rpc.ClockSyncResp
import pico.proto.rpc.ConnectPeerServiceReq
import pico.proto.rpc.ConnectPeerServiceResp
import pico.proto.rpc.DeviceInfo
import pico.proto.rpc.Direction
import pico.proto.rpc.EventMessage
import pico.proto.rpc.KeepAliveReq
import pico.proto.rpc.KeepAliveResp
import pico.proto.rpc.Result
import pico.proto.rpc.ServiceInfo
import pico.proto.rpc.VideoCodecConfig
import java.io.OutputStream
import java.net.ServerSocket
import java.net.Socket
import java.nio.ByteBuffer
import java.util.concurrent.Executors
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger

/**
 * Drives a real [PeerSession] over localhost TCP with a simulated PICO headset, following the
 * message sequence of pico-connect-linux's `tests/protocol_e2e.rs` (desktop streaming + PCH).
 */
class SimulatedHeadsetTest {

    private val exec = Executors.newSingleThreadScheduledExecutor()
    private val scheduler = object : SessionScheduler {
        override fun post(r: Runnable) { exec.execute(r) }
        override fun postDelayed(r: Runnable, delayMs: Long) { exec.schedule(r, delayMs, TimeUnit.MILLISECONDS) }
    }

    private class FakeHost : SessionHost {
        override val config = HostConfig(
            serviceId = "xre_test0001", deviceId = "dev-1", deviceName = "Test Phone (Android)",
            codec = VideoCodec.H265, fps = 60, bitrateKbps = 20_000, audio = false,
            mouseSensitivity = 1f, scrollSpeed = 1f,
        )
        @Volatile var captured = false
        val keyframeRequests = AtomicInteger()
        val logs = LinkedBlockingQueue<String>()
        @Volatile var videoThread: Thread? = null
        val frames = listOf(
            byteArrayOf(0, 0, 0, 1, 0x40, 1, 0, 0, 0, 1, 0x26, 1, 0x11),
            byteArrayOf(0, 0, 0, 1, 0x02, 1, 0x22),
        )

        override fun log(msg: String) { logs.add(msg) }
        override fun stateChanged() {}
        override fun displayInfo(): DisplayInfo {
            val r = Resolution.newBuilder().setWidth(1080f).setHeight(2400f).setScale(1.0).build()
            return DisplayInfo.newBuilder().setDisplayId("1").setDisplayType(DisplayType.kDisplayTypePhysical)
                .setDisplayName(config.deviceName).setRefreshRateKhz(60_000).setMainDisplay(true)
                .setConnected(true).setCapturable(true).setCurrentResolution(r).addResolutionList(r).build()
        }
        override fun canStream() = true
        override fun planVideo(width: Int, height: Int, fps: Int, bitrateKbps: Int) =
            EncoderSettings(width and 1.inv(), height and 1.inv(), fps, bitrateKbps, VideoCodec.H265)
        override fun startVideo(owner: PeerSession, settings: EncoderSettings, onFrame: (ByteArray, Boolean) -> Unit): EncoderSettings {
            videoThread = Thread { frames.forEachIndexed { i, f -> onFrame(f, i == 0) } }.also { it.start() }
            return settings
        }
        override fun stopVideo(owner: PeerSession) {}
        override fun requestKeyframe(owner: PeerSession) { keyframeRequests.incrementAndGet() }
        override fun startAudio(owner: PeerSession, onChunk: (ByteArray) -> Unit) {}
        override fun stopAudio(owner: PeerSession) {}
        override fun inputCaptured() = captured
    }

    /** The headset side of the link. */
    private class Headset(val socket: Socket) {
        val out: OutputStream = socket.getOutputStream()
        val inbox = LinkedBlockingQueue<Packet>()
        init {
            Thread {
                val dec = PacketDecoder()
                val buf = ByteArray(65536)
                try {
                    val input = socket.getInputStream()
                    while (true) {
                        val n = input.read(buf)
                        if (n < 0) break
                        dec.push(buf, 0, n)
                        while (true) inbox.add(dec.next() ?: break)
                    }
                } catch (_: Exception) {}
            }.apply { isDaemon = true }.start()
        }

        fun send(ch: Int, payload: ByteArray) { synchronized(out) { out.write(Framing.encode(ch, payload)); out.flush() } }
        fun sendEvent(ch: Int, type: String, msg: MessageLite) = send(ch, Rpc.event(type, msg).toByteArray())

        /** Packets read but not yet matched by any [expect] call, oldest first. */
        private val unmatched = ArrayDeque<Packet>()

        /** Next packet matching [pred]; packets it skips stay available to later calls. */
        fun expect(timeoutMs: Long = 3000, pred: (Packet) -> Boolean): Packet {
            unmatched.firstOrNull(pred)?.let { unmatched.remove(it); return it }
            val deadline = System.currentTimeMillis() + timeoutMs
            while (true) {
                val left = deadline - System.currentTimeMillis()
                check(left > 0) { "timed out waiting for packet" }
                val p = inbox.poll(left, TimeUnit.MILLISECONDS) ?: continue
                if (pred(p)) return p
                unmatched.addLast(p)
            }
        }

        fun expectEvent(ch: Int, type: String, timeoutMs: Long = 3000): EventMessage {
            val p = expect(timeoutMs) { it.channel == ch && runCatching { EventMessage.parseFrom(it.payload).eventType.toStringUtf8() == type }.getOrDefault(false) }
            return EventMessage.parseFrom(p.payload)
        }
    }

    private var server: ServerSocket? = null
    private var session: PeerSession? = null

    @After
    fun tearDown() {
        session?.close()
        server?.close()
        exec.shutdownNow()
    }

    @Test
    fun desktopStreamingAndKeyboardMouseSharing() {
        val host = FakeHost()
        val ss = ServerSocket(0).also { server = it }
        val hmdSocket = Socket("127.0.0.1", ss.localPort)
        val conn = PeerConnection.accepted(ss.accept())
        val s = PeerSession(conn, host, scheduler, dialed = false).also { session = it }
        s.start()
        val hmd = Headset(hmdSocket)

        // 1. Channel 0: ConnectPeerServiceReq → response + our AllocateSwitchChannelEvent.
        hmd.send(0, Rpc.encodeRequest(Rpc.CONNECT_PEER_SERVICE, 1, ConnectPeerServiceReq.newBuilder()
            .setDeviceInfo(DeviceInfo.newBuilder().setDeviceId("pico-01").setDeviceName("PICO 4 Ultra")
                .setDeviceOsType("Android").setDeviceVersion("5.12.0"))
            .setServiceInfo(ServiceInfo.newBuilder().setServiceId("hmd-svc").setServiceName("PICO HMD").setServiceVersion("2.5.6.7"))
            .setConnectionId("conn-1").setTelemetryTraceId("trace-1").build()))
        var switchCh = -1
        var gotConnResp = false
        repeat(2) {
            val p = hmd.expect { it.channel == 0 }
            when (val m = Rpc.decode(p.payload)) {
                is Rpc.Message.Resp -> {
                    assertEquals(1, m.resp.requestId)
                    val cr = ConnectPeerServiceResp.parseFrom(m.resp.body)
                    assertEquals(0, cr.result.resultCode)
                    assertEquals("Test Phone (Android)", cr.deviceInfo.deviceName)
                    assertEquals("Windows", cr.deviceInfo.deviceOsType)
                    assertEquals("conn-1", cr.connectionId)
                    gotConnResp = true
                }
                is Rpc.Message.Req -> {
                    assertEquals(Rpc.PROCESS_SERVICE_REQUEST, m.req.cmdId)
                    val em = EventMessage.parseFrom(m.req.body)
                    assertEquals("AllocateSwitchChannelEvent", em.eventType.toStringUtf8())
                    val a = AllocateSwitchChannelEvent.parseFrom(em.contents)
                    assertEquals("PICOConnect", a.switchType)
                    switchCh = a.channelId
                }
                else -> error("unexpected $m")
            }
        }
        assertTrue(gotConnResp)
        assertTrue(switchCh > 0)
        assertFalse("ConnectPeerService alone must not mark the app connected", s.appConnected)

        // 2. KeepAlive + ClockSync.
        hmd.send(0, Rpc.encodeRequest(Rpc.KEEP_ALIVE, 2, KeepAliveReq.newBuilder().setTimestamp(123).setServiceId("hmd-svc").build()))
        var p = hmd.expect { it.channel == 0 && (Rpc.decode(it.payload) as? Rpc.Message.Resp)?.resp?.requestId == 2 }
        assertEquals(123, KeepAliveResp.parseFrom((Rpc.decode(p.payload) as Rpc.Message.Resp).resp.body).timestamp)
        hmd.send(0, Rpc.encodeRequest(Rpc.CLOCK_SYNC, 3, ClockSyncReq.newBuilder().setSequence(7).setT1Us(999_000).build()))
        p = hmd.expect { it.channel == 0 && (Rpc.decode(it.payload) as? Rpc.Message.Resp)?.resp?.requestId == 3 }
        val cs = ClockSyncResp.parseFrom((Rpc.decode(p.payload) as Rpc.Message.Resp).resp.body)
        assertEquals(7, cs.sequence); assertEquals(999_000, cs.t1Us); assertTrue(cs.t3Us >= cs.t2Us && cs.t2Us > 0)

        // 3. Headset allocates its switch channel 1 → "Success" + ResetConnectPermissionEvent on ch 1.
        hmd.send(0, Rpc.encodeRequest(Rpc.PROCESS_SERVICE_REQUEST, 4, Rpc.event("AllocateSwitchChannelEvent",
            AllocateSwitchChannelEvent.newBuilder().setSwitchType("PICOConnect").setChannelId(1).build())))
        p = hmd.expect { it.channel == 0 && (Rpc.decode(it.payload) as? Rpc.Message.Resp)?.resp?.requestId == 4 }
        val okEm = EventMessage.parseFrom((Rpc.decode(p.payload) as Rpc.Message.Resp).resp.body)
        assertEquals("Success", Result.parseFrom(okEm.contents).description)
        val reset = ResetConnectPermissionEvent.parseFrom(hmd.expectEvent(1, "ResetConnectPermissionEvent").contents)
        assertEquals(0x1000_03FD, reset.reason.resultCode)
        assertEquals(PICOConnectStateType.kPICOConnectStateIdle, reset.stateType)

        // 4. Permission + Connect (raw EventMessages on the switch channels).
        hmd.sendEvent(switchCh, "ApplyConnectPermissionRequest", ApplyConnectPermissionRequest.getDefaultInstance())
        val perm = ApplyConnectPermissionResponse.parseFrom(hmd.expectEvent(1, "ApplyConnectPermissionResponse").contents)
        assertEquals(0, perm.result.resultCode)
        assertEquals(10, perm.appInfo.appVersionCode)
        assertEquals("win32", perm.appInfo.platformType)
        val cfg = JSONObject(perm.configJsonString)
        assertEquals(true, cfg.getJSONObject("connect").getBoolean("autoKmReverseControl"))
        assertEquals(0, cfg.getJSONObject("game").getInt("dpMode"))
        assertFalse(s.appConnected)

        host.captured = true // the activity holds pointer capture
        hmd.sendEvent(switchCh, "ConnectToExternalDeviceRequest", ConnectToExternalDeviceRequest.getDefaultInstance())
        val cer = ConnectToExternalDeviceResponse.parseFrom(hmd.expectEvent(1, "ConnectToExternalDeviceResponse").contents)
        assertEquals(PICOConnectStateType.kPICOConnectStateConnected, cer.stateType)
        assertTrue(JSONObject(cer.configJsonStr).getJSONArray("virtualDisplays").length() == 0)

        // 5. PCH 3-way handshake: our request → headset PREPARE (active) → our confirmation.
        val req = PCHRequestEvent.parseFrom(hmd.expectEvent(1, "PCHRequestEvent").contents)
        assertTrue(req.active)
        assertEquals(1L, req.cursorScreenObjectId)
        hmd.sendEvent(switchCh, "PCHActiveEvent", PCHActiveEvent.newBuilder().setActive(true).build())
        val confirm = PCHActiveEvent.parseFrom(hmd.expectEvent(1, "PCHActiveEvent").contents)
        assertTrue(confirm.active)
        assertFalse(confirm.showCursor)

        // 6. Captured mouse & keyboard arrive as InputDeviceEvents.
        exec.execute { s.sendInput(PeerSession.mouseMove(5, -3)) }
        var ide = InputDeviceEvent.parseFrom(hmd.expectEvent(1, "InputDeviceEvent").contents)
        assertEquals(InputDeviceType.kInputDeviceMouse, ide.type)
        assertEquals(100, ide.keycode)
        assertEquals(5f, ide.relative.x); assertEquals(-3f, ide.relative.y)
        exec.execute { s.sendInput(PeerSession.mouseButton(1, true)) }
        ide = InputDeviceEvent.parseFrom(hmd.expectEvent(1, "InputDeviceEvent").contents)
        assertEquals(1, ide.keycode); assertTrue(ide.down)
        exec.execute { s.sendInput(PeerSession.wheel(0, 2)) }
        ide = InputDeviceEvent.parseFrom(hmd.expectEvent(1, "InputDeviceEvent").contents)
        assertEquals(101, ide.keycode); assertEquals(2f, ide.relative.y)
        exec.execute { s.sendInput(PeerSession.key(30, true)) }
        ide = InputDeviceEvent.parseFrom(hmd.expectEvent(1, "InputDeviceEvent").contents)
        assertEquals(InputDeviceType.kInputDeviceKeyboardUInput, ide.type)
        assertEquals(30, ide.keycode); assertTrue(ide.down)

        // 7. Display detection: the phone screen + its PCH window map.
        hmd.sendEvent(switchCh, "StartDisplayDetectRequest", StartDisplayDetectRequest.newBuilder().setRequestId("det-1").build())
        val det = StartDisplayDetectResponse.parseFrom(hmd.expectEvent(1, "StartDisplayDetectResponse").contents)
        assertEquals("det-1", det.requestId)
        assertEquals(1, det.displayInfosCount)
        assertEquals("1", det.getDisplayInfos(0).displayId)
        val map = PCHWindowMapEvent.parseFrom(hmd.expectEvent(1, "PCHWindowMapEvent").contents)
        assertEquals(1080f, map.desktopWidth); assertEquals(2400f, map.desktopHeight)

        // 8. Start streaming: session param (1 video, 2 audio, 1 event stream), response, frames.
        hmd.sendEvent(switchCh, "StartDisplayStreamingRequest", StartDisplayStreamingRequest.newBuilder()
            .setRequestId("desk-1")
            .addStreamingParams(DisplayStreamingParam.newBuilder().setDisplayId("1")
                .setResolution(Resolution.newBuilder().setWidth(1080f).setHeight(2400f).setScale(1.0))
                .setFrameRate(60_000).setBitrateKbps(30_000))
            .build())
        val sp = SetStreamingSessionParamRequest.parseFrom(hmd.expectEvent(1, "SetStreamingSessionParamRequest").contents)
        assertEquals(StreamingContentType.kStreamingContentDesktop, sp.contentType)
        val param = sp.sessionParam
        assertEquals(1, param.videoStreamsCount)
        assertEquals(2, param.audioStreamsCount)
        assertEquals(1, param.eventStreamsCount)
        val vs = param.getVideoStreams(0)
        assertEquals("1", vs.description.toStringUtf8())
        assertEquals(VideoCodecConfig.VideoCodecType.kH265, vs.videoCodecConfig.videoCodecType)
        assertEquals(1080, vs.videoCodecConfig.width)
        assertEquals(2400, vs.videoCodecConfig.height)
        assertEquals(60, vs.videoCodecConfig.fps)
        assertEquals(20_000, vs.videoCodecConfig.bitrateKbps) // capped at the configured maximum
        assertEquals(Direction.kSend, vs.connectionConfig.direction)
        assertEquals(Direction.kSend, param.getAudioStreams(0).connectionConfig.direction)
        assertEquals(Direction.kReceive, param.getAudioStreams(1).connectionConfig.direction)
        val videoCh = vs.connectionConfig.channel
        val channels = listOf(videoCh, switchCh, param.getAudioStreams(0).connectionConfig.channel,
            param.getAudioStreams(1).connectionConfig.channel, param.getEventStreams(0).connectionConfig.channel)
        assertEquals("channels must be distinct", channels.size, channels.toSet().size)

        val startResp = StartDisplayStreamingResponse.parseFrom(hmd.expectEvent(1, "StartDisplayStreamingResponse").contents)
        assertEquals(0, startResp.result.resultCode)
        assertEquals(1080f, startResp.getStreamingParams(0).resolution.width)

        for ((i, frame) in host.frames.withIndex()) {
            val v = hmd.expect { it.channel == videoCh }
            val b = ByteBuffer.wrap(v.payload)
            assertEquals(i + 1, b.int) // frame index
            assertEquals(2, b.get().toInt()) // TimeStatics + CodecInfo
            b.position(b.position() + 6 + 24 + 6 + 16)
            assertArrayEquals(frame, ByteArray(b.remaining()).also { b.get(it) })
        }

        // 9. Keyframe request from the headset on the video channel.
        hmd.send(videoCh, byteArrayOf(0xBD.toByte(), 1))
        val deadline = System.currentTimeMillis() + 2000
        while (host.keyframeRequests.get() == 0 && System.currentTimeMillis() < deadline) Thread.sleep(10)
        assertEquals(1, host.keyframeRequests.get())

        // 10. Stop streaming: content type back to Undef before the response.
        hmd.sendEvent(switchCh, "StopDisplayStreamingRequest", StopDisplayStreamingRequest.newBuilder().setRequestId("stop-1").setStopAllFlag(true).build())
        val undef = SetStreamingSessionParamRequest.parseFrom(hmd.expectEvent(1, "SetStreamingSessionParamRequest").contents)
        assertEquals(StreamingContentType.kStreamingContentUndef, undef.contentType)
        assertEquals(0, undef.sessionParam.videoStreamsCount)
        assertEquals(0, StopDisplayStreamingResponse.parseFrom(hmd.expectEvent(1, "StopDisplayStreamingResponse").contents).result.resultCode)

        // 11. Releasing capture hands keyboard & mouse back and drops the headset's input device.
        host.captured = false
        exec.execute { s.syncPch() }
        val rel = PCHRequestEvent.parseFrom(hmd.expectEvent(1, "PCHRequestEvent").contents)
        assertFalse(rel.active)
        ide = InputDeviceEvent.parseFrom(hmd.expectEvent(1, "InputDeviceEvent").contents)
        assertEquals(InputDeviceType.kInputDeviceNone, ide.type)

        // 12. An unsolicited PREPARE while not capturing is reset.
        hmd.sendEvent(switchCh, "PCHActiveEvent", PCHActiveEvent.newBuilder().setActive(true).build())
        assertFalse(PCHRequestEvent.parseFrom(hmd.expectEvent(1, "PCHRequestEvent").contents).active)

        // 13. Disconnect.
        hmd.sendEvent(switchCh, "DisconnectFromPeerDeviceRequest", DisconnectFromPeerDeviceRequest.getDefaultInstance())
        assertEquals(0, DisconnectFromPeerDeviceResponse.parseFrom(hmd.expectEvent(1, "DisconnectFromPeerDeviceResponse").contents).result.resultCode)
        Thread.sleep(100)
        assertFalse(s.appConnected)
        hmdSocket.close()
    }

    @Test
    fun dialingSendsReconnectHelloAndConnectPeerService() {
        val host = FakeHost()
        val ss = ServerSocket(0).also { server = it }
        val conn = PeerConnection.dial(java.net.InetSocketAddress("127.0.0.1", ss.localPort))
        val hmdSocket = ss.accept()
        val s = PeerSession(conn, host, scheduler, dialed = true).also { session = it }
        s.start()
        val hmd = Headset(hmdSocket)
        val hello = hmd.expect { true }
        assertEquals(Framing.CHANNEL_RECONNECT_HELLO, hello.channel)
        assertTrue(Framing.isReconnectHello(hello.payload))
        val req = hmd.expect { it.channel == 0 }
        val m = Rpc.decode(req.payload) as Rpc.Message.Req
        assertEquals(Rpc.CONNECT_PEER_SERVICE, m.req.cmdId)
        val c = ConnectPeerServiceReq.parseFrom(m.req.body)
        assertEquals("xre_test0001", c.serviceInfo.serviceId)
        assertEquals(1, c.serviceInfo.serviceTypeValue) // kStreamingServiceMRExternal
        hmdSocket.close()
    }
}
