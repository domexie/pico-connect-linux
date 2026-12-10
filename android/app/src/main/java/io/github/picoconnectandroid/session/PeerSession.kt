package io.github.picoconnectandroid.session

import com.google.protobuf.ByteString
import com.google.protobuf.MessageLite
import io.github.picoconnectandroid.media.AudioStreamer
import io.github.picoconnectandroid.media.EncoderSettings
import io.github.picoconnectandroid.media.MediaPackets
import io.github.picoconnectandroid.net.Framing
import io.github.picoconnectandroid.net.Packet
import io.github.picoconnectandroid.net.PeerConnection
import io.github.picoconnectandroid.net.Rpc
import pico.proto.connect.AddVirtualDisplayRequest
import pico.proto.connect.AddVirtualDisplayResponse
import pico.proto.connect.ApplyConnectPermissionRequest
import pico.proto.connect.ApplyConnectPermissionResponse
import pico.proto.connect.ChangeDisplayStreamingParamRequest
import pico.proto.connect.ChangeDisplayStreamingParamResponse
import pico.proto.connect.CloseDisplayRequest
import pico.proto.connect.CloseDisplayResponse
import pico.proto.connect.ConnectToExternalDeviceRequest
import pico.proto.connect.ConnectToExternalDeviceResponse
import pico.proto.connect.DisconnectFromPeerDeviceRequest
import pico.proto.connect.DisconnectFromPeerDeviceResponse
import pico.proto.connect.DisplayInfo
import pico.proto.connect.DisplayStreamingParam
import pico.proto.connect.InputDeviceEvent
import pico.proto.connect.InputDeviceType
import pico.proto.connect.LaunchDisplayRequest
import pico.proto.connect.LaunchDisplayResponse
import pico.proto.connect.PCHActiveEvent
import pico.proto.connect.PCHEnableEvent
import pico.proto.connect.PCHRequestEvent
import pico.proto.connect.PCHWindowMapEvent
import pico.proto.connect.PICOConnectStateType
import pico.proto.connect.ResetConnectPermissionEvent
import pico.proto.connect.Resolution
import pico.proto.connect.SetDisplayResolutionRequest
import pico.proto.connect.SetDisplayResolutionResponse
import pico.proto.connect.SetPrivacyModeRequest
import pico.proto.connect.SetPrivacyModeResponse
import pico.proto.connect.SetStreamingSessionParamRequest
import pico.proto.connect.SetStreamingSessionParamResponse
import pico.proto.connect.StartDisplayDetectRequest
import pico.proto.connect.StartDisplayDetectResponse
import pico.proto.connect.StartDisplayStreamingRequest
import pico.proto.connect.StartDisplayStreamingResponse
import pico.proto.connect.StopDisplayDetectRequest
import pico.proto.connect.StopDisplayDetectResponse
import pico.proto.connect.StopDisplayStreamingRequest
import pico.proto.connect.StopDisplayStreamingResponse
import pico.proto.connect.StreamingContentType
import pico.proto.rpc.AllocateSwitchChannelEvent
import pico.proto.rpc.AudioCodecConfig
import pico.proto.rpc.AudioStream
import pico.proto.rpc.ClockSyncReq
import pico.proto.rpc.ClockSyncResp
import pico.proto.rpc.CompatibleConnectPeerServiceReq
import pico.proto.rpc.CompatibleConnectPeerServiceResp
import pico.proto.rpc.CompatibleServiceEventNotify
import pico.proto.rpc.ConnectPeerServiceReq
import pico.proto.rpc.ConnectPeerServiceResp
import pico.proto.rpc.ConnectionConfig
import pico.proto.rpc.ConnectionType
import pico.proto.rpc.CreateSessionReq
import pico.proto.rpc.CreateSessionResp
import pico.proto.rpc.DeviceInfo
import pico.proto.rpc.Direction
import pico.proto.rpc.DisconnectPeerServiceReq
import pico.proto.rpc.DisconnectPeerServiceResp
import pico.proto.rpc.EventMessage
import pico.proto.rpc.EventStream
import pico.proto.rpc.KeepAliveReq
import pico.proto.rpc.KeepAliveResp
import pico.proto.rpc.PackageConfig
import pico.proto.rpc.ReleaseSwitchChannelEvent
import pico.proto.rpc.Result
import pico.proto.rpc.SessionParam
import pico.proto.rpc.StreamingServiceType
import pico.proto.rpc.UpdateSessionStateReq
import pico.proto.rpc.UpdateSessionStateResp
import pico.proto.rpc.Vector
import pico.proto.rpc.VideoCodecConfig
import pico.proto.rpc.VideoStream
import java.util.UUID
import java.util.concurrent.atomic.AtomicInteger

/** Runs session work serially on one thread (a Handler on Android, an executor in tests). */
interface SessionScheduler {
    fun post(r: Runnable)
    fun postDelayed(r: Runnable, delayMs: Long)
}

/** What a session needs from the service that owns the screen capture and the UI state. */
interface SessionHost {
    val config: HostConfig
    fun log(msg: String)
    fun stateChanged()
    /** The phone screen as a PICO Connect display. */
    fun displayInfo(): DisplayInfo
    /** Whether the screen can be streamed (the user granted screen capture). */
    fun canStream(): Boolean
    /** Fit a requested stream to what this phone's encoder supports. */
    fun planVideo(width: Int, height: Int, fps: Int, bitrateKbps: Int): EncoderSettings
    /** Start mirroring for [owner]; stops any stream owned by another session. */
    fun startVideo(owner: PeerSession, settings: EncoderSettings, onFrame: (ByteArray, Boolean) -> Unit): EncoderSettings
    fun stopVideo(owner: PeerSession)
    fun requestKeyframe(owner: PeerSession)
    fun startAudio(owner: PeerSession, onChunk: (ByteArray) -> Unit)
    fun stopAudio(owner: PeerSession)
    /** True while the app is in the foreground with the mouse & keyboard captured. */
    fun inputCaptured(): Boolean
}

/**
 * One headset link: a port of the desktop-streaming and PCH (keyboard & mouse sharing) parts of
 * pico-connect-linux's `session.rs`. All methods run on [handler]'s thread.
 *
 * Channels: 0 carries `ps_rpc.StreamingServer` RPC; the "PICOConnect" switch channels carry raw
 * `EventMessage`s; dynamic channels carry video (with the headset's keyframe requests coming back
 * on them), the speaker / microphone PCM and the desktop event stream.
 */
class PeerSession(
    private val conn: PeerConnection,
    private val host: SessionHost,
    private val handler: SessionScheduler,
    private val dialed: Boolean,
) : PeerConnection.Listener {

    private enum class Role { SWITCH, VIDEO, AUDIO_SPEAKER, AUDIO_MIC, EVENT_STREAM }

    private val cfg get() = host.config
    private val nextReqId = AtomicInteger(1)
    private var nextChannel = 1
    private val roles = HashMap<Int, Role>()
    private var localSwitch: Int? = null
    private var remoteSwitch: Int? = null
    private var connectionId = UUID.randomUUID().toString()
    private var clockSeq = 1
    private var closed = false
    val isClosed get() = closed

    var hmdInfo: DeviceInfo? = null
        private set
    /** Channel-0 handshake done: the headset lists this phone. */
    var peerConnected = false
        private set
    /** The user pressed Connect on the headset. */
    var appConnected = false
        private set
    val peerAddr get() = conn.peerAddr

    // Desktop streaming state (one display: the phone screen, id "1").
    private var desktopSessionId: ByteArray? = null
    private var eventStream: EventStream? = null
    private var videoStream: VideoStream? = null
    private val videoTxChannel = AtomicInteger(0)
    private var audioStreams: List<AudioStream> = emptyList()
    private val speakerTxChannel = AtomicInteger(0)
    private val frameIndex = AtomicInteger(1)
    var streaming: EncoderSettings? = null
        private set

    // PCH: we asked the headset to take our mouse & keyboard / it confirmed.
    var pchRequested = false
        private set
    var pchActive = false
        private set
    private var lastPchRequestAt = 0L

    fun start() {
        conn.onVideoDropped = { host.requestKeyframe(this) }
        conn.start(this)
        handler.post {
            if (dialed) sendConnectPeerServiceReq()
            scheduleTimers()
        }
    }

    fun close() {
        conn.close()
    }

    // ---------------------------------------------------------------- transport callbacks

    override fun onPacket(conn: PeerConnection, pkt: Packet) {
        handler.post {
            if (closed) return@post
            try {
                handlePacket(pkt)
            } catch (e: Exception) {
                host.log("Packet error on ch ${pkt.channel}: ${e.message}")
            }
        }
    }

    override fun onClosed(conn: PeerConnection) {
        handler.post {
            if (closed) return@post
            closed = true
            teardownStreams()
            pchRequested = false
            pchActive = false
            appConnected = false
            peerConnected = false
            host.log("Headset link closed: ${conn.peerAddr}")
            host.stateChanged()
        }
    }

    private fun scheduleTimers() {
        handler.postDelayed(object : Runnable {
            override fun run() {
                if (closed) return
                if (peerConnected) {
                    val req = KeepAliveReq.newBuilder()
                        .setTimestamp(System.currentTimeMillis())
                        .setServiceId(cfg.serviceId)
                        .setConnectionId(connectionId)
                        .setServiceVersion(HostConfig.SERVICE_VERSION)
                        .build()
                    conn.send(Framing.CHANNEL_RPC_MAIN, Rpc.encodeRequest(Rpc.KEEP_ALIVE, nextReqId.getAndIncrement(), req))
                }
                handler.postDelayed(this, 5000)
            }
        }, 5000)
        handler.postDelayed(object : Runnable {
            override fun run() {
                if (closed) return
                if (peerConnected) {
                    val req = ClockSyncReq.newBuilder().setSequence(clockSeq++).setT1Us(nowUs()).build()
                    conn.send(Framing.CHANNEL_RPC_MAIN, Rpc.encodeRequest(Rpc.CLOCK_SYNC, nextReqId.getAndIncrement(), req))
                }
                handler.postDelayed(this, 3000)
            }
        }, 3000)
    }

    private fun handlePacket(pkt: Packet) {
        if (pkt.channel == Framing.CHANNEL_RPC_MAIN) {
            handleMainRpc(pkt.payload)
            return
        }
        // The headset's 2-byte keyframe request may come on our video channel or on the channel
        // number it assigned to the stream, which can collide with one of our other channels.
        if (pkt.payload.size == 2 && MediaPackets.isKeyframeRequest(pkt.payload)) {
            host.requestKeyframe(this)
            return
        }
        when (roles[pkt.channel]) {
            Role.SWITCH -> handleSwitchChannel(pkt.payload)
            Role.VIDEO, Role.AUDIO_MIC, Role.AUDIO_SPEAKER, Role.EVENT_STREAM, null -> Unit
        }
    }

    // ---------------------------------------------------------------- channel 0

    private fun sendConnectPeerServiceReq() {
        val req = ConnectPeerServiceReq.newBuilder()
            .setDeviceInfo(cfg.deviceInfo())
            .setServiceInfo(cfg.serviceInfo())
            .setConnectionId(connectionId)
            .setTelemetryTraceId(UUID.randomUUID().toString())
            .build()
        conn.send(Framing.CHANNEL_RPC_MAIN, Rpc.encodeRequest(Rpc.CONNECT_PEER_SERVICE, nextReqId.getAndIncrement(), req))
    }

    private fun respond(requestId: Int, body: MessageLite, errorCode: Int = 0) {
        conn.send(Framing.CHANNEL_RPC_MAIN, Rpc.encodeResponse(requestId, errorCode, body))
    }

    private fun handleMainRpc(payload: ByteArray) {
        when (val m = Rpc.decode(payload)) {
            is Rpc.Message.Req -> {
                val req = m.req
                val body = req.body
                when (req.cmdId) {
                    Rpc.CONNECT_PEER_SERVICE -> {
                        val c = ConnectPeerServiceReq.parseFrom(body)
                        if (c.hasServiceInfo() && c.serviceInfo.serviceType == StreamingServiceType.kStreamingServiceMRExternal) {
                            // Another PC-side host, not a headset.
                            respond(req.requestId, ConnectPeerServiceResp.newBuilder()
                                .setResult(result(-1, "peer is external PC host"))
                                .setDeviceInfo(cfg.deviceInfo()).setServiceInfo(cfg.serviceInfo())
                                .setConnectionId(connectionId).setTelemetryTraceId(c.telemetryTraceId).build())
                            return
                        }
                        hmdInfo = c.deviceInfo
                        if (c.connectionId.isNotEmpty()) connectionId = c.connectionId
                        markPeerConnected()
                        respond(req.requestId, ConnectPeerServiceResp.newBuilder()
                            .setResult(ok()).setDeviceInfo(cfg.deviceInfo()).setServiceInfo(cfg.serviceInfo())
                            .setConnectionId(connectionId).setTelemetryTraceId(c.telemetryTraceId).build())
                        ensureSwitchChannel()
                    }
                    Rpc.COMPATIBLE_CONNECT_PEER_SERVICE -> {
                        val c = CompatibleConnectPeerServiceReq.parseFrom(body)
                        hmdInfo = DeviceInfo.newBuilder().setDeviceId(c.deviceId).setDeviceName(c.deviceName)
                            .setDeviceOsType(c.deviceOsType).setDeviceVersion(c.serviceVersion).build()
                        markPeerConnected()
                        respond(req.requestId, CompatibleConnectPeerServiceResp.newBuilder()
                            .setResult(ok()).setServiceId(cfg.serviceId).setServiceName(HostConfig.SERVICE_NAME)
                            .setServiceVersion(HostConfig.SERVICE_VERSION).setDeviceId(cfg.deviceId)
                            .setDeviceName(cfg.deviceName).setDeviceOsType(cfg.deviceOsType).build())
                        ensureSwitchChannel()
                    }
                    Rpc.DISCONNECT_PEER_SERVICE -> {
                        DisconnectPeerServiceReq.parseFrom(body)
                        respond(req.requestId, DisconnectPeerServiceResp.newBuilder().setResult(ok())
                            .setServiceId(cfg.serviceId).setConnectionId(connectionId).build())
                        peerConnected = false
                        appConnected = false
                        teardownStreams()
                        resetPch()
                        host.stateChanged()
                    }
                    Rpc.KEEP_ALIVE -> {
                        val ka = KeepAliveReq.parseFrom(body)
                        respond(req.requestId, KeepAliveResp.newBuilder().setTimestamp(ka.timestamp)
                            .setServiceId(cfg.serviceId).setConnectionId(connectionId)
                            .setServiceVersion(HostConfig.SERVICE_VERSION).build())
                    }
                    Rpc.CLOCK_SYNC -> {
                        val t2 = nowUs()
                        val cs = ClockSyncReq.parseFrom(body)
                        respond(req.requestId, ClockSyncResp.newBuilder().setSequence(cs.sequence)
                            .setT1Us(cs.t1Us).setT2Us(t2).setT3Us(nowUs()).build())
                    }
                    Rpc.PROCESS_SERVICE_REQUEST -> {
                        val em = EventMessage.parseFrom(body)
                        val allocated = handleServiceEvent(em)
                        val okEm = EventMessage.newBuilder().setContents(ok().toByteString()).build()
                        respond(req.requestId, okEm)
                        if (allocated) {
                            ensureSwitchChannel()
                            sendResetConnectPermission()
                        }
                    }
                    Rpc.COMPATIBLE_CREATE_SESSION -> {
                        val cr = CreateSessionReq.parseFrom(body)
                        respond(req.requestId, CreateSessionResp.newBuilder().setResult(ok())
                            .setSessionId(cr.sessionParam.sessionId).build())
                    }
                    Rpc.COMPATIBLE_UPDATE_SESSION_STATE -> {
                        val up = UpdateSessionStateReq.parseFrom(body)
                        respond(req.requestId, UpdateSessionStateResp.newBuilder().setResult(ok())
                            .setSessionId(up.sessionParam.sessionId).build())
                    }
                    else -> respond(req.requestId, EventMessage.getDefaultInstance(), -1)
                }
            }
            is Rpc.Message.Resp -> {
                val body = m.resp.body
                if (!peerConnected) {
                    val c = runCatching { ConnectPeerServiceResp.parseFrom(body) }.getOrNull()
                    if (c != null && c.hasDeviceInfo()) {
                        if (c.hasServiceInfo() && c.serviceInfo.serviceType == StreamingServiceType.kStreamingServiceMRExternal) {
                            host.log("${conn.peerAddr} is another PC host, ignoring")
                            close()
                            return
                        }
                        hmdInfo = c.deviceInfo
                        markPeerConnected()
                        ensureSwitchChannel()
                    }
                }
            }
            is Rpc.Message.Notify -> when (m.cmdId) {
                Rpc.PROCESS_SERVICE_NOTIFY -> {
                    if (handleServiceEvent(EventMessage.parseFrom(m.body))) {
                        ensureSwitchChannel()
                        sendResetConnectPermission()
                    }
                }
                Rpc.COMPATIBLE_PROCESS_SERVICE_EVENT -> {
                    val ev = CompatibleServiceEventNotify.parseFrom(m.body)
                    if (ev.hasEvent()) handlePicoConnectEvent(ev.event)
                }
            }
            is Rpc.Message.Raw -> Unit
        }
    }

    private fun markPeerConnected() {
        if (!peerConnected) host.log("Headset found: ${hmdName()} (${conn.peerAddr})")
        peerConnected = true
        host.stateChanged()
    }

    /** Returns true when the headset just allocated its "PICOConnect" switch channel. */
    private fun handleServiceEvent(em: EventMessage): Boolean {
        when (eventName(em)) {
            EventTypes.ALLOCATE_SWITCH_CHANNEL -> {
                val ev = AllocateSwitchChannelEvent.parseFrom(em.contents)
                val isPc = ev.switchType.equals(EventTypes.SWITCH_TYPE_PICO_CONNECT, true) ||
                    ev.switchType.equals("pico_connect", true)
                if (isPc && ev.channelId in 1..253) {
                    remoteSwitch = ev.channelId
                    return true
                }
            }
            EventTypes.RELEASE_SWITCH_CHANNEL -> {
                val ev = ReleaseSwitchChannelEvent.parseFrom(em.contents)
                if (remoteSwitch == ev.channelId) remoteSwitch = null
            }
        }
        return false
    }

    private fun allocChannel(): Int {
        repeat(240) {
            val ch = nextChannel
            nextChannel = if (nextChannel >= 240) 1 else nextChannel + 1
            if (ch != 0 && !roles.containsKey(ch)) return ch
        }
        throw IllegalStateException("no free channels")
    }

    private fun ensureSwitchChannel(): Int {
        localSwitch?.let { return it }
        val ch = allocChannel()
        roles[ch] = Role.SWITCH
        localSwitch = ch
        val ev = AllocateSwitchChannelEvent.newBuilder()
            .setSwitchType(EventTypes.SWITCH_TYPE_PICO_CONNECT).setChannelId(ch).build()
        val em = Rpc.event(EventTypes.ALLOCATE_SWITCH_CHANNEL, ev)
        conn.send(Framing.CHANNEL_RPC_MAIN, Rpc.encodeRequest(Rpc.PROCESS_SERVICE_REQUEST, nextReqId.getAndIncrement(), em))
        return ch
    }

    /** Prompts the headset to send ApplyConnectPermissionRequest and list this phone. */
    private fun sendResetConnectPermission() {
        val ch = remoteSwitch ?: return
        val ev = ResetConnectPermissionEvent.newBuilder()
            .setReason(result(0x1000_03FD, "Init Connect Permission"))
            .setStateType(PICOConnectStateType.kPICOConnectStateIdle)
            .build()
        conn.send(ch, Rpc.event(EventTypes.RESET_CONNECT_PERMISSION, ev).toByteArray())
    }

    // ---------------------------------------------------------------- switch channel

    /** Switch channels carry raw serialized EventMessages. */
    private fun sendEvent(type: String, msg: MessageLite) {
        val ch = remoteSwitch ?: ensureSwitchChannel()
        conn.send(ch, Rpc.event(type, msg).toByteArray())
    }

    private fun handleSwitchChannel(payload: ByteArray) {
        val first = payload.firstOrNull()?.toInt()?.and(0xFF)
        if (first == 0x08 || first == 0x12 || first == 0x1A) {
            val em = runCatching { EventMessage.parseFrom(payload) }.getOrNull()
            if (em != null && !em.eventType.isEmpty &&
                em.eventType.toByteArray().all { it.toInt().toChar().let { c -> c.isLetterOrDigit() || c == '.' || c == '_' } }
            ) {
                handlePicoConnectEvent(em)
                return
            }
        }
        // Legacy EventServer framing.
        when (val m = Rpc.decode(payload)) {
            is Rpc.Message.Notify -> if (m.cmdId == Rpc.EVENT_NOTIFY) handlePicoConnectEvent(EventMessage.parseFrom(m.body))
            is Rpc.Message.Req -> if (m.req.cmdId == Rpc.EVENT_REQUEST) handlePicoConnectEvent(EventMessage.parseFrom(m.req.body))
            is Rpc.Message.Resp -> runCatching { EventMessage.parseFrom(m.resp.body) }.getOrNull()
                ?.takeIf { !it.eventType.isEmpty }?.let { handlePicoConnectEvent(it) }
            is Rpc.Message.Raw -> Unit
        }
    }

    private fun handlePicoConnectEvent(em: EventMessage) {
        val c = em.contents
        when (val type = eventName(em)) {
            EventTypes.APPLY_CONNECT_PERMISSION_REQ -> {
                val req = ApplyConnectPermissionRequest.parseFrom(c)
                if (req.hasDeviceInfo()) hmdInfo = req.deviceInfo
                host.log("Headset ${hmdName()} lists this phone")
                sendEvent(EventTypes.APPLY_CONNECT_PERMISSION_RESP, ApplyConnectPermissionResponse.newBuilder()
                    .setResult(ok()).setDeviceInfo(cfg.deviceInfo())
                    .setConnectionType(ConnectionType.kConnectionTcp)
                    .setStateType(PICOConnectStateType.kPICOConnectStateIdle)
                    .setAppInfo(cfg.appInfo()).setConfigJsonString(cfg.configJson()).build())
                host.stateChanged()
            }
            EventTypes.CONNECT_TO_EXTERNAL_DEVICE_REQ -> {
                val req = ConnectToExternalDeviceRequest.parseFrom(c)
                if (req.hasHmdDeviceInfo()) hmdInfo = req.hmdDeviceInfo
                appConnected = true
                host.log("Headset connected: ${hmdName()}" + if (req.isOnlyKmReverseControl) " (keyboard & mouse only)" else "")
                sendEvent(EventTypes.CONNECT_TO_EXTERNAL_DEVICE_RESP, ConnectToExternalDeviceResponse.newBuilder()
                    .setResult(ok()).setHmdDeviceInfo(hmdInfo ?: DeviceInfo.getDefaultInstance())
                    .setExternalDeviceInfo(cfg.deviceInfo())
                    .setConnectionType(ConnectionType.kConnectionTcp)
                    .setStateType(PICOConnectStateType.kPICOConnectStateConnected)
                    .setConfigJsonStr(cfg.configJson()).build())
                host.stateChanged()
                // Hand over mouse & keyboard right away if the app is capturing them.
                handler.postDelayed({ syncPch() }, 500)
            }
            EventTypes.DISCONNECT_FROM_PEER_DEVICE_REQ -> {
                DisconnectFromPeerDeviceRequest.parseFrom(c)
                appConnected = false
                resetPch()
                teardownStreams()
                host.log("Headset disconnected from this phone")
                sendEvent(EventTypes.DISCONNECT_FROM_PEER_DEVICE_RESP, DisconnectFromPeerDeviceResponse.newBuilder()
                    .setResult(ok()).setHmdDeviceInfo(hmdInfo ?: DeviceInfo.getDefaultInstance())
                    .setExternalDeviceInfo(cfg.deviceInfo())
                    .setConnectionType(ConnectionType.kConnectionTcp).build())
                host.stateChanged()
            }

            // ------------------------------------------------ displays
            EventTypes.START_DISPLAY_DETECT_REQ -> {
                val req = StartDisplayDetectRequest.parseFrom(c)
                val d = host.displayInfo()
                sendEvent(EventTypes.START_DISPLAY_DETECT_RESP, StartDisplayDetectResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(ok()).addDisplayInfos(d).build())
                val res = d.currentResolution
                sendEvent(EventTypes.PCH_WINDOW_MAP, PCHWindowMapEvent.newBuilder()
                    .setContainerId(d.displayId).setDisplayId(d.displayId).setDelete(false)
                    .setDesktopOriginX(0f).setDesktopOriginY(0f)
                    .setDesktopWidth(res.width).setDesktopHeight(res.height).build())
            }
            EventTypes.STOP_DISPLAY_DETECT_REQ -> {
                val req = StopDisplayDetectRequest.parseFrom(c)
                sendEvent(EventTypes.STOP_DISPLAY_DETECT_RESP, StopDisplayDetectResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(ok()).build())
            }
            EventTypes.LAUNCH_DISPLAY_REQ -> {
                val req = LaunchDisplayRequest.parseFrom(c)
                sendEvent(EventTypes.LAUNCH_DISPLAY_RESP, LaunchDisplayResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(ok()).setDisplayInfo(host.displayInfo()).build())
            }
            EventTypes.ADD_VIRTUAL_DISPLAY_REQ -> {
                val req = AddVirtualDisplayRequest.parseFrom(c)
                sendEvent(EventTypes.ADD_VIRTUAL_DISPLAY_RESP, AddVirtualDisplayResponse.newBuilder()
                    .setRequestId(req.requestId)
                    .setResult(result(-1, "Virtual displays are not supported on Android")).build())
            }
            EventTypes.CLOSE_DISPLAY_REQ -> {
                val req = CloseDisplayRequest.parseFrom(c)
                sendEvent(EventTypes.CLOSE_DISPLAY_RESP, CloseDisplayResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(ok()).addAllDisplayId(req.displayIdList).build())
            }
            EventTypes.SET_DISPLAY_RESOLUTION_REQ -> {
                val req = SetDisplayResolutionRequest.parseFrom(c)
                sendEvent(EventTypes.SET_DISPLAY_RESOLUTION_RESP, SetDisplayResolutionResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(ok()).setDisplayId(req.displayId)
                    .setResolution(req.resolution).build())
            }
            EventTypes.START_DISPLAY_STREAMING_REQ -> {
                val req = StartDisplayStreamingRequest.parseFrom(c)
                val applied = startDesktopStreaming(req.streamingParamsList)
                sendEvent(EventTypes.START_DISPLAY_STREAMING_RESP, StartDisplayStreamingResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(applied.first).addAllStreamingParams(applied.second).build())
            }
            EventTypes.CHANGE_DISPLAY_STREAMING_PARAM_REQ -> {
                val req = ChangeDisplayStreamingParamRequest.parseFrom(c)
                val applied = startDesktopStreaming(req.streamingParamsList)
                sendEvent(EventTypes.CHANGE_DISPLAY_STREAMING_PARAM_RESP, ChangeDisplayStreamingParamResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(applied.first).addAllStreamingParams(applied.second).build())
            }
            EventTypes.STOP_DISPLAY_STREAMING_REQ -> {
                val req = StopDisplayStreamingRequest.parseFrom(c)
                stopVideoOnly()
                // Tell the headset the desktop content is gone before answering, like the official
                // app, so it can switch to another mode afterwards.
                desktopSessionId?.let { sid ->
                    sendEvent(EventTypes.SET_STREAMING_SESSION_PARAM_REQ, SetStreamingSessionParamRequest.newBuilder()
                        .setRequestId(ByteString.copyFromUtf8(UUID.randomUUID().toString()))
                        .setContentType(StreamingContentType.kStreamingContentUndef)
                        .setSessionParam(sessionParam(sid, null))
                        .setConfigJson(ByteString.copyFromUtf8(cfg.configJson())).build())
                }
                sendEvent(EventTypes.STOP_DISPLAY_STREAMING_RESP, StopDisplayStreamingResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(ok()).build())
                host.stateChanged()
            }
            EventTypes.SET_PRIVACY_MODE_REQ -> {
                val req = SetPrivacyModeRequest.parseFrom(c)
                sendEvent(EventTypes.SET_PRIVACY_MODE_RESP, SetPrivacyModeResponse.newBuilder()
                    .setRequestId(req.requestId).setResult(ok()).setPrivacyMode(req.privacyMode).build())
            }
            EventTypes.SET_STREAMING_SESSION_PARAM_RESP -> {
                val resp = SetStreamingSessionParamResponse.parseFrom(c)
                if (resp.hasResult() && resp.result.resultCode != 0) {
                    host.log("Headset rejected stream setup: ${resp.result.description} (${resp.result.resultCode})")
                }
                if (resp.hasSessionParam()) retargetChannels(resp.sessionParam)
            }

            // ------------------------------------------------ PCH
            EventTypes.PCH_ACTIVE -> {
                val ev = PCHActiveEvent.parseFrom(c)
                if (ev.active) {
                    if (pchRequested) {
                        // 3-way handshake: PC request → headset PREPARE (active) → PC confirm.
                        sendEvent(EventTypes.PCH_ACTIVE, PCHActiveEvent.newBuilder().setActive(true).setShowCursor(false).build())
                        pchActive = true
                        host.log("Keyboard & mouse now control the headset")
                    } else {
                        // Unsolicited PREPARE while we are not capturing: reset it.
                        sendEvent(EventTypes.PCH_REQUEST, pchRequest(false))
                    }
                } else {
                    if (pchRequested || pchActive) host.log("Headset ended keyboard & mouse sharing")
                    pchRequested = false
                    pchActive = false
                }
                host.stateChanged()
            }
            EventTypes.PCH_ENABLE -> PCHEnableEvent.parseFrom(c).let { host.log("Headset PCH enable=${it.enable}") }
            EventTypes.PCH_REQUEST -> PCHRequestEvent.parseFrom(c)
            EventTypes.PCH_WINDOW_MAP -> Unit
            EventTypes.INPUT_DEVICE_EVENT -> Unit // headset keyboard aimed at the phone: ignored
            in EventTypes.IGNORED_INPUT -> Unit
            else -> host.log("Unhandled headset event: $type")
        }
    }

    // ---------------------------------------------------------------- desktop streaming

    private fun startDesktopStreaming(requested: List<DisplayStreamingParam>): Pair<Result, List<DisplayStreamingParam>> {
        val display = host.displayInfo()
        val p = requested.firstOrNull { it.displayId == display.displayId } ?: requested.firstOrNull()
            ?: DisplayStreamingParam.newBuilder().setDisplayId(display.displayId).build()
        if (!host.canStream()) {
            host.log("Headset asked for the screen, but screen capture is not granted")
            val r = result(-1, "Screen capture not granted on the Android device")
            return r to listOf(p.toBuilder().setReason(r).build())
        }
        stopVideoOnly()

        // Fit the requested size to the phone screen's aspect ratio.
        val screen = display.currentResolution
        val reqW = p.resolution.width.takeIf { it.isFinite() && it > 0 } ?: screen.width
        val reqH = p.resolution.height.takeIf { it.isFinite() && it > 0 } ?: screen.height
        val fit = minOf(reqW / screen.width, reqH / screen.height, 1f).coerceAtLeast(0.1f)
        val w = (screen.width * fit).toInt()
        val h = (screen.height * fit).toInt()
        val fpsReq = when {
            p.frameRate > 1000 -> (p.frameRate + 500) / 1000
            p.frameRate > 0 -> p.frameRate
            else -> cfg.fps
        }.coerceIn(15, cfg.fps.coerceAtLeast(15))
        val kbps = (if (p.bitrateKbps > 0) p.bitrateKbps else cfg.bitrateKbps).coerceIn(2_000, cfg.bitrateKbps.coerceAtLeast(2_000))

        val settings = try {
            host.planVideo(w, h, fpsReq, kbps)
        } catch (e: Exception) {
            host.log("No usable video encoder: ${e.message}")
            val r = result(-1, "No usable video encoder")
            return r to listOf(p.toBuilder().setReason(r).build())
        }

        val vch = allocChannel()
        roles[vch] = Role.VIDEO
        videoTxChannel.set(vch)
        val vs = VideoStream.newBuilder()
            .setStreamId(ByteString.copyFromUtf8(UUID.randomUUID().toString()))
            .setDescription(ByteString.copyFromUtf8(p.displayId))
            .setVideoCodecConfig(VideoCodecConfig.newBuilder()
                .setVideoCodecTypeValue(settings.codec.wire)
                .setWidth(settings.width).setHeight(settings.height)
                .setBitrateKbps(settings.bitrateKbps).setFps(settings.fps)
                .setSliceEnabled(false).setGop(settings.fps)
                .setBitDepth(VideoCodecConfig.VideoBitDepth.k8Bit))
            .setConnectionConfig(connCfg(Direction.kSend, vch))
            .setPackageConfig(PackageConfig.newBuilder().setPacketType(PackageConfig.PackageType.kDynamicExtension))
            .setRenderWidth(settings.width).setRenderHeight(settings.height)
            .setEffectiveWidth(settings.width).setEffectiveHeight(settings.height)
            .build()
        videoStream = vs

        if (audioStreams.isEmpty()) audioStreams = prepareAudioStreams()
        val es = eventStream ?: run {
            val ch = allocChannel()
            roles[ch] = Role.EVENT_STREAM
            EventStream.newBuilder()
                .setStreamId(ByteString.copyFromUtf8(UUID.randomUUID().toString()))
                .setConnectionConfig(connCfg(Direction.kSendAndReceive, ch)).build()
                .also { eventStream = it }
        }
        val sid = desktopSessionId ?: ByteString.copyFromUtf8(UUID.randomUUID().toString()).toByteArray()
            .also { desktopSessionId = it }

        sendEvent(EventTypes.SET_STREAMING_SESSION_PARAM_REQ, SetStreamingSessionParamRequest.newBuilder()
            .setRequestId(ByteString.copyFromUtf8(UUID.randomUUID().toString()))
            .setContentType(StreamingContentType.kStreamingContentDesktop)
            .setSessionParam(sessionParam(sid, vs))
            .setConfigJson(ByteString.copyFromUtf8(cfg.configJson()))
            .build())

        val used = try {
            host.startVideo(this, settings) { au, key -> sendFrame(au, key) }
        } catch (e: Exception) {
            host.log("Encoder start failed: ${e.message}")
            val r = result(-1, "Encoder start failed")
            return r to listOf(p.toBuilder().setReason(r).build())
        }
        streaming = used
        if (cfg.audio) {
            host.startAudio(this) { chunk ->
                val ch = speakerTxChannel.get()
                if (ch > 0) conn.send(ch, chunk)
            }
        }
        appConnected = true
        host.log("Streaming screen ${used.width}x${used.height}@${used.fps} ${used.codec}")
        host.stateChanged()
        val applied = p.toBuilder()
            .setResolution(Resolution.newBuilder().setWidth(used.width.toFloat()).setHeight(used.height.toFloat()).setScale(1.0))
            .setFrameRate(used.fps)
            .setBitrateKbps(used.bitrateKbps)
            .setReason(ok())
            .build()
        return ok() to listOf(applied)
    }

    private fun sendFrame(au: ByteArray, key: Boolean) {
        val ch = videoTxChannel.get()
        if (ch <= 0 || conn.isClosed) return
        val pkt = MediaPackets.dynamicExtension(frameIndex.getAndIncrement(), au, System.nanoTime(), System.currentTimeMillis())
        conn.sendVideo(ch, pkt, key)
    }

    private fun prepareAudioStreams(): List<AudioStream> {
        val spk = allocChannel()
        roles[spk] = Role.AUDIO_SPEAKER
        speakerTxChannel.set(spk)
        val mic = allocChannel()
        roles[mic] = Role.AUDIO_MIC
        val codec = AudioCodecConfig.newBuilder()
            .setAudioCodecType(AudioCodecConfig.AudioCodecType.kPcm)
            .setChannels(AudioStreamer.CHANNELS)
            .setSampleDepth(AudioStreamer.SAMPLE_DEPTH)
            .setSampleRate(AudioStreamer.SAMPLE_RATE)
            .build()
        val pkg = PackageConfig.newBuilder().setPacketType(PackageConfig.PackageType.kDynamic).build()
        return listOf(
            AudioStream.newBuilder().setStreamId(ByteString.copyFromUtf8(UUID.randomUUID().toString()))
                .setAudioCodecConfig(codec).setConnectionConfig(connCfg(Direction.kSend, spk)).setPackageConfig(pkg).build(),
            AudioStream.newBuilder().setStreamId(ByteString.copyFromUtf8(UUID.randomUUID().toString()))
                .setAudioCodecConfig(codec).setConnectionConfig(connCfg(Direction.kReceive, mic)).setPackageConfig(pkg).build(),
        )
    }

    private fun sessionParam(sid: ByteArray, video: VideoStream?): SessionParam {
        val b = SessionParam.newBuilder()
            .setSessionId(ByteString.copyFrom(sid))
            .setDescription(ByteString.copyFromUtf8("desktop"))
            .setConnectionType(ConnectionType.kConnectionTcp)
            .addAllAudioStreams(audioStreams)
        video?.let { b.addVideoStreams(it) }
        eventStream?.let { b.addEventStreams(it) }
        return b.build()
    }

    /** The headset may answer with its own channel numbers for our streams: send on those. */
    private fun retargetChannels(sp: SessionParam) {
        val vs = videoStream
        for (v in sp.videoStreamsList) {
            val ch = v.connectionConfig.channel
            if (vs != null && v.streamId == vs.streamId && ch > 0 && videoTxChannel.getAndSet(ch) != ch) {
                host.requestKeyframe(this)
            }
        }
        val spk = audioStreams.firstOrNull()
        for (a in sp.audioStreamsList) {
            val ch = a.connectionConfig.channel
            if (spk != null && a.streamId == spk.streamId && ch > 0) speakerTxChannel.set(ch)
        }
    }

    private fun stopVideoOnly() {
        host.stopVideo(this)
        host.stopAudio(this)
        videoStream?.let { roles.remove(it.connectionConfig.channel) }
        videoStream = null
        videoTxChannel.set(0)
        streaming = null
    }

    private fun teardownStreams() {
        stopVideoOnly()
        for (a in audioStreams) roles.remove(a.connectionConfig.channel)
        audioStreams = emptyList()
        speakerTxChannel.set(0)
        eventStream?.let { roles.remove(it.connectionConfig.channel) }
        eventStream = null
        desktopSessionId = null
    }

    // ---------------------------------------------------------------- PCH (phone keyboard & mouse → headset)

    private fun pchRequest(active: Boolean) = PCHRequestEvent.newBuilder()
        .setCursorScreenObjectId(host.displayInfo().displayId.toLongOrNull() ?: 1L)
        .setMousePositionX(0.5f).setMousePositionY(0.5f)
        .setActive(active).build()

    /** Start or stop handing our mouse & keyboard to the headset to match the capture state. */
    fun syncPch() {
        if (closed) return
        val want = appConnected && host.inputCaptured()
        if (want && !pchRequested) {
            val now = System.nanoTime() / 1_000_000
            if (now - lastPchRequestAt < 1000) return
            lastPchRequestAt = now
            pchRequested = true
            sendEvent(EventTypes.PCH_REQUEST, pchRequest(true))
            host.log("Asking headset to take keyboard & mouse")
            host.stateChanged()
        } else if (!want && pchRequested) {
            sendEvent(EventTypes.PCH_REQUEST, pchRequest(false))
            releaseHmdInputDevice()
            pchRequested = false
            pchActive = false
            host.log("Keyboard & mouse returned to the phone")
            host.stateChanged()
        }
    }

    private fun resetPch() {
        pchRequested = false
        pchActive = false
    }

    /** `kInputDeviceNone` makes the headset drop its virtual input device, releasing held keys. */
    private fun releaseHmdInputDevice() {
        sendEvent(EventTypes.INPUT_DEVICE_EVENT, InputDeviceEvent.newBuilder().setType(InputDeviceType.kInputDeviceNone).build())
    }

    /** Forward one input event; re-requests PCH if the headset had ended it. */
    fun sendInput(ev: InputDeviceEvent) {
        if (closed || !appConnected) return
        if (!pchRequested) {
            syncPch()
            if (!pchRequested) return
        }
        sendEvent(EventTypes.INPUT_DEVICE_EVENT, ev)
    }

    // ---------------------------------------------------------------- helpers

    fun hmdName(): String = hmdInfo?.deviceName?.takeIf { it.isNotEmpty() } ?: "PICO"

    private fun eventName(em: EventMessage): String = em.eventType.toStringUtf8().substringAfterLast('.')

    private fun connCfg(dir: Direction, ch: Int) = ConnectionConfig.newBuilder()
        .setConnectionType(ConnectionType.kConnectionTcp).setDirection(dir).setChannel(ch).build()

    companion object {
        fun ok(): Result = Result.newBuilder().setResultCode(0).setDescription("Success").build()
        fun result(code: Int, desc: String): Result = Result.newBuilder().setResultCode(code).setDescription(desc).build()
        private fun nowUs() = System.currentTimeMillis() * 1000

        fun mouseMove(dx: Int, dy: Int): InputDeviceEvent = InputDeviceEvent.newBuilder()
            .setType(InputDeviceType.kInputDeviceMouse).setKeycode(100)
            .setRelative(Vector.newBuilder().setX(dx.toFloat()).setY(dy.toFloat())).build()

        fun mouseButton(btn: Int, down: Boolean): InputDeviceEvent = InputDeviceEvent.newBuilder()
            .setType(InputDeviceType.kInputDeviceMouse).setKeycode(btn).setDown(down).build()

        fun wheel(h: Int, v: Int): InputDeviceEvent = InputDeviceEvent.newBuilder()
            .setType(InputDeviceType.kInputDeviceMouse).setKeycode(101)
            .setRelative(Vector.newBuilder().setX(h.toFloat()).setY(v.toFloat())).build()

        fun key(evdev: Int, down: Boolean): InputDeviceEvent = InputDeviceEvent.newBuilder()
            .setType(InputDeviceType.kInputDeviceKeyboardUInput).setKeycode(evdev).setDown(down).build()
    }
}
