package io.github.picoconnectandroid.net

import com.google.protobuf.ByteString
import com.google.protobuf.MessageLite
import pico.proto.rpc.EventMessage
import pico.proto.rpc.Request
import pico.proto.rpc.Response

/**
 * `ps_rpc::Rpc` wire format on channel 0. The high nibble of the first byte selects the kind:
 * 1 raw, 2 notify (`[0x2000 | cmd_id : be16][body]`), 3 request, 4 response.
 */
object Rpc {
    // StreamingServer command ids (channel 0)
    const val CONNECT_PEER_SERVICE = 101
    const val DISCONNECT_PEER_SERVICE = 102
    const val PROCESS_SERVICE_REQUEST = 201
    const val COMPATIBLE_CONNECT_PEER_SERVICE = 1001
    const val COMPATIBLE_CREATE_SESSION = 2001
    const val COMPATIBLE_UPDATE_SESSION_STATE = 2002
    const val KEEP_ALIVE = 3001
    const val CLOCK_SYNC = 3002

    const val PROCESS_SERVICE_NOTIFY = 202
    const val COMPATIBLE_UPDATE_CLIENT_INFO = 2003
    const val COMPATIBLE_PROCESS_SERVICE_EVENT = 2004

    // EventServer command ids
    const val EVENT_REQUEST = 101
    const val EVENT_NOTIFY = 201

    sealed class Message {
        class Raw(val body: ByteArray) : Message()
        class Notify(val cmdId: Int, val body: ByteArray) : Message()
        class Req(val req: Request) : Message()
        class Resp(val resp: Response) : Message()
    }

    fun encodeNotify(cmdId: Int, body: ByteArray): ByteArray {
        val hdr = 0x2000 or (cmdId and 0x0FFF)
        val out = ByteArray(2 + body.size)
        out[0] = (hdr ushr 8).toByte()
        out[1] = hdr.toByte()
        body.copyInto(out, 2)
        return out
    }

    fun encodeRequest(cmdId: Int, requestId: Int, body: MessageLite): ByteArray {
        val req = Request.newBuilder().setCmdId(cmdId).setRequestId(requestId)
            .setBody(body.toByteString()).build()
        return byteArrayOf(0x30) + req.toByteArray()
    }

    fun encodeResponse(requestId: Int, errorCode: Int, body: MessageLite): ByteArray {
        val resp = Response.newBuilder().setRequestId(requestId).setErrorCode(errorCode)
            .setBody(body.toByteString()).build()
        return byteArrayOf(0x40) + resp.toByteArray()
    }

    fun decode(payload: ByteArray): Message {
        require(payload.isNotEmpty()) { "empty RPC payload" }
        return when ((payload[0].toInt() and 0xFF) ushr 4) {
            1 -> Message.Raw(payload.copyOfRange(1, payload.size))
            2 -> {
                require(payload.size >= 2) { "truncated notify" }
                val hdr = ((payload[0].toInt() and 0xFF) shl 8) or (payload[1].toInt() and 0xFF)
                Message.Notify(hdr and 0x0FFF, payload.copyOfRange(2, payload.size))
            }
            3 -> Message.Req(Request.parseFrom(ByteString.copyFrom(payload, 1, payload.size - 1)))
            4 -> Message.Resp(Response.parseFrom(ByteString.copyFrom(payload, 1, payload.size - 1)))
            else -> throw IllegalArgumentException("unknown RPC type nibble")
        }
    }

    fun event(eventType: String, msg: MessageLite): EventMessage =
        EventMessage.newBuilder()
            .setEventId(0)
            .setEventType(ByteString.copyFromUtf8(eventType))
            .setContents(msg.toByteString())
            .build()
}
