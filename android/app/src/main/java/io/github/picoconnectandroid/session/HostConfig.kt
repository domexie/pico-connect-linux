package io.github.picoconnectandroid.session

import android.content.Context
import android.os.Build
import io.github.picoconnectandroid.media.VideoCodec
import org.json.JSONArray
import org.json.JSONObject
import pico.proto.connect.PICOConnectAppInfo
import pico.proto.rpc.DeviceInfo
import pico.proto.rpc.ServiceInfo
import pico.proto.rpc.StreamingServiceType
import java.util.UUID

/** How this phone presents itself to the headset and how it streams. */
data class HostConfig(
    val serviceId: String,
    val deviceId: String,
    val deviceName: String,
    val codec: VideoCodec,
    val fps: Int,
    val bitrateKbps: Int,
    val audio: Boolean,
    val mouseSensitivity: Float,
    val scrollSpeed: Float,
    val tcpPort: Int = 56137,
) {
    /** Headsets only enable desktop streaming for hosts that report "Windows". */
    val deviceOsType = "Windows"

    fun deviceInfo(): DeviceInfo = DeviceInfo.newBuilder()
        .setDeviceId(deviceId)
        .setDeviceName(deviceName)
        .setDeviceOsType(deviceOsType)
        .setDeviceVersion("10.0.22631")
        .build()

    fun serviceInfo(): ServiceInfo = ServiceInfo.newBuilder()
        .setServiceId(serviceId)
        .setServiceName(SERVICE_NAME)
        .setServiceVersion(SERVICE_VERSION)
        .setServiceType(StreamingServiceType.kStreamingServiceMRExternal)
        .build()

    fun appInfo(): PICOConnectAppInfo = PICOConnectAppInfo.newBuilder()
        .setAppVersionCode(10)
        .setAppVersionName("20.6.7.8")
        .setPlatformType("win32")
        .setPlatformVersionName("10.0.22631")
        .setCpuModel((if (Build.VERSION.SDK_INT >= 31) "${Build.SOC_MANUFACTURER} ${Build.SOC_MODEL}" else Build.HARDWARE) + " (Android)")
        .setMemorySize("8 GB")
        .setGraphicsCard("Android MediaCodec")
        .setDeviceId(com.google.protobuf.ByteString.copyFromUtf8(deviceId))
        .build()

    /** The `{"game", "desktop", "connect", "audio"}` config JSON the official PC app sends. */
    fun configJson(): String {
        val game = JSONObject()
            .put("resolution", JSONObject().put("width", 3840).put("height", 3840))
            .put("bitrateMbps", 100)
            .put("autoBitrate", false)
            .put("codec", if (codec == VideoCodec.H265) "hevc" else "avc")
            .put("bitDepth", 8)
            .put("bright", 1)
            .put("saturation", 1.2)
            .put("contrast", 1)
            .put("sharpenRate", 0.2)
            .put("colorMode", "default")
            .put("gamma", 0.9)
            .put("frameBuffer", true)
            .put("asw", false)
            .put("superResolution", false)
            .put("dpMode", 0)
            .put("faceTrackingMode", 0)
            .put("faceTrackingTransferProtocol", 0)
            .put("controllerSensitivity", 25)
            .put("hmdSensitivity", 33)
            .put("performancePanel", false)
            .put("handTracking", false)
        return JSONObject()
            .put("game", game)
            .put("desktop", JSONObject()
                .put("sharpenRate", 0.0)
                .put("mipmapBias", -0.25)
                .put("clipboard", false)
                .put("privacyMode", false))
            .put("connect", JSONObject()
                .put("autoConnect", true)
                .put("verification", false)
                .put("token", "")
                .put("confirmWirelessConnect", false)
                .put("autoKmReverseControl", true))
            .put("audio", JSONObject()
                .put("mic", false)
                .put("micVolume", 50)
                .put("output", "both")
                .put("changeDefaultMic", false)
                .put("micDenoise", true)
                .put("desktopSpatialAudioEnabled", false))
            .put("virtualDisplays", JSONArray())
            .toString()
    }

    companion object {
        const val SERVICE_NAME = "StreamingServiceExternal"
        const val SERVICE_VERSION = "2.5.6.7"
        private const val PREFS = "host"

        fun load(ctx: Context): HostConfig {
            val p = ctx.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
            if (!p.contains("device_id")) {
                p.edit().putString("device_id", UUID.randomUUID().toString()).apply()
            }
            val defaultName = "${Build.MODEL} (Android)"
            return HostConfig(
                // A fresh service id per start, like the official app; "xre_" ids are ignored by
                // headsets as peers, so they never dial us back as if we were a headset.
                serviceId = "xre_" + UUID.randomUUID().toString().substring(0, 8),
                deviceId = p.getString("device_id", null)!!,
                deviceName = p.getString("device_name", null)?.takeIf { it.isNotBlank() } ?: defaultName,
                codec = runCatching { VideoCodec.valueOf(p.getString("codec", "H265")!!) }.getOrDefault(VideoCodec.H265),
                fps = p.getInt("fps", 60),
                bitrateKbps = p.getInt("bitrate_kbps", 20_000),
                audio = p.getBoolean("audio", true),
                mouseSensitivity = p.getFloat("mouse_sensitivity", 1.0f),
                scrollSpeed = p.getFloat("scroll_speed", 1.0f),
            )
        }

        fun save(ctx: Context, name: String, codec: VideoCodec, fps: Int, bitrateKbps: Int, audio: Boolean, sens: Float, scroll: Float) {
            ctx.getSharedPreferences(PREFS, Context.MODE_PRIVATE).edit()
                .putString("device_name", name)
                .putString("codec", codec.name)
                .putInt("fps", fps)
                .putInt("bitrate_kbps", bitrateKbps)
                .putBoolean("audio", audio)
                .putFloat("mouse_sensitivity", sens)
                .putFloat("scroll_speed", scroll)
                .apply()
        }
    }
}
