package io.github.picoconnectandroid.session

/** `EventMessage.event_type` names (short protobuf message names) used by PICO Connect. */
object EventTypes {
    const val ALLOCATE_SWITCH_CHANNEL = "AllocateSwitchChannelEvent"
    const val RELEASE_SWITCH_CHANNEL = "ReleaseSwitchChannelEvent"
    const val SWITCH_TYPE_PICO_CONNECT = "PICOConnect"

    const val APPLY_CONNECT_PERMISSION_REQ = "ApplyConnectPermissionRequest"
    const val APPLY_CONNECT_PERMISSION_RESP = "ApplyConnectPermissionResponse"
    const val RESET_CONNECT_PERMISSION = "ResetConnectPermissionEvent"
    const val CONNECT_TO_EXTERNAL_DEVICE_REQ = "ConnectToExternalDeviceRequest"
    const val CONNECT_TO_EXTERNAL_DEVICE_RESP = "ConnectToExternalDeviceResponse"
    const val DISCONNECT_FROM_PEER_DEVICE_REQ = "DisconnectFromPeerDeviceRequest"
    const val DISCONNECT_FROM_PEER_DEVICE_RESP = "DisconnectFromPeerDeviceResponse"
    const val SET_STREAMING_SESSION_PARAM_REQ = "SetStreamingSessionParamRequest"
    const val SET_STREAMING_SESSION_PARAM_RESP = "SetStreamingSessionParamResponse"

    const val START_DISPLAY_DETECT_REQ = "StartDisplayDetectRequest"
    const val START_DISPLAY_DETECT_RESP = "StartDisplayDetectResponse"
    const val STOP_DISPLAY_DETECT_REQ = "StopDisplayDetectRequest"
    const val STOP_DISPLAY_DETECT_RESP = "StopDisplayDetectResponse"
    const val LAUNCH_DISPLAY_REQ = "LaunchDisplayRequest"
    const val LAUNCH_DISPLAY_RESP = "LaunchDisplayResponse"
    const val ADD_VIRTUAL_DISPLAY_REQ = "AddVirtualDisplayRequest"
    const val ADD_VIRTUAL_DISPLAY_RESP = "AddVirtualDisplayResponse"
    const val CLOSE_DISPLAY_REQ = "CloseDisplayRequest"
    const val CLOSE_DISPLAY_RESP = "CloseDisplayResponse"
    const val START_DISPLAY_STREAMING_REQ = "StartDisplayStreamingRequest"
    const val START_DISPLAY_STREAMING_RESP = "StartDisplayStreamingResponse"
    const val CHANGE_DISPLAY_STREAMING_PARAM_REQ = "ChangeDisplayStreamingParamRequest"
    const val CHANGE_DISPLAY_STREAMING_PARAM_RESP = "ChangeDisplayStreamingParamResponse"
    const val STOP_DISPLAY_STREAMING_REQ = "StopDisplayStreamingRequest"
    const val STOP_DISPLAY_STREAMING_RESP = "StopDisplayStreamingResponse"
    const val SET_DISPLAY_RESOLUTION_REQ = "SetDisplayResolutionRequest"
    const val SET_DISPLAY_RESOLUTION_RESP = "SetDisplayResolutionResponse"
    const val SET_PRIVACY_MODE_REQ = "SetPrivacyModeRequest"
    const val SET_PRIVACY_MODE_RESP = "SetPrivacyModeResponse"
    const val UPDATE_DISPLAY_LAYOUT = "UpdateDisplayLayoutEvent"
    const val GET_STEAMVR_STATE_REQ = "GetSteamVRStateRequest"

    // PC → headset keyboard & mouse sharing (PCH)
    const val INPUT_DEVICE_EVENT = "InputDeviceEvent"
    const val PCH_ENABLE = "PCHEnableEvent"
    const val PCH_ACTIVE = "PCHActiveEvent"
    const val PCH_REQUEST = "PCHRequestEvent"
    const val PCH_WINDOW_MAP = "PCHWindowMapEvent"

    // Headset input aimed at the host; this app never lets the headset control the phone.
    val IGNORED_INPUT = setOf(
        "MotionEvent", "MultiMotionEvent", "MultipleTouchEvent", "XRShellInputButtonEvent",
        "ClipboardUpdateEvent", "ChangeDisplayWindowLayoutEvent", "ChangeConfigEvent",
        "DynamicCommandEvent", "DesktopStreamingHmdEvent", "UpdateStreamingStatisticsEvent",
        "UpdateDesktopStreamingStatisticsEvent", "DeviceBatteryVolumesEvent", "ControllerStateEvent",
    )
}
