// PICO Connect Linux OpenVR Driver (driver_pico_linux.so)
//
// Implements OpenVR:
//   - IServerTrackedDeviceProvider_004
//   - ITrackedDeviceServerDriver_005
//   - IVRDisplayComponent_003
//   - IVRDriverDirectModeComponent_009  (New SteamVR Linux Direct-Mode Capture API!)
//   - IVRIPCResourceManagerClient_003   (Vulkan OPAQUE_FD shared swapchain textures)
//   - IVRDriverInput_005
//
// Communicates with `pico-connect-linux` over Unix paths inside `$HOME/.local/share/pico-connect-linux/`
// (shared seamlessly across NixOS host, Steam bubblewrap sandbox, and uu-netns):
//   - `vr-bridge.sock`: 6DoF poses, controller inputs, FOV/IPD -> vrserver, haptics <- vrserver
//   - `vr-frames.shm`:  seqlock mmap stereo frame buffer written directly by Present()!

#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>
#include <openvr_driver.h>

#include "dp_direct_output.h"
#include "nvenc_direct.h"
#include "hand_gestures.h"
#include "swap_index.h"
#include "stream_aadt_spv.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <cstdarg>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>

namespace {

constexpr uint32_t kBridgeMagic = 0x5049434Fu; // "PICO"
constexpr uint32_t kBridgeVersion = 9u;
constexpr uint32_t kShmMagic = 0x50564B46u;    // "PVKF"
constexpr uint32_t kEncodedMagic = 0x50454E43u; // "PENC"
constexpr size_t kShmHeaderSize = 128;
// 256 MiB stereo RGBA8 SHM slot (supports up to 5792x5792 per eye raw, plus GPU blit-downscale
// for even higher 6xxx/8xxx SteamVR supersampled swapchains without ever dropping frames).
constexpr size_t kShmSlotCapacity = 256u * 1024u * 1024u;
constexpr size_t kShmTotalSize = kShmHeaderSize + kShmSlotCapacity;
constexpr size_t kHandJointCount = 26;
constexpr size_t kOpenVrBoneCount = 31;

// Must match `BridgeHandData` in `src/vr/steamvr_bridge.rs` (792 bytes).
struct BridgeHandData {
    uint32_t active;
    uint32_t aim_valid;
    float aim_pos[3];
    float aim_rot[4]; // x, y, z, w
    float pinch_index;
    float pinch_middle;
    float pinch_ring;
    float pinch_little;
    float grasp_value;
    float click_strength;
    uint32_t joint_valid_mask;
    float joint_pos[kHandJointCount][3];
    float joint_rot[kHandJointCount][4]; // x, y, z, w
};
static_assert(sizeof(BridgeHandData) == 792, "BridgeHandData must be 792 bytes");

// The headset only reports live hand joints while its active input device is hands, so a valid
// wrist/palm joint is the input-mode signal (not "controllers inactive", see `hg::HandPriority`).
inline bool HandDataLive(const BridgeHandData& hand) {
    return hand.active != 0 && (hand.joint_valid_mask & ((1u << 0) | (1u << 1))) != 0;
}

// Must match `BridgeTrackingPacket` in `src/vr/steamvr_bridge.rs` (2016 bytes).
struct BridgeTrackingPacket {
    uint32_t magic;
    uint32_t version;
    int64_t timestamp_ns;
    uint32_t hmd_active;
    float hmd_pos[3];
    float hmd_rot[4]; // x, y, z, w
    float hmd_lin_vel[3];
    float hmd_ang_vel[3];
    float ipd;
    float refresh_rate;
    uint32_t eye_width;
    uint32_t eye_height;
    uint32_t dp_mode;
    uint32_t dp_rotation;
    uint32_t enc_codec;        // 0 = SHM fallback, 1 = H264, 2 = H265, 3 = AV1
    uint32_t enc_bitrate_kbps; // per-eye bitrate in kbps
    uint32_t enc_force_idr_seq;
    uint32_t dp_relink_seq;    // bumped by the GUI to restart the DP output (fresh link start)
    float left_gaze[2];
    float right_gaze[2];
    float left_fov[4];
    float right_fov[4];
    uint32_t left_active;
    float left_pos[3];
    float left_rot[4];
    float left_lin_vel[3];
    float left_ang_vel[3];
    uint32_t left_buttons;
    float left_joy_x;
    float left_joy_y;
    float left_trigger;
    float left_grip;
    uint32_t right_active;
    float right_pos[3];
    float right_rot[4];
    float right_lin_vel[3];
    float right_ang_vel[3];
    uint32_t right_buttons;
    float right_joy_x;
    float right_joy_y;
    float right_trigger;
    float right_grip;
    BridgeHandData left_hand;
    BridgeHandData right_hand;
    uint32_t eye_to_head_valid;
    uint32_t eye_to_head_pad;
    float left_eye_pos[3];
    float left_eye_rot[4]; // x, y, z, w
    float right_eye_pos[3];
    float right_eye_rot[4]; // x, y, z, w
    // Battery levels in [0.0, 1.0] for the headset and the controllers.
    float hmd_battery;
    float left_battery;
    float right_battery;
    uint32_t battery_pad;
    // Controller linear acceleration (m/s^2), filled into the SteamVR pose like the official driver.
    float left_lin_acc[3];
    float right_lin_acc[3];
    // Combined eye gaze for SteamVR's `/eyetracking` input: unit direction in head space
    // (-Z forward, +Y up), meaningful when `gaze_valid` is 1.
    uint32_t gaze_valid;
    float gaze_dir[3];
};
static_assert(sizeof(BridgeTrackingPacket) == 2016, "BridgeTrackingPacket must be 2016 bytes");

// Wire header sent over `vr-encoded.sock` (followed immediately by `payload_len` NAL/OBU bytes).
// Must match `EncodedEyePacketHeader` in `src/vr/steamvr_bridge.rs` (104 bytes).
struct EncodedEyePacketHeader {
    uint32_t magic;
    uint32_t eye;           // 0 = left_eye, 1 = right_eye
    uint32_t frame_index;   // strictly paired left/right frame index
    uint32_t codec;         // 1 = H264, 2 = H265, 3 = AV1
    uint32_t width;
    uint32_t height;
    uint32_t payload_len;
    uint32_t flags;         // bit 0 = IDR
    float orientation[4];   // x, y, z, w
    float position[3];      // x, y, z
    float gaze[2];          // normalized 0..1
    uint32_t pad;
    int64_t pose_ts_ns;
    int64_t capture_ts_ns;
    int64_t encode_start_ms;
    int64_t encode_finish_ms;
};
static_assert(sizeof(EncodedEyePacketHeader) == 104, "EncodedEyePacketHeader must be 104 bytes");

struct BridgeHapticPacket {
    uint32_t magic;
    uint32_t side; // 1 = Left, 2 = Right
    float amplitude;
    float duration;
    float frequency;
};

// Driver -> GUI, same size as BridgeHapticPacket (the GUI reads fixed 20-byte records).
constexpr uint32_t kDpStatusMagic = 0x50445354u; // "PDST"
struct BridgeDpStatusPacket {
    uint32_t magic;
    uint32_t status;    // pico_dp::DpDirectOutput::kStatus*
    uint32_t modesets;  // full modesets so far
    uint32_t reserved[2];
};
static_assert(sizeof(BridgeDpStatusPacket) == sizeof(BridgeHapticPacket), "bridge records are 20 bytes");

struct ShmFrameHeader {
    uint32_t magic;
    uint32_t version;
    std::atomic<uint64_t> seq;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t format; // 1 = RGBA8, 2 = BGRA8
    int64_t timestamp_ns;
    float left_gaze[2];
    float right_gaze[2];
    uint8_t reserved[72];
};
static_assert(sizeof(ShmFrameHeader) == kShmHeaderSize, "ShmFrameHeader must be 128 bytes");

constexpr uint32_t kAadtHighResThreshold = 3000u;

inline uint32_t Align64(uint32_t v) {
    return std::max<uint32_t>(320u, (v + 31u) & ~63u);
}

inline uint32_t CalcStreamAadtDim(uint32_t render_dim, bool large_size) {
    uint32_t raw = large_size ? (render_dim * 5u) / 12u : (render_dim / 2u);
    return Align64(raw);
}

struct StreamAadtPush {
    float bounds[4];     // uMin, uMax, vMin, vMax
    float gaze[2];       // normalized 0..1
    int32_t large_size;  // 1 if render_w >= 3000 else 0
    int32_t decode_srgb; // 1 if source is UNORM holding sRGB values
};
static_assert(sizeof(StreamAadtPush) == 32, "StreamAadtPush must be 32 bytes");

// KeyStateBitmask from ps_common.pdb
constexpr uint32_t kBtnAXClick = 1u << 0;
constexpr uint32_t kBtnAXTouch = 1u << 1;
constexpr uint32_t kBtnBYClick = 1u << 2;
constexpr uint32_t kBtnBYTouch = 1u << 3;
constexpr uint32_t kBtnRockerTouch = 1u << 4;
constexpr uint32_t kBtnRockerClick = 1u << 5;
constexpr uint32_t kBtnTriggerClick = 1u << 6;
constexpr uint32_t kBtnTriggerTouch = 1u << 7;
constexpr uint32_t kBtnHomeClick = 1u << 8;
constexpr uint32_t kBtnGripClick = 1u << 9;
constexpr uint32_t kBtnMenuClick = 1u << 12;
constexpr uint32_t kBtnThumbrestTouch = 1u << 13;

std::string GetDataDir() {
    const char* home = std::getenv("HOME");
    if (!home) home = "/tmp";
    std::string base = std::string(home) + "/.local/share/pico-connect-linux";
    ::mkdir((std::string(home) + "/.local").c_str(), 0755);
    ::mkdir((std::string(home) + "/.local/share").c_str(), 0755);
    ::mkdir(base.c_str(), 0755);
    return base;
}

std::string GetBridgeSocketPath() { return GetDataDir() + "/vr-bridge.sock"; }
std::string GetShmFramePath() { return GetDataDir() + "/vr-frames.shm"; }
std::string GetEncodedSocketPath() { return GetDataDir() + "/vr-encoded.sock"; }
std::string GetDriverConfigPath() { return GetDataDir() + "/driver-config.txt"; }

// Eye gaze is offered to SteamVR apps unless `PICO_STEAMVR_EYE_TRACKING=0` (read once, at HMD
// activation).
bool SteamVrEyeTrackingEnabled() {
    const char* env = std::getenv("PICO_STEAMVR_EYE_TRACKING");
    return !(env && env[0] == '0');
}

// Wi-Fi streaming ET-AADT follows the eye-tracking gaze unless `PICO_STREAM_LIVE_GAZE=0` or the
// `stream-live-gaze` file (written by the GUI / CLI) holds 0. The file is re-read at most once a
// second, so switching it needs no SteamVR restart.
bool StreamLiveGazeEnabled() {
    if (const char* env = std::getenv("PICO_STREAM_LIVE_GAZE")) return env[0] != '0';
    static std::atomic<int64_t> next_check_ns{0};
    static std::atomic<bool> enabled{true};
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();
    if (now >= next_check_ns.load(std::memory_order_relaxed)) {
        next_check_ns.store(now + 1000000000LL, std::memory_order_relaxed);
        int v = 1;
        if (FILE* fp = std::fopen((GetDataDir() + "/stream-live-gaze").c_str(), "r")) {
            if (std::fscanf(fp, "%d", &v) != 1) v = 1;
            std::fclose(fp);
        }
        enabled.store(v != 0, std::memory_order_relaxed);
    }
    return enabled.load(std::memory_order_relaxed);
}

// Keep the previous streaming gaze until the new one moves more than the deadband.
// With `PICO_STREAM_GAZE_TRACE=1`: one vrserver.txt line per move of the streaming foveation
// centre (at most 10 a second), with the direction relative to straight ahead, to check that the
// sharp region follows the eyes.
void LogStreamGazeMove(const float used_l[2], const float used_r[2], const float raw_l[2],
                       const float raw_r[2]) {
    static const bool trace = [] {
        const char* env = std::getenv("PICO_STREAM_GAZE_TRACE");
        return env && env[0] == '1';
    }();
    if (!trace) return;
    static std::chrono::steady_clock::time_point last{};
    const auto now = std::chrono::steady_clock::now();
    if (now - last < std::chrono::milliseconds(100)) return;
    last = now;
    auto* log = vr::VRDriverLog();
    if (!log) return;
    // Straight ahead is about (0.5986, 0.5) / (0.4014, 0.5) per eye, so the mean is ~(0.5, 0.5);
    // y grows downwards.
    const float dx = (raw_l[0] + raw_r[0]) * 0.5f - 0.5f;
    const float dy = (raw_l[1] + raw_r[1]) * 0.5f - 0.5f;
    const char* dir = "centre";
    if (std::max(std::fabs(dx), std::fabs(dy)) > 0.04f) {
        dir = std::fabs(dx) >= std::fabs(dy) ? (dx > 0 ? "right" : "left") : (dy > 0 ? "down" : "up");
    }
    char msg[256];
    std::snprintf(msg, sizeof(msg),
                  "[pico_linux] Gaze move: dir=%s used L=[%.3f,%.3f] R=[%.3f,%.3f] raw L=[%.3f,%.3f] "
                  "R=[%.3f,%.3f]\n",
                  dir, used_l[0], used_l[1], used_r[0], used_r[1], raw_l[0], raw_l[1], raw_r[0],
                  raw_r[1]);
    log->Log(msg);
}

// Returns whether the held gaze moved.
bool HoldStreamGaze(float held[2], float gaze[2]) {
    constexpr float kDeadband = 0.02f;
    if (std::fabs(gaze[0] - held[0]) > kDeadband || std::fabs(gaze[1] - held[1]) > kDeadband) {
        held[0] = gaze[0];
        held[1] = gaze[1];
        return true;
    }
    gaze[0] = held[0];
    gaze[1] = held[1];
    return false;
}

// PipeWire node ids and names of the headset audio devices, published by the GUI in
// `audio-nodes.txt` while audio streams ("playback=<id> <name>", "recording=<id> <name>"; absent or
// 0 when not streaming).
struct AudioNodes {
    int32_t playback = 0;
    int32_t recording = 0;
    std::string playback_name;
    std::string recording_name;
    bool operator==(const AudioNodes&) const = default;
};

AudioNodes ReadAudioNodes() {
    AudioNodes n;
    if (FILE* fp = std::fopen((GetDataDir() + "/audio-nodes.txt").c_str(), "r")) {
        char line[256];
        while (std::fgets(line, sizeof(line), fp)) {
            int id = 0;
            char name[200] = {};
            if (std::sscanf(line, "playback=%d %199s", &id, name) >= 1) {
                n.playback = id;
                n.playback_name = name;
            } else if (std::sscanf(line, "recording=%d %199s", &id, name) >= 1) {
                n.recording = id;
                n.recording_name = name;
            }
        }
        std::fclose(fp);
    }
    if (n.playback <= 0) n.playback_name.clear();
    if (n.recording <= 0) n.recording_name.clear();
    return n;
}

// Live gaze for the streaming ET-AADT warp: the centre without eye data (0, 0 / NaN), else
// clamped to [0.375, 0.625] like the official PICO Connect, which keeps the warp borders
// inside the image.
void SanitizeStreamGaze(const float in[2], float out[2]) {
    if (!std::isfinite(in[0]) || !std::isfinite(in[1]) || (in[0] == 0.0f && in[1] == 0.0f)) {
        out[0] = out[1] = 0.5f;
        return;
    }
    out[0] = std::clamp(in[0], 0.375f, 0.625f);
    out[1] = std::clamp(in[1], 0.375f, 0.625f);
}

// The headset model the server recognised (`headset-model.txt`, first line), e.g. "PICO Space Pro".
std::string LoadHeadsetModelName() {
    std::string name = "PICO";
    FILE* f = std::fopen((GetDataDir() + "/headset-model.txt").c_str(), "r");
    if (!f) return name;
    char line[128]{};
    if (std::fgets(line, sizeof(line), f)) {
        std::string s(line);
        while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
        if (!s.empty()) name = s;
    }
    std::fclose(f);
    return name;
}

void LoadDriverDisplayConfig(uint32_t& eye_w, uint32_t& eye_h, float& fps,
                             uint32_t& dp_mode, uint32_t& dp_rotation) {
    FILE* f = std::fopen(GetDriverConfigPath().c_str(), "r");
    if (!f) return;
    char line[128]{};
    while (std::fgets(line, sizeof(line), f)) {
        uint32_t val_u = 0;
        float val_f = 0.0f;
        if (std::sscanf(line, "width=%u", &val_u) == 1 && val_u >= 320 && val_u <= 8192) {
            eye_w = val_u & ~1u;
        } else if (std::sscanf(line, "height=%u", &val_u) == 1 && val_u >= 320 && val_u <= 8192) {
            eye_h = val_u & ~1u;
        } else if (std::sscanf(line, "fps=%f", &val_f) == 1 && val_f >= 30.0f && val_f <= 144.0f) {
            fps = val_f;
        } else if (std::sscanf(line, "dp_mode=%u", &val_u) == 1 && val_u <= 3) {
            dp_mode = val_u;
        } else if (std::sscanf(line, "dp_rotation=%u", &val_u) == 1 && val_u <= 3) {
            dp_rotation = val_u;
        }
    }
    std::fclose(f);
}

int64_t NowNs() {
    auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

// Convert OpenVR SwapTextureSetDesc_t::nFormat (either VkFormat on Linux or legacy DXGI_FORMAT)
// into a valid VkFormat.
VkFormat ResolveVkFormat(uint32_t fmt) {
    switch (fmt) {
        // Legacy DXGI_FORMAT values (do not collide with VK_FORMAT_R8G8B8A8_* / B8G8R8A8_*)
        case 28: return VK_FORMAT_R8G8B8A8_UNORM;       // DXGI_FORMAT_R8G8B8A8_UNORM
        case 29: return VK_FORMAT_R8G8B8A8_SRGB;        // DXGI_FORMAT_R8G8B8A8_UNORM_SRGB
        case 87: return VK_FORMAT_B8G8R8A8_UNORM;       // DXGI_FORMAT_B8G8R8A8_UNORM
        case 91: return VK_FORMAT_B8G8R8A8_SRGB;        // DXGI_FORMAT_B8G8R8A8_UNORM_SRGB
        case 10: return VK_FORMAT_R16G16B16A16_SFLOAT;  // DXGI_FORMAT_R16G16B16A16_FLOAT
        // Native VkFormat values passed by SteamVR Linux vrcompositor
        case VK_FORMAT_R8G8B8A8_UNORM:
        case VK_FORMAT_R8G8B8A8_SRGB:
        case VK_FORMAT_B8G8R8A8_UNORM:
        case VK_FORMAT_B8G8R8A8_SRGB:
        case VK_FORMAT_A8B8G8R8_UNORM_PACK32:
        case VK_FORMAT_A8B8G8R8_SRGB_PACK32:
        case VK_FORMAT_R16G16B16A16_SFLOAT:
            return static_cast<VkFormat>(fmt);
        default:
            return VK_FORMAT_R8G8B8A8_SRGB;
    }
}

bool Is4BppFormat(VkFormat f) {
    return f == VK_FORMAT_R8G8B8A8_UNORM || f == VK_FORMAT_R8G8B8A8_SRGB ||
           f == VK_FORMAT_B8G8R8A8_UNORM || f == VK_FORMAT_B8G8R8A8_SRGB ||
           f == VK_FORMAT_A8B8G8R8_UNORM_PACK32 || f == VK_FORMAT_A8B8G8R8_SRGB_PACK32;
}

bool IsBgraFormat(VkFormat f) {
    return f == VK_FORMAT_B8G8R8A8_UNORM || f == VK_FORMAT_B8G8R8A8_SRGB;
}

int32_t ClampCoord(float norm, uint32_t dim) {
    float c = std::clamp(norm, 0.0f, 1.0f);
    return static_cast<int32_t>(std::lround(c * static_cast<float>(dim)));
}

// Extract rigid pose (orientation [x,y,z,w] + position [x,y,z]) from SteamVR's
// `SubmitLayerPerEye_t::mHmdPose` (row-major 3x4 `WorldFromHmd` matrix).
bool ExtractRigidPoseFromHmdMatrix34(const vr::HmdMatrix34_t& m, float out_rot[4], float out_pos[3]) {
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!std::isfinite(m.m[r][c])) return false;
        }
    }
    const float r00 = m.m[0][0], r01 = m.m[0][1], r02 = m.m[0][2];
    const float r10 = m.m[1][0], r11 = m.m[1][1], r12 = m.m[1][2];
    const float r20 = m.m[2][0], r21 = m.m[2][1], r22 = m.m[2][2];

    const float c0 = r00 * r00 + r10 * r10 + r20 * r20;
    const float c1 = r01 * r01 + r11 * r11 + r21 * r21;
    const float c2 = r02 * r02 + r12 * r12 + r22 * r22;
    if (c0 < 0.8f || c0 > 1.2f || c1 < 0.8f || c1 > 1.2f || c2 < 0.8f || c2 > 1.2f) {
        return false;
    }
    const float det = r00 * (r11 * r22 - r12 * r21) - r01 * (r10 * r22 - r12 * r20) +
                      r02 * (r10 * r21 - r11 * r20);
    if (det < 0.5f || det > 1.5f) return false;

    float w, x, y, z;
    const float tr = r00 + r11 + r22;
    if (tr > 0.0f) {
        float s = std::sqrt(tr + 1.0f) * 2.0f;
        w = 0.25f * s;
        x = (r21 - r12) / s;
        y = (r02 - r20) / s;
        z = (r10 - r01) / s;
    } else if (r00 > r11 && r00 > r22) {
        float s = std::sqrt(1.0f + r00 - r11 - r22) * 2.0f;
        w = (r21 - r12) / s;
        x = 0.25f * s;
        y = (r01 + r10) / s;
        z = (r02 + r20) / s;
    } else if (r11 > r22) {
        float s = std::sqrt(1.0f + r11 - r00 - r22) * 2.0f;
        w = (r02 - r20) / s;
        x = (r01 + r10) / s;
        y = 0.25f * s;
        z = (r12 + r21) / s;
    } else {
        float s = std::sqrt(1.0f + r22 - r00 - r11) * 2.0f;
        w = (r10 - r01) / s;
        x = (r02 + r20) / s;
        y = (r12 + r21) / s;
        z = 0.25f * s;
    }
    const float n2 = x * x + y * y + z * z + w * w;
    if (!std::isfinite(n2) || n2 < 1e-6f) return false;
    const float inv = 1.0f / std::sqrt(n2);
    out_rot[0] = x * inv;
    out_rot[1] = y * inv;
    out_rot[2] = z * inv;
    out_rot[3] = w * inv;
    out_pos[0] = m.m[0][3];
    out_pos[1] = m.m[1][3];
    out_pos[2] = m.m[2][3];
    return true;
}

// DP-VR KMS "running start": SteamVR is told vsync happens `lead` before the real vblank (and
// photons `lead` after it), so the compositor finishes just before the real vblank instead of
// idling ~10 ms in the flip queue. The lead adapts to the measured compositor + present time.
// `~/.local/share/pico-connect-linux/dp-lead-us`: absent/"auto" = adaptive, "0" = off,
// 1000..10000 = fixed microseconds.
int64_t KmsLeadMode() {
    static const int64_t v = []() -> int64_t {
        const char* home = std::getenv("HOME");
        if (!home) return -1;
        std::string f = std::string(home) + "/.local/share/pico-connect-linux/dp-lead-us";
        FILE* fp = std::fopen(f.c_str(), "r");
        if (!fp) return -1;
        long x = -1;
        if (std::fscanf(fp, "%ld", &x) != 1) x = -1;
        std::fclose(fp);
        if (x == 0) return 0;
        return (x >= 1000 && x <= 10000) ? x : -1;
    }();
    return v;
}

vr::DriverPose_t MakePose(bool active, const float pos[3], const float rot[4],
                          const float lin[3], const float ang[3]) {
    vr::DriverPose_t pose{};
    pose.poseIsValid = true;
    pose.result = vr::TrackingResult_Running_OK;
    pose.deviceIsConnected = true;
    pose.willDriftInYaw = false;
    pose.shouldApplyHeadModel = false;

    pose.qWorldFromDriverRotation = {1.0, 0.0, 0.0, 0.0};
    pose.qDriverFromHeadRotation = {1.0, 0.0, 0.0, 0.0};

    if (active) {
        pose.vecPosition[0] = pos[0];
        pose.vecPosition[1] = pos[1];
        pose.vecPosition[2] = pos[2];
        // OpenVR HmdQuaternion_t is {w, x, y, z}, PICO protobuf is [x, y, z, w]
        pose.qRotation.w = rot[3];
        pose.qRotation.x = rot[0];
        pose.qRotation.y = rot[1];
        pose.qRotation.z = rot[2];
        if (lin) {
            pose.vecVelocity[0] = lin[0];
            pose.vecVelocity[1] = lin[1];
            pose.vecVelocity[2] = lin[2];
        }
        if (ang) {
            pose.vecAngularVelocity[0] = ang[0];
            pose.vecAngularVelocity[1] = ang[1];
            pose.vecAngularVelocity[2] = ang[2];
        }
    } else {
        pose.vecPosition[1] = 1.6;
        pose.qRotation = {1.0, 0.0, 0.0, 0.0};
    }
    return pose;
}

// Export the sync_file fd a reader must wait on (the writer's fences) from a dma-buf fd.
// Returns -1 when the fd is not a dma-buf (e.g. NVIDIA OPAQUE_FD) or kernel lacks the ioctl.
inline int ExportReadSyncFile(int dmabuf_fd) {
#if defined(DMA_BUF_IOCTL_EXPORT_SYNC_FILE)
    if (dmabuf_fd < 0) return -1;
    struct dma_buf_export_sync_file export_info {};
    export_info.flags = DMA_BUF_SYNC_READ;
    export_info.fd = -1;
    if (::ioctl(dmabuf_fd, DMA_BUF_IOCTL_EXPORT_SYNC_FILE, &export_info) != 0) {
        return -1;
    }
    return export_info.fd;
#else
    (void)dmabuf_fd;
    return -1;
#endif
}

inline void CloseWaitFds(int fds[2]) {
    for (int e = 0; e < 2; ++e) {
        if (fds[e] >= 0) {
            ::close(fds[e]);
            fds[e] = -1;
        }
    }
}

// SteamVR per-texture Vulkan timeline semaphore reader (learned from Valve's driver_vrlink.so
// & ALVR PR #3425 SteamVrSync.h). On NVIDIA Linux, OPAQUE_FD shared images carry no implicit
// dma-buf fence, so waiting on SteamVR's per-texture timeline semaphore synchronizes our
// Vulkan AADT read to the exact microsecond VRChat/vrcompositor finishes drawing each eye.
class SteamVrSync {
public:
    static constexpr size_t kStateSize = 0x48;
    static constexpr size_t kImageSemaphoreOffset = 0x40;

    static uint32_t Crc32(const char* data, size_t len) {
        uint32_t crc = 0xffffffffu;
        for (size_t i = 0; i < len; ++i) {
            crc ^= static_cast<uint8_t>(data[i]);
            for (int b = 0; b < 8; ++b) {
                crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
            }
        }
        return ~crc;
    }

    uint64_t SemaphoreOf(uint64_t texture_handle) {
        if (texture_handle == 0) return 0;
        std::lock_guard<std::mutex> lk(mu_);
        auto it = sem_of_.find(texture_handle);
        if (it != sem_of_.end()) return it->second;
        const volatile uint8_t* st = StateLocked(texture_handle);
        if (!st) return 0;
        uint64_t sem = __atomic_load_n(
            reinterpret_cast<const volatile uint64_t*>(st + kImageSemaphoreOffset), __ATOMIC_ACQUIRE);
        if (sem != 0) {
            sem_of_[texture_handle] = sem;
        }
        return sem;
    }

    bool Value(uint64_t sem_handle, uint64_t* out_val) {
        if (sem_handle == 0 || !out_val) return false;
        std::lock_guard<std::mutex> lk(mu_);
        const volatile uint8_t* st = StateLocked(sem_handle);
        if (!st) return false;
        *out_val = __atomic_load_n(reinterpret_cast<const volatile uint64_t*>(st), __ATOMIC_ACQUIRE);
        return true;
    }

    int DupFd(uint64_t sem_handle) {
        if (sem_handle == 0) return -1;
        std::lock_guard<std::mutex> lk(mu_);
        auto it = fds_.find(sem_handle);
        if (it == fds_.end()) {
            auto* ipc = vr::VRIPCResourceManager();
            if (!ipc) return -1;
            uint64_t ipc_handle = 0;
            int fd = -1;
            if (!ipc->RefResource(sem_handle, &ipc_handle)) {
                return -1;
            }
            if (!ipc->ReceiveSharedFd(ipc_handle, &fd) || fd < 0) {
                if (fd >= 0) ::close(fd);
                ipc->UnrefResource(sem_handle);
                return -1;
            }
            it = fds_.emplace(sem_handle, fd).first;
        }
        return (it->second >= 0) ? ::dup(it->second) : -1;
    }

    uint64_t ForgetTexture(uint64_t tex_handle) {
        std::lock_guard<std::mutex> lk(mu_);
        uint64_t sem_out = 0;
        auto sit = sem_of_.find(tex_handle);
        if (sit != sem_of_.end()) {
            sem_out = sit->second;
            sem_of_.erase(sit);
            // Several images can share one timeline semaphore: release it only with the
            // last texture that still refers to it.
            const bool still_used = std::any_of(sem_of_.begin(), sem_of_.end(),
                                                [sem_out](const auto& e) { return e.second == sem_out; });
            if (still_used) {
                UnmapLocked(tex_handle);
                return 0;
            }
            UnmapLocked(sem_out);
            auto fit = fds_.find(sem_out);
            if (fit != fds_.end()) {
                if (fit->second >= 0) {
                    ::close(fit->second);
                    if (auto* ipc = vr::VRIPCResourceManager()) {
                        ipc->UnrefResource(sem_out);
                    }
                }
                fds_.erase(fit);
            }
        }
        UnmapLocked(tex_handle);
        return sem_out;
    }

    void ForgetAll() {
        std::lock_guard<std::mutex> lk(mu_);
        auto* ipc = vr::VRIPCResourceManager();
        for (auto& [sem, fd] : fds_) {
            if (fd >= 0) {
                ::close(fd);
                if (ipc) ipc->UnrefResource(sem);
            }
        }
        fds_.clear();
        for (auto& [h, ptr] : states_) {
            if (ptr) ::munmap(const_cast<void*>(static_cast<const volatile void*>(ptr)), kStateSize);
        }
        states_.clear();
        sem_of_.clear();
    }

private:
    std::mutex mu_;
    std::unordered_map<uint64_t, const volatile uint8_t*> states_;
    std::unordered_map<uint64_t, uint64_t> sem_of_;
    std::unordered_map<uint64_t, int> fds_;

    void UnmapLocked(uint64_t handle) {
        auto it = states_.find(handle);
        if (it != states_.end()) {
            if (it->second) ::munmap(const_cast<void*>(static_cast<const volatile void*>(it->second)), kStateSize);
            states_.erase(it);
        }
    }

    const volatile uint8_t* StateLocked(uint64_t handle) {
        auto it = states_.find(handle);
        if (it != states_.end()) return it->second;
        char name[96];
        std::snprintf(name, sizeof(name), "VR_CompositorResourceState_%llx_0_%u",
                      static_cast<unsigned long long>(handle), static_cast<unsigned>(::getpid()));
        char path[96];
        std::snprintf(path, sizeof(path), "/dev/shm/u%u-Shm_%x",
                      static_cast<unsigned>(::getuid()), Crc32(name, std::strlen(name)));
        int fd = ::open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) return nullptr;
        void* map = ::mmap(nullptr, kStateSize, PROT_READ, MAP_SHARED, fd, 0);
        ::close(fd);
        if (map == MAP_FAILED) return nullptr;
        auto* ptr = static_cast<const volatile uint8_t*>(map);
        states_[handle] = ptr;
        return ptr;
    }
};

inline bool IsPidVrCompositor(uint32_t pid) {
    char path[48];
    std::snprintf(path, sizeof(path), "/proc/%u/comm", pid);
    FILE* f = std::fopen(path, "r");
    if (!f) return false;
    char buf[32]{};
    bool is_comp = false;
    if (std::fgets(buf, sizeof(buf), f)) {
        is_comp = (std::strncmp(buf, "vrcompositor", 12) == 0);
    }
    std::fclose(f);
    return is_comp;
}

// Convert quaternion [x, y, z, w] to row-major 3x3 rotation matrix matching OpenVR HmdMatrix34_t.
inline void QuatXyzwToMat33(const float q[4], float m[3][3]) {
    float x = q[0], y = q[1], z = q[2], w = q[3];
    const float n2 = x * x + y * y + z * z + w * w;
    if (n2 > 1e-8f) {
        const float inv = 1.0f / std::sqrt(n2);
        x *= inv; y *= inv; z *= inv; w *= inv;
    } else {
        x = 0.0f; y = 0.0f; z = 0.0f; w = 1.0f;
    }
    const float xx = x * x, yy = y * y, zz = z * z;
    const float xy = x * y, xz = x * z, yz = y * z;
    const float wx = w * x, wy = w * y, wz = w * z;
    m[0][0] = 1.0f - 2.0f * (yy + zz);
    m[0][1] = 2.0f * (xy - wz);
    m[0][2] = 2.0f * (xz + wy);
    m[1][0] = 2.0f * (xy + wz);
    m[1][1] = 1.0f - 2.0f * (xx + zz);
    m[1][2] = 2.0f * (yz - wx);
    m[2][0] = 2.0f * (xz - wy);
    m[2][1] = 2.0f * (yz + wx);
    m[2][2] = 1.0f - 2.0f * (xx + yy);
}

// Battery from the bridge: 0..1, or NaN when the headset has no valid reading (device off,
// no report yet). Advertise a battery only while there is a reading instead of showing a
// made-up level; `last` < 0 means none is advertised.
static void UpdateBatteryProperty(vr::PropertyContainerHandle_t props, float reading, float& last) {
    if (!std::isfinite(reading)) {
        if (last >= 0.0f) {
            last = -1.0f;
            vr::VRProperties()->SetBoolProperty(props, vr::Prop_DeviceProvidesBatteryStatus_Bool, false);
        }
        return;
    }
    const float bat = std::clamp(reading, 0.0f, 1.0f);
    if (last < 0.0f) {
        vr::VRProperties()->SetBoolProperty(props, vr::Prop_DeviceProvidesBatteryStatus_Bool, true);
    } else if (std::fabs(bat - last) < 0.01f) {
        return;
    }
    last = bat;
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_DeviceBatteryPercentage_Float, bat);
}

// IVRIPCResourceManagerClient_004 (newer OpenVR SDKs) adds bDepthStencil and bMutable to
// NewSharedVulkanImage(). Pick the signature of the headers we are built with at compile time;
// the running SteamVR must still expose that interface version.
template <class IPC>
static bool NewSharedColorImage(IPC* ipc, uint32_t format, uint32_t width, uint32_t height, uint32_t usage,
                                vr::SharedTextureHandle_t* handle) {
    // Renderable colour image: not mappable, no compute access, no depth/stencil, fixed format.
    if constexpr (requires {
                      ipc->NewSharedVulkanImage(format, width, height, true, false, false, false, false, 1u, 1u,
                                                0u, usage, handle);
                  }) {
        return ipc->NewSharedVulkanImage(format, width, height, true, false, false, false, false, 1u, 1u, 0u,
                                         usage, handle);
    } else {
        return ipc->NewSharedVulkanImage(format, width, height, true, false, false, 1u, 1u, 0u, usage, handle);
    }
}

// Lightweight Vulkan importer + stereo frame copier for SteamVR Linux Direct Mode
// (`IVRDriverDirectModeComponent_009` + the IPC resource manager of the OpenVR SDK it is built with).
class LinuxDirectModeVulkan {
public:
    struct ImportedTex {
        vr::SharedTextureHandle_t handle = 0;
        VkImage image = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        int sync_fd = -1; // dup of shared image fd for DMA_BUF_IOCTL_EXPORT_SYNC_FILE
        uint32_t width = 0;
        uint32_t height = 0;
        VkFormat format = VK_FORMAT_R8G8B8A8_SRGB;
        uint32_t pid = 0;
        bool compositor_owned = false;
    };

    struct SwapSet {
        uint32_t pid = 0;
        vr::SharedTextureHandle_t handles[3] = {0, 0, 0};
        uint32_t next_index = 0;
    };

    struct SubmittedLayer {
        vr::SharedTextureHandle_t left = 0;
        vr::SharedTextureHandle_t right = 0;
        vr::VRTextureBounds_t left_bounds{0.0f, 0.0f, 1.0f, 1.0f};
        vr::VRTextureBounds_t right_bounds{0.0f, 0.0f, 1.0f, 1.0f};
        float pose_rot[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        float pose_pos[3] = {0.0f, 1.6f, 0.0f};
        float live_rot[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        float ang_vel[3] = {0.0f, 0.0f, 0.0f};
        float best_err = 0.0f;
        float pred_s = 0.0f;
        float eye01_diff = 0.0f;
        int64_t pose_ts_ns = 0;
        bool pose_matched_history = false;
    };

    bool Init() {
        {
            std::lock_guard<std::mutex> elk(enc_mu_);
            std::lock_guard<std::mutex> plk(present_mu_);
            if (ready_) return true;
            if (!InitLocked()) {
                ShutdownLocked();
                return false;
            }
        }
        StartBackgroundThreads();
        return true;
    }

    void Shutdown() {
        StopBackgroundThreads();
        std::lock_guard<std::mutex> elk(enc_mu_);
        std::lock_guard<std::mutex> plk(present_mu_);
        ShutdownLocked();
    }

    bool IsReady() const { return ready_; }
    void SetTargetEyeSize(uint32_t w, uint32_t h) {
        if (w >= 320 && w <= 8192 && h >= 320 && h <= 8192) {
            target_eye_w_.store(w & ~1u, std::memory_order_relaxed);
            target_eye_h_.store(h & ~1u, std::memory_order_relaxed);
        }
    }
    void SetRefreshRate(float fps) {
        if (fps >= 30.0f && fps <= 144.0f) {
            const int64_t iv_ns = static_cast<int64_t>(std::llround(1e9 / static_cast<double>(fps)));
            vsync_interval_ns_.store(iv_ns, std::memory_order_relaxed);
        }
    }
    void SetDpState(uint32_t dp_mode, uint32_t dp_rotation,
                    const pico_dp::DpEyeMetadata& left_meta,
                    const pico_dp::DpEyeMetadata& right_meta) {
        std::lock_guard<std::mutex> lk(dp_meta_mu_);
        dp_mode_ = dp_mode;
        dp_rotation_ = dp_rotation;
        dp_meta_left_ = left_meta;
        dp_meta_right_ = right_meta;
    }
    struct PoseHistoryEntry {
        float rot[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        float pos[3] = {0.0f, 1.6f, 0.0f};
        float mat[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
        int64_t ts_ns = 0;
        std::chrono::steady_clock::time_point recv_tp{};
        bool valid = false;
    };

    // `seq` comes with every bridge packet; a change asks for a DP output restart.
    void SetDpRelinkSeq(uint32_t seq) {
        const uint32_t prev = dp_relink_seq_.exchange(seq, std::memory_order_acq_rel);
        if (dp_relink_seq_seen_ && prev != seq) dp_relink_pending_.store(true, std::memory_order_release);
        dp_relink_seq_seen_ = true;
    }
    uint32_t DpStatus() const { return dp_out_.Status(); }
    uint32_t DpModesets() const { return dp_out_.Modesets(); }

    void SetStreamState(uint32_t enc_codec, uint32_t enc_bitrate_kbps, uint32_t fps,
                        uint32_t force_idr_seq, const float hmd_rot[4],
                        const float hmd_pos[3], const float hmd_ang_vel[3], int64_t pose_ts_ns) {
        if (fps >= 30 && fps <= 144) {
            SetRefreshRate(static_cast<float>(fps));
        }
        std::lock_guard<std::mutex> lk(dp_meta_mu_);
        enc_codec_ = enc_codec;
        if (enc_bitrate_kbps >= 2000) enc_bitrate_kbps_ = enc_bitrate_kbps;
        if (fps >= 30 && fps <= 144) enc_fps_ = fps;
        enc_force_idr_seq_ = force_idr_seq;
        if (hmd_ang_vel) {
            for (int i = 0; i < 3; ++i) cur_pose_ang_vel_[i] = hmd_ang_vel[i];
        }
        const float qn2 = hmd_rot[0] * hmd_rot[0] + hmd_rot[1] * hmd_rot[1] +
                          hmd_rot[2] * hmd_rot[2] + hmd_rot[3] * hmd_rot[3];
        if (std::isfinite(qn2) && qn2 >= 0.5f) {
            for (int i = 0; i < 4; ++i) cur_pose_rot_[i] = hmd_rot[i];
            for (int i = 0; i < 3; ++i) cur_pose_pos_[i] = hmd_pos[i];
            cur_pose_ts_ns_ = pose_ts_ns;
            if (pose_ts_ns > 0 && pose_ts_ns != last_ring_ts_ns_) {
                last_ring_ts_ns_ = pose_ts_ns;
                auto& slot = pose_ring_[pose_ring_head_];
                for (int i = 0; i < 4; ++i) slot.rot[i] = hmd_rot[i];
                for (int i = 0; i < 3; ++i) slot.pos[i] = hmd_pos[i];
                QuatXyzwToMat33(hmd_rot, slot.mat);
                slot.ts_ns = pose_ts_ns;
                slot.recv_tp = std::chrono::steady_clock::now();
                slot.valid = true;
                pose_ring_head_ = (pose_ring_head_ + 1u) % kPoseRingSize;
                dp_pose_rx_count_.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }
    bool HasAdapterLuid(uint64_t* out_luid) const {
        if (has_luid_ && out_luid) {
            *out_luid = adapter_luid_;
            return true;
        }
        return false;
    }

    void CreateSwapTextureSet(
        uint32_t unPid,
        const vr::IVRDriverDirectModeComponent::SwapTextureSetDesc_t* pDesc,
        vr::IVRDriverDirectModeComponent::SwapTextureSet_t* pOut) {
        std::lock_guard<std::mutex> elk(enc_mu_);
        std::lock_guard<std::mutex> plk(present_mu_);
        if (!ready_ || !pDesc || !pOut) return;
        for (int i = 0; i < 3; ++i) pOut->rSharedTextureHandles[i] = 0;
        pOut->unTextureFlags = 0;

        auto* ipc = vr::VRIPCResourceManager();
        if (!ipc) {
            if (auto* log = vr::VRDriverLog()) {
                log->Log("[pico_linux] CreateSwapTextureSet: VRIPCResourceManager() returned null\n");
            }
            return;
        }

        VkFormat vk_fmt = ResolveVkFormat(pDesc->nFormat);
        const bool is_comp_owned = IsPidVrCompositor(unPid);
        SwapSet set{};
        set.pid = unPid;
        set.next_index = 0;
        bool all_ok = true;

        for (int i = 0; i < 3; ++i) {
            vr::SharedTextureHandle_t h = 0;
            bool ok = NewSharedColorImage(ipc, static_cast<uint32_t>(vk_fmt), pDesc->nWidth, pDesc->nHeight,
                                          VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                                              VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,
                                          &h);
            if (!ok || h == 0) {
                all_ok = false;
                break;
            }
            uint64_t ipc_handle = 0;
            int fd = -1;
            if (!ipc->RefResource(h, &ipc_handle) || !ipc->ReceiveSharedFd(ipc_handle, &fd) || fd < 0) {
                if (fd >= 0) ::close(fd);
                ipc->UnrefResource(h);
                all_ok = false;
                break;
            }

            int sync_fd = ::dup(fd);
            ImportedTex tex{};
            if (!ImportOpaqueFdImageLocked(h, fd, pDesc->nWidth, pDesc->nHeight, vk_fmt, unPid, &tex)) {
                if (sync_fd >= 0) ::close(sync_fd);
                if (fd >= 0) ::close(fd);
                ipc->UnrefResource(h);
                all_ok = false;
                break;
            }
            tex.sync_fd = sync_fd;
            tex.compositor_owned = is_comp_owned;
            // Keep the creation/process reference alive until DestroySwapTextureSet();
            // RefResource() is per-process, so unreffing here destroys the handle before vrcompositor can ref it.
            textures_[h] = tex;
            set.handles[i] = h;
            pOut->rSharedTextureHandles[i] = h;
        }

        if (!all_ok) {
            for (int i = 0; i < 3; ++i) {
                if (set.handles[i] != 0) {
                    DestroySingleTextureLocked(set.handles[i]);
                }
                pOut->rSharedTextureHandles[i] = 0;
            }
            return;
        }

        if (auto* log = vr::VRDriverLog()) {
            char msg[256];
            std::snprintf(msg, sizeof(msg),
                          "[pico_linux] CreateSwapTextureSet: pid=%u(%s) %ux%u fmt=%u (vk=%d) h0=0x%llx\n",
                          unPid, is_comp_owned ? "compositor" : "app",
                          pDesc->nWidth, pDesc->nHeight, pDesc->nFormat,
                          static_cast<int>(vk_fmt),
                          static_cast<unsigned long long>(set.handles[0]));
            log->Log(msg);
        }
        swap_sets_.push_back(set);
    }

    // Before textures are destroyed: wait for every GPU read of them, including DP renders the
    // async KMS present submitted with their own fences.
    void WaitGpuReadsIdleLocked() {
        if (fence_in_flight_ && device_ && fence_ && pfn_wait_fences_) {
            pfn_wait_fences_(device_, 1, &fence_, VK_TRUE, UINT64_MAX);
            fence_in_flight_ = false;
        }
        if (!dp_out_.WaitAsyncRendersIdle(std::chrono::steady_clock::now() + std::chrono::milliseconds(500))) {
            if (auto* log = vr::VRDriverLog()) {
                log->Log("[pico_linux] DestroySwapTextureSet: async DP renders still running after 500 ms\n");
            }
        }
    }

    void DestroySwapTextureSet(vr::SharedTextureHandle_t h) {
        if (h == 0) return;
        DrainPendingJob();
        std::lock_guard<std::mutex> elk(enc_mu_);
        std::lock_guard<std::mutex> plk(present_mu_);
        ++swap_generation_;
        WaitGpuReadsIdleLocked();
        auto it = std::find_if(swap_sets_.begin(), swap_sets_.end(), [h](const SwapSet& s) {
            return s.handles[0] == h || s.handles[1] == h || s.handles[2] == h;
        });
        if (it == swap_sets_.end()) return;
        for (auto sh : it->handles) {
            DestroySingleTextureLocked(sh);
        }
        swap_sets_.erase(it);
    }

    void DestroyAllSwapTextureSets(uint32_t pid) {
        DrainPendingJob();
        std::lock_guard<std::mutex> elk(enc_mu_);
        std::lock_guard<std::mutex> plk(present_mu_);
        ++swap_generation_;
        WaitGpuReadsIdleLocked();
        for (auto it = swap_sets_.begin(); it != swap_sets_.end();) {
            if (it->pid == pid) {
                for (auto sh : it->handles) {
                    DestroySingleTextureLocked(sh);
                }
                it = swap_sets_.erase(it);
            } else {
                ++it;
            }
        }
    }

    void GetNextSwapTextureSetIndex(vr::SharedTextureHandle_t handles[2], uint32_t (*pIndices)[2]) {
        std::lock_guard<std::mutex> plk(present_mu_);
        if (!pIndices) return;
        SwapSet* sets[2] = {};
        for (int eye = 0; eye < 2; ++eye) {
            if (handles[eye] == 0) continue;
            for (auto& s : swap_sets_) {
                if (s.handles[0] == handles[eye] || s.handles[1] == handles[eye] ||
                    s.handles[2] == handles[eye]) {
                    sets[eye] = &s;
                    break;
                }
            }
        }
        // Both eyes may name the same set (side-by-side or mono layers): advance it once.
        NextStereoSwapIndices(sets[0], sets[1], *pIndices);
    }

    void SubmitLayer(const vr::IVRDriverDirectModeComponent::SubmitLayerPerEye_t (&perEye)[2]) {
        std::lock_guard<std::mutex> plk(present_mu_);
        if (submitted_layers_.size() >= 8) return;
        if (perEye[0].hTexture == 0 && perEye[1].hTexture == 0) return;
        SubmittedLayer layer{};
        layer.left = perEye[0].hTexture;
        layer.right = perEye[1].hTexture;
        layer.left_bounds = perEye[0].bounds;
        layer.right_bounds = perEye[1].bounds;

        float mat_rot[4]{};
        float mat_pos[3]{};
        const bool has_mat_pose = ExtractRigidPoseFromHmdMatrix34(perEye[0].mHmdPose, mat_rot, mat_pos);

        float fallback_rot[4]{};
        float fallback_pos[3]{};
        float cur_ang_vel[3]{};
        float matched_rot[4]{};
        float matched_pos[3]{};
        int64_t matched_ts_ns = 0;
        bool matched_history = false;
        float best_err = 1e9f;
        {
            std::lock_guard<std::mutex> dlk(dp_meta_mu_);
            for (int i = 0; i < 4; ++i) fallback_rot[i] = cur_pose_rot_[i];
            for (int i = 0; i < 3; ++i) fallback_pos[i] = cur_pose_pos_[i];
            for (int i = 0; i < 3; ++i) cur_ang_vel[i] = cur_pose_ang_vel_[i];
            matched_ts_ns = cur_pose_ts_ns_;
            if (has_mat_pose) {
                // ALVR PoseHistory::GetBestPoseMatch: search newest-first within 250 ms
                // using Frobenius distance on the 3x3 rotation matrix so we recover the EXACT
                // verbatim HMD quaternion, position, and HMD-clock `pose_ts_ns` (zero matrix->quat
                // sign flips, zero float rounding drift, zero playspace transform mismatch!).
                const auto now_tp = std::chrono::steady_clock::now();
                constexpr auto kMatchWindow = std::chrono::milliseconds(250);
                for (uint32_t step = 0; step < kPoseRingSize; ++step) {
                    const uint32_t idx = (pose_ring_head_ + kPoseRingSize - 1u - step) % kPoseRingSize;
                    const auto& e = pose_ring_[idx];
                    if (!e.valid) break;
                    if (now_tp - e.recv_tp > kMatchWindow) break;
                    float dist = 0.0f;
                    for (int r = 0; r < 3; ++r) {
                        for (int c = 0; c < 3; ++c) {
                            const float d = e.mat[r][c] - perEye[0].mHmdPose.m[r][c];
                            dist += d * d;
                        }
                    }
                    if (dist < best_err) {
                        best_err = dist;
                        matched_ts_ns = e.ts_ns;
                        for (int i = 0; i < 4; ++i) matched_rot[i] = e.rot[i];
                        for (int i = 0; i < 3; ++i) matched_pos[i] = e.pos[i];
                        matched_history = true;
                    }
                }
            }
        }
        if (matched_history && best_err < 1e-5f) {
            for (int i = 0; i < 4; ++i) layer.pose_rot[i] = matched_rot[i];
            for (int i = 0; i < 3; ++i) layer.pose_pos[i] = matched_pos[i];
            layer.pose_matched_history = true;
        } else if (has_mat_pose) {
            // Keep quaternion hemisphere aligned with HMD's live quaternion to prevent q/-q flips
            // when SteamVR smoothly extrapolates mHmdPose between 90Hz USB pose packets.
            const float dot = mat_rot[0] * fallback_rot[0] + mat_rot[1] * fallback_rot[1] +
                              mat_rot[2] * fallback_rot[2] + mat_rot[3] * fallback_rot[3];
            const float sign = (dot < 0.0f) ? -1.0f : 1.0f;
            for (int i = 0; i < 4; ++i) layer.pose_rot[i] = mat_rot[i] * sign;
            for (int i = 0; i < 3; ++i) layer.pose_pos[i] = mat_pos[i];
        } else {
            for (int i = 0; i < 4; ++i) layer.pose_rot[i] = fallback_rot[i];
            for (int i = 0; i < 3; ++i) layer.pose_pos[i] = fallback_pos[i];
        }
        for (int i = 0; i < 4; ++i) layer.live_rot[i] = fallback_rot[i];
        for (int i = 0; i < 3; ++i) layer.ang_vel[i] = cur_ang_vel[i];
        layer.best_err = best_err;
        layer.pred_s = perEye[0].flHmdPosePredictionTimeInSecondsFromNow;
        float e01 = 0.0f;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 4; ++c) {
                e01 = std::max(e01, std::fabs(perEye[0].mHmdPose.m[r][c] - perEye[1].mHmdPose.m[r][c]));
            }
        }
        layer.eye01_diff = e01;
        layer.pose_ts_ns = matched_ts_ns;

        if (submit_pose_log_count_ < 5) {
            ++submit_pose_log_count_;
            if (auto* log = vr::VRDriverLog()) {
                char msg[420];
                std::snprintf(
                    msg, sizeof(msg),
                    "[pico_linux] SubmitLayer #%u: mat=%d hist=%d(err=%.6f) pose q=[%.4f,%.4f,%.4f,%.4f] p=[%.3f,%.3f,%.3f] cur q=[%.4f,%.4f,%.4f,%.4f]\n",
                    submit_pose_log_count_, has_mat_pose ? 1 : 0, matched_history ? 1 : 0, best_err,
                    layer.pose_rot[0], layer.pose_rot[1], layer.pose_rot[2], layer.pose_rot[3],
                    layer.pose_pos[0], layer.pose_pos[1], layer.pose_pos[2],
                    fallback_rot[0], fallback_rot[1], fallback_rot[2], fallback_rot[3]);
                log->Log(msg);
            }
        }
        submitted_layers_.push_back(layer);
    }

    void Present() {
        {
            std::lock_guard<std::mutex> rlk(read_mu_);
            queued_this_present_ = false;
            hold_until_read_ = false;
        }
        {
            std::lock_guard<std::mutex> dvlk(dp_vblank_mu_);
            dp_present_pending_ = false;
        }
        EncodeJob job{};
        bool enqueue_job = false;
        bool run_dp = false;
        SubmittedLayer dp_layers[pico_dp::LinuxDpDirectOutput::kMaxDpLayers]{};
        uint32_t dp_valid_layers = 0;
        uint32_t dp_layers_cnt = 0;
        uint32_t cur_dp_mode = 0;
        uint32_t cur_dp_rot = 0;
        pico_dp::DpEyeMetadata cur_meta_l{};
        pico_dp::DpEyeMetadata cur_meta_r{};
        {
            // Lock ONLY `present_mu_` (< 20 us): NEVER contend with `enc_mu_` held by EncodeWorker!
            std::lock_guard<std::mutex> plk(present_mu_);
            auto layers = std::move(submitted_layers_);
            submitted_layers_.clear();

            if (!ready_ || layers.empty()) return;
            dp_layers_cnt = static_cast<uint32_t>(layers.size());

            // Collect all layers that have valid imported textures for both eyes
            const SubmittedLayer* active = nullptr;
            const ImportedTex* tl = nullptr;
            const ImportedTex* tr = nullptr;
            for (const auto& layer : layers) {
                auto it_l = textures_.find(layer.left);
                auto it_r = textures_.find(layer.right);
                if (it_l != textures_.end() && it_r != textures_.end()) {
                    if (!active) {
                        active = &layer;
                        tl = &it_l->second;
                        tr = &it_r->second;
                    }
                    if (dp_valid_layers < pico_dp::LinuxDpDirectOutput::kMaxDpLayers) {
                        dp_layers[dp_valid_layers++] = layer;
                    }
                }
            }
            if (!active || !tl || !tr || dp_valid_layers == 0) return;

            uint32_t cur_enc_codec = 0;
            uint32_t cur_enc_bitrate_kbps = 75000;
            uint32_t cur_enc_fps = 90;
            uint32_t cur_idr_seq = 0;
            {
                std::lock_guard<std::mutex> dlk(dp_meta_mu_);
                cur_dp_mode = dp_mode_;
                cur_dp_rot = dp_rotation_;
                cur_enc_codec = enc_codec_;
                cur_enc_bitrate_kbps = enc_bitrate_kbps_;
                cur_enc_fps = enc_fps_;
                cur_idr_seq = enc_force_idr_seq_;
                cur_meta_l = dp_meta_left_;
                cur_meta_r = dp_meta_right_;
            }

            if (cur_dp_mode > 0 && has_graphics_queue_) {
                run_dp = true;
            } else if (cur_enc_codec == 0) {
                // Idle fast-path (`enc_codec == 0` when VR streaming is stopped or not yet started):
                // return in < 5 us so vrcompositor never hits WaitForAcquire timeouts or crashes on exit!
                return;
            } else {
                job.frame = ++present_frame_;
                job.layer_count = dp_valid_layers;
                for (uint32_t li = 0; li < dp_valid_layers; ++li) {
                    job.layers[li].left_handle = dp_layers[li].left;
                    job.layers[li].right_handle = dp_layers[li].right;
                    job.layers[li].left_bounds = dp_layers[li].left_bounds;
                    job.layers[li].right_bounds = dp_layers[li].right_bounds;
                }
                for (int i = 0; i < 4; ++i) job.pose_rot[i] = active->pose_rot[i];
                for (int i = 0; i < 3; ++i) job.pose_pos[i] = active->pose_pos[i];
                job.pose_ts_ns = active->pose_ts_ns;
                job.pose_matched_history = active->pose_matched_history;
                job.enc_codec = cur_enc_codec;
                job.enc_bitrate_kbps = cur_enc_bitrate_kbps;
                job.enc_fps = cur_enc_fps;
                job.idr_seq = cur_idr_seq;
                job.meta_l = cur_meta_l;
                job.meta_r = cur_meta_r;
                job.generation = swap_generation_;
                job.enqueue_tp = std::chrono::steady_clock::now();
                // Without the blend pipeline (or on the blit / raw-copy fallbacks) the worker
                // draws only the scene, so do not wait on overlay timelines it will never read.
                if (!stream_overlays_ok_.load(std::memory_order_relaxed)) {
                    job.layer_count = std::min(job.layer_count, 1u);
                }

                // Read SteamVR's per-texture Vulkan timeline semaphore target values NOW (at Present)
                // while the write submitted for this frame is the latest value in shm!
                // Overlay layers are only composited when we can wait for their writes on
                // timeline semaphores; the sync_file and guard-sleep fallbacks cover only the
                // scene, so without timelines the job carries the scene alone.
                if (has_timeline_sem_) {
                    uint32_t kept = 0;
                    for (uint32_t li = 0; li < job.layer_count; ++li) {
                        const uint64_t handles[2] = {job.layers[li].left_handle, job.layers[li].right_handle};
                        uint64_t sems[2] = {0, 0};
                        uint64_t vals[2] = {0, 0};
                        bool ok[2] = {false, false};
                        for (int e = 0; e < 2; ++e) {
                            sems[e] = steamvr_sync_.SemaphoreOf(handles[e]);
                            ok[e] = sems[e] != 0 && steamvr_sync_.Value(sems[e], &vals[e]);
                        }
                        if (li > 0 && !(ok[0] && ok[1])) {  // overlay we cannot wait for
                            if (!logged_overlay_no_tl_) {
                                logged_overlay_no_tl_ = true;
                                if (auto* log = vr::VRDriverLog()) {
                                    log->Log("[pico_linux] Present: dropping an overlay layer without a SteamVR "
                                             "timeline semaphore from the stream (logged once)\n");
                                }
                            }
                            continue;
                        }
                        for (int e = 0; e < 2; ++e) {
                            if (!ok[e]) continue;
                            // Deduplicate if eyes or layers share a semaphore. An overlay never
                            // raises a scene entry: a later value on a semaphore the scene shares
                            // gets its own overlay entry, so a late overlay drops only overlays.
                            bool merged = false;
                            for (uint32_t k = 0; k < job.tl_wait_count; ++k) {
                                if (job.tl_sems[k] != sems[e]) continue;
                                if (li > 0 && k < job.scene_tl_count) {
                                    if (vals[e] <= job.tl_vals[k]) {
                                        merged = true;  // already covered by the scene wait
                                        break;
                                    }
                                    continue;
                                }
                                job.tl_vals[k] = std::max(job.tl_vals[k], vals[e]);
                                merged = true;
                                break;
                            }
                            if (!merged && job.tl_wait_count < EncodeJob::kMaxTlSems) {
                                job.tl_sems[job.tl_wait_count] = sems[e];
                                job.tl_vals[job.tl_wait_count] = vals[e];
                                ++job.tl_wait_count;
                            }
                        }
                        if (li == 0) job.scene_tl_count = job.tl_wait_count;
                        job.layers[kept++] = job.layers[li];
                    }
                    job.layer_count = kept;
                }
                if (job.scene_tl_count == 0) {
                    // No timeline for the scene: keep the scene on the sync_file / guard-sleep
                    // fallback below, without overlays.
                    job.tl_wait_count = 0;
                    job.layer_count = std::min(job.layer_count, 1u);
                }
                // Hold PostPresent for compositor-owned textures among the layers we will read
                // (the Dashboard can be a later layer over the app's scene), not for dropped ones.
                for (uint32_t li = 0; li < job.layer_count; ++li) {
                    auto it_l = textures_.find(job.layers[li].left_handle);
                    auto it_r = textures_.find(job.layers[li].right_handle);
                    if (it_l != textures_.end() && it_r != textures_.end()) {
                        job.compositor_owned |= it_l->second.compositor_owned || it_r->second.compositor_owned;
                    }
                }

                // Only attempt dma-buf sync_file export if SteamVR timeline semaphores are absent
                // AND the kernel driver supports it (prevents NVRM unknown ioctl 0x2 dmesg spam!).
                if (job.tl_wait_count == 0 && dma_buf_sync_supported_) {
                    job.wait_fds[0] = ExportReadSyncFile(tl->sync_fd);
                    job.wait_fds[1] = ExportReadSyncFile(tr->sync_fd);
                    if (job.wait_fds[0] < 0 || job.wait_fds[1] < 0) {
                        CloseWaitFds(job.wait_fds);
                        dma_buf_sync_supported_ = false;
                    }
                }
                if (!logged_sync_fd_mode_) {
                    logged_sync_fd_mode_ = true;
                    if (auto* log = vr::VRDriverLog()) {
                        char msg[224];
                        std::snprintf(
                            msg, sizeof(msg),
                            "[pico_linux] Present sync mode: timeline_sem=%u (vk_tl=%d) dma_buf_sync_file=%d guard_sleep_ms=%d\n",
                            job.tl_wait_count, has_timeline_sem_ ? 1 : 0,
                            (job.wait_fds[0] >= 0 && job.wait_fds[1] >= 0) ? 1 : 0, kGuardSleepMs);
                        log->Log(msg);
                    }
                }
                enqueue_job = true;
            }
        }

        if (run_dp) {
            constexpr uint32_t kMaxTlSems = pico_dp::LinuxDpDirectOutput::kMaxDpLayers * 2u;
            uint64_t dp_tl_sems[kMaxTlSems]{};
            uint64_t dp_tl_vals[kMaxTlSems]{};
            uint32_t dp_tl_cnt = 0;
            std::lock_guard<std::mutex> elk(enc_mu_);
            pico_dp::LinuxDpDirectOutput::DpEyeLayerInput dp_inputs[pico_dp::LinuxDpDirectOutput::kMaxDpLayers]{};
            uint32_t dp_input_cnt = 0;
            bool primary_comp_owned = false;
            const SubmittedLayer& dp_layer = dp_layers[0];
            {
                std::lock_guard<std::mutex> plk(present_mu_);
                if (!ready_) return;
                for (uint32_t li = 0; li < dp_valid_layers; ++li) {
                    auto it_l = textures_.find(dp_layers[li].left);
                    auto it_r = textures_.find(dp_layers[li].right);
                    if (it_l == textures_.end() || it_r == textures_.end()) continue;
                    auto& dst = dp_inputs[dp_input_cnt++];
                    dst.left_img = it_l->second.image;
                    dst.left_fmt = it_l->second.format;
                    dst.left_bounds = dp_layers[li].left_bounds;
                    dst.right_img = it_r->second.image;
                    dst.right_fmt = it_r->second.format;
                    dst.right_bounds = dp_layers[li].right_bounds;
                    // The Dashboard can be a later, compositor-owned layer over the app's scene.
                    primary_comp_owned |= it_l->second.compositor_owned || it_r->second.compositor_owned;
                    if (has_timeline_sem_) {
                        const uint64_t handles[2] = {dp_layers[li].left, dp_layers[li].right};
                        for (int e = 0; e < 2; ++e) {
                            uint64_t sem_h = steamvr_sync_.SemaphoreOf(handles[e]);
                            uint64_t val = 0;
                            if (sem_h != 0 && steamvr_sync_.Value(sem_h, &val)) {
                                bool merged = false;
                                for (uint32_t k = 0; k < dp_tl_cnt; ++k) {
                                    if (dp_tl_sems[k] == sem_h) {
                                        dp_tl_vals[k] = std::max(dp_tl_vals[k], val);
                                        merged = true;
                                        break;
                                    }
                                }
                                if (!merged && dp_tl_cnt < kMaxTlSems) {
                                    dp_tl_sems[dp_tl_cnt] = sem_h;
                                    dp_tl_vals[dp_tl_cnt] = val;
                                    ++dp_tl_cnt;
                                }
                            }
                        }
                    }
                }
            }
            if (dp_input_cnt == 0) return;
            if (fence_in_flight_) {
                if (pfn_wait_fences_(device_, 1, &fence_, VK_TRUE, UINT64_MAX) != VK_SUCCESS) {
                    return;
                }
                fence_in_flight_ = false;
            }
            // Wait on SteamVR's per-texture timeline semaphore before sampling in dp_pack.frag
            // (with guard-sleep fallback if timeline sync is unavailable on this GPU/SteamVR).
            const auto t_dp0 = std::chrono::steady_clock::now();
            if (dp_relink_pending_.exchange(false, std::memory_order_acq_rel)) {
                dp_out_.Relink();
            }
            const bool dp_active = dp_out_.EnsureActive();
            // KMS async present: hand SteamVR's timelines to the GPU instead of waiting on the CPU.
            VkSemaphore dp_wait_sems[kMaxTlSems]{};
            uint32_t dp_wait_cnt = 0;
            bool dp_async = dp_active && dp_out_.CanSubmitKmsAsync() && dp_tl_cnt > 0;
            if (dp_async) {
                for (uint32_t k = 0; k < dp_tl_cnt; ++k) {
                    VkSemaphore sem = ImportTimelineLocked(dp_tl_sems[k]);
                    if (sem == VK_NULL_HANDLE) {
                        dp_async = false;
                        break;
                    }
                    dp_wait_sems[dp_wait_cnt++] = sem;
                }
                if (!dp_async) dp_wait_cnt = 0;
            }
            bool dp_tl_ok = dp_async;  // async: the GPU waits on the timelines
            if (!dp_async) {
                dp_tl_ok = (dp_tl_cnt > 0);
                for (uint32_t k = 0; k < dp_tl_cnt; ++k) {
                    if (WaitTimelineLocked(dp_tl_sems[k], dp_tl_vals[k], 50'000'000ULL) !=
                        TimelineWaitResult::Reached) {
                        dp_tl_ok = false;
                    }
                }
                if (!dp_tl_ok && kGuardSleepMs > 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(kGuardSleepMs));
                }
            }
            const auto t_dp1 = std::chrono::steady_clock::now();
            if (dp_active) {
                uint32_t fidx = ++dp_frame_index_;
                cur_meta_l.frame_index = fidx;
                cur_meta_r.frame_index = fidx;
                // Use the exact HMD pose SteamVR rendered this layer with (for artifact-free HMD TimeWarp),
                // guarding against degenerate zero quaternions.
                const float dqn2 = dp_layer.pose_rot[0] * dp_layer.pose_rot[0] +
                                   dp_layer.pose_rot[1] * dp_layer.pose_rot[1] +
                                   dp_layer.pose_rot[2] * dp_layer.pose_rot[2] +
                                   dp_layer.pose_rot[3] * dp_layer.pose_rot[3];
                if (std::isfinite(dqn2) && dqn2 >= 0.5f) {
                    for (int i = 0; i < 4; ++i) {
                        cur_meta_l.orientation[i] = dp_layer.pose_rot[i];
                        cur_meta_r.orientation[i] = dp_layer.pose_rot[i];
                    }
                    for (int i = 0; i < 3; ++i) {
                        cur_meta_l.position[i] = dp_layer.pose_pos[i];
                        cur_meta_r.position[i] = dp_layer.pose_pos[i];
                    }
                }
                uint64_t pre_vb_seq = 0;
                int64_t vb_off_us = -1;
                {
                    std::lock_guard<std::mutex> dvlk(dp_vblank_mu_);
                    pre_vb_seq = dp_vblank_seq_;
                    if (dp_has_hw_vblank_tp_) {
                        vb_off_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                        t_dp1 - dp_last_hw_vblank_tp_)
                                        .count();
                    }
                }
                pico_dp::LinuxDpDirectOutput::PresentTimings pt{};
                if (dp_out_.PresentDirect(cmd_buf_, fence_,
                                          dp_inputs, dp_input_cnt,
                                          cur_meta_l, cur_meta_r,
                                          static_cast<int32_t>(cur_dp_mode),
                                          static_cast<int32_t>(cur_dp_rot),
                                          &pt,
                                          dp_async ? dp_wait_sems : nullptr,
                                          dp_async ? dp_tl_vals : nullptr,
                                          dp_async ? dp_wait_cnt : 0u)) {
                    // The async path used its own per-buffer fence; the sync paths used `fence_`.
                    const bool used_own_fence =
                        pt.submission == pico_dp::LinuxDpDirectOutput::PresentSubmission::BufferFence;
                    fence_in_flight_ = !used_own_fence;
                    const auto t_dp2 = std::chrono::steady_clock::now();
                    // Wait for dp_pack.frag + dp_metadata.frag GPU read to finish BEFORE returning
                    // to vrcompositor! On NVIDIA Linux, OPAQUE_FD shared images have no implicit
                    // sync, so returning early allows vrcompositor to overwrite eye textures while
                    // dp_pack.frag is still sampling them.
                    if (!used_own_fence &&
                        pfn_wait_fences_(device_, 1, &fence_, VK_TRUE, 200'000'000ULL) == VK_SUCCESS) {
                        fence_in_flight_ = false;
                    }
                    const auto now = std::chrono::steady_clock::now();
                    const int64_t tl_us =
                        std::chrono::duration_cast<std::chrono::microseconds>(t_dp1 - t_dp0).count();
                    const int64_t fence_us =
                        std::chrono::duration_cast<std::chrono::microseconds>(now - t_dp2).count();
                    const uint32_t sc_cnt = dp_out_.SwapImageCount();
                    const bool hw_vb = dp_out_.HasHardwareVBlank();

                    // Live head-motion pose diagnostic (logs 35 consecutive frames once head turns
                    // after initial 2s startup settle)
                    auto quat_yaw_deg = [](const float q[4]) -> float {
                        const float x = q[0], y = q[1], z = q[2], w = q[3];
                        const float siny = 2.0f * (w * y + x * z);
                        const float cosy = 1.0f - 2.0f * (y * y + x * x);
                        return std::atan2(siny, cosy) * (180.0f / 3.14159265358979323846f);
                    };
                    const float yaw_sub = quat_yaw_deg(cur_meta_l.orientation);
                    const float yaw_live = quat_yaw_deg(dp_layer.live_rot);
                    float dyaw_sub = 0.0f;
                    if (dp_has_prev_yaw_) {
                        dyaw_sub = yaw_sub - dp_prev_yaw_sub_;
                        if (dyaw_sub > 180.0f) dyaw_sub -= 360.0f;
                        if (dyaw_sub < -180.0f) dyaw_sub += 360.0f;
                    }
                    dp_prev_yaw_sub_ = yaw_sub;
                    dp_has_prev_yaw_ = true;
                    const int64_t ts_dt_us =
                        (dp_prev_pose_ts_ns_ > 0 && dp_layer.pose_ts_ns > 0)
                            ? ((dp_layer.pose_ts_ns - dp_prev_pose_ts_ns_) / 1000LL)
                            : 0LL;
                    dp_prev_pose_ts_ns_ = dp_layer.pose_ts_ns;
                    if (!dp_motion_log_armed_ && fidx > 180u && std::fabs(dyaw_sub) > 0.6f) {
                        dp_motion_log_armed_ = true;
                    }
                    if (dp_motion_log_armed_ && dp_motion_log_count_ < 35u) {
                        ++dp_motion_log_count_;
                        float yaw_gap = yaw_sub - yaw_live;
                        if (yaw_gap > 180.0f) yaw_gap -= 360.0f;
                        if (yaw_gap < -180.0f) yaw_gap += 360.0f;
                        pico_dp::DpLog(
                            "[pico_dp] Motion #%02u f=%u vb_off=%lldus tl=%lldus fnc=%lldus ts_dt=%lldus hist=%d(err=%.5f) pred=%.2fms layers=%u yaw_sub=%.2f(d=%.2f) yaw_live=%.2f(gap=%.2f) w=%.3f/%.3f\n",
                            dp_motion_log_count_, fidx,
                            static_cast<long long>(vb_off_us),
                            static_cast<long long>(tl_us),
                            static_cast<long long>(fence_us),
                            static_cast<long long>(ts_dt_us),
                            dp_layer.pose_matched_history ? 1 : 0, dp_layer.best_err,
                            dp_layer.pred_s * 1000.0f, dp_input_cnt,
                            yaw_sub, dyaw_sub, yaw_live, yaw_gap,
                            cur_meta_l.orientation[3], dp_layer.live_rot[3]);
                    }

                    if (fidx <= 5u) {
                        pico_dp::DpLog(
                            "[pico_dp] Sync #%u: tl_cnt=%u tl_ok=%d tl_us=%lld acq_us=%lld sub_us=%lld pres_us=%lld fence_us=%lld img=%u/%u layers=%u/%u hw_vb=%d comp=%d\n",
                            fidx, dp_tl_cnt, dp_tl_ok ? 1 : 0,
                            static_cast<long long>(tl_us),
                            static_cast<long long>(pt.acq_us),
                            static_cast<long long>(pt.sub_us),
                            static_cast<long long>(pt.pres_us),
                            static_cast<long long>(fence_us),
                            pt.img_idx, sc_cnt, dp_input_cnt, dp_layers_cnt, hw_vb ? 1 : 0,
                            primary_comp_owned ? 1 : 0);
                    }

                    // 2-second steady-state DP-VR pacing & timing telemetry
                    if (!dp_stat_init_) {
                        dp_stat_init_ = true;
                        dp_stat_window_start_ = now;
                        dp_stat_vb_start_ = dp_hw_vblank_count_.load(std::memory_order_relaxed);
                        dp_stat_pose_start_ = dp_pose_rx_count_.load(std::memory_order_relaxed);
                    }
                    ++dp_stat_frames_;
                    dp_stat_tl_sum_ += tl_us;
                    dp_stat_acq_sum_ += pt.acq_us;
                    dp_stat_sub_sum_ += pt.sub_us;
                    dp_stat_pres_sum_ += pt.pres_us;
                    dp_stat_fence_sum_ += fence_us;
                    if (dp_layers_cnt > dp_stat_layers_max_) dp_stat_layers_max_ = dp_layers_cnt;
                    const auto win_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                            now - dp_stat_window_start_)
                                            .count();
                    if (win_ms >= 2000 && dp_stat_frames_ > 0) {
                        const uint64_t vb_now = dp_hw_vblank_count_.load(std::memory_order_relaxed);
                        const uint64_t vb_delta = vb_now - dp_stat_vb_start_;
                        const uint64_t pose_now = dp_pose_rx_count_.load(std::memory_order_relaxed);
                        const uint64_t pose_delta = pose_now - dp_stat_pose_start_;
                        const double secs = static_cast<double>(win_ms) / 1000.0;
                        const double fps = static_cast<double>(dp_stat_frames_) / secs;
                        const double vb_hz = static_cast<double>(vb_delta) / secs;
                        const double pose_hz = static_cast<double>(pose_delta) / secs;
                        pico_dp::DpLog(
                            "[pico_dp] Stats 2s: frames=%u fps=%.1f hw_vb=%d vb_hz=%.1f pose_hz=%.1f tl=%lldus acq=%lldus sub=%lldus pres=%lldus fence=%lldus sc=%u layers_max=%u q=[%.3f,%.3f,%.3f,%.3f]\n",
                            dp_stat_frames_, fps, hw_vb ? 1 : 0, vb_hz, pose_hz,
                            static_cast<long long>(dp_stat_tl_sum_ / dp_stat_frames_),
                            static_cast<long long>(dp_stat_acq_sum_ / dp_stat_frames_),
                            static_cast<long long>(dp_stat_sub_sum_ / dp_stat_frames_),
                            static_cast<long long>(dp_stat_pres_sum_ / dp_stat_frames_),
                            static_cast<long long>(dp_stat_fence_sum_ / dp_stat_frames_),
                            sc_cnt, dp_stat_layers_max_,
                            cur_meta_l.orientation[0], cur_meta_l.orientation[1],
                            cur_meta_l.orientation[2], cur_meta_l.orientation[3]);
                        dp_stat_window_start_ = now;
                        dp_stat_vb_start_ = vb_now;
                        dp_stat_pose_start_ = pose_now;
                        dp_stat_frames_ = 0;
                        dp_stat_tl_sum_ = 0;
                        dp_stat_acq_sum_ = 0;
                        dp_stat_sub_sum_ = 0;
                        dp_stat_pres_sum_ = 0;
                        dp_stat_fence_sum_ = 0;
                        dp_stat_layers_max_ = 0;
                    }

                    // Lock DP-VR to strictly 1 presented frame per DisplayPort VBlank:
                    // If `PresentDirect` returned quickly without crossing a VBlank (e.g. triple-buffered
                    // swapchain), `PostPresent()` waits for `pre_vb_seq + 1` so we NEVER slam 200+ FPS
                    // into the FIFO queue or tear mid-scanout. If `vkAcquireNextImageKHR` already waited
                    // across VBlank, `dp_vblank_seq_ >= pre_vb_seq + 1` is already satisfied (0ms extra wait).
                    // If modeset stalled (`pres_us > 25ms` on Frame #1), re-anchor to current `dp_vblank_seq_`.
                    {
                        std::lock_guard<std::mutex> dvlk(dp_vblank_mu_);
                        dp_target_vblank_seq_ = (pt.pres_us > 25000) ? (dp_vblank_seq_ + 1u) : (pre_vb_seq + 1u);
                        dp_present_pending_ = true;
                    }
                    // Only an async submission lands through the flip thread; a synchronous one
                    // (e.g. the first modeset frame) has nothing for PostPresent to wait for.
                    dp_async_frame_ = used_own_fence ? fidx : 0;
                    if (used_own_fence) dp_async_present_tp_ = t_dp0;
                    // The lead keeps adapting while the app runs below the refresh rate. Switching it
                    // off then (a87379a) only saved a little pose latency in GPU-bound apps, but
                    // without it every frame misses its vblank on this path, so an app that merely
                    // hitched (a loading screen) was held at half the refresh rate for good.
                    if (dp_out_.IsKmsScanout() && KmsLeadMode() < 0) {
                        if (dp_out_.IsKmsAsync()) {
                            UpdateAdaptiveLeadAsync();
                        } else {
                            UpdateAdaptiveLead(t_dp2);
                        }
                    }
                    std::lock_guard<std::mutex> rlk(read_mu_);
                    queued_this_present_ = true;
                    hold_until_read_ = false;
                } else if (pt.submission == pico_dp::LinuxDpDirectOutput::PresentSubmission::CallerFence) {
                    // Submitted on `fence_`, then presenting failed: the GPU may still sample the
                    // eye textures, so treat the fence as in flight and wait for it like above.
                    fence_in_flight_ = true;
                    if (pfn_wait_fences_(device_, 1, &fence_, VK_TRUE, 200'000'000ULL) == VK_SUCCESS) {
                        fence_in_flight_ = false;
                    }
                }
            }
            return;
        }

        if (enqueue_job) {
            uint64_t replaced_frame = 0;
            {
                std::lock_guard<std::mutex> jlk(job_mu_);
                if (worker_stop_) {
                    CloseWaitFds(job.wait_fds);
                    return;
                }
                if (job_pending_) {
                    CloseWaitFds(pending_job_.wait_fds);
                    replaced_frame = pending_job_.frame;
                }
                pending_job_ = job;
                job_pending_ = true;
            }
            if (replaced_frame != 0) {
                MarkRead(replaced_frame);
            }
            {
                std::lock_guard<std::mutex> rlk(read_mu_);
                last_queued_frame_ = job.frame;
                hold_until_read_ = job.compositor_owned;
                queued_this_present_ = true;
            }
            job_cv_.notify_one();
        }
    }

    void PostPresent(uint32_t throttle_frames) {
        const auto interval = GetVsyncInterval();

        // DP-VR hardware VBlank lock with running-start lead time:
        // Wait until the DisplayPort VBlank that scans out our presented frame, then sleep to
        // `lead_us` (default 3000us) BEFORE the *next* HW VBlank so `vrcompositor` renders with
        // the freshest HMD pose and `PresentDirect` (~1.8ms) completes BEFORE VBlank (cutting
        // 11.1ms of scanout queue delay while staying 1:1 locked at 90.0 Hz!).
        {
            std::unique_lock<std::mutex> dvlk(dp_vblank_mu_);
            if (dp_present_pending_ && dp_async_frame_ != 0 && dp_out_.IsKmsAsync()) {
                // Async KMS: wait (at most ~1 frame) for our own frame to land, then release the
                // compositor at the next running-start point (`lead` before a real vblank). On time,
                // the frame lands first and nothing extra is waited; if a flip queue built up, the
                // bounded wait skips one compositor frame and restores 1 frame in flight; when the
                // GPU is the bottleneck, we stop waiting after ~1 frame so the GPU stays fed.
                dp_present_pending_ = false;
                int64_t period_ns = dp_hw_vblank_period_ns_;
                if (period_ns < 5'000'000LL || period_ns > 25'000'000LL) {
                    period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(interval).count();
                }
                const uint64_t frame = dp_async_frame_;
                const auto present_tp = dp_async_present_tp_;
                dvlk.unlock();
                dp_out_.WaitFrameLanded(frame, present_tp + std::chrono::nanoseconds(period_ns) +
                                                   std::chrono::milliseconds(1));
                std::chrono::steady_clock::time_point vb_tp;
                {
                    std::lock_guard<std::mutex> plk(dp_vblank_mu_);
                    vb_tp = dp_last_hw_vblank_tp_;
                }
                const int64_t lead_us = CurrentLeadUs();
                const auto per = std::chrono::nanoseconds(period_ns);
                const auto now = std::chrono::steady_clock::now();
                auto wake = vb_tp + per * (1u + throttle_frames) - std::chrono::microseconds(lead_us);
                while (wake <= now) wake += per;
                std::this_thread::sleep_until(wake);
                return;
            }
            if (dp_present_pending_ && dp_out_.IsKmsScanout()) {
                // KMS: release the compositor exactly when our own flip lands (1 frame in flight).
                dp_present_pending_ = false;
                dvlk.unlock();
                const auto max_wait = interval * 2u + std::chrono::milliseconds(5);
                const bool landed = dp_out_.WaitPresentedFlip(
                    static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(max_wait).count()));
                // Running start (experimental, off by default): hold the compositor until `lead` us
                // before the next vblank so its frame lands on that vblank instead of idling ~10 ms
                // in the queue. KMS flips can't tear; set via the `dp-lead-us` flag file.
                const int64_t kKmsLeadUs = CurrentLeadUs();
                if (landed && kKmsLeadUs > 0 && throttle_frames == 0) {
                    int64_t period_ns = 0;
                    {
                        std::lock_guard<std::mutex> plk(dp_vblank_mu_);
                        period_ns = dp_hw_vblank_period_ns_;
                    }
                    if (period_ns < 5'000'000LL || period_ns > 25'000'000LL) {
                        period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(interval).count();
                    }
                    const auto wake = dp_out_.LastFlipTime() +
                                      std::chrono::nanoseconds(period_ns - kKmsLeadUs * 1000LL);
                    if (wake > std::chrono::steady_clock::now()) std::this_thread::sleep_until(wake);
                }
                if (throttle_frames > 0) {
                    std::unique_lock<std::mutex> tlk(dp_vblank_mu_);
                    const uint64_t wait_seq = dp_vblank_seq_ + static_cast<uint64_t>(throttle_frames);
                    dp_vblank_cv_.wait_for(tlk, interval * throttle_frames + std::chrono::milliseconds(5),
                                           [this, wait_seq] {
                                               return dp_vblank_seq_ >= wait_seq ||
                                                      vsync_stop_.load(std::memory_order_acquire) || worker_stop_;
                                           });
                }
                return;
            }
            if (dp_present_pending_) {
                dp_present_pending_ = false;
                const uint64_t wait_seq = dp_target_vblank_seq_ + static_cast<uint64_t>(throttle_frames);
                const auto max_wait = interval * (1u + throttle_frames) + std::chrono::milliseconds(5);
                dp_vblank_cv_.wait_for(dvlk, max_wait, [this, wait_seq] {
                    return dp_vblank_seq_ >= wait_seq || vsync_stop_.load(std::memory_order_acquire) ||
                           worker_stop_;
                });
                const bool has_vb_tp = dp_has_hw_vblank_tp_;
                const auto vb_tp = dp_last_hw_vblank_tp_;
                const int64_t period_ns = dp_hw_vblank_period_ns_;
                dvlk.unlock();

                // Keep default lead time at 0us so vrcompositor & scene apps (e.g. VRChat) get the
                // full 11.12ms frame budget and PresentDirect lands right after HW VBlank (avoiding
                // mid-scanout vertical tear lines on the 90 deg CW rotated panel and 45 FPS locks).
                static const int64_t kLeadUs = []() -> int64_t {
                    if (const char* env = std::getenv("PICO_DP_LEAD_US")) {
                        long v = std::strtol(env, nullptr, 10);
                        if (v >= 0 && v <= 9000) return static_cast<int64_t>(v);
                    }
                    return 0;
                }();
                if (has_vb_tp && kLeadUs > 0 && period_ns > (kLeadUs + 1000) * 1000LL) {
                    const auto wake_tp = vb_tp + std::chrono::nanoseconds(period_ns - kLeadUs * 1000LL);
                    const auto now = std::chrono::steady_clock::now();
                    if (wake_tp > now) {
                        std::this_thread::sleep_until(wake_tp);
                    }
                }
                return;
            }
        }

        // ALVR PR #3425 Commit 5 (Wi-Fi / USB streaming path):
        // - While idle (`!queued`) or when SteamVR asks to throttle (`throttle_frames > 0`),
        //   keep upstream vsync-grid pacing so idle compositor doesn't spin or hit Xid 32.
        // - For `vrcompositor`'s own textures (`hold_until_read == true`, e.g. empty room / Home /
        //   Dashboard), hold PostPresent ONLY until EncodeWorker finishes the GPU read (~0.7-1.5ms,
        //   capped at 1 frame interval) so vrcompositor's right-eye write doesn't overlap our read.
        // - For scene application textures (e.g. VRChat!), return IMMEDIATELY (0 ms hold!) so
        //   holding SteamVR's submit thread never stalls the app or drops FPS!
        bool queued = false;
        bool hold_read = false;
        uint64_t wait_frame = 0;
        {
            std::lock_guard<std::mutex> rlk(read_mu_);
            queued = queued_this_present_;
            hold_read = hold_until_read_;
            wait_frame = last_queued_frame_;
        }

        if (queued && throttle_frames == 0) {
            if (hold_read && wait_frame != 0) {
                std::unique_lock<std::mutex> rlk(read_mu_);
                read_cv_.wait_for(rlk, interval, [this, wait_frame] {
                    return last_read_frame_ >= wait_frame || worker_stop_;
                });
            }
            return;
        }

        std::chrono::steady_clock::time_point target{};
        bool has_tick = false;
        {
            std::lock_guard<std::mutex> vlk(vsync_mu_);
            if (vsync_has_last_tick_) {
                target = vsync_last_tick_ + interval * (1u + throttle_frames);
                has_tick = true;
            }
        }
        if (!has_tick) {
            std::this_thread::sleep_for(interval);
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (target > now) {
            std::this_thread::sleep_until(target);
        }
    }

    uint32_t TakeSkippedVsyncs() {
        std::lock_guard<std::mutex> vlk(vsync_mu_);
        const uint64_t skipped = vsync_skipped_;
        vsync_skipped_ = 0;
        return static_cast<uint32_t>(std::min<uint64_t>(skipped, UINT32_MAX));
    }

private:
    static constexpr int kGuardSleepMs = 4;
    static constexpr double kJobAgeLimitFrames = 1.5;
    static constexpr int64_t kGpuWaitPollCapFrames = 2;
    static constexpr uint32_t kGpuWaitDisarmThreshold = 30;
    static constexpr auto kVsyncRunningStart = std::chrono::microseconds(2000);

    static constexpr uint32_t kMaxStreamLayers = pico_dp::LinuxDpDirectOutput::kMaxDpLayers;

    struct EncodeJob {
        static constexpr uint32_t kMaxTlSems = kMaxStreamLayers * 2u;
        struct Layer {
            vr::SharedTextureHandle_t left_handle = 0;
            vr::SharedTextureHandle_t right_handle = 0;
            vr::VRTextureBounds_t left_bounds{0.0f, 0.0f, 1.0f, 1.0f};
            vr::VRTextureBounds_t right_bounds{0.0f, 0.0f, 1.0f, 1.0f};
        };
        uint64_t frame = 0;
        // Layer 0 is the scene; later layers (SteamVR overlays, Dashboard) are blended on top.
        uint32_t layer_count = 0;
        Layer layers[kMaxStreamLayers]{};
        float pose_rot[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        float pose_pos[3] = {0.0f, 1.6f, 0.0f};
        int64_t pose_ts_ns = 0;
        bool pose_matched_history = false;
        bool compositor_owned = false;
        uint32_t enc_codec = 0;
        uint32_t enc_bitrate_kbps = 75000;
        uint32_t enc_fps = 90;
        uint32_t idr_seq = 0;
        pico_dp::DpEyeMetadata meta_l{};
        pico_dp::DpEyeMetadata meta_r{};
        uint64_t generation = 0;
        uint32_t tl_wait_count = 0;
        // tl_sems[0..scene_tl_count) guard the scene layer, the rest only overlay layers.
        uint32_t scene_tl_count = 0;
        uint64_t tl_sems[kMaxTlSems]{};
        uint64_t tl_vals[kMaxTlSems]{};
        int wait_fds[2] = {-1, -1};
        std::chrono::steady_clock::time_point enqueue_tp{};
    };

    enum class TimelineWaitResult {
        Reached,
        TimedOut,
        NotImportable,
    };

    void MarkRead(uint64_t frame) {
        if (frame == 0) return;
        {
            std::lock_guard<std::mutex> rlk(read_mu_);
            if (frame > last_read_frame_) {
                last_read_frame_ = frame;
            }
        }
        read_cv_.notify_all();
    }

    // Import (once) SteamVR's OPAQUE_FD timeline semaphore for GPU- or CPU-side waits.
    VkSemaphore ImportTimelineLocked(uint64_t sem_handle) {
        if (!has_timeline_sem_ || !device_ || !pfn_create_sem_ || !pfn_import_sem_fd_) return VK_NULL_HANDLE;
        auto it = timeline_sems_.find(sem_handle);
        if (it != timeline_sems_.end()) return it->second;
        if (!pfn_wait_sems_) return VK_NULL_HANDLE;
        // Reuse the import path below via a zero-timeout wait on value 0 (always reached).
        WaitTimelineLocked(sem_handle, 0, 0);
        it = timeline_sems_.find(sem_handle);
        return (it != timeline_sems_.end()) ? it->second : VK_NULL_HANDLE;
    }

    TimelineWaitResult WaitTimelineLocked(uint64_t sem_handle, uint64_t target_value, uint64_t timeout_ns) {
        if (!has_timeline_sem_ || !device_ || !pfn_create_sem_ || !pfn_import_sem_fd_ || !pfn_wait_sems_) {
            return TimelineWaitResult::NotImportable;
        }
        auto it = timeline_sems_.find(sem_handle);
        if (it == timeline_sems_.end()) {
            int fd = steamvr_sync_.DupFd(sem_handle);
            if (fd < 0) return TimelineWaitResult::NotImportable;
            VkSemaphoreTypeCreateInfo stci{};
            stci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO;
            stci.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
            stci.initialValue = 0;
            VkSemaphoreCreateInfo sci{};
            sci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
            sci.pNext = &stci;
            VkSemaphore sem = VK_NULL_HANDLE;
            if (pfn_create_sem_(device_, &sci, nullptr, &sem) != VK_SUCCESS || sem == VK_NULL_HANDLE) {
                ::close(fd);
                return TimelineWaitResult::NotImportable;
            }
            VkImportSemaphoreFdInfoKHR isi{};
            isi.sType = VK_STRUCTURE_TYPE_IMPORT_SEMAPHORE_FD_INFO_KHR;
            isi.semaphore = sem;
            isi.flags = 0;
            isi.handleType = VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_FD_BIT;
            isi.fd = fd;
            if (pfn_import_sem_fd_(device_, &isi) != VK_SUCCESS) {
                ::close(fd);
                if (pfn_destroy_sem_) pfn_destroy_sem_(device_, sem, nullptr);
                return TimelineWaitResult::NotImportable;
            }
            // Vulkan now owns `fd` on successful import.
            it = timeline_sems_.emplace(sem_handle, sem).first;
        }
        VkSemaphoreWaitInfo wi{};
        wi.sType = VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO;
        wi.flags = 0;
        wi.semaphoreCount = 1;
        wi.pSemaphores = &it->second;
        wi.pValues = &target_value;
        VkResult r = pfn_wait_sems_(device_, &wi, timeout_ns);
        return (r == VK_SUCCESS) ? TimelineWaitResult::Reached : TimelineWaitResult::TimedOut;
    }

    void DestroyTimelineSemLocked(uint64_t sem_handle) {
        if (sem_handle == 0) return;
        auto it = timeline_sems_.find(sem_handle);
        if (it != timeline_sems_.end()) {
            if (device_ && it->second && pfn_destroy_sem_) {
                pfn_destroy_sem_(device_, it->second, nullptr);
            }
            timeline_sems_.erase(it);
        }
    }

    void DestroyAllTimelineSemsLocked() {
        if (device_ && pfn_destroy_sem_) {
            for (auto& [h, sem] : timeline_sems_) {
                if (sem) pfn_destroy_sem_(device_, sem, nullptr);
            }
        }
        timeline_sems_.clear();
        steamvr_sync_.ForgetAll();
    }

    std::chrono::nanoseconds GetVsyncInterval() const {
        int64_t ns = vsync_interval_ns_.load(std::memory_order_relaxed);
        if (ns < 5'000'000LL || ns > 40'000'000LL) {
            ns = 11'111'111LL; // 90 Hz default
        }
        return std::chrono::nanoseconds(ns);
    }

    void StartBackgroundThreads() {
        {
            std::lock_guard<std::mutex> jlk(job_mu_);
            worker_stop_ = false;
            job_pending_ = false;
        }
        if (!encode_thread_.joinable()) {
            encode_thread_ = std::thread(&LinuxDirectModeVulkan::EncodeWorkerLoop, this);
        }
        vsync_stop_.store(false, std::memory_order_release);
        if (!vsync_thread_.joinable()) {
            vsync_thread_ = std::thread(&LinuxDirectModeVulkan::VsyncAnnouncerLoop, this);
        }
    }

    void StopBackgroundThreads() {
        // Stop VSync announcer before encode worker (exact ALVR teardown order).
        vsync_stop_.store(true, std::memory_order_release);
        dp_vblank_cv_.notify_all();
        if (vsync_thread_.joinable()) {
            vsync_thread_.join();
        }
        uint64_t dropped = 0;
        {
            std::lock_guard<std::mutex> jlk(job_mu_);
            worker_stop_ = true;
            if (job_pending_) {
                CloseWaitFds(pending_job_.wait_fds);
                dropped = pending_job_.frame;
                job_pending_ = false;
            }
        }
        if (dropped != 0) MarkRead(dropped);
        read_cv_.notify_all();
        dp_vblank_cv_.notify_all();
        job_cv_.notify_all();
        if (encode_thread_.joinable()) {
            encode_thread_.join();
        }
    }

    void DrainPendingJob() {
        uint64_t dropped = 0;
        {
            std::lock_guard<std::mutex> jlk(job_mu_);
            if (job_pending_) {
                CloseWaitFds(pending_job_.wait_fds);
                dropped = pending_job_.frame;
                job_pending_ = false;
            }
        }
        if (dropped != 0) MarkRead(dropped);
    }

public:
    // Current running-start lead (0 unless KMS scanout is active).
    int64_t CurrentLeadUs() const {
        if (!dp_out_.IsKmsScanout()) return 0;
        const int64_t mode = KmsLeadMode();
        if (mode >= 0) return mode;
        return dp_lead_us_.load(std::memory_order_acquire);
    }

private:
    // `done`: when our page flip was committed. work = done - announced vsync covers the
    // compositor and our render/copy; the flip must be committed before the real vblank, which
    // is `lead` after the announced one.
    void UpdateAdaptiveLead(std::chrono::steady_clock::time_point done) {
        std::chrono::steady_clock::time_point ann{};
        {
            std::lock_guard<std::mutex> vlk(vsync_mu_);
            if (!vsync_has_last_tick_) return;
            ann = vsync_last_tick_;
        }
        int64_t period_us = 11119;
        {
            std::lock_guard<std::mutex> plk(dp_vblank_mu_);
            if (dp_hw_vblank_period_ns_ > 5'000'000LL && dp_hw_vblank_period_ns_ < 25'000'000LL) {
                period_us = dp_hw_vblank_period_ns_ / 1000LL;
            }
        }
        const int64_t work = std::chrono::duration_cast<std::chrono::microseconds>(done - ann).count();
        if (work < 0 || work > period_us) return;  // stale announcement / stalled frame
        const int64_t lead = dp_lead_us_.load(std::memory_order_acquire);
        constexpr int64_t kMin = 2500, kMargin = 1500;
        const int64_t kMax = LeadCapUs();
        auto set_lead = [&](int64_t nl, const char* why, int64_t ref) {
            nl = std::clamp<int64_t>(nl, kMin, kMax);
            if (nl == lead) return;
            dp_lead_us_.store(nl, std::memory_order_release);
            pico_dp::DpLog("[pico_dp] KMS lead %lld -> %lld us (%s, work=%lld us)\n", static_cast<long long>(lead),
                           static_cast<long long>(nl), why, static_cast<long long>(ref));
        };
        if (work > lead - 500) {  // about to miss the real vblank: back off right away
            set_lead(std::max(lead + kMargin, work + kMargin + 500), "near miss", work);
            lead_hist_n_ = 0;
            return;
        }
        lead_hist_[lead_hist_n_++] = work;
        if (lead_hist_n_ >= kLeadHist) {
            std::array<int64_t, kLeadHist> v = lead_hist_;
            std::sort(v.begin(), v.end());
            const int64_t p98 = v[(kLeadHist * 98) / 100];
            const int64_t target = p98 + kMargin;
            set_lead(target > lead ? target : std::max(target, lead - 250), "p98", p98);
            lead_hist_n_ = 0;
        }
    }

    // Largest running-start lead: just under one refresh period (~10.4 ms at 90 Hz). A fixed 9 ms
    // cap was too low under game load: compositor + copy + flip then took slightly longer, every
    // frame missed its vblank by a hair and SteamVR sat at half the refresh rate.
    int64_t LeadCapUs() {
        int64_t period_us = 11111;
        {
            std::lock_guard<std::mutex> plk(dp_vblank_mu_);
            if (dp_hw_vblank_period_ns_ > 5'000'000LL && dp_hw_vblank_period_ns_ < 25'000'000LL) {
                period_us = dp_hw_vblank_period_ns_ / 1000LL;
            }
        }
        return std::max<int64_t>(3000, period_us - 700);
    }

    // Async KMS: adapt the running-start lead from landed flips. Keep the GPU-done -> vblank margin
    // around 1.5 ms: grow at once when frames come in tight or slip a vblank, shrink slowly.
    void UpdateAdaptiveLeadAsync() {
        pico_dp::LinuxDpDirectOutput::LeadSample smp;
        while (dp_out_.PopLeadSample(&smp)) {
            const int64_t lead = dp_lead_us_.load(std::memory_order_acquire);
            constexpr int64_t kMin = 2500;
            const int64_t kMax = LeadCapUs();
            auto set_lead = [&](int64_t nl, const char* why) {
                nl = std::clamp<int64_t>(nl, kMin, kMax);
                if (nl == lead) return;
                dp_lead_us_.store(nl, std::memory_order_release);
                pico_dp::DpLog("[pico_dp] KMS lead %lld -> %lld us (%s, margin=%lld us)\n",
                               static_cast<long long>(lead), static_cast<long long>(nl), why,
                               static_cast<long long>(smp.margin_us));
            };
            if (smp.missed) {
                set_lead(lead + 1000, "missed vblank");
                lead_ok_frames_ = 0;
                lead_min_margin_ = INT64_MAX;
                continue;
            }
            if (smp.margin_us < 700) {
                set_lead(lead + (1500 - smp.margin_us), "tight");
                lead_ok_frames_ = 0;
                lead_min_margin_ = INT64_MAX;
                continue;
            }
            lead_min_margin_ = std::min(lead_min_margin_, smp.margin_us);
            if (++lead_ok_frames_ >= 180) {  // ~2 s without tight frames
                if (lead_min_margin_ > 2000) set_lead(lead - std::min<int64_t>(250, lead_min_margin_ - 1500), "slack");
                lead_ok_frames_ = 0;
                lead_min_margin_ = INT64_MAX;
            }
        }
    }

    void VsyncAnnouncerLoop() {
        {
            std::lock_guard<std::mutex> vlk(vsync_mu_);
            vsync_next_ = std::chrono::steady_clock::now() + GetVsyncInterval();
            vsync_has_last_tick_ = false;
            vsync_skipped_ = 0;
        }
        uint32_t hw_vb_log_count = 0;
        bool has_prev_hw_vb = false;
        std::chrono::steady_clock::time_point prev_hw_vb{};

        while (!vsync_stop_.load(std::memory_order_acquire)) {
            const auto interval = GetVsyncInterval();

            // Hardware DisplayPort VBlank lock (exact Linux equivalent of official
            // `NvDirectModeModule::BeforeRender` waiting on the DisplayPort VSync event):
            if (dp_out_.HasHardwareVBlank()) {
                if (dp_out_.WaitForVBlank(25'000'000ULL)) {
                    if (vsync_stop_.load(std::memory_order_acquire)) break;
                    const auto now = std::chrono::steady_clock::now();
                    if (hw_vb_log_count < 5u) {
                        const int64_t dt_us =
                            has_prev_hw_vb
                                ? std::chrono::duration_cast<std::chrono::microseconds>(now - prev_hw_vb)
                                      .count()
                                : 0;
                        ++hw_vb_log_count;
                        pico_dp::DpLog("[pico_dp] HW VBlank #%u: dt_us=%lld\n",
                                       hw_vb_log_count, static_cast<long long>(dt_us));
                    }
                    prev_hw_vb = now;
                    has_prev_hw_vb = true;

                    dp_hw_vblank_count_.fetch_add(1u, std::memory_order_relaxed);
                    {
                        std::lock_guard<std::mutex> dvlk(dp_vblank_mu_);
                        if (dp_has_hw_vblank_tp_) {
                            const int64_t dt_ns =
                                std::chrono::duration_cast<std::chrono::nanoseconds>(
                                    now - dp_last_hw_vblank_tp_)
                                    .count();
                            if (dt_ns > 5'000'000LL && dt_ns < 25'000'000LL) {
                                dp_hw_vblank_period_ns_ =
                                    (dp_hw_vblank_period_ns_ * 7LL + dt_ns) / 8LL;
                            }
                        }
                        dp_last_hw_vblank_tp_ = now;
                        dp_has_hw_vblank_tp_ = true;
                        ++dp_vblank_seq_;
                    }
                    dp_vblank_cv_.notify_all();

                    // KMS running start: announce the vblank `lead` early (relative to the next one).
                    auto announced = now;
                    if (const int64_t lead_us = CurrentLeadUs(); lead_us > 0) {
                        int64_t period_ns = 0;
                        {
                            std::lock_guard<std::mutex> plk(dp_vblank_mu_);
                            period_ns = dp_hw_vblank_period_ns_;
                        }
                        announced = now + std::chrono::nanoseconds(period_ns - lead_us * 1000LL);
                        std::this_thread::sleep_until(announced);
                        if (vsync_stop_.load(std::memory_order_acquire)) break;
                    }
                    if (auto* host = vr::VRServerDriverHost()) {
                        host->VsyncEvent(0.0);
                    }
                    {
                        std::lock_guard<std::mutex> vlk(vsync_mu_);
                        vsync_last_tick_ = announced;
                        vsync_has_last_tick_ = true;
                        vsync_next_ = now + interval;
                    }
                    continue;
                }
                if (vsync_stop_.load(std::memory_order_acquire)) break;
                // Transient timeout or HW VBlank disabled: reset software grid to avoid catchup burst
                has_prev_hw_vb = false;
                {
                    std::lock_guard<std::mutex> vlk(vsync_mu_);
                    vsync_next_ = std::chrono::steady_clock::now() + interval;
                }
            } else {
                has_prev_hw_vb = false;
            }

            std::chrono::steady_clock::time_point next{};
            {
                std::lock_guard<std::mutex> vlk(vsync_mu_);
                next = vsync_next_;
            }
            const auto announce = next - kVsyncRunningStart;
            const auto before = std::chrono::steady_clock::now();
            if (announce > before) {
                std::this_thread::sleep_until(announce);
            }
            if (vsync_stop_.load(std::memory_order_acquire)) break;

            // Signed offset (negative if wake overshot): absorbs OS timer jitter instead of drifting!
            const auto now = std::chrono::steady_clock::now();
            const double offset_s = std::chrono::duration<double>(announce - now).count();
            {
                std::lock_guard<std::mutex> dvlk(dp_vblank_mu_);
                ++dp_vblank_seq_;
            }
            dp_vblank_cv_.notify_all();
            if (auto* host = vr::VRServerDriverHost()) {
                host->VsyncEvent(offset_s);
            }

            {
                std::lock_guard<std::mutex> vlk(vsync_mu_);
                vsync_last_tick_ = next;
                vsync_has_last_tick_ = true;
                auto advance = next + interval;
                const auto after = std::chrono::steady_clock::now();
                while (advance <= after) {
                    advance += interval;
                    ++vsync_skipped_;
                }
                vsync_next_ = advance;
            }
        }
        dp_vblank_cv_.notify_all();
        std::lock_guard<std::mutex> vlk(vsync_mu_);
        vsync_has_last_tick_ = false;
    }

    void EncodeWorkerLoop() {
        auto stat_window_start = std::chrono::steady_clock::now();
        uint32_t stat_enc = 0;
        uint32_t stat_skip_age = 0;
        uint32_t stat_skip_tl = 0;
        uint32_t stat_hist_hit = 0;
        uint32_t stat_comp = 0;
        uint32_t stat_layers_max = 0;  // most layers composited into one frame
        uint32_t stat_tl_used = 0;
        int64_t stat_tl_wait_us_sum = 0;
        int64_t stat_aadt_us_sum = 0;
        int64_t stat_nvenc_us_sum = 0;

        while (true) {
            EncodeJob job{};
            {
                std::unique_lock<std::mutex> jlk(job_mu_);
                job_cv_.wait(jlk, [this] { return job_pending_ || worker_stop_; });
                if (worker_stop_) break;
                job = pending_job_;
                pending_job_.wait_fds[0] = -1;
                pending_job_.wait_fds[1] = -1;
                job_pending_ = false;
            }

            const auto interval = GetVsyncInterval();
            const auto age_limit = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double, std::nano>(interval.count() * kJobAgeLimitFrames));
            if (std::chrono::steady_clock::now() - job.enqueue_tp > age_limit) {
                CloseWaitFds(job.wait_fds);
                MarkRead(job.frame);
                ++stat_skip_age;
                continue;
            }

            // Hold ONLY `enc_mu_` during timeline wait + Vulkan AADT + NVENC + socket send so
            // SubmitLayer(), GetNextSwapTextureSetIndex(), and Present() NEVER block!
            std::lock_guard<std::mutex> elk(enc_mu_);
            if (dp_out_.IsActive()) {
                dp_out_.Shutdown();
            }
            dp_out_.MarkIdle();

            bool generation_ok = false;
            {
                std::lock_guard<std::mutex> plk(present_mu_);
                generation_ok = ready_ && (job.generation == swap_generation_);
            }
            if (!generation_ok) {
                CloseWaitFds(job.wait_fds);
                MarkRead(job.frame);
                continue;
            }

            int64_t tl_wait_us = 0;
            bool used_timeline = false;
            if (job.tl_wait_count > 0 && has_timeline_sem_) {
                // Exact SteamVR per-texture Vulkan timeline semaphore wait (ALVR PR #3425):
                // shared budget across both eyes (4 frame intervals ~44ms), zero blind guard sleep!
                const auto t_tl0 = std::chrono::steady_clock::now();
                auto deadline = t_tl0 + interval * 4;
                bool confirmed = true;
                for (uint32_t k = 0; k < job.tl_wait_count; ++k) {
                    if (k == job.scene_tl_count) {
                        // Overlays get at most one more frame interval: a slow overlay must not
                        // hold back a scene frame that is already ready.
                        deadline = std::min(deadline, std::chrono::steady_clock::now() + interval);
                    }
                    const auto rem_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        deadline - std::chrono::steady_clock::now()).count();
                    const uint64_t timeout_ns = (rem_ns > 0) ? static_cast<uint64_t>(rem_ns) : 0ULL;
                    auto res = WaitTimelineLocked(job.tl_sems[k], job.tl_vals[k], timeout_ns);
                    if (res != TimelineWaitResult::Reached) {
                        // Overlay semaphores come after the scene's: a failed overlay wait drops
                        // the overlays, not the frame.
                        if (k >= job.scene_tl_count) {
                            job.layer_count = std::min(job.layer_count, 1u);
                            break;
                        }
                        confirmed = false;
                        if (tl_fail_log_count_ < 8) {
                            ++tl_fail_log_count_;
                            if (auto* log = vr::VRDriverLog()) {
                                char msg[192];
                                std::snprintf(
                                    msg, sizeof(msg),
                                    "[pico_linux] Timeline wait failed (#%u): sem=0x%llx val=%llu res=%d\n",
                                    tl_fail_log_count_,
                                    static_cast<unsigned long long>(job.tl_sems[k]),
                                    static_cast<unsigned long long>(job.tl_vals[k]),
                                    static_cast<int>(res));
                                log->Log(msg);
                            }
                        }
                        break;
                    }
                }
                tl_wait_us = std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - t_tl0).count();
                CloseWaitFds(job.wait_fds);
                if (!confirmed) {
                    MarkRead(job.frame);
                    ++stat_skip_tl;
                    continue;
                }
                used_timeline = true;
            } else {
                // Fallback path when SteamVR timeline semaphore is unavailable (e.g. non-NVIDIA/old SteamVR)
                if (job.wait_fds[0] >= 0 || job.wait_fds[1] >= 0) {
                    bool drop_fds = gpu_wait_poll_disarmed_;
                    if (!drop_fds) {
                        struct pollfd pfds[2]{};
                        nfds_t count = 0;
                        for (int e = 0; e < 2; ++e) {
                            if (job.wait_fds[e] >= 0) {
                                pfds[count].fd = job.wait_fds[e];
                                pfds[count].events = POLLIN;
                                ++count;
                            }
                        }
                        const auto deadline = std::chrono::steady_clock::now() + interval * kGpuWaitPollCapFrames;
                        bool all_signaled = false;
                        while (!all_signaled) {
                            const int rem_ms = static_cast<int>(
                                std::chrono::duration_cast<std::chrono::milliseconds>(
                                    deadline - std::chrono::steady_clock::now()).count());
                            if (rem_ms < 0) break;
                            if (::poll(pfds, count, rem_ms) <= 0) break;
                            all_signaled = true;
                            for (nfds_t i = 0; i < count; ++i) {
                                if ((pfds[i].revents & POLLIN) == 0) {
                                    all_signaled = false;
                                }
                            }
                        }
                        if (all_signaled) {
                            gpu_wait_consec_timeouts_ = 0;
                        } else if (++gpu_wait_consec_timeouts_ >= kGpuWaitDisarmThreshold) {
                            gpu_wait_poll_disarmed_ = true;
                            if (auto* log = vr::VRDriverLog()) {
                                log->Log("[pico_linux] EncodeWorker: writer fence poll timed out 30x; disarming\n");
                            }
                        }
                    }
                    CloseWaitFds(job.wait_fds);
                }
                if (kGuardSleepMs > 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(kGuardSleepMs));
                }
                if (worker_stop_) {
                    MarkRead(job.frame);
                    break;
                }
            }

            int64_t aadt_us = 0;
            int64_t nvenc_us = 0;
            if (ProcessEncodeJobLocked(job, &aadt_us, &nvenc_us)) {
                ++stat_enc;
                if (used_timeline) {
                    ++stat_tl_used;
                    stat_tl_wait_us_sum += tl_wait_us;
                }
                if (job.pose_matched_history) ++stat_hist_hit;
                if (job.compositor_owned) ++stat_comp;
                stat_layers_max = std::max(stat_layers_max, job.layer_count);
                stat_aadt_us_sum += aadt_us;
                stat_nvenc_us_sum += nvenc_us;
            }
            // Safety net: ensure PostPresent is always released even if ProcessEncodeJobLocked exited early.
            MarkRead(job.frame);

            const auto now_tp = std::chrono::steady_clock::now();
            if (now_tp - stat_window_start >= std::chrono::seconds(5)) {
                if (stat_enc > 0 || stat_skip_age > 0 || stat_skip_tl > 0) {
                    if (auto* log = vr::VRDriverLog()) {
                        const int64_t avg_tl = stat_tl_used ? (stat_tl_wait_us_sum / stat_tl_used) : 0;
                        const int64_t avg_aadt = stat_enc ? (stat_aadt_us_sum / stat_enc) : 0;
                        const int64_t avg_nvenc = stat_enc ? (stat_nvenc_us_sum / stat_enc) : 0;
                        char msg[384];
                        std::snprintf(
                            msg, sizeof(msg),
                            "[pico_linux] Worker 5s: enc=%u skip_age=%u skip_tl=%u tl=%u(avg=%lldus) aadt=%lldus nvenc=%lldus hist=%u/%u comp=%u layers=%u gaze=%s L=[%.3f,%.3f] R=[%.3f,%.3f] moves=%u\n",
                            stat_enc, stat_skip_age, stat_skip_tl, stat_tl_used,
                            static_cast<long long>(avg_tl), static_cast<long long>(avg_aadt),
                            static_cast<long long>(avg_nvenc), stat_hist_hit, stat_enc, stat_comp, stat_layers_max,
                            StreamLiveGazeEnabled() ? "live" : "locked",
                            stream_gaze_hold_l_[0], stream_gaze_hold_l_[1],
                            stream_gaze_hold_r_[0], stream_gaze_hold_r_[1],
                            stream_gaze_moves_.exchange(0, std::memory_order_relaxed));
                        log->Log(msg);
                    }
                }
                stat_window_start = now_tp;
                stat_enc = 0;
                stat_skip_age = 0;
                stat_skip_tl = 0;
                stat_hist_hit = 0;
                stat_comp = 0;
                stat_layers_max = 0;
                stat_tl_used = 0;
                stat_tl_wait_us_sum = 0;
                stat_aadt_us_sum = 0;
                stat_nvenc_us_sum = 0;
            }
        }
    }

    bool ProcessEncodeJobLocked(const EncodeJob& job, int64_t* out_aadt_us, int64_t* out_nvenc_us) {
        struct ResolvedLayer {
            ImportedTex tl{};
            ImportedTex tr{};
            vr::VRTextureBounds_t left_bounds{0.0f, 0.0f, 1.0f, 1.0f};
            vr::VRTextureBounds_t right_bounds{0.0f, 0.0f, 1.0f, 1.0f};
            VkImageView view_l = VK_NULL_HANDLE;
            VkImageView view_r = VK_NULL_HANDLE;
        };
        ResolvedLayer layers[kMaxStreamLayers]{};
        uint32_t layer_cnt = 0;
        {
            std::lock_guard<std::mutex> plk(present_mu_);
            if (!ready_ || job.generation != swap_generation_ || job.layer_count == 0) return false;
            const uint32_t n = std::min(job.layer_count, kMaxStreamLayers);
            for (uint32_t li = 0; li < n; ++li) {
                auto it_l = textures_.find(job.layers[li].left_handle);
                auto it_r = textures_.find(job.layers[li].right_handle);
                if (it_l == textures_.end() || it_r == textures_.end()) {
                    if (li == 0) return false;  // no scene, nothing to encode
                    continue;
                }
                layers[layer_cnt].tl = it_l->second;
                layers[layer_cnt].tr = it_r->second;
                layers[layer_cnt].left_bounds = job.layers[li].left_bounds;
                layers[layer_cnt].right_bounds = job.layers[li].right_bounds;
                ++layer_cnt;
            }
        }
        if (fence_in_flight_) {
            if (pfn_wait_fences_(device_, 1, &fence_, VK_TRUE, UINT64_MAX) != VK_SUCCESS) {
                return false;
            }
            fence_in_flight_ = false;
        }
        const ImportedTex* tl = &layers[0].tl;
        const ImportedTex* tr = &layers[0].tr;

        const uint32_t cur_enc_codec = job.enc_codec;
        const uint32_t cur_enc_bitrate_kbps = job.enc_bitrate_kbps;
        const uint32_t cur_enc_fps = job.enc_fps;
        const uint32_t cur_idr_seq = job.idr_seq;
        const pico_dp::DpEyeMetadata& cur_meta_l = job.meta_l;
        const pico_dp::DpEyeMetadata& cur_meta_r = job.meta_r;
        const ResolvedLayer* active = &layers[0];

        auto span_dim = [](uint32_t full, float mn, float mx) -> uint32_t {
            float span = std::fabs(std::clamp(mx, 0.0f, 1.0f) - std::clamp(mn, 0.0f, 1.0f));
            if (span < 1e-4f) return full;
            return std::max<uint32_t>(4u, static_cast<uint32_t>(std::lround(span * static_cast<float>(full))));
        };
        uint32_t l_w = span_dim(tl->width, active->left_bounds.uMin, active->left_bounds.uMax);
        uint32_t l_h = span_dim(tl->height, active->left_bounds.vMin, active->left_bounds.vMax);
        uint32_t r_w = span_dim(tr->width, active->right_bounds.uMin, active->right_bounds.uMax);
        uint32_t r_h = span_dim(tr->height, active->right_bounds.vMin, active->right_bounds.vMax);
        uint32_t src_eye_w = std::min(l_w, r_w);
        uint32_t src_eye_h = std::min(l_h, r_h);
        if (src_eye_w < 4 || src_eye_h < 4) return false;

        // Streaming mode: HMD `AADTModuleGLES` (`PipeConfig[0] = 4`) ALWAYS runs ET-AADT +
        // `CalculateExpansionUV` expansion on incoming video frames. Pre-compressing each eye on
        // the GPU with the exact mathematical inverse (`stream_aadt.frag`) both eliminates lens
        // warp/magnification distortion AND reduces pixel count by 4x (5.76x for render_w >= 3000)
        // while preserving 1:1 native sharpness in the fovea!
        const uint32_t tgt_w = target_eye_w_.load(std::memory_order_relaxed);
        const uint32_t tgt_h = target_eye_h_.load(std::memory_order_relaxed);
        const uint32_t render_w = (tgt_w >= 320) ? tgt_w : src_eye_w;
        const uint32_t render_h = (tgt_h >= 320) ? tgt_h : src_eye_h;
        const bool aadt_large = (render_w >= kAadtHighResThreshold);
        const bool can_aadt = has_graphics_queue_ && EnsureStreamAadtPipelineLocked();
        stream_overlays_ok_.store(can_aadt && aadt_blend_pipe_ != VK_NULL_HANDLE, std::memory_order_relaxed);

        uint32_t eye_w = can_aadt ? CalcStreamAadtDim(render_w, aadt_large) : src_eye_w;
        uint32_t eye_h = can_aadt ? CalcStreamAadtDim(render_h, aadt_large) : src_eye_h;
        if (!can_aadt && tgt_w >= 320 && tgt_h >= 320 && (eye_w > tgt_w || eye_h > tgt_h)) {
            eye_w = std::min(eye_w, tgt_w) & ~1u;
            eye_h = std::min(eye_h, tgt_h) & ~1u;
        }
        size_t bytes = static_cast<size_t>(eye_w) * 2u * 4u * static_cast<size_t>(eye_h);
        if (bytes > kShmSlotCapacity) {
            double scale = std::sqrt(static_cast<double>(kShmSlotCapacity) / static_cast<double>(bytes));
            eye_w = std::max<uint32_t>(4u, static_cast<uint32_t>(std::floor(eye_w * scale)) & ~1u);
            eye_h = std::max<uint32_t>(4u, static_cast<uint32_t>(std::floor(eye_h * scale)) & ~1u);
            bytes = static_cast<size_t>(eye_w) * 2u * 4u * static_cast<size_t>(eye_h);
        }
        uint32_t total_w = eye_w * 2u;
        uint32_t stride = total_w * 4u;
        if (eye_w < 4 || eye_h < 4 || bytes > kShmSlotCapacity) return false;

        // ET-AADT warp centre. Following the eye-tracking gaze keeps whatever the user looks at
        // at full detail, as the official PICO Connect does; locked to (0.5, 0.5) the sharp
        // region stays in the middle and looking elsewhere shows the ~4x compressed periphery.
        // The same gaze goes into the frame header (GazePoint2D), so the headset expands with it.
        float used_gaze_l[2] = {0.5f, 0.5f};
        float used_gaze_r[2] = {0.5f, 0.5f};
        if (StreamLiveGazeEnabled()) {
            SanitizeStreamGaze(cur_meta_l.gaze, used_gaze_l);
            SanitizeStreamGaze(cur_meta_r.gaze, used_gaze_r);
            // Ignore eye-tracker noise and microsaccades (~2 deg): the sharp region is far wider,
            // and re-warping on every small wobble only makes the periphery shimmer and costs
            // bitrate as inter prediction breaks.
            const bool moved_l = HoldStreamGaze(stream_gaze_hold_l_, used_gaze_l);
            const bool moved_r = HoldStreamGaze(stream_gaze_hold_r_, used_gaze_r);
            if (moved_l || moved_r) {
                stream_gaze_moves_.fetch_add(1, std::memory_order_relaxed);
                LogStreamGazeMove(used_gaze_l, used_gaze_r, cur_meta_l.gaze, cur_meta_r.gaze);
            }
        }

        // Zero-copy in-VRAM Vulkan -> CUDA -> NVENC direct hardware encoding path!
        // Eliminates FFmpeg subprocesses, OS pipes, and all 6 CPU pixel copies.
        const bool try_nvenc =
            can_aadt && (cur_enc_codec >= 1 && cur_enc_codec <= 3) &&
            EnsureNvencExportLocked(eye_w, eye_h, cur_enc_fps, cur_enc_codec, cur_enc_bitrate_kbps);
        const uint32_t res_w = try_nvenc ? eye_w : total_w;
        const uint32_t res_h = try_nvenc ? (eye_h * 2u) : eye_h;

        if (!try_nvenc && !shm_ptr_) return false;

        // Determine if we run GPU AADT shader pass, fallback blit, or direct 4-BPP copy
        auto is_identity_bounds = [](const vr::VRTextureBounds_t& b) {
            return std::fabs(b.uMin - 0.0f) < 1e-4f && std::fabs(b.uMax - 1.0f) < 1e-4f &&
                   std::fabs(b.vMin - 0.0f) < 1e-4f && std::fabs(b.vMax - 1.0f) < 1e-4f;
        };
        const bool same_image = (tl->image == tr->image);
        const bool resized = (eye_w != src_eye_w) || (eye_h != src_eye_h);

        // AADT pass: every layer with views for both eyes (the scene must have them). The blit
        // and raw-copy fallbacks below only carry the scene layer.
        uint32_t aadt_layer_cnt = 0;
        if (can_aadt && EnsureResolveImageLocked(res_w, res_h) && resolve_fb_ != VK_NULL_HANDLE) {
            // Overlay layers need the blend pipeline; without it only the scene is drawn.
            const uint32_t max_layers = (aadt_blend_pipe_ != VK_NULL_HANDLE) ? layer_cnt : std::min(layer_cnt, 1u);
            for (uint32_t li = 0; li < max_layers; ++li) {
                const VkImageView vl = GetOrCreateStreamEyeViewLocked(layers[li].tl.image, layers[li].tl.format);
                const VkImageView vr_ = GetOrCreateStreamEyeViewLocked(layers[li].tr.image, layers[li].tr.format);
                if (vl == VK_NULL_HANDLE || vr_ == VK_NULL_HANDLE) {
                    if (li == 0) break;
                    continue;
                }
                if (aadt_layer_cnt != li) layers[aadt_layer_cnt] = layers[li];
                layers[aadt_layer_cnt].view_l = vl;
                layers[aadt_layer_cnt].view_r = vr_;
                ++aadt_layer_cnt;
            }
        }
        const bool use_aadt = aadt_layer_cnt > 0;
        const bool use_nvenc = try_nvenc && use_aadt;

        const bool need_blit =
            !use_aadt &&
            (same_image || resized ||
             !Is4BppFormat(tl->format) || !Is4BppFormat(tr->format) ||
             (IsBgraFormat(tl->format) != IsBgraFormat(tr->format)) ||
             !is_identity_bounds(active->left_bounds) || !is_identity_bounds(active->right_bounds));

        const bool use_blit = need_blit && has_graphics_queue_ && pfn_cmd_blit_img_ &&
                              EnsureResolveImageLocked(total_w, eye_h);
        if (!use_aadt && !use_blit && (resized || !Is4BppFormat(tl->format) || !Is4BppFormat(tr->format))) {
            return false;
        }
        if (!use_aadt && !use_blit && (eye_w > tl->width || eye_h > tl->height || eye_w > tr->width || eye_h > tr->height)) {
            return false;
        }

        if (!logged_first_present_) {
            logged_first_present_ = true;
            if (auto* log = vr::VRDriverLog()) {
                char msg[384];
                std::snprintf(
                    msg, sizeof(msg),
                    "[pico_linux] Present first frame: tl=%ux%u(fmt=%d) tr=%ux%u render=%ux%u eye=%ux%u aadt=%d(large=%d) nvenc=%d(codec=%u,%ukbps) blit=%d raw_gazeL=[%.3f,%.3f] raw_gazeR=[%.3f,%.3f]\n",
                    tl->width, tl->height, static_cast<int>(tl->format),
                    tr->width, tr->height, render_w, render_h, eye_w, eye_h,
                    use_aadt ? 1 : 0, aadt_large ? 1 : 0,
                    use_nvenc ? 1 : 0, cur_enc_codec, cur_enc_bitrate_kbps, use_blit ? 1 : 0,
                    cur_meta_l.gaze[0], cur_meta_l.gaze[1], cur_meta_r.gaze[0], cur_meta_r.gaze[1]);
                log->Log(msg);
            }
        }
        if (!use_nvenc && !EnsureStagingLocked(bytes)) return false;

        if (use_aadt) {
            // Descriptor set 2*li samples layer li's left eye, 2*li+1 its right eye.
            VkDescriptorImageInfo dii[kMaxStreamLayers * 2u]{};
            VkWriteDescriptorSet writes[kMaxStreamLayers * 2u]{};
            for (uint32_t i = 0; i < aadt_layer_cnt * 2u; ++i) {
                const ResolvedLayer& l = layers[i / 2u];
                dii[i] = {aadt_sampler_, (i % 2u) ? l.view_r : l.view_l, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
                writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[i].dstSet = aadt_dsets_[i];
                writes[i].dstBinding = 0;
                writes[i].descriptorCount = 1;
                writes[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
                writes[i].pImageInfo = &dii[i];
            }
            pfn_update_desc_(device_, aadt_layer_cnt * 2u, writes, 0, nullptr);
        }

        pfn_reset_fences_(device_, 1, &fence_);
        pfn_reset_cmd_buf_(cmd_buf_, 0);

        VkCommandBufferBeginInfo bi{};
        bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        pfn_begin_cmd_buf_(cmd_buf_, &bi);

        // Cross-process OPAQUE_FD acquire + transition for sampling or transfer
        // Each distinct image once (eyes and layers may share one).
        VkImage imgs[kMaxStreamLayers * 2u]{};
        uint32_t barrier_count = 0;
        auto add_img = [&](VkImage img) {
            if (img == VK_NULL_HANDLE) return;
            for (uint32_t k = 0; k < barrier_count; ++k) {
                if (imgs[k] == img) return;
            }
            imgs[barrier_count++] = img;
        };
        const uint32_t barrier_layers = use_aadt ? aadt_layer_cnt : 1u;
        for (uint32_t li = 0; li < barrier_layers; ++li) {
            add_img(layers[li].tl.image);
            add_img(layers[li].tr.image);
        }
        const VkImageLayout work_layout =
            use_aadt ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL : VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        const VkAccessFlags work_access =
            use_aadt ? VK_ACCESS_SHADER_READ_BIT : VK_ACCESS_TRANSFER_READ_BIT;
        const VkPipelineStageFlags work_stage =
            use_aadt ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_TRANSFER_BIT;

        VkImageMemoryBarrier to_src[kMaxStreamLayers * 2u]{};
        for (uint32_t i = 0; i < barrier_count; ++i) {
            to_src[i].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            to_src[i].srcAccessMask = 0;
            to_src[i].dstAccessMask = work_access;
            to_src[i].oldLayout = VK_IMAGE_LAYOUT_GENERAL;
            to_src[i].newLayout = work_layout;
            to_src[i].srcQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
            to_src[i].dstQueueFamilyIndex = queue_family_;
            to_src[i].image = imgs[i];
            to_src[i].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        }
        pfn_cmd_barrier_(cmd_buf_, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         work_stage, 0, 0, nullptr, 0, nullptr, barrier_count, to_src);

        uint32_t out_shm_format = 1u; // RGBA8
        if (use_aadt) {
            auto needs_srgb_decode = [](VkFormat f) -> int32_t {
                // UNORM 8-bit images hold sRGB bytes directly; convert to linear before SRGB RT
                return (f == VK_FORMAT_R8G8B8A8_UNORM || f == VK_FORMAT_B8G8R8A8_UNORM ||
                        f == VK_FORMAT_A8B8G8R8_UNORM_PACK32)
                           ? 1
                           : 0;
            };
            auto sanitize_bounds = [](const vr::VRTextureBounds_t& b, float out[4]) {
                bool valid_u = std::fabs(b.uMax - b.uMin) > 1e-4f;
                bool valid_v = std::fabs(b.vMax - b.vMin) > 1e-4f;
                out[0] = valid_u ? b.uMin : 0.0f;
                out[1] = valid_u ? b.uMax : 1.0f;
                out[2] = valid_v ? b.vMin : 0.0f;
                out[3] = valid_v ? b.vMax : 1.0f;
            };

            VkRenderPassBeginInfo rpbi{};
            rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
            rpbi.renderPass = aadt_rp_;
            rpbi.framebuffer = resolve_fb_;
            rpbi.renderArea = {{0, 0}, {res_w, res_h}};
            pfn_cmd_begin_rp_(cmd_buf_, &rpbi, VK_SUBPASS_CONTENTS_INLINE);

            // Right eye -> stacked [0..eye_w, eye_h..2*eye_h] for NVENC contiguous VRAM,
            // or side-by-side [eye_w..2*eye_w, 0..eye_h] for SHM fallback!
            const float rx_f = use_nvenc ? 0.0f : static_cast<float>(eye_w);
            const float ry_f = use_nvenc ? static_cast<float>(eye_h) : 0.0f;
            const int32_t rx_i = use_nvenc ? 0 : static_cast<int32_t>(eye_w);
            const int32_t ry_i = use_nvenc ? static_cast<int32_t>(eye_h) : 0;
            // Layer 0 (the scene) is written opaque; later layers (SteamVR overlays, Dashboard)
            // are alpha-blended on top, as in the DP path.
            for (uint32_t li = 0; li < aadt_layer_cnt; ++li) {
                const ResolvedLayer& layer = layers[li];
                pfn_cmd_bind_pipe_(cmd_buf_, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                   (li == 0u) ? aadt_pipe_ : aadt_blend_pipe_);

                // Left eye -> [0..eye_w, 0..eye_h]
                VkViewport vp_l{0.0f, 0.0f, static_cast<float>(eye_w), static_cast<float>(eye_h), 0.0f, 1.0f};
                VkRect2D sc_l{{0, 0}, {eye_w, eye_h}};
                pfn_cmd_set_vp_(cmd_buf_, 0, 1, &vp_l);
                pfn_cmd_set_sc_(cmd_buf_, 0, 1, &sc_l);
                pfn_cmd_bind_desc_(cmd_buf_, VK_PIPELINE_BIND_POINT_GRAPHICS, aadt_pipe_layout_,
                                   0, 1, &aadt_dsets_[li * 2u], 0, nullptr);
                StreamAadtPush pc_l{};
                sanitize_bounds(layer.left_bounds, pc_l.bounds);
                pc_l.gaze[0] = used_gaze_l[0];
                pc_l.gaze[1] = used_gaze_l[1];
                pc_l.large_size = aadt_large ? 1 : 0;
                pc_l.decode_srgb = needs_srgb_decode(layer.tl.format);
                pfn_cmd_push_const_(cmd_buf_, aadt_pipe_layout_, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    0, sizeof(pc_l), &pc_l);
                pfn_cmd_draw_(cmd_buf_, 3, 1, 0, 0);

                VkViewport vp_r{rx_f, ry_f, static_cast<float>(eye_w), static_cast<float>(eye_h), 0.0f, 1.0f};
                VkRect2D sc_r{{rx_i, ry_i}, {eye_w, eye_h}};
                pfn_cmd_set_vp_(cmd_buf_, 0, 1, &vp_r);
                pfn_cmd_set_sc_(cmd_buf_, 0, 1, &sc_r);
                pfn_cmd_bind_desc_(cmd_buf_, VK_PIPELINE_BIND_POINT_GRAPHICS, aadt_pipe_layout_,
                                   0, 1, &aadt_dsets_[li * 2u + 1u], 0, nullptr);
                StreamAadtPush pc_r{};
                sanitize_bounds(layer.right_bounds, pc_r.bounds);
                pc_r.gaze[0] = used_gaze_r[0];
                pc_r.gaze[1] = used_gaze_r[1];
                pc_r.large_size = aadt_large ? 1 : 0;
                pc_r.decode_srgb = needs_srgb_decode(layer.tr.format);
                pfn_cmd_push_const_(cmd_buf_, aadt_pipe_layout_, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    0, sizeof(pc_r), &pc_r);
                pfn_cmd_draw_(cmd_buf_, 3, 1, 0, 0);
            }

            pfn_cmd_end_rp_(cmd_buf_);

            // RenderPass finalLayout is VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL (with external subpass dep)
            VkBufferImageCopy reg{};
            reg.bufferOffset = 0;
            reg.bufferRowLength = res_w;
            reg.bufferImageHeight = res_h;
            reg.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            reg.imageExtent = {res_w, res_h, 1};
            pfn_cmd_copy_img_to_buf_(cmd_buf_, resolve_img_, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                     use_nvenc ? nvenc_export_buf_ : staging_buf_, 1, &reg);
            out_shm_format = 1u; // resolve_img_ is VK_FORMAT_R8G8B8A8_SRGB
        } else if (use_blit) {
            VkImageMemoryBarrier res_to_dst{};
            res_to_dst.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            res_to_dst.srcAccessMask = 0;
            res_to_dst.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            res_to_dst.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            res_to_dst.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            res_to_dst.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            res_to_dst.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            res_to_dst.image = resolve_img_;
            res_to_dst.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            pfn_cmd_barrier_(cmd_buf_, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &res_to_dst);

            auto make_blit = [](uint32_t sw, uint32_t sh, const vr::VRTextureBounds_t& b,
                                int32_t dx0, int32_t dx1, int32_t dy1) {
                VkImageBlit blit{};
                blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                blit.srcOffsets[0] = {ClampCoord(b.uMin, sw), ClampCoord(b.vMin, sh), 0};
                blit.srcOffsets[1] = {ClampCoord(b.uMax, sw), ClampCoord(b.vMax, sh), 1};
                if (blit.srcOffsets[0].x == blit.srcOffsets[1].x) {
                    blit.srcOffsets[0].x = 0;
                    blit.srcOffsets[1].x = static_cast<int32_t>(sw);
                }
                if (blit.srcOffsets[0].y == blit.srcOffsets[1].y) {
                    blit.srcOffsets[0].y = 0;
                    blit.srcOffsets[1].y = static_cast<int32_t>(sh);
                }
                blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                blit.dstOffsets[0] = {dx0, 0, 0};
                blit.dstOffsets[1] = {dx1, dy1, 1};
                return blit;
            };

            VkImageBlit bl_l = make_blit(tl->width, tl->height, active->left_bounds,
                                         0, static_cast<int32_t>(eye_w), static_cast<int32_t>(eye_h));
            pfn_cmd_blit_img_(cmd_buf_, tl->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                              resolve_img_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                              1, &bl_l, VK_FILTER_LINEAR);

            VkImageBlit bl_r = make_blit(tr->width, tr->height, active->right_bounds,
                                         static_cast<int32_t>(eye_w), static_cast<int32_t>(total_w),
                                         static_cast<int32_t>(eye_h));
            pfn_cmd_blit_img_(cmd_buf_, tr->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                              resolve_img_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                              1, &bl_r, VK_FILTER_LINEAR);

            VkImageMemoryBarrier res_to_src{};
            res_to_src.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            res_to_src.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            res_to_src.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
            res_to_src.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            res_to_src.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
            res_to_src.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            res_to_src.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            res_to_src.image = resolve_img_;
            res_to_src.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            pfn_cmd_barrier_(cmd_buf_, VK_PIPELINE_STAGE_TRANSFER_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &res_to_src);

            VkBufferImageCopy reg{};
            reg.bufferOffset = 0;
            reg.bufferRowLength = total_w;
            reg.bufferImageHeight = eye_h;
            reg.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            reg.imageExtent = {total_w, eye_h, 1};
            pfn_cmd_copy_img_to_buf_(cmd_buf_, resolve_img_, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                     staging_buf_, 1, &reg);
            out_shm_format = 1u;
        } else {
            // Direct 4-BPP copy: Left eye to [0..eye_w) and Right eye to [eye_w..2*eye_w)
            VkBufferImageCopy reg_l{};
            reg_l.bufferOffset = 0;
            reg_l.bufferRowLength = total_w;
            reg_l.bufferImageHeight = eye_h;
            reg_l.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            reg_l.imageExtent = {eye_w, eye_h, 1};
            pfn_cmd_copy_img_to_buf_(cmd_buf_, tl->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                     staging_buf_, 1, &reg_l);

            VkBufferImageCopy reg_r = reg_l;
            reg_r.bufferOffset = static_cast<VkDeviceSize>(eye_w) * 4;
            pfn_cmd_copy_img_to_buf_(cmd_buf_, tr->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                     staging_buf_, 1, &reg_r);
            out_shm_format = IsBgraFormat(tl->format) ? 2u : 1u;
        }

        // Release back to VK_QUEUE_FAMILY_EXTERNAL / GENERAL layout for vrcompositor
        VkImageMemoryBarrier to_gen[kMaxStreamLayers * 2u]{};
        for (uint32_t i = 0; i < barrier_count; ++i) {
            to_gen[i].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            to_gen[i].srcAccessMask = work_access;
            to_gen[i].dstAccessMask = 0;
            to_gen[i].oldLayout = work_layout;
            to_gen[i].newLayout = VK_IMAGE_LAYOUT_GENERAL;
            to_gen[i].srcQueueFamilyIndex = queue_family_;
            to_gen[i].dstQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
            to_gen[i].image = imgs[i];
            to_gen[i].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        }
        pfn_cmd_barrier_(cmd_buf_, work_stage,
                         VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, 0, nullptr, 0, nullptr, barrier_count, to_gen);

        pfn_end_cmd_buf_(cmd_buf_);

        VkSubmitInfo si{};
        si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
        si.commandBufferCount = 1;
        si.pCommandBuffers = &cmd_buf_;
        auto t_submit = std::chrono::steady_clock::now();
        if (pfn_queue_submit_(queue_, 1, &si, fence_) != VK_SUCCESS) return false;
        fence_in_flight_ = true;

        if (pfn_wait_fences_(device_, 1, &fence_, VK_TRUE, 200'000'000ULL) != VK_SUCCESS) {
            // Keep fence_in_flight_ = true so next Present waits UINT64_MAX before resetting!
            return false;
        }
        fence_in_flight_ = false;
        // GPU has finished reading SteamVR's eye textures into `nvenc_export_buf_` / `staging_buf_`!
        // Release any held PostPresent BEFORE NVENC encoding begins (ALVR PR #3425 afterRead).
        MarkRead(job.frame);
        auto t_fenced = std::chrono::steady_clock::now();

        if (use_nvenc) {
            if (!EnsureEncodedSockLocked()) return false;
            const int64_t cap_ns = NowNs();
            const int64_t vk_aadt_us =
                std::chrono::duration_cast<std::chrono::microseconds>(t_fenced - t_submit).count();
            const int64_t enc_start_ms = NowNs() / 1000000;
            auto t_enc_begin = std::chrono::steady_clock::now();
            bool need_idr = (cur_idr_seq != last_idr_seq_) || (enc_frame_index_ == 0) || enc_sock_reconnected_;
            last_idr_seq_ = cur_idr_seq;
            enc_sock_reconnected_ = false;
            uint32_t fidx = ++enc_frame_index_;
            if (fidx == 0) fidx = ++enc_frame_index_;

            bool idr_l = false, idr_r = false;
            bool ok_l = nvenc_.EncodeEye(0, need_idr, nal_buf_l_, idr_l);
            bool ok_r = ok_l && nvenc_.EncodeEye(1, need_idr, nal_buf_r_, idr_r);
            const int64_t enc_finish_ms = NowNs() / 1000000;
            auto t_enc_end = std::chrono::steady_clock::now();
            const int64_t enc_us =
                std::chrono::duration_cast<std::chrono::microseconds>(t_enc_end - t_enc_begin).count();
            if (out_aadt_us) *out_aadt_us = vk_aadt_us;
            if (out_nvenc_us) *out_nvenc_us = enc_us;

            if (ok_l && ok_r) {
                SendEncodedEyeLocked(0, fidx, cur_enc_codec, eye_w, eye_h, idr_l,
                                     job.pose_rot, job.pose_pos, used_gaze_l,
                                     job.pose_ts_ns, cap_ns, enc_start_ms, enc_finish_ms,
                                     nal_buf_l_);
                SendEncodedEyeLocked(1, fidx, cur_enc_codec, eye_w, eye_h, idr_r,
                                     job.pose_rot, job.pose_pos, used_gaze_r,
                                     job.pose_ts_ns, cap_ns, enc_start_ms, enc_finish_ms,
                                     nal_buf_r_);
            }
            if (timing_log_count_ < 5) {
                ++timing_log_count_;
                if (auto* log = vr::VRDriverLog()) {
                    char msg[224];
                    std::snprintf(msg, sizeof(msg),
                                  "[pico_linux] Direct NVENC #%u (Worker): vk_aadt=%lldus nvenc_2eye=%lldus L=%zuB R=%zuB idr=%d\n",
                                  timing_log_count_, static_cast<long long>(vk_aadt_us),
                                  static_cast<long long>(enc_us), nal_buf_l_.size(), nal_buf_r_.size(),
                                  (idr_l || idr_r) ? 1 : 0);
                    log->Log(msg);
                }
            }
            return ok_l && ok_r;
        }

        // Fallback SHM path (non-NVIDIA GPUs)
        auto* hdr = reinterpret_cast<ShmFrameHeader*>(shm_ptr_);
        hdr->magic = kShmMagic;
        hdr->version = 1;
        uint64_t seq = (hdr->seq.load(std::memory_order_relaxed) + 1ULL) & ~1ULL;
        hdr->seq.store(seq + 1, std::memory_order_release); // odd = writing
        std::atomic_thread_fence(std::memory_order_release);
        hdr->width = total_w;
        hdr->height = eye_h;
        hdr->stride = stride;
        hdr->format = out_shm_format;
        hdr->timestamp_ns = NowNs();
        hdr->left_gaze[0] = used_gaze_l[0];
        hdr->left_gaze[1] = used_gaze_l[1];
        hdr->right_gaze[0] = used_gaze_r[0];
        hdr->right_gaze[1] = used_gaze_r[1];
        std::memcpy(shm_ptr_ + kShmHeaderSize, staging_mapped_, bytes);
        hdr->seq.store(seq + 2, std::memory_order_release); // even = stable
        auto t_copied = std::chrono::steady_clock::now();
        const int64_t wait_us =
            std::chrono::duration_cast<std::chrono::microseconds>(t_fenced - t_submit).count();
        const int64_t copy_us =
            std::chrono::duration_cast<std::chrono::microseconds>(t_copied - t_fenced).count();
        if (out_aadt_us) *out_aadt_us = wait_us;
        if (out_nvenc_us) *out_nvenc_us = copy_us;

        if (timing_log_count_ < 5) {
            ++timing_log_count_;
            if (auto* log = vr::VRDriverLog()) {
                char msg[192];
                std::snprintf(msg, sizeof(msg),
                              "[pico_linux] Present timing #%u: gpu_wait=%lldus shm_memcpy=%lldus bytes=%zu\n",
                              timing_log_count_, static_cast<long long>(wait_us),
                              static_cast<long long>(copy_us), bytes);
                log->Log(msg);
            }
        }
        return true;
    }
    bool InitLocked() {
        OpenShm();

        vk_lib_ = ::dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
        if (!vk_lib_) return false;
        pfn_get_inst_ = reinterpret_cast<PFN_vkGetInstanceProcAddr>(
            ::dlsym(vk_lib_, "vkGetInstanceProcAddr"));
        if (!pfn_get_inst_) return false;

        auto pfn_create_inst = reinterpret_cast<PFN_vkCreateInstance>(
            pfn_get_inst_(VK_NULL_HANDLE, "vkCreateInstance"));
        if (!pfn_create_inst) return false;

        VkApplicationInfo app{};
        app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
        app.pApplicationName = "pico_connect_linux_driver";
        app.apiVersion = VK_API_VERSION_1_2;

        auto pfn_enum_inst_ext = reinterpret_cast<PFN_vkEnumerateInstanceExtensionProperties>(
            pfn_get_inst_(VK_NULL_HANDLE, "vkEnumerateInstanceExtensionProperties"));
        std::vector<const char*> inst_exts;
        auto try_add_inst_ext = [&](const char* name) -> bool {
            if (!pfn_enum_inst_ext) return false;
            uint32_t cnt = 0;
            if (pfn_enum_inst_ext(nullptr, &cnt, nullptr) != VK_SUCCESS || cnt == 0) return false;
            std::vector<VkExtensionProperties> props(cnt);
            pfn_enum_inst_ext(nullptr, &cnt, props.data());
            for (const auto& p : props) {
                if (std::strcmp(p.extensionName, name) == 0) {
                    inst_exts.push_back(name);
                    return true;
                }
            }
            return false;
        };
        try_add_inst_ext(VK_KHR_EXTERNAL_MEMORY_CAPABILITIES_EXTENSION_NAME);
        try_add_inst_ext(VK_KHR_EXTERNAL_SEMAPHORE_CAPABILITIES_EXTENSION_NAME);
        try_add_inst_ext(VK_KHR_SURFACE_EXTENSION_NAME);
        try_add_inst_ext(VK_KHR_DISPLAY_EXTENSION_NAME);
        try_add_inst_ext(VK_EXT_DIRECT_MODE_DISPLAY_EXTENSION_NAME);
        try_add_inst_ext(VK_EXT_ACQUIRE_DRM_DISPLAY_EXTENSION_NAME);
        const bool has_disp_surf_counter =
            try_add_inst_ext(VK_EXT_DISPLAY_SURFACE_COUNTER_EXTENSION_NAME);

        VkInstanceCreateInfo ici{};
        ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
        ici.pApplicationInfo = &app;
        ici.enabledExtensionCount = static_cast<uint32_t>(inst_exts.size());
        ici.ppEnabledExtensionNames = inst_exts.empty() ? nullptr : inst_exts.data();

        bool vk12_inst = true;
        if (pfn_create_inst(&ici, nullptr, &instance_) != VK_SUCCESS) {
            app.apiVersion = VK_API_VERSION_1_1;
            vk12_inst = false;
            if (pfn_create_inst(&ici, nullptr, &instance_) != VK_SUCCESS) {
                ici.enabledExtensionCount = 0;
                ici.ppEnabledExtensionNames = nullptr;
                if (pfn_create_inst(&ici, nullptr, &instance_) != VK_SUCCESS) {
                    return false;
                }
            }
        }

        LoadInstanceProcs();
        if (!pfn_enum_phys_ || !pfn_create_device_ || !pfn_get_dev_proc_) {
            return false;
        }

        uint32_t gpu_count = 0;
        pfn_enum_phys_(instance_, &gpu_count, nullptr);
        if (gpu_count == 0) return false;
        std::vector<VkPhysicalDevice> gpus(gpu_count);
        pfn_enum_phys_(instance_, &gpu_count, gpus.data());

        // Prefer discrete GPU (e.g. NVIDIA RTX 4090)
        phys_ = gpus[0];
        for (auto g : gpus) {
            VkPhysicalDeviceProperties props{};
            pfn_get_phys_props_(g, &props);
            if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
                phys_ = g;
                break;
            }
        }

        // Capture adapter LUID & UUID so vrcompositor & CUDA match our exact physical GPU
        if (pfn_get_phys_props2_) {
            VkPhysicalDeviceIDProperties id_props{};
            id_props.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES;
            VkPhysicalDeviceProperties2 props2{};
            props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
            props2.pNext = &id_props;
            pfn_get_phys_props2_(phys_, &props2);
            if (id_props.deviceLUIDValid) {
                std::memcpy(&adapter_luid_, id_props.deviceLUID, sizeof(adapter_luid_));
                has_luid_ = true;
            }
            std::memcpy(vk_uuid_, id_props.deviceUUID, 16);
            has_uuid_ = true;
        }

        pfn_get_mem_props_(phys_, &mem_props_);

        uint32_t qf_count = 0;
        pfn_get_qf_props_(phys_, &qf_count, nullptr);
        std::vector<VkQueueFamilyProperties> qfs(qf_count);
        pfn_get_qf_props_(phys_, &qf_count, qfs.data());
        queue_family_ = 0;
        has_graphics_queue_ = false;
        for (uint32_t i = 0; i < qf_count; ++i) {
            if (qfs[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) {
                queue_family_ = i;
                has_graphics_queue_ = true;
                break;
            }
        }
        if (!has_graphics_queue_) {
            for (uint32_t i = 0; i < qf_count; ++i) {
                if (qfs[i].queueFlags & VK_QUEUE_TRANSFER_BIT) {
                    queue_family_ = i;
                    break;
                }
            }
        }

        float prio = 1.0f;
        VkDeviceQueueCreateInfo qci{};
        qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        qci.queueFamilyIndex = queue_family_;
        qci.queueCount = 1;
        qci.pQueuePriorities = &prio;

        std::vector<const char*> dev_exts = {
            VK_KHR_EXTERNAL_MEMORY_EXTENSION_NAME,
            VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
        };
        bool has_ext_sem = false;
        bool has_ext_sem_fd = false;
        bool has_qf_foreign = false;
        if (auto pfn_enum_dev_ext = reinterpret_cast<PFN_vkEnumerateDeviceExtensionProperties>(
                pfn_get_inst_(instance_, "vkEnumerateDeviceExtensionProperties"))) {
            uint32_t cnt = 0;
            if (pfn_enum_dev_ext(phys_, nullptr, &cnt, nullptr) == VK_SUCCESS && cnt > 0) {
                std::vector<VkExtensionProperties> props(cnt);
                pfn_enum_dev_ext(phys_, nullptr, &cnt, props.data());
                auto has_ext = [&](const char* name) {
                    for (const auto& p : props) {
                        if (std::strcmp(p.extensionName, name) == 0) return true;
                    }
                    return false;
                };
                bool has_swapchain = false;
                if (has_ext(VK_KHR_SWAPCHAIN_EXTENSION_NAME)) {
                    dev_exts.push_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
                    has_swapchain = true;
                }
                if (has_swapchain && has_disp_surf_counter &&
                    has_ext(VK_EXT_DISPLAY_CONTROL_EXTENSION_NAME)) {
                    dev_exts.push_back(VK_EXT_DISPLAY_CONTROL_EXTENSION_NAME);
                }
                // DP-VR KMS scanout: render into dma-buf images with a DRM format modifier.
                if (has_ext(VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME) &&
                    has_ext(VK_EXT_IMAGE_DRM_FORMAT_MODIFIER_EXTENSION_NAME)) {
                    dev_exts.push_back(VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME);
                    dev_exts.push_back(VK_EXT_IMAGE_DRM_FORMAT_MODIFIER_EXTENSION_NAME);
                    if (has_ext(VK_KHR_IMAGE_FORMAT_LIST_EXTENSION_NAME)) {
                        dev_exts.push_back(VK_KHR_IMAGE_FORMAT_LIST_EXTENSION_NAME);
                    }
                    if (has_ext(VK_EXT_QUEUE_FAMILY_FOREIGN_EXTENSION_NAME)) {
                        dev_exts.push_back(VK_EXT_QUEUE_FAMILY_FOREIGN_EXTENSION_NAME);
                        has_qf_foreign = true;
                    }
                }
                if (has_ext(VK_KHR_EXTERNAL_SEMAPHORE_EXTENSION_NAME) &&
                    has_ext(VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME)) {
                    dev_exts.push_back(VK_KHR_EXTERNAL_SEMAPHORE_EXTENSION_NAME);
                    dev_exts.push_back(VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME);
                    has_ext_sem = true;
                    has_ext_sem_fd = true;
                }
            }
        }

        // Enable Vulkan 1.2 timeline semaphores so we can wait directly on SteamVR's
        // per-texture OPAQUE_FD timeline semaphores (exact GPU sync on NVIDIA Linux!).
        bool want_timeline = false;
        VkPhysicalDeviceTimelineSemaphoreFeatures tl_feat{};
        tl_feat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_TIMELINE_SEMAPHORE_FEATURES;
        if (vk12_inst && has_ext_sem && has_ext_sem_fd) {
            VkPhysicalDeviceProperties dev_props{};
            pfn_get_phys_props_(phys_, &dev_props);
            if (dev_props.apiVersion >= VK_API_VERSION_1_2) {
                if (pfn_get_phys_feats2_) {
                    VkPhysicalDeviceFeatures2 feats2{};
                    feats2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
                    feats2.pNext = &tl_feat;
                    pfn_get_phys_feats2_(phys_, &feats2);
                    want_timeline = (tl_feat.timelineSemaphore == VK_TRUE);
                } else {
                    tl_feat.timelineSemaphore = VK_TRUE;
                    want_timeline = true;
                }
            }
        }

        VkDeviceCreateInfo dci{};
        dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
        dci.pNext = want_timeline ? &tl_feat : nullptr;
        dci.queueCreateInfoCount = 1;
        dci.pQueueCreateInfos = &qci;
        dci.enabledExtensionCount = static_cast<uint32_t>(dev_exts.size());
        dci.ppEnabledExtensionNames = dev_exts.data();

        if (pfn_create_device_(phys_, &dci, nullptr, &device_) != VK_SUCCESS) {
            if (want_timeline) {
                want_timeline = false;
                dci.pNext = nullptr;
                if (pfn_create_device_(phys_, &dci, nullptr, &device_) != VK_SUCCESS) {
                    return false;
                }
            } else {
                return false;
            }
        }

        LoadDeviceProcs();
        has_timeline_sem_ =
            want_timeline && pfn_create_sem_ && pfn_destroy_sem_ && pfn_wait_sems_ && pfn_import_sem_fd_;
        if (!pfn_create_image_ || !pfn_alloc_mem_ || !pfn_bind_img_mem_ || !pfn_queue_submit_) {
            return false;
        }

        pfn_get_dev_queue_(device_, queue_family_, 0, &queue_);

        VkCommandPoolCreateInfo cpci{};
        cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        cpci.queueFamilyIndex = queue_family_;
        if (pfn_create_cmd_pool_(device_, &cpci, nullptr, &cmd_pool_) != VK_SUCCESS) {
            return false;
        }

        VkCommandBufferAllocateInfo cbai{};
        cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        cbai.commandPool = cmd_pool_;
        cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cbai.commandBufferCount = 1;
        if (pfn_alloc_cmd_buf_(device_, &cbai, &cmd_buf_) != VK_SUCCESS) {
            return false;
        }

        VkFenceCreateInfo fci{};
        fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
        if (pfn_create_fence_(device_, &fci, nullptr, &fence_) != VK_SUCCESS) {
            return false;
        }

        dp_out_.SetForeignQueueSupported(has_qf_foreign);
        dp_out_.BindVulkan(instance_, phys_, device_, queue_, queue_family_, mem_props_,
                           pfn_get_inst_, pfn_get_dev_proc_);
        ready_ = true;
        return true;
    }

    void ShutdownLocked() {
        if (device_ && pfn_dev_wait_idle_) {
            pfn_dev_wait_idle_(device_);
        }
        fence_in_flight_ = false;
        dp_out_.Shutdown();
        DestroyNvencExportLocked();
        CloseEncodedSockLocked();
        DestroyAllTimelineSemsLocked();
        DestroyAllTexturesLocked();
        DestroyResolveImageLocked();
        DestroyStreamAadtLocked();
        DestroyStagingLocked();
        if (device_) {
            if (fence_ && pfn_destroy_fence_) pfn_destroy_fence_(device_, fence_, nullptr);
            if (cmd_pool_ && pfn_destroy_cmd_pool_) pfn_destroy_cmd_pool_(device_, cmd_pool_, nullptr);
            if (pfn_destroy_device_) pfn_destroy_device_(device_, nullptr);
            device_ = VK_NULL_HANDLE;
            fence_ = VK_NULL_HANDLE;
            cmd_pool_ = VK_NULL_HANDLE;
            cmd_buf_ = VK_NULL_HANDLE;
        }
        if (instance_ && pfn_destroy_instance_) {
            pfn_destroy_instance_(instance_, nullptr);
            instance_ = VK_NULL_HANDLE;
        }
        if (shm_ptr_) {
            ::munmap(shm_ptr_, kShmTotalSize);
            shm_ptr_ = nullptr;
        }
        if (shm_fd_ >= 0) {
            ::close(shm_fd_);
            shm_fd_ = -1;
        }
        if (vk_lib_) {
            ::dlclose(vk_lib_);
            vk_lib_ = nullptr;
        }
        ready_ = false;
    }

    void OpenShm() {
        std::string path = GetShmFramePath();
        shm_fd_ = ::open(path.c_str(), O_RDWR | O_CREAT, 0666);
        if (shm_fd_ < 0) return;
        if (::ftruncate(shm_fd_, static_cast<off_t>(kShmTotalSize)) != 0) {
            ::close(shm_fd_);
            shm_fd_ = -1;
            return;
        }
        void* p = ::mmap(nullptr, kShmTotalSize, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
        if (p == MAP_FAILED) {
            ::close(shm_fd_);
            shm_fd_ = -1;
            return;
        }
        shm_ptr_ = static_cast<uint8_t*>(p);
    }

    uint32_t FindMemoryType(uint32_t type_bits, VkMemoryPropertyFlags flags) const {
        for (uint32_t i = 0; i < mem_props_.memoryTypeCount; ++i) {
            if ((type_bits & (1u << i)) &&
                (mem_props_.memoryTypes[i].propertyFlags & flags) == flags) {
                return i;
            }
        }
        return UINT32_MAX;
    }

    bool ImportOpaqueFdImageLocked(vr::SharedTextureHandle_t handle, int& fd, uint32_t w, uint32_t h,
                                   VkFormat fmt, uint32_t pid, ImportedTex* out) {
        VkExternalMemoryImageCreateInfo ext_info{};
        ext_info.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
        ext_info.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

        VkImageCreateInfo ici{};
        ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        ici.pNext = &ext_info;
        ici.imageType = VK_IMAGE_TYPE_2D;
        ici.format = fmt;
        ici.extent = {w, h, 1};
        ici.mipLevels = 1;
        ici.arrayLayers = 1;
        ici.samples = VK_SAMPLE_COUNT_1_BIT;
        ici.tiling = VK_IMAGE_TILING_OPTIMAL;
        ici.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                    VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
        ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

        VkImage img = VK_NULL_HANDLE;
        if (pfn_create_image_(device_, &ici, nullptr, &img) != VK_SUCCESS) {
            return false;
        }

        VkMemoryRequirements req{};
        pfn_get_img_mem_reqs_(device_, img, &req);
        uint32_t mem_type = FindMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (mem_type == UINT32_MAX) {
            mem_type = FindMemoryType(req.memoryTypeBits, 0);
        }
        if (mem_type == UINT32_MAX) {
            pfn_destroy_image_(device_, img, nullptr);
            return false;
        }

        // Dedicated allocation is critical on NVIDIA proprietary drivers for OPAQUE_FD images!
        VkMemoryDedicatedAllocateInfo ded_info{};
        ded_info.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
        ded_info.image = img;

        VkImportMemoryFdInfoKHR imp_info{};
        imp_info.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR;
        imp_info.pNext = &ded_info;
        imp_info.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
        imp_info.fd = fd;

        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.pNext = &imp_info;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = mem_type;

        VkDeviceMemory mem = VK_NULL_HANDLE;
        if (pfn_alloc_mem_(device_, &mai, nullptr, &mem) != VK_SUCCESS) {
            pfn_destroy_image_(device_, img, nullptr);
            return false;
        }
        // Vulkan now owns `fd` — clear caller's handle so it can never be double-closed!
        fd = -1;

        if (pfn_bind_img_mem_(device_, img, mem, 0) != VK_SUCCESS) {
            pfn_free_mem_(device_, mem, nullptr);
            pfn_destroy_image_(device_, img, nullptr);
            return false;
        }

        out->handle = handle;
        out->image = img;
        out->memory = mem;
        out->width = w;
        out->height = h;
        out->format = fmt;
        out->pid = pid;
        return true;
    }

    void DestroySingleTextureLocked(vr::SharedTextureHandle_t h) {
        if (h == 0) return;
        uint64_t sem_h = steamvr_sync_.ForgetTexture(h);
        if (sem_h != 0) {
            DestroyTimelineSemLocked(sem_h);
        }
        auto it = textures_.find(h);
        if (it != textures_.end()) {
            dp_out_.NotifyImportedImageDestroyed(it->second.image);
            DestroyStreamEyeViewLocked(it->second.image);
            if (it->second.sync_fd >= 0) {
                ::close(it->second.sync_fd);
                it->second.sync_fd = -1;
            }
            if (device_) {
                if (it->second.image && pfn_destroy_image_)
                    pfn_destroy_image_(device_, it->second.image, nullptr);
                if (it->second.memory && pfn_free_mem_)
                    pfn_free_mem_(device_, it->second.memory, nullptr);
            }
            textures_.erase(it);
        }
        if (auto* ipc = vr::VRIPCResourceManager()) {
            ipc->UnrefResource(h);
        }
    }

    void DestroyAllTexturesLocked() {
        auto* ipc = vr::VRIPCResourceManager();
        for (auto& [h, tex] : textures_) {
            dp_out_.NotifyImportedImageDestroyed(tex.image);
            DestroyStreamEyeViewLocked(tex.image);
            if (tex.sync_fd >= 0) {
                ::close(tex.sync_fd);
                tex.sync_fd = -1;
            }
            if (device_) {
                if (tex.image && pfn_destroy_image_) pfn_destroy_image_(device_, tex.image, nullptr);
                if (tex.memory && pfn_free_mem_) pfn_free_mem_(device_, tex.memory, nullptr);
            }
            if (ipc && h != 0) {
                ipc->UnrefResource(h);
            }
        }
        textures_.clear();
        swap_sets_.clear();
    }

    bool EnsureStreamAadtPipelineLocked() {
        if (aadt_ready_) return true;
        if (aadt_failed_ || !device_ || !has_graphics_queue_) return false;
        if (!pfn_create_img_view_ || !pfn_destroy_img_view_ || !pfn_create_sampler_ ||
            !pfn_destroy_sampler_ || !pfn_create_shader_ || !pfn_destroy_shader_ ||
            !pfn_create_rp_ || !pfn_destroy_rp_ || !pfn_create_fb_ || !pfn_destroy_fb_ ||
            !pfn_create_dsl_ || !pfn_destroy_dsl_ || !pfn_create_desc_pool_ ||
            !pfn_destroy_desc_pool_ || !pfn_alloc_desc_ || !pfn_update_desc_ ||
            !pfn_create_pipe_layout_ || !pfn_destroy_pipe_layout_ || !pfn_create_gfx_pipes_ ||
            !pfn_destroy_pipe_ || !pfn_cmd_begin_rp_ || !pfn_cmd_end_rp_ ||
            !pfn_cmd_bind_pipe_ || !pfn_cmd_bind_desc_ || !pfn_cmd_push_const_ ||
            !pfn_cmd_set_vp_ || !pfn_cmd_set_sc_ || !pfn_cmd_draw_) {
            aadt_failed_ = true;
            return false;
        }

        VkSamplerCreateInfo sci{};
        sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        sci.magFilter = VK_FILTER_LINEAR;
        sci.minFilter = VK_FILTER_LINEAR;
        sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        if (pfn_create_sampler_(device_, &sci, nullptr, &aadt_sampler_) != VK_SUCCESS) {
            DestroyStreamAadtLocked();
            aadt_failed_ = true;
            return false;
        }

        VkDescriptorSetLayoutBinding bnd{};
        bnd.binding = 0;
        bnd.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bnd.descriptorCount = 1;
        bnd.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        VkDescriptorSetLayoutCreateInfo dslci{};
        dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dslci.bindingCount = 1;
        dslci.pBindings = &bnd;
        if (pfn_create_dsl_(device_, &dslci, nullptr, &aadt_dsl_) != VK_SUCCESS) {
            DestroyStreamAadtLocked();
            aadt_failed_ = true;
            return false;
        }

        constexpr uint32_t kTotalSets = kMaxStreamLayers * 2u;  // one per layer and eye
        VkDescriptorPoolSize pool_sz{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, kTotalSets};
        VkDescriptorPoolCreateInfo dpci{};
        dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        dpci.maxSets = kTotalSets;
        dpci.poolSizeCount = 1;
        dpci.pPoolSizes = &pool_sz;
        if (pfn_create_desc_pool_(device_, &dpci, nullptr, &aadt_desc_pool_) != VK_SUCCESS) {
            DestroyStreamAadtLocked();
            aadt_failed_ = true;
            return false;
        }

        VkDescriptorSetLayout dsls[kTotalSets]{};
        for (auto& l : dsls) l = aadt_dsl_;
        VkDescriptorSetAllocateInfo dsai{};
        dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        dsai.descriptorPool = aadt_desc_pool_;
        dsai.descriptorSetCount = kTotalSets;
        dsai.pSetLayouts = dsls;
        if (pfn_alloc_desc_(device_, &dsai, aadt_dsets_) != VK_SUCCESS) {
            DestroyStreamAadtLocked();
            aadt_failed_ = true;
            return false;
        }

        VkAttachmentDescription att{};
        att.format = VK_FORMAT_R8G8B8A8_SRGB;
        att.samples = VK_SAMPLE_COUNT_1_BIT;
        att.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        att.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        att.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        att.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        att.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;

        VkAttachmentReference cref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription sub{};
        sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        sub.colorAttachmentCount = 1;
        sub.pColorAttachments = &cref;

        VkSubpassDependency dep{};
        dep.srcSubpass = 0;
        dep.dstSubpass = VK_SUBPASS_EXTERNAL;
        dep.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        dep.dstStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT;
        dep.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        dep.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;

        VkRenderPassCreateInfo rpci{};
        rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        rpci.attachmentCount = 1;
        rpci.pAttachments = &att;
        rpci.subpassCount = 1;
        rpci.pSubpasses = &sub;
        rpci.dependencyCount = 1;
        rpci.pDependencies = &dep;
        if (pfn_create_rp_(device_, &rpci, nullptr, &aadt_rp_) != VK_SUCCESS) {
            DestroyStreamAadtLocked();
            aadt_failed_ = true;
            return false;
        }

        VkPushConstantRange pcr{};
        pcr.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        pcr.offset = 0;
        pcr.size = sizeof(StreamAadtPush);

        VkPipelineLayoutCreateInfo plci{};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.setLayoutCount = 1;
        plci.pSetLayouts = &aadt_dsl_;
        plci.pushConstantRangeCount = 1;
        plci.pPushConstantRanges = &pcr;
        if (pfn_create_pipe_layout_(device_, &plci, nullptr, &aadt_pipe_layout_) != VK_SUCCESS) {
            DestroyStreamAadtLocked();
            aadt_failed_ = true;
            return false;
        }

        VkShaderModule vs = VK_NULL_HANDLE;
        VkShaderModule fs = VK_NULL_HANDLE;
        VkShaderModuleCreateInfo vsci{};
        vsci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
        vsci.codeSize = sizeof(kDpFullscreenVertSpv);
        vsci.pCode = kDpFullscreenVertSpv;
        VkShaderModuleCreateInfo fsci{};
        fsci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
        fsci.codeSize = kStreamAadtFragSpvSize;
        fsci.pCode = kStreamAadtFragSpv;
        if (pfn_create_shader_(device_, &vsci, nullptr, &vs) != VK_SUCCESS ||
            pfn_create_shader_(device_, &fsci, nullptr, &fs) != VK_SUCCESS) {
            if (vs) pfn_destroy_shader_(device_, vs, nullptr);
            if (fs) pfn_destroy_shader_(device_, fs, nullptr);
            DestroyStreamAadtLocked();
            aadt_failed_ = true;
            return false;
        }

        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = vs;
        stages[0].pName = "main";
        stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[1].module = fs;
        stages[1].pName = "main";

        VkPipelineVertexInputStateCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo vp{};
        vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount = 1;
        VkPipelineRasterizationStateCreateInfo rs{};
        rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        rs.polygonMode = VK_POLYGON_MODE_FILL;
        rs.cullMode = VK_CULL_MODE_NONE;
        rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        rs.lineWidth = 1.0f;
        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineColorBlendAttachmentState cba{};
        cba.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                             VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        VkPipelineColorBlendStateCreateInfo cb{};
        cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        cb.attachmentCount = 1;
        cb.pAttachments = &cba;
        VkDynamicState dyn[2] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo ds{};
        ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        ds.dynamicStateCount = 2;
        ds.pDynamicStates = dyn;

        VkGraphicsPipelineCreateInfo gpci{};
        gpci.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        gpci.stageCount = 2;
        gpci.pStages = stages;
        gpci.pVertexInputState = &vi;
        gpci.pInputAssemblyState = &ia;
        gpci.pViewportState = &vp;
        gpci.pRasterizationState = &rs;
        gpci.pMultisampleState = &ms;
        gpci.pColorBlendState = &cb;
        gpci.pDynamicState = &ds;
        gpci.layout = aadt_pipe_layout_;
        gpci.renderPass = aadt_rp_;
        gpci.subpass = 0;

        VkResult pr = pfn_create_gfx_pipes_(device_, VK_NULL_HANDLE, 1, &gpci, nullptr, &aadt_pipe_);
        if (pr == VK_SUCCESS) {
            // Same pipeline with straight-alpha blending for overlay layers (matches dp_pack).
            cba.blendEnable = VK_TRUE;
            cba.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            cba.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            cba.colorBlendOp = VK_BLEND_OP_ADD;
            cba.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            cba.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            cba.alphaBlendOp = VK_BLEND_OP_ADD;
            // Optional: without it only the scene layer is streamed (see ProcessEncodeJobLocked).
            if (pfn_create_gfx_pipes_(device_, VK_NULL_HANDLE, 1, &gpci, nullptr, &aadt_blend_pipe_) !=
                VK_SUCCESS) {
                aadt_blend_pipe_ = VK_NULL_HANDLE;
            }
        }
        pfn_destroy_shader_(device_, vs, nullptr);
        pfn_destroy_shader_(device_, fs, nullptr);
        if (pr != VK_SUCCESS) {
            DestroyStreamAadtLocked();
            aadt_failed_ = true;
            return false;
        }
        aadt_ready_ = true;
        return true;
    }

    VkImageView GetOrCreateStreamEyeViewLocked(VkImage img, VkFormat fmt) {
        auto it = stream_eye_views_.find(img);
        if (it != stream_eye_views_.end()) return it->second;
        if (!device_ || !pfn_create_img_view_) return VK_NULL_HANDLE;
        VkImageViewCreateInfo ivci{};
        ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        ivci.image = img;
        ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
        ivci.format = fmt;
        ivci.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        VkImageView v = VK_NULL_HANDLE;
        if (pfn_create_img_view_(device_, &ivci, nullptr, &v) != VK_SUCCESS) {
            return VK_NULL_HANDLE;
        }
        stream_eye_views_[img] = v;
        return v;
    }

    void DestroyStreamEyeViewLocked(VkImage img) {
        auto it = stream_eye_views_.find(img);
        if (it != stream_eye_views_.end()) {
            if (device_ && it->second && pfn_destroy_img_view_) {
                pfn_destroy_img_view_(device_, it->second, nullptr);
            }
            stream_eye_views_.erase(it);
        }
    }

    void DestroyStreamAadtLocked() {
        if (device_) {
            for (auto& [img, v] : stream_eye_views_) {
                if (v && pfn_destroy_img_view_) pfn_destroy_img_view_(device_, v, nullptr);
            }
            if (aadt_blend_pipe_ && pfn_destroy_pipe_) pfn_destroy_pipe_(device_, aadt_blend_pipe_, nullptr);
            if (aadt_pipe_ && pfn_destroy_pipe_) pfn_destroy_pipe_(device_, aadt_pipe_, nullptr);
            if (aadt_pipe_layout_ && pfn_destroy_pipe_layout_)
                pfn_destroy_pipe_layout_(device_, aadt_pipe_layout_, nullptr);
            if (aadt_rp_ && pfn_destroy_rp_) pfn_destroy_rp_(device_, aadt_rp_, nullptr);
            if (aadt_desc_pool_ && pfn_destroy_desc_pool_)
                pfn_destroy_desc_pool_(device_, aadt_desc_pool_, nullptr);
            if (aadt_dsl_ && pfn_destroy_dsl_) pfn_destroy_dsl_(device_, aadt_dsl_, nullptr);
            if (aadt_sampler_ && pfn_destroy_sampler_)
                pfn_destroy_sampler_(device_, aadt_sampler_, nullptr);
        }
        stream_eye_views_.clear();
        aadt_blend_pipe_ = VK_NULL_HANDLE;
        aadt_pipe_ = VK_NULL_HANDLE;
        aadt_pipe_layout_ = VK_NULL_HANDLE;
        aadt_rp_ = VK_NULL_HANDLE;
        aadt_desc_pool_ = VK_NULL_HANDLE;
        aadt_dsl_ = VK_NULL_HANDLE;
        aadt_sampler_ = VK_NULL_HANDLE;
        for (auto& ds : aadt_dsets_) ds = VK_NULL_HANDLE;
        aadt_ready_ = false;
    }

    bool EnsureResolveImageLocked(uint32_t w, uint32_t h) {
        if (resolve_img_ != VK_NULL_HANDLE && resolve_w_ == w && resolve_h_ == h) {
            return true;
        }
        DestroyResolveImageLocked();

        VkImageCreateInfo ici{};
        ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        ici.imageType = VK_IMAGE_TYPE_2D;
        // SteamVR swapchains are VK_FORMAT_R8G8B8A8_SRGB (43); resolving into SRGB keeps
        // gamma-correct filtering and hardware Linear->sRGB encoding in AADT render pass.
        ici.format = VK_FORMAT_R8G8B8A8_SRGB;
        ici.extent = {w, h, 1};
        ici.mipLevels = 1;
        ici.arrayLayers = 1;
        ici.samples = VK_SAMPLE_COUNT_1_BIT;
        ici.tiling = VK_IMAGE_TILING_OPTIMAL;
        ici.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                    VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
        ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

        if (pfn_create_image_(device_, &ici, nullptr, &resolve_img_) != VK_SUCCESS) {
            return false;
        }
        VkMemoryRequirements req{};
        pfn_get_img_mem_reqs_(device_, resolve_img_, &req);
        uint32_t mem_type = FindMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (mem_type == UINT32_MAX) mem_type = FindMemoryType(req.memoryTypeBits, 0);
        if (mem_type == UINT32_MAX) {
            DestroyResolveImageLocked();
            return false;
        }
        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = mem_type;
        if (pfn_alloc_mem_(device_, &mai, nullptr, &resolve_mem_) != VK_SUCCESS ||
            pfn_bind_img_mem_(device_, resolve_img_, resolve_mem_, 0) != VK_SUCCESS) {
            DestroyResolveImageLocked();
            return false;
        }
        if (aadt_rp_ != VK_NULL_HANDLE && pfn_create_img_view_ && pfn_create_fb_) {
            VkImageViewCreateInfo ivci{};
            ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
            ivci.image = resolve_img_;
            ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
            ivci.format = VK_FORMAT_R8G8B8A8_SRGB;
            ivci.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            if (pfn_create_img_view_(device_, &ivci, nullptr, &resolve_view_) == VK_SUCCESS) {
                VkFramebufferCreateInfo fbci{};
                fbci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
                fbci.renderPass = aadt_rp_;
                fbci.attachmentCount = 1;
                fbci.pAttachments = &resolve_view_;
                fbci.width = w;
                fbci.height = h;
                fbci.layers = 1;
                if (pfn_create_fb_(device_, &fbci, nullptr, &resolve_fb_) != VK_SUCCESS) {
                    resolve_fb_ = VK_NULL_HANDLE;
                }
            }
        }
        resolve_w_ = w;
        resolve_h_ = h;
        return true;
    }

    void DestroyResolveImageLocked() {
        if (device_) {
            if (resolve_fb_ && pfn_destroy_fb_) pfn_destroy_fb_(device_, resolve_fb_, nullptr);
            if (resolve_view_ && pfn_destroy_img_view_) pfn_destroy_img_view_(device_, resolve_view_, nullptr);
            if (resolve_img_ && pfn_destroy_image_) pfn_destroy_image_(device_, resolve_img_, nullptr);
            if (resolve_mem_ && pfn_free_mem_) pfn_free_mem_(device_, resolve_mem_, nullptr);
        }
        resolve_fb_ = VK_NULL_HANDLE;
        resolve_view_ = VK_NULL_HANDLE;
        resolve_img_ = VK_NULL_HANDLE;
        resolve_mem_ = VK_NULL_HANDLE;
        resolve_w_ = 0;
        resolve_h_ = 0;
    }

    bool EnsureStagingLocked(size_t bytes) {
        if (staging_size_ >= bytes && staging_mapped_) return true;
        DestroyStagingLocked();

        VkBufferCreateInfo bci{};
        bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bci.size = bytes;
        bci.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        if (pfn_create_buf_(device_, &bci, nullptr, &staging_buf_) != VK_SUCCESS) return false;

        VkMemoryRequirements req{};
        pfn_get_buf_mem_reqs_(device_, staging_buf_, &req);
        // Prefer HOST_CACHED system RAM for GPU->CPU readback! Without HOST_CACHED_BIT,
        // NVIDIA picks uncached write-combining memory where 52 MB CPU memcpy takes ~120ms
        // instead of ~1.5ms, starving both vrcompositor and vr-frames.shm readers.
        uint32_t mem_type = FindMemoryType(
            req.memoryTypeBits,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
                VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
        if (mem_type == UINT32_MAX) {
            mem_type = FindMemoryType(
                req.memoryTypeBits,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        }
        if (mem_type == UINT32_MAX) {
            DestroyStagingLocked();
            return false;
        }
        if (auto* log = vr::VRDriverLog()) {
            char msg[160];
            std::snprintf(msg, sizeof(msg),
                          "[pico_linux] EnsureStagingLocked: bytes=%zu mem_type=%u flags=0x%x\n",
                          bytes, mem_type, mem_props_.memoryTypes[mem_type].propertyFlags);
            log->Log(msg);
        }
        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = mem_type;
        if (pfn_alloc_mem_(device_, &mai, nullptr, &staging_mem_) != VK_SUCCESS) {
            DestroyStagingLocked();
            return false;
        }
        if (pfn_bind_buf_mem_(device_, staging_buf_, staging_mem_, 0) != VK_SUCCESS ||
            pfn_map_mem_(device_, staging_mem_, 0, bytes, 0, &staging_mapped_) != VK_SUCCESS) {
            DestroyStagingLocked();
            return false;
        }
        staging_size_ = bytes;
        return true;
    }

    void DestroyStagingLocked() {
        if (device_) {
            if (staging_mapped_ && staging_mem_ && pfn_unmap_mem_) {
                pfn_unmap_mem_(device_, staging_mem_);
            }
            if (staging_buf_ && pfn_destroy_buf_) pfn_destroy_buf_(device_, staging_buf_, nullptr);
            if (staging_mem_ && pfn_free_mem_) pfn_free_mem_(device_, staging_mem_, nullptr);
        }
        staging_mapped_ = nullptr;
        staging_buf_ = VK_NULL_HANDLE;
        staging_mem_ = VK_NULL_HANDLE;
        staging_size_ = 0;
    }

    bool EnsureNvencExportLocked(uint32_t eye_w, uint32_t eye_h, uint32_t fps,
                                 uint32_t codec, uint32_t bitrate_kbps) {
        if (nvenc_disabled_) return false;
        if (nvenc_.IsReady() && nvenc_.Width() == eye_w && nvenc_.Height() == eye_h &&
            nvenc_.Codec() == codec && nvenc_.Fps() == fps &&
            nvenc_.BitrateKbps() == bitrate_kbps && nvenc_export_buf_ != VK_NULL_HANDLE) {
            return true;
        }
        DestroyNvencExportLocked();
        if (!device_ || !pfn_get_mem_fd_ || !pfn_create_buf_ || !pfn_alloc_mem_ || !pfn_bind_buf_mem_) {
            nvenc_disabled_ = true;
            return false;
        }

        const uint64_t buf_bytes = static_cast<uint64_t>(eye_w) * static_cast<uint64_t>(eye_h) * 4ULL * 2ULL;
        VkExternalMemoryBufferCreateInfo emb{};
        emb.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO;
        emb.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

        VkBufferCreateInfo bci{};
        bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bci.pNext = &emb;
        bci.size = buf_bytes;
        bci.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        if (pfn_create_buf_(device_, &bci, nullptr, &nvenc_export_buf_) != VK_SUCCESS) {
            nvenc_disabled_ = true;
            return false;
        }

        VkMemoryRequirements req{};
        pfn_get_buf_mem_reqs_(device_, nvenc_export_buf_, &req);
        uint32_t mem_type = FindMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (mem_type == UINT32_MAX) {
            DestroyNvencExportLocked();
            nvenc_disabled_ = true;
            return false;
        }

        VkMemoryDedicatedAllocateInfo ded{};
        ded.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
        ded.buffer = nvenc_export_buf_;

        VkExportMemoryAllocateInfo exp{};
        exp.sType = VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO;
        exp.pNext = &ded;
        exp.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.pNext = &exp;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = mem_type;
        if (pfn_alloc_mem_(device_, &mai, nullptr, &nvenc_export_mem_) != VK_SUCCESS ||
            pfn_bind_buf_mem_(device_, nvenc_export_buf_, nvenc_export_mem_, 0) != VK_SUCCESS) {
            DestroyNvencExportLocked();
            nvenc_disabled_ = true;
            return false;
        }

        VkMemoryGetFdInfoKHR fg{};
        fg.sType = VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR;
        fg.memory = nvenc_export_mem_;
        fg.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
        int fd = -1;
        if (pfn_get_mem_fd_(device_, &fg, &fd) != VK_SUCCESS || fd < 0) {
            DestroyNvencExportLocked();
            nvenc_disabled_ = true;
            return false;
        }

        std::string err;
        if (!nvenc_.Init(vk_uuid_, has_uuid_, fd, req.size, buf_bytes,
                         eye_w, eye_h, fps, codec, bitrate_kbps, &err)) {
            if (fd >= 0) ::close(fd);
            if (auto* log = vr::VRDriverLog()) {
                char msg[256];
                std::snprintf(msg, sizeof(msg),
                              "[pico_linux] Direct NVENC init failed (%s); falling back to SHM\n",
                              err.c_str());
                log->Log(msg);
            }
            DestroyNvencExportLocked();
            nvenc_disabled_ = true;
            return false;
        }

        enc_frame_index_ = 0;
        if (auto* log = vr::VRDriverLog()) {
            char msg[224];
            std::snprintf(msg, sizeof(msg),
                          "[pico_linux] Zero-copy Vulkan->CUDA->NVENC active: 2x %ux%u@%ufps codec=%u bitrate=%ukbps/eye\n",
                          eye_w, eye_h, fps, codec, bitrate_kbps);
            log->Log(msg);
        }
        return true;
    }

    void DestroyNvencExportLocked() {
        nvenc_.Shutdown();
        if (device_) {
            if (nvenc_export_buf_ && pfn_destroy_buf_)
                pfn_destroy_buf_(device_, nvenc_export_buf_, nullptr);
            if (nvenc_export_mem_ && pfn_free_mem_)
                pfn_free_mem_(device_, nvenc_export_mem_, nullptr);
        }
        nvenc_export_buf_ = VK_NULL_HANDLE;
        nvenc_export_mem_ = VK_NULL_HANDLE;
    }

    void CloseEncodedSockLocked() {
        if (enc_sock_fd_ >= 0) {
            ::close(enc_sock_fd_);
            enc_sock_fd_ = -1;
        }
    }

    bool EnsureEncodedSockLocked() {
        if (enc_sock_fd_ >= 0) return true;
        auto now = std::chrono::steady_clock::now();
        if (now - last_enc_sock_try_ < std::chrono::milliseconds(200)) return false;
        last_enc_sock_try_ = now;

        int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (fd < 0) return false;
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::string path = GetEncodedSocketPath();
        if (path.size() >= sizeof(addr.sun_path)) {
            ::close(fd);
            return false;
        }
        std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
        if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            ::close(fd);
            return false;
        }
        int sndbuf = 4 * 1024 * 1024;
        ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
        timeval tv{0, 100000}; // 100ms send timeout so vrcompositor never deadlocks
        ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        enc_sock_fd_ = fd;
        enc_sock_reconnected_ = true;
        return true;
    }

    static bool SendAll(int fd, const void* data, size_t len) {
        const auto* p = static_cast<const uint8_t*>(data);
        size_t sent = 0;
        while (sent < len) {
            ssize_t n = ::send(fd, p + sent, len - sent, MSG_NOSIGNAL);
            if (n <= 0) return false;
            sent += static_cast<size_t>(n);
        }
        return true;
    }

    void SendEncodedEyeLocked(uint32_t eye, uint32_t frame_index, uint32_t codec,
                              uint32_t width, uint32_t height, bool is_idr,
                              const float rot[4], const float pos[3], const float gaze[2],
                              int64_t pose_ts_ns, int64_t cap_ts_ns,
                              int64_t enc_start_ms, int64_t enc_finish_ms,
                              const std::vector<uint8_t>& payload) {
        if (payload.empty() || !EnsureEncodedSockLocked()) return;
        EncodedEyePacketHeader hdr{};
        hdr.magic = kEncodedMagic;
        hdr.eye = eye;
        hdr.frame_index = frame_index;
        hdr.codec = codec;
        hdr.width = width;
        hdr.height = height;
        hdr.payload_len = static_cast<uint32_t>(payload.size());
        hdr.flags = is_idr ? 1u : 0u;
        for (int i = 0; i < 4; ++i) hdr.orientation[i] = rot[i];
        for (int i = 0; i < 3; ++i) hdr.position[i] = pos[i];
        hdr.gaze[0] = gaze[0];
        hdr.gaze[1] = gaze[1];
        hdr.pad = 0;
        hdr.pose_ts_ns = pose_ts_ns;
        hdr.capture_ts_ns = cap_ts_ns;
        hdr.encode_start_ms = enc_start_ms;
        hdr.encode_finish_ms = enc_finish_ms;
        if (!SendAll(enc_sock_fd_, &hdr, sizeof(hdr)) ||
            !SendAll(enc_sock_fd_, payload.data(), payload.size())) {
            CloseEncodedSockLocked();
        }
    }

    template <typename T>
    void LoadInst(T& fn, const char* name) {
        fn = reinterpret_cast<T>(pfn_get_inst_(instance_, name));
    }
    template <typename T>
    void LoadDev(T& fn, const char* name) {
        fn = reinterpret_cast<T>(pfn_get_dev_proc_(device_, name));
    }

    void LoadInstanceProcs() {
        LoadInst(pfn_destroy_instance_, "vkDestroyInstance");
        LoadInst(pfn_enum_phys_, "vkEnumeratePhysicalDevices");
        LoadInst(pfn_get_phys_props_, "vkGetPhysicalDeviceProperties");
        LoadInst(pfn_get_phys_props2_, "vkGetPhysicalDeviceProperties2");
        LoadInst(pfn_get_phys_feats2_, "vkGetPhysicalDeviceFeatures2");
        LoadInst(pfn_get_mem_props_, "vkGetPhysicalDeviceMemoryProperties");
        LoadInst(pfn_get_qf_props_, "vkGetPhysicalDeviceQueueFamilyProperties");
        LoadInst(pfn_create_device_, "vkCreateDevice");
        LoadInst(pfn_get_dev_proc_, "vkGetDeviceProcAddr");
    }

    void LoadDeviceProcs() {
        LoadDev(pfn_destroy_device_, "vkDestroyDevice");
        LoadDev(pfn_dev_wait_idle_, "vkDeviceWaitIdle");
        LoadDev(pfn_get_dev_queue_, "vkGetDeviceQueue");
        LoadDev(pfn_create_image_, "vkCreateImage");
        LoadDev(pfn_destroy_image_, "vkDestroyImage");
        LoadDev(pfn_get_img_mem_reqs_, "vkGetImageMemoryRequirements");
        LoadDev(pfn_bind_img_mem_, "vkBindImageMemory");
        LoadDev(pfn_create_buf_, "vkCreateBuffer");
        LoadDev(pfn_destroy_buf_, "vkDestroyBuffer");
        LoadDev(pfn_get_buf_mem_reqs_, "vkGetBufferMemoryRequirements");
        LoadDev(pfn_bind_buf_mem_, "vkBindBufferMemory");
        LoadDev(pfn_alloc_mem_, "vkAllocateMemory");
        LoadDev(pfn_free_mem_, "vkFreeMemory");
        LoadDev(pfn_map_mem_, "vkMapMemory");
        LoadDev(pfn_unmap_mem_, "vkUnmapMemory");
        LoadDev(pfn_create_cmd_pool_, "vkCreateCommandPool");
        LoadDev(pfn_destroy_cmd_pool_, "vkDestroyCommandPool");
        LoadDev(pfn_alloc_cmd_buf_, "vkAllocateCommandBuffers");
        LoadDev(pfn_reset_cmd_buf_, "vkResetCommandBuffer");
        LoadDev(pfn_begin_cmd_buf_, "vkBeginCommandBuffer");
        LoadDev(pfn_end_cmd_buf_, "vkEndCommandBuffer");
        LoadDev(pfn_cmd_barrier_, "vkCmdPipelineBarrier");
        LoadDev(pfn_cmd_blit_img_, "vkCmdBlitImage");
        LoadDev(pfn_cmd_copy_img_to_buf_, "vkCmdCopyImageToBuffer");
        LoadDev(pfn_create_fence_, "vkCreateFence");
        LoadDev(pfn_destroy_fence_, "vkDestroyFence");
        LoadDev(pfn_reset_fences_, "vkResetFences");
        LoadDev(pfn_wait_fences_, "vkWaitForFences");
        LoadDev(pfn_queue_submit_, "vkQueueSubmit");
        LoadDev(pfn_create_img_view_, "vkCreateImageView");
        LoadDev(pfn_destroy_img_view_, "vkDestroyImageView");
        LoadDev(pfn_create_sampler_, "vkCreateSampler");
        LoadDev(pfn_destroy_sampler_, "vkDestroySampler");
        LoadDev(pfn_create_shader_, "vkCreateShaderModule");
        LoadDev(pfn_destroy_shader_, "vkDestroyShaderModule");
        LoadDev(pfn_create_rp_, "vkCreateRenderPass");
        LoadDev(pfn_destroy_rp_, "vkDestroyRenderPass");
        LoadDev(pfn_create_fb_, "vkCreateFramebuffer");
        LoadDev(pfn_destroy_fb_, "vkDestroyFramebuffer");
        LoadDev(pfn_create_dsl_, "vkCreateDescriptorSetLayout");
        LoadDev(pfn_destroy_dsl_, "vkDestroyDescriptorSetLayout");
        LoadDev(pfn_create_desc_pool_, "vkCreateDescriptorPool");
        LoadDev(pfn_destroy_desc_pool_, "vkDestroyDescriptorPool");
        LoadDev(pfn_alloc_desc_, "vkAllocateDescriptorSets");
        LoadDev(pfn_update_desc_, "vkUpdateDescriptorSets");
        LoadDev(pfn_create_pipe_layout_, "vkCreatePipelineLayout");
        LoadDev(pfn_destroy_pipe_layout_, "vkDestroyPipelineLayout");
        LoadDev(pfn_create_gfx_pipes_, "vkCreateGraphicsPipelines");
        LoadDev(pfn_destroy_pipe_, "vkDestroyPipeline");
        LoadDev(pfn_cmd_begin_rp_, "vkCmdBeginRenderPass");
        LoadDev(pfn_cmd_end_rp_, "vkCmdEndRenderPass");
        LoadDev(pfn_cmd_bind_pipe_, "vkCmdBindPipeline");
        LoadDev(pfn_cmd_bind_desc_, "vkCmdBindDescriptorSets");
        LoadDev(pfn_cmd_push_const_, "vkCmdPushConstants");
        LoadDev(pfn_cmd_set_vp_, "vkCmdSetViewport");
        LoadDev(pfn_cmd_set_sc_, "vkCmdSetScissor");
        LoadDev(pfn_cmd_draw_, "vkCmdDraw");
        LoadDev(pfn_get_mem_fd_, "vkGetMemoryFdKHR");
        LoadDev(pfn_create_sem_, "vkCreateSemaphore");
        LoadDev(pfn_destroy_sem_, "vkDestroySemaphore");
        LoadDev(pfn_wait_sems_, "vkWaitSemaphores");
        LoadDev(pfn_import_sem_fd_, "vkImportSemaphoreFdKHR");
    }

    // Lock ordering: enc_mu_ -> present_mu_ -> dp_meta_mu_ (job_mu_ and vsync_mu_ are leaf locks).
    // enc_mu_ serializes Vulkan AADT + NVENC + swapchain teardown;
    // present_mu_ protects submitted_layers_, swap_sets_, and textures_ (< 20 us holds).
    std::mutex enc_mu_;
    std::mutex present_mu_;
    bool ready_ = false;
    bool has_graphics_queue_ = false;
    bool fence_in_flight_ = false;
    bool logged_first_present_ = false;
    uint32_t timing_log_count_ = 0;
    uint32_t submit_pose_log_count_ = 0;
    void* vk_lib_ = nullptr;
    PFN_vkGetInstanceProcAddr pfn_get_inst_ = nullptr;

    VkInstance instance_ = VK_NULL_HANDLE;
    VkPhysicalDevice phys_ = VK_NULL_HANDLE;
    VkPhysicalDeviceMemoryProperties mem_props_{};
    uint32_t queue_family_ = 0;
    VkDevice device_ = VK_NULL_HANDLE;
    VkQueue queue_ = VK_NULL_HANDLE;
    VkCommandPool cmd_pool_ = VK_NULL_HANDLE;
    VkCommandBuffer cmd_buf_ = VK_NULL_HANDLE;
    VkFence fence_ = VK_NULL_HANDLE;

    bool has_luid_ = false;
    uint64_t adapter_luid_ = 0;
    bool has_uuid_ = false;
    uint8_t vk_uuid_[16]{};

    VkImage resolve_img_ = VK_NULL_HANDLE;
    VkDeviceMemory resolve_mem_ = VK_NULL_HANDLE;
    VkImageView resolve_view_ = VK_NULL_HANDLE;
    VkFramebuffer resolve_fb_ = VK_NULL_HANDLE;
    uint32_t resolve_w_ = 0;
    uint32_t resolve_h_ = 0;

    bool aadt_ready_ = false;
    bool aadt_failed_ = false;
    VkSampler aadt_sampler_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout aadt_dsl_ = VK_NULL_HANDLE;
    VkDescriptorPool aadt_desc_pool_ = VK_NULL_HANDLE;
    VkDescriptorSet aadt_dsets_[kMaxStreamLayers * 2u]{};
    VkRenderPass aadt_rp_ = VK_NULL_HANDLE;
    VkPipelineLayout aadt_pipe_layout_ = VK_NULL_HANDLE;
    VkPipeline aadt_pipe_ = VK_NULL_HANDLE;
    VkPipeline aadt_blend_pipe_ = VK_NULL_HANDLE;  // overlay layers: straight-alpha blend
    std::unordered_map<VkImage, VkImageView> stream_eye_views_;

    bool nvenc_disabled_ = false;
    VkBuffer nvenc_export_buf_ = VK_NULL_HANDLE;
    VkDeviceMemory nvenc_export_mem_ = VK_NULL_HANDLE;
    pico_nvenc::DirectStereoNvenc nvenc_;
    std::vector<uint8_t> nal_buf_l_;
    std::vector<uint8_t> nal_buf_r_;
    int enc_sock_fd_ = -1;
    bool enc_sock_reconnected_ = false;
    std::chrono::steady_clock::time_point last_enc_sock_try_{};
    uint32_t enc_frame_index_ = 0;
    uint32_t last_idr_seq_ = 0;
    bool logged_sync_fd_mode_ = false;
    bool logged_overlay_no_tl_ = false;  // under present_mu_
    // Whether the stream worker can blend overlay layers (AADT + blend pipeline); until the first
    // job is processed this is assumed.
    std::atomic<bool> stream_overlays_ok_{true};
    bool dma_buf_sync_supported_ = true;
    bool has_timeline_sem_ = false;
    uint32_t tl_fail_log_count_ = 0;
    uint64_t swap_generation_ = 0;
    SteamVrSync steamvr_sync_;
    std::unordered_map<uint64_t, VkSemaphore> timeline_sems_;

    // PostPresent hold (only for vrcompositor-owned textures, released right after GPU read)
    uint64_t present_frame_ = 0;
    std::mutex read_mu_;
    std::condition_variable read_cv_;
    uint64_t last_queued_frame_ = 0;
    uint64_t last_read_frame_ = 0;
    bool hold_until_read_ = false;
    bool queued_this_present_ = false;

    // ALVR Linux Direct-Mode VSync grid & async EncodeWorker state
    std::atomic<int64_t> vsync_interval_ns_{11'111'111LL};
    std::atomic<bool> vsync_stop_{false};
    std::thread vsync_thread_;
    std::mutex vsync_mu_;
    std::chrono::steady_clock::time_point vsync_next_{};
    std::chrono::steady_clock::time_point vsync_last_tick_{};
    bool vsync_has_last_tick_ = false;
    uint64_t vsync_skipped_ = 0;

    // DP-VR hardware VBlank pacing & telemetry
    std::mutex dp_vblank_mu_;
    std::condition_variable dp_vblank_cv_;
    uint64_t dp_vblank_seq_ = 0;
    uint64_t dp_target_vblank_seq_ = 0;
    bool dp_present_pending_ = false;
    bool dp_has_hw_vblank_tp_ = false;
    std::chrono::steady_clock::time_point dp_last_hw_vblank_tp_{};
    int64_t dp_hw_vblank_period_ns_ = 11'118'600LL; // 89.939 Hz PICO Space Pro default
    static constexpr size_t kLeadHist = 180;  // 2 s at 90 Hz
    static constexpr int64_t kLeadStartUs = 5000;
    std::atomic<int64_t> dp_lead_us_{kLeadStartUs};
    std::array<int64_t, kLeadHist> lead_hist_{};
    size_t lead_hist_n_ = 0;
    uint32_t lead_ok_frames_ = 0;
    uint64_t dp_async_frame_ = 0;
    std::chrono::steady_clock::time_point dp_async_present_tp_{};
    int64_t lead_min_margin_ = INT64_MAX;
    bool dp_has_prev_yaw_ = false;
    float dp_prev_yaw_sub_ = 0.0f;
    int64_t dp_prev_pose_ts_ns_ = 0;
    bool dp_motion_log_armed_ = false;
    uint32_t dp_motion_log_count_ = 0;
    std::atomic<uint64_t> dp_hw_vblank_count_{0};
    std::atomic<uint64_t> dp_pose_rx_count_{0};
    bool dp_stat_init_ = false;
    std::chrono::steady_clock::time_point dp_stat_window_start_{};
    uint64_t dp_stat_vb_start_ = 0;
    uint64_t dp_stat_pose_start_ = 0;
    uint32_t dp_stat_frames_ = 0;
    int64_t dp_stat_tl_sum_ = 0;
    int64_t dp_stat_acq_sum_ = 0;
    int64_t dp_stat_sub_sum_ = 0;
    int64_t dp_stat_pres_sum_ = 0;
    int64_t dp_stat_fence_sum_ = 0;
    uint32_t dp_stat_layers_max_ = 0;

    std::thread encode_thread_;
    std::mutex job_mu_;
    std::condition_variable job_cv_;
    EncodeJob pending_job_{};
    bool job_pending_ = false;
    bool worker_stop_ = false;
    uint32_t gpu_wait_consec_timeouts_ = 0;
    bool gpu_wait_poll_disarmed_ = false;

    VkBuffer staging_buf_ = VK_NULL_HANDLE;
    VkDeviceMemory staging_mem_ = VK_NULL_HANDLE;
    void* staging_mapped_ = nullptr;
    size_t staging_size_ = 0;

    int shm_fd_ = -1;
    uint8_t* shm_ptr_ = nullptr;
    std::atomic<uint32_t> target_eye_w_{0};
    std::atomic<uint32_t> target_eye_h_{0};

    std::mutex dp_meta_mu_;
    uint32_t dp_mode_ = 0;
    uint32_t dp_rotation_ = 0;
    uint32_t dp_frame_index_ = 0;
    uint32_t enc_codec_ = 0;
    uint32_t enc_bitrate_kbps_ = 75000;
    uint32_t enc_fps_ = 90;
    uint32_t enc_force_idr_seq_ = 0;
    std::atomic<uint32_t> dp_relink_seq_{0};
    bool dp_relink_seq_seen_ = false;  // bridge thread only
    std::atomic<bool> dp_relink_pending_{false};
    float cur_pose_rot_[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    float cur_pose_pos_[3] = {0.0f, 1.6f, 0.0f};
    float cur_pose_ang_vel_[3] = {0.0f, 0.0f, 0.0f};
    int64_t cur_pose_ts_ns_ = 0;
    int64_t last_ring_ts_ns_ = 0;
    static constexpr uint32_t kPoseRingSize = 360;
    PoseHistoryEntry pose_ring_[kPoseRingSize]{};
    uint32_t pose_ring_head_ = 0;
    pico_dp::DpEyeMetadata dp_meta_left_{};
    // Streaming ET-AADT gaze last sent per eye (deadband, see HoldStreamGaze).
    float stream_gaze_hold_l_[2] = {0.5f, 0.5f};
    float stream_gaze_hold_r_[2] = {0.5f, 0.5f};
    std::atomic<uint32_t> stream_gaze_moves_{0};
    pico_dp::DpEyeMetadata dp_meta_right_{};
    pico_dp::LinuxDpDirectOutput dp_out_;

    std::unordered_map<vr::SharedTextureHandle_t, ImportedTex> textures_;
    std::vector<SwapSet> swap_sets_;
    std::vector<SubmittedLayer> submitted_layers_;

    // Vulkan function pointers
    PFN_vkDestroyInstance pfn_destroy_instance_ = nullptr;
    PFN_vkEnumeratePhysicalDevices pfn_enum_phys_ = nullptr;
    PFN_vkGetPhysicalDeviceProperties pfn_get_phys_props_ = nullptr;
    PFN_vkGetPhysicalDeviceProperties2 pfn_get_phys_props2_ = nullptr;
    PFN_vkGetPhysicalDeviceFeatures2 pfn_get_phys_feats2_ = nullptr;
    PFN_vkGetPhysicalDeviceMemoryProperties pfn_get_mem_props_ = nullptr;
    PFN_vkGetPhysicalDeviceQueueFamilyProperties pfn_get_qf_props_ = nullptr;
    PFN_vkCreateDevice pfn_create_device_ = nullptr;
    PFN_vkGetDeviceProcAddr pfn_get_dev_proc_ = nullptr;
    PFN_vkDestroyDevice pfn_destroy_device_ = nullptr;
    PFN_vkDeviceWaitIdle pfn_dev_wait_idle_ = nullptr;
    PFN_vkGetDeviceQueue pfn_get_dev_queue_ = nullptr;
    PFN_vkCreateImage pfn_create_image_ = nullptr;
    PFN_vkDestroyImage pfn_destroy_image_ = nullptr;
    PFN_vkGetImageMemoryRequirements pfn_get_img_mem_reqs_ = nullptr;
    PFN_vkBindImageMemory pfn_bind_img_mem_ = nullptr;
    PFN_vkCreateBuffer pfn_create_buf_ = nullptr;
    PFN_vkDestroyBuffer pfn_destroy_buf_ = nullptr;
    PFN_vkGetBufferMemoryRequirements pfn_get_buf_mem_reqs_ = nullptr;
    PFN_vkBindBufferMemory pfn_bind_buf_mem_ = nullptr;
    PFN_vkAllocateMemory pfn_alloc_mem_ = nullptr;
    PFN_vkFreeMemory pfn_free_mem_ = nullptr;
    PFN_vkMapMemory pfn_map_mem_ = nullptr;
    PFN_vkUnmapMemory pfn_unmap_mem_ = nullptr;
    PFN_vkCreateCommandPool pfn_create_cmd_pool_ = nullptr;
    PFN_vkDestroyCommandPool pfn_destroy_cmd_pool_ = nullptr;
    PFN_vkAllocateCommandBuffers pfn_alloc_cmd_buf_ = nullptr;
    PFN_vkResetCommandBuffer pfn_reset_cmd_buf_ = nullptr;
    PFN_vkBeginCommandBuffer pfn_begin_cmd_buf_ = nullptr;
    PFN_vkEndCommandBuffer pfn_end_cmd_buf_ = nullptr;
    PFN_vkCmdPipelineBarrier pfn_cmd_barrier_ = nullptr;
    PFN_vkCmdBlitImage pfn_cmd_blit_img_ = nullptr;
    PFN_vkCmdCopyImageToBuffer pfn_cmd_copy_img_to_buf_ = nullptr;
    PFN_vkCreateFence pfn_create_fence_ = nullptr;
    PFN_vkDestroyFence pfn_destroy_fence_ = nullptr;
    PFN_vkResetFences pfn_reset_fences_ = nullptr;
    PFN_vkWaitForFences pfn_wait_fences_ = nullptr;
    PFN_vkQueueSubmit pfn_queue_submit_ = nullptr;
    PFN_vkCreateImageView pfn_create_img_view_ = nullptr;
    PFN_vkDestroyImageView pfn_destroy_img_view_ = nullptr;
    PFN_vkCreateSampler pfn_create_sampler_ = nullptr;
    PFN_vkDestroySampler pfn_destroy_sampler_ = nullptr;
    PFN_vkCreateShaderModule pfn_create_shader_ = nullptr;
    PFN_vkDestroyShaderModule pfn_destroy_shader_ = nullptr;
    PFN_vkCreateRenderPass pfn_create_rp_ = nullptr;
    PFN_vkDestroyRenderPass pfn_destroy_rp_ = nullptr;
    PFN_vkCreateFramebuffer pfn_create_fb_ = nullptr;
    PFN_vkDestroyFramebuffer pfn_destroy_fb_ = nullptr;
    PFN_vkCreateDescriptorSetLayout pfn_create_dsl_ = nullptr;
    PFN_vkDestroyDescriptorSetLayout pfn_destroy_dsl_ = nullptr;
    PFN_vkCreateDescriptorPool pfn_create_desc_pool_ = nullptr;
    PFN_vkDestroyDescriptorPool pfn_destroy_desc_pool_ = nullptr;
    PFN_vkAllocateDescriptorSets pfn_alloc_desc_ = nullptr;
    PFN_vkUpdateDescriptorSets pfn_update_desc_ = nullptr;
    PFN_vkCreatePipelineLayout pfn_create_pipe_layout_ = nullptr;
    PFN_vkDestroyPipelineLayout pfn_destroy_pipe_layout_ = nullptr;
    PFN_vkCreateGraphicsPipelines pfn_create_gfx_pipes_ = nullptr;
    PFN_vkDestroyPipeline pfn_destroy_pipe_ = nullptr;
    PFN_vkCmdBeginRenderPass pfn_cmd_begin_rp_ = nullptr;
    PFN_vkCmdEndRenderPass pfn_cmd_end_rp_ = nullptr;
    PFN_vkCmdBindPipeline pfn_cmd_bind_pipe_ = nullptr;
    PFN_vkCmdBindDescriptorSets pfn_cmd_bind_desc_ = nullptr;
    PFN_vkCmdPushConstants pfn_cmd_push_const_ = nullptr;
    PFN_vkCmdSetViewport pfn_cmd_set_vp_ = nullptr;
    PFN_vkCmdSetScissor pfn_cmd_set_sc_ = nullptr;
    PFN_vkCmdDraw pfn_cmd_draw_ = nullptr;
    PFN_vkGetMemoryFdKHR pfn_get_mem_fd_ = nullptr;
    PFN_vkCreateSemaphore pfn_create_sem_ = nullptr;
    PFN_vkDestroySemaphore pfn_destroy_sem_ = nullptr;
    PFN_vkWaitSemaphores pfn_wait_sems_ = nullptr;
    PFN_vkImportSemaphoreFdKHR pfn_import_sem_fd_ = nullptr;
};

class PicoHmdDevice : public vr::ITrackedDeviceServerDriver,
                      public vr::IVRDisplayComponent,
                      public vr::IVRDriverDirectModeComponent {
public:
    PicoHmdDevice(uint32_t eye_w, uint32_t eye_h, float fps, uint32_t dp_mode, uint32_t dp_rotation)
        : eye_w_(eye_w), eye_h_(eye_h), fps_(fps), last_dp_mode_(dp_mode) {
        pose_ = MakePose(false, nullptr, nullptr, nullptr, nullptr);
        direct_vk_.SetTargetEyeSize(eye_w, eye_h);
        direct_vk_.SetRefreshRate(fps);
        pico_dp::DpEyeMetadata init_meta{};
        direct_vk_.SetDpState(dp_mode, dp_rotation, init_meta, init_meta);
    }

    vr::EVRInitError Activate(uint32_t unObjectId) override {
        object_id_ = unObjectId;
        prop_container_ = vr::VRProperties()->TrackedDeviceToPropertyContainer(unObjectId);

        // Initialize our Vulkan Direct Mode importer here, but do NOT call vr::VRIPCResourceManager()
        // inside Activate()! On SteamVR 2.19+, GetGenericInterface(IVRIPCResourceManagerClient)
        // immediately tries to connect to VR_CompositorPipe_<pid>, which does not exist until after
        // Activate() finishes and vrcompositor launches — causing a 5s timeout, nullptr return,
        // direct_mode_enabled_=false, and VRInitError_Compositor_CannotDRMLeaseDisplay.
        // VRIPCResourceManager() is acquired lazily inside CreateSwapTextureSet() once vrcompositor is up.
        direct_mode_enabled_ = direct_vk_.Init();
        if (auto* log = vr::VRDriverLog()) {
            uint64_t dbg_luid = 0;
            bool has_dbg_luid = direct_vk_.HasAdapterLuid(&dbg_luid);
            char msg[256];
            std::snprintf(msg, sizeof(msg),
                          "[pico_linux] Activate: direct_mode_enabled=%d has_luid=%d luid=0x%llx\n",
                          direct_mode_enabled_ ? 1 : 0, has_dbg_luid ? 1 : 0,
                          static_cast<unsigned long long>(dbg_luid));
            log->Log(msg);
        }

        const std::string model = LoadHeadsetModelName();
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_ModelNumber_String, model.c_str());
        vr::VRDriverLog()->Log(("[pico_linux] headset model: " + model + "\n").c_str());
        auto set_hmd_icon = [&](vr::ETrackedDeviceProperty prop, const char* suffix) {
            char buf[128];
            std::snprintf(buf, sizeof(buf), "{vrlink}/icons/headset_pico4_%s", suffix);
            vr::VRProperties()->SetStringProperty(prop_container_, prop, buf);
        };
        set_hmd_icon(vr::Prop_NamedIconPathDeviceOff_String, "off.png");
        set_hmd_icon(vr::Prop_NamedIconPathDeviceSearching_String, "searching.gif");
        set_hmd_icon(vr::Prop_NamedIconPathDeviceSearchingAlert_String, "searching.gif");
        set_hmd_icon(vr::Prop_NamedIconPathDeviceReady_String, "ready.png");
        set_hmd_icon(vr::Prop_NamedIconPathDeviceReadyAlert_String, "info.png");
        set_hmd_icon(vr::Prop_NamedIconPathDeviceNotReady_String, "off.png");
        set_hmd_icon(vr::Prop_NamedIconPathDeviceStandby_String, "off.png");
        set_hmd_icon(vr::Prop_NamedIconPathDeviceAlertLow_String, "ready_low.png");
        // No battery until the headset reports a valid reading (see UpdateBatteryProperty).
        last_battery_ = -1.0f;
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_DeviceProvidesBatteryStatus_Bool, false);
        // Eye gaze for apps (OpenXR XR_EXT_eye_gaze_interaction, eye-tracked foveated rendering),
        // declared like Valve's Steam Link driver does: the property plus an `/eyetracking`
        // component on the HMD.
        if (SteamVrEyeTrackingEnabled()) {
            vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_SupportsXrEyeGazeInteraction_Bool, true);
            if (auto* inp = vr::VRDriverInput()) {
                const vr::EVRInputError err =
                    inp->CreateEyeTrackingComponent(prop_container_, "/eyetracking", &eye_tracking_);
                char msg[128];
                std::snprintf(msg, sizeof(msg), "[pico_linux] /eyetracking component: err=%d\n",
                              static_cast<int>(err));
                vr::VRDriverLog()->Log(msg);
                if (err != vr::VRInputError_None) eye_tracking_ = vr::k_ulInvalidInputComponentHandle;
            }
        }
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_ManufacturerName_String, "PICO");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_RenderModelName_String, "generic_hmd");
        vr::VRProperties()->SetFloatProperty(prop_container_, vr::Prop_UserIpdMeters_Float, last_ipd_);
        vr::VRProperties()->SetFloatProperty(prop_container_, vr::Prop_UserHeadToEyeDepthMeters_Float, 0.0f);
        vr::VRProperties()->SetFloatProperty(prop_container_, vr::Prop_DisplayFrequency_Float, fps_);
        // Official `driver_pico.dll::PicoHmd::Activate` (`0x180020308`) sets
        // `Prop_SecondsFromVsyncToPhotons_Float = 0.0f` for direct DP-VR (HMD ATW handles scanout);
        // keep `1/fps` for Wi-Fi/USB streamed mode.
        const float vsync_to_photons =
            (last_dp_mode_ > 0) ? static_cast<float>(direct_vk_.CurrentLeadUs()) * 1e-6f
                                : ((fps_ > 0.0f) ? (1.0f / fps_) : (1.0f / 90.0f));
        vr::VRProperties()->SetFloatProperty(prop_container_, vr::Prop_SecondsFromVsyncToPhotons_Float,
                                             vsync_to_photons);
        vr::VRProperties()->SetUint64Property(prop_container_, vr::Prop_CurrentUniverseId_Uint64, 2);
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_ReportsTimeSinceVSync_Bool, true);
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_IsOnDesktop_Bool, false);
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_DisplayDebugMode_Bool, false);
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_HasDriverDirectModeComponent_Bool,
                                            direct_mode_enabled_);
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_DriverDirectModeSendsVsyncEvents_Bool,
                                            direct_mode_enabled_);
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_Hmd_AllowsClientToControlTextureIndex, true);
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_Hmd_SupportsAppThrottling_Bool, true);
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_SupportsXrTextureSets_Bool, true);

        uint64_t luid = 0;
        if (direct_mode_enabled_ && direct_vk_.HasAdapterLuid(&luid)) {
            vr::VRProperties()->SetUint64Property(prop_container_, vr::Prop_GraphicsAdapterLuid_Uint64, luid);
        }
        return vr::VRInitError_None;
    }

    void Deactivate() override {
        direct_vk_.Shutdown();
        direct_mode_enabled_ = false;
        object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    }

    void EnterStandby() override {}

    void* GetComponent(const char* pchComponentNameAndVersion) override {
        if (std::strcmp(pchComponentNameAndVersion, vr::IVRDisplayComponent_Version) == 0) {
            return static_cast<vr::IVRDisplayComponent*>(this);
        }
        if (direct_mode_enabled_ &&
            std::strcmp(pchComponentNameAndVersion, vr::IVRDriverDirectModeComponent_Version) == 0) {
            return static_cast<vr::IVRDriverDirectModeComponent*>(this);
        }
        return nullptr;
    }

    void DebugRequest(const char*, char* pchResponseBuffer, uint32_t unResponseBufferSize) override {
        if (unResponseBufferSize > 0) pchResponseBuffer[0] = 0;
    }

    vr::DriverPose_t GetPose() override {
        std::lock_guard<std::mutex> lk(mu_);
        return pose_;
    }

    // Same shape as Valve's Steam Link driver: origin at the head, target along the gaze
    // direction; all flags off (target straight ahead) while the eyes are not tracked.
    void UpdateEyeTracking(const BridgeTrackingPacket& pkt) {
        if (eye_tracking_ == vr::k_ulInvalidInputComponentHandle) return;
        vr::VREyeTrackingData_t d{};
        d.vGazeTarget = {0.0f, 0.0f, -1.0f};
        const float n2 = pkt.gaze_dir[0] * pkt.gaze_dir[0] + pkt.gaze_dir[1] * pkt.gaze_dir[1] +
                         pkt.gaze_dir[2] * pkt.gaze_dir[2];
        const bool valid = pkt.gaze_valid != 0 && std::isfinite(n2) && n2 > 0.25f;
        if (valid) {
            const float inv = 1.0f / std::sqrt(n2);
            d.bActive = d.bValid = d.bTracked = true;
            d.vGazeTarget = {pkt.gaze_dir[0] * inv, pkt.gaze_dir[1] * inv, pkt.gaze_dir[2] * inv};
        }
        vr::VRDriverInput()->UpdateEyeTrackingComponent(eye_tracking_, &d, 0.0);
    }

    // Report the headset's PipeWire audio devices, which SteamVR plays its own sounds (dashboard,
    // UI) to and makes the default while it runs. Re-read once a second: the GUI recreates them
    // when the audio streams restart.
    void UpdateAudioDevices() {
        const auto now = std::chrono::steady_clock::now();
        if (now < next_audio_check_) return;
        next_audio_check_ = now + std::chrono::seconds(1);
        const AudioNodes n = ReadAudioNodes();
        if (n == audio_nodes_) return;
        audio_nodes_ = n;
        auto* props = vr::VRProperties();
        props->SetInt32Property(prop_container_, vr::Prop_Audio_PipewirePlaybackNode_Int32, n.playback);
        props->SetInt32Property(prop_container_, vr::Prop_Audio_PipewireRecordingNode_Int32, n.recording);
        props->SetStringProperty(prop_container_, vr::Prop_Audio_DefaultPlaybackDeviceId_String,
                                 n.playback_name.c_str());
        props->SetStringProperty(prop_container_, vr::Prop_Audio_DefaultRecordingDeviceId_String,
                                 n.recording_name.c_str());
        char msg[256];
        std::snprintf(msg, sizeof(msg), "[pico_linux] HMD audio devices: playback=%d %s recording=%d %s\n",
                      n.playback, n.playback_name.c_str(), n.recording, n.recording_name.c_str());
        vr::VRDriverLog()->Log(msg);
    }

    uint32_t DpStatus() const { return direct_vk_.DpStatus(); }
    uint32_t DpModesets() const { return direct_vk_.DpModesets(); }

    void UpdateFromBridge(const BridgeTrackingPacket& pkt) {
        if (object_id_ == vr::k_unTrackedDeviceIndexInvalid) return;
        UpdateEyeTracking(pkt);
        UpdateAudioDevices();
        UpdateBatteryProperty(prop_container_, pkt.hmd_battery, last_battery_);
        const float pkt_qn2 = pkt.hmd_rot[0] * pkt.hmd_rot[0] + pkt.hmd_rot[1] * pkt.hmd_rot[1] +
                              pkt.hmd_rot[2] * pkt.hmd_rot[2] + pkt.hmd_rot[3] * pkt.hmd_rot[3];
        const bool valid_hmd_quat = (pkt.hmd_active != 0) && std::isfinite(pkt_qn2) && (pkt_qn2 >= 0.5f);
        // Keep velocity extrapolation off by default (`PICO_DP_USE_VEL=0`) so asynchronous 90.00Hz
        // USB poses vs 89.939Hz DP VBlank never overshoot and snap backwards on the next USB packet,
        // and `SubmitLayer` matches exact verbatim HMD quaternions in `pose_ring_`. Set
        // `PICO_DP_USE_VEL=1` to A/B test SteamVR velocity extrapolation.
        static const bool kDpUseVel = []() -> bool {
            const char* env = std::getenv("PICO_DP_USE_VEL");
            return env && env[0] == '1';
        }();
        const float* hmd_lin = (pkt.dp_mode > 0 && kDpUseVel) ? pkt.hmd_lin_vel : nullptr;
        const float* hmd_ang = (pkt.dp_mode > 0 && kDpUseVel) ? pkt.hmd_ang_vel : nullptr;
        vr::DriverPose_t p = MakePose(valid_hmd_quat, pkt.hmd_pos, pkt.hmd_rot, hmd_lin, hmd_ang);
        bool ipd_changed = false;
        float new_ipd = last_ipd_;
        bool fps_changed = false;
        float new_fps = fps_;
        bool dp_mode_changed = false;
        bool fov_changed = false;
        float new_left_fov[4]{};
        float new_right_fov[4]{};
        bool eye_to_head_changed = false;
        vr::HmdMatrix34_t new_eye_l{};
        vr::HmdMatrix34_t new_eye_r{};
        auto valid_fov = [](const float f[4]) {
            return std::isfinite(f[0]) && std::isfinite(f[1]) && std::isfinite(f[2]) &&
                   std::isfinite(f[3]) && f[0] < -0.1f && f[1] > 0.1f && f[2] > 0.1f &&
                   f[3] < -0.1f;
        };
        auto build_eye_mat = [](const float pos[3], const float rot[4], vr::HmdMatrix34_t& out) {
            float r[3][3]{};
            QuatXyzwToMat33(rot, r);
            for (int row = 0; row < 3; ++row) {
                for (int col = 0; col < 3; ++col) {
                    out.m[row][col] = r[row][col];
                }
                out.m[row][3] = pos[row];
            }
        };
        {
            std::lock_guard<std::mutex> lk(mu_);
            pose_ = p;
            if (pkt.dp_mode != last_dp_mode_) {
                last_dp_mode_ = pkt.dp_mode;
                dp_mode_changed = true;
            }
            if (pkt.ipd > 0.04f && pkt.ipd < 0.09f && std::fabs(pkt.ipd - last_ipd_) > 1e-4f) {
                last_ipd_ = pkt.ipd;
                new_ipd = pkt.ipd;
                ipd_changed = true;
            }
            if (pkt.refresh_rate >= 60.0f && pkt.refresh_rate <= 144.0f &&
                std::fabs(pkt.refresh_rate - fps_) > 0.5f) {
                fps_ = pkt.refresh_rate;
                new_fps = pkt.refresh_rate;
                fps_changed = true;
            }
            if (pkt.eye_width >= 320 && pkt.eye_width <= 8192 &&
                pkt.eye_height >= 320 && pkt.eye_height <= 8192) {
                eye_w_ = pkt.eye_width & ~1u;
                eye_h_ = pkt.eye_height & ~1u;
                direct_vk_.SetTargetEyeSize(eye_w_, eye_h_);
            }
            if (valid_fov(pkt.left_fov) && valid_fov(pkt.right_fov)) {
                for (int i = 0; i < 4; ++i) {
                    if (std::fabs(pkt.left_fov[i] - left_fov_[i]) > 1e-4f ||
                        std::fabs(pkt.right_fov[i] - right_fov_[i]) > 1e-4f) {
                        fov_changed = true;
                    }
                    left_fov_[i] = pkt.left_fov[i];
                    right_fov_[i] = pkt.right_fov[i];
                    new_left_fov[i] = left_fov_[i];
                    new_right_fov[i] = right_fov_[i];
                }
            }
            if (pkt.eye_to_head_valid != 0) {
                bool diff = !has_eye_to_head_;
                for (int i = 0; i < 3 && !diff; ++i) {
                    if (std::fabs(pkt.left_eye_pos[i] - last_left_eye_pos_[i]) > 1e-4f ||
                        std::fabs(pkt.right_eye_pos[i] - last_right_eye_pos_[i]) > 1e-4f) {
                        diff = true;
                    }
                }
                for (int i = 0; i < 4 && !diff; ++i) {
                    if (std::fabs(pkt.left_eye_rot[i] - last_left_eye_rot_[i]) > 1e-4f ||
                        std::fabs(pkt.right_eye_rot[i] - last_right_eye_rot_[i]) > 1e-4f) {
                        diff = true;
                    }
                }
                if (diff) {
                    has_eye_to_head_ = true;
                    for (int i = 0; i < 3; ++i) {
                        last_left_eye_pos_[i] = pkt.left_eye_pos[i];
                        last_right_eye_pos_[i] = pkt.right_eye_pos[i];
                    }
                    for (int i = 0; i < 4; ++i) {
                        last_left_eye_rot_[i] = pkt.left_eye_rot[i];
                        last_right_eye_rot_[i] = pkt.right_eye_rot[i];
                    }
                    build_eye_mat(pkt.left_eye_pos, pkt.left_eye_rot, new_eye_l);
                    build_eye_mat(pkt.right_eye_pos, pkt.right_eye_rot, new_eye_r);
                    eye_to_head_changed = true;
                }
            }
        }
        {
            pico_dp::DpEyeMetadata ml{};
            pico_dp::DpEyeMetadata mr{};
            for (int i = 0; i < 4; ++i) {
                ml.fov[i] = pkt.left_fov[i];
                mr.fov[i] = pkt.right_fov[i];
                if (valid_hmd_quat) {
                    ml.orientation[i] = pkt.hmd_rot[i];
                    mr.orientation[i] = pkt.hmd_rot[i];
                }
            }
            if (valid_hmd_quat) {
                for (int i = 0; i < 3; ++i) {
                    ml.position[i] = pkt.hmd_pos[i];
                    mr.position[i] = pkt.hmd_pos[i];
                }
            }
            ml.gaze[0] = pkt.left_gaze[0];
            ml.gaze[1] = pkt.left_gaze[1];
            mr.gaze[0] = pkt.right_gaze[0];
            mr.gaze[1] = pkt.right_gaze[1];
            direct_vk_.SetDpState(pkt.dp_mode, pkt.dp_rotation, ml, mr);
            direct_vk_.SetDpRelinkSeq(pkt.dp_relink_seq);
            direct_vk_.SetStreamState(
                pkt.enc_codec,
                pkt.enc_bitrate_kbps,
                static_cast<uint32_t>(std::lround(new_fps)),
                pkt.enc_force_idr_seq,
                pkt.hmd_rot,
                pkt.hmd_pos,
                pkt.hmd_ang_vel,
                pkt.timestamp_ns);
        }
        if (ipd_changed) {
            vr::VRProperties()->SetFloatProperty(prop_container_, vr::Prop_UserIpdMeters_Float, new_ipd);
        }
        if (eye_to_head_changed) {
            vr::VRServerDriverHost()->SetDisplayEyeToHead(object_id_, new_eye_l, new_eye_r);
            if (auto* log = vr::VRDriverLog()) {
                char msg[256];
                std::snprintf(
                    msg, sizeof(msg),
                    "[pico_linux] SetDisplayEyeToHead: L_pos=[%.4f,%.4f,%.4f] L_rot=[%.4f,%.4f,%.4f,%.4f] R_pos=[%.4f,%.4f,%.4f] R_rot=[%.4f,%.4f,%.4f,%.4f]\n",
                    pkt.left_eye_pos[0], pkt.left_eye_pos[1], pkt.left_eye_pos[2],
                    pkt.left_eye_rot[0], pkt.left_eye_rot[1], pkt.left_eye_rot[2], pkt.left_eye_rot[3],
                    pkt.right_eye_pos[0], pkt.right_eye_pos[1], pkt.right_eye_pos[2],
                    pkt.right_eye_rot[0], pkt.right_eye_rot[1], pkt.right_eye_rot[2], pkt.right_eye_rot[3]);
                log->Log(msg);
            }
        }
        const bool now_streaming = (pkt.enc_codec != 0 || pkt.dp_mode != 0);
        const bool streaming_started = now_streaming && !streaming_active_;
        streaming_active_ = now_streaming;
        if (fps_changed || dp_mode_changed || streaming_started) {
            direct_vk_.SetRefreshRate(new_fps);
            vr::VRProperties()->SetFloatProperty(prop_container_, vr::Prop_DisplayFrequency_Float, new_fps);
            const float v2p =
                (pkt.dp_mode > 0) ? static_cast<float>(direct_vk_.CurrentLeadUs()) * 1e-6f
                                  : ((new_fps > 0.0f) ? (1.0f / new_fps) : (1.0f / 90.0f));
            vr::VRProperties()->SetFloatProperty(prop_container_, vr::Prop_SecondsFromVsyncToPhotons_Float, v2p);
            last_v2p_lead_us_ = (pkt.dp_mode > 0) ? direct_vk_.CurrentLeadUs() : -1;
        } else if (pkt.dp_mode > 0) {
            // Keep SteamVR's vsync->photons in step with the adaptive running-start lead.
            const int64_t lead = direct_vk_.CurrentLeadUs();
            if (last_v2p_lead_us_ < 0 || std::llabs(lead - last_v2p_lead_us_) >= 500) {
                vr::VRProperties()->SetFloatProperty(prop_container_, vr::Prop_SecondsFromVsyncToPhotons_Float,
                                                     static_cast<float>(lead) * 1e-6f);
                last_v2p_lead_us_ = lead;
            }
        }
        if (fov_changed) {
            vr::HmdRect2_t rect_l{};
            rect_l.vTopLeft.v[0] = std::tan(new_left_fov[0]);
            rect_l.vTopLeft.v[1] = std::tan(-new_left_fov[2]);
            rect_l.vBottomRight.v[0] = std::tan(new_left_fov[1]);
            rect_l.vBottomRight.v[1] = std::tan(-new_left_fov[3]);
            vr::HmdRect2_t rect_r{};
            rect_r.vTopLeft.v[0] = std::tan(new_right_fov[0]);
            rect_r.vTopLeft.v[1] = std::tan(-new_right_fov[2]);
            rect_r.vBottomRight.v[0] = std::tan(new_right_fov[1]);
            rect_r.vBottomRight.v[1] = std::tan(-new_right_fov[3]);
            vr::VRServerDriverHost()->SetDisplayProjectionRaw(object_id_, rect_l, rect_r);
            vr::VREvent_Data_t ev{};
            vr::VRServerDriverHost()->VendorSpecificEvent(
                object_id_, vr::VREvent_LensDistortionChanged, ev, 0.0);
            if (auto* log = vr::VRDriverLog()) {
                char msg[256];
                std::snprintf(
                    msg, sizeof(msg),
                    "[pico_linux] FOV updated -> SetDisplayProjectionRaw L=[%.4f,%.4f,%.4f,%.4f] R=[%.4f,%.4f,%.4f,%.4f]\n",
                    new_left_fov[0], new_left_fov[1], new_left_fov[2], new_left_fov[3],
                    new_right_fov[0], new_right_fov[1], new_right_fov[2], new_right_fov[3]);
                log->Log(msg);
            }
        }
        // Only push TrackedDevicePoseUpdated when a genuinely new HMD pose timestamp arrives;
        // asynchronous hand/controller/keepalive bridge packets carry the previous HMD pose and
        // re-submitting a duplicate pose at a later wall-clock time causes stop-go HMD micro-jitter!
        if (!has_hmd_pose_ || (valid_hmd_quat && (pkt.timestamp_ns != last_hmd_ts_ns_ || pkt.timestamp_ns == 0))) {
            has_hmd_pose_ = true;
            last_hmd_ts_ns_ = pkt.timestamp_ns;
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, p, sizeof(vr::DriverPose_t));
        }
    }

    // IVRDisplayComponent
    void GetWindowBounds(int32_t* pnX, int32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) override {
        std::lock_guard<std::mutex> lk(mu_);
        *pnX = 0;
        *pnY = 0;
        *pnWidth = eye_w_ * 2;
        *pnHeight = eye_h_;
    }

    bool IsDisplayOnDesktop() override { return false; }
    bool IsDisplayRealDisplay() override { return false; }

    void GetRecommendedRenderTargetSize(uint32_t* pnWidth, uint32_t* pnHeight) override {
        std::lock_guard<std::mutex> lk(mu_);
        *pnWidth = eye_w_;
        *pnHeight = eye_h_;
    }

    void GetEyeOutputViewport(vr::EVREye eEye, uint32_t* pnX, uint32_t* pnY,
                              uint32_t* pnWidth, uint32_t* pnHeight) override {
        std::lock_guard<std::mutex> lk(mu_);
        *pnY = 0;
        *pnWidth = eye_w_;
        *pnHeight = eye_h_;
        *pnX = (eEye == vr::Eye_Left) ? 0 : eye_w_;
    }

    void GetProjectionRaw(vr::EVREye eEye, float* pfLeft, float* pfRight, float* pfTop, float* pfBottom) override {
        std::lock_guard<std::mutex> lk(mu_);
        const float* f = (eEye == vr::Eye_Left) ? left_fov_ : right_fov_;
        auto to_tan = [](float v) { return std::tan(v); };
        *pfLeft = to_tan(f[0]);
        *pfRight = to_tan(f[1]);
        *pfTop = to_tan(-f[2]);
        *pfBottom = to_tan(-f[3]);
    }

    vr::DistortionCoordinates_t ComputeDistortion(vr::EVREye, float fU, float fV) override {
        vr::DistortionCoordinates_t c{};
        c.rfRed[0] = fU;   c.rfRed[1] = fV;
        c.rfGreen[0] = fU; c.rfGreen[1] = fV;
        c.rfBlue[0] = fU;  c.rfBlue[1] = fV;
        return c;
    }

    bool ComputeInverseDistortion(vr::HmdVector2_t* pResult, vr::EVREye, uint32_t, float fU, float fV) override {
        if (pResult) {
            pResult->v[0] = fU;
            pResult->v[1] = fV;
        }
        return true;
    }

    // IVRDriverDirectModeComponent_009 (New SteamVR Linux Direct-Mode Capture API)
    void CreateSwapTextureSet(uint32_t unPid, const SwapTextureSetDesc_t* pSwapTextureSetDesc,
                              SwapTextureSet_t* pOutSwapTextureSet) override {
        direct_vk_.CreateSwapTextureSet(unPid, pSwapTextureSetDesc, pOutSwapTextureSet);
    }

    void DestroySwapTextureSet(vr::SharedTextureHandle_t sharedTextureHandle) override {
        direct_vk_.DestroySwapTextureSet(sharedTextureHandle);
    }

    void DestroyAllSwapTextureSets(uint32_t unPid) override {
        direct_vk_.DestroyAllSwapTextureSets(unPid);
    }

    void GetNextSwapTextureSetIndex(vr::SharedTextureHandle_t sharedTextureHandles[2],
                                    uint32_t (*pIndices)[2]) override {
        direct_vk_.GetNextSwapTextureSetIndex(sharedTextureHandles, pIndices);
    }

    void SubmitLayer(const SubmitLayerPerEye_t (&perEye)[2]) override {
        direct_vk_.SubmitLayer(perEye);
    }

    void Present(vr::SharedTextureHandle_t syncTexture) override {
        if (present_log_count_ < 5 || (syncTexture != 0 && !logged_nonzero_sync_)) {
            if (syncTexture != 0) logged_nonzero_sync_ = true;
            ++present_log_count_;
            if (auto* log = vr::VRDriverLog()) {
                char msg[128];
                std::snprintf(msg, sizeof(msg),
                              "[pico_linux] Present #%u: syncTexture=0x%llx\n",
                              present_log_count_,
                              static_cast<unsigned long long>(syncTexture));
                log->Log(msg);
            }
        }
        direct_vk_.Present();
    }

    void PostPresent(const Throttling_t* pThrottling) override {
        uint32_t throttle_frames = 0;
        if (pThrottling != nullptr) {
            throttle_frames = pThrottling->nFramesToThrottle;
            if (pThrottling->nFramesToThrottle != last_throttle_frames_ ||
                pThrottling->nAdditionalFramesToPredict != last_predict_frames_) {
                last_throttle_frames_ = pThrottling->nFramesToThrottle;
                last_predict_frames_ = pThrottling->nAdditionalFramesToPredict;
                if (auto* log = vr::VRDriverLog()) {
                    char msg[160];
                    std::snprintf(
                        msg, sizeof(msg),
                        "[pico_linux] Throttling: framesToThrottle=%u additionalFramesToPredict=%u\n",
                        last_throttle_frames_, last_predict_frames_);
                    log->Log(msg);
                }
            }
        }
        direct_vk_.PostPresent(throttle_frames);
    }

    void GetFrameTiming(vr::DriverDirectMode_FrameTiming* pFrameTiming) override {
        if (!pFrameTiming || pFrameTiming->m_nSize < sizeof(vr::DriverDirectMode_FrameTiming)) {
            return;
        }
        // ALVR Linux pattern: consume skipped ticks without reporting dropped frames (which
        // would push vrcompositor into a half-rate interleaved reprojection spiral).
        (void)direct_vk_.TakeSkippedVsyncs();
        pFrameTiming->m_nNumFramePresents = 1;
        pFrameTiming->m_nNumMisPresented = 0;
        pFrameTiming->m_nNumDroppedFrames = 0;
        pFrameTiming->m_nReprojectionFlags = 0;
    }

private:
    uint32_t object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    vr::PropertyContainerHandle_t prop_container_ = vr::k_ulInvalidPropertyContainer;
    uint32_t eye_w_;
    uint32_t eye_h_;
    float fps_;
    uint32_t last_dp_mode_ = 0;
    float last_ipd_ = 0.064f;
    float last_battery_ = -1.0f;  // < 0: no battery reported to SteamVR
    vr::VRInputComponentHandle_t eye_tracking_ = vr::k_ulInvalidInputComponentHandle;
    AudioNodes audio_nodes_;
    std::chrono::steady_clock::time_point next_audio_check_{};
    bool has_eye_to_head_ = false;
    float last_left_eye_pos_[3] = {-0.032f, 0.0f, 0.0f};
    float last_left_eye_rot_[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    float last_right_eye_pos_[3] = {0.032f, 0.0f, 0.0f};
    float last_right_eye_rot_[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    // Default to PICO Space Pro (swan) asymmetric optical FOV so even frame 1 has
    // exact stereo convergence; updated dynamically via VREvent_LensDistortionChanged.
    float left_fov_[4] = {-0.9162734f, 0.7417405f, 0.7523713f, -0.7523713f};
    float right_fov_[4] = {-0.7417405f, 0.9162734f, 0.7523713f, -0.7523713f};
    std::mutex mu_;
    vr::DriverPose_t pose_{};
    bool direct_mode_enabled_ = false;
    bool has_hmd_pose_ = false;
    bool streaming_active_ = false;
    int64_t last_hmd_ts_ns_ = 0;
    uint32_t present_log_count_ = 0;
    bool logged_nonzero_sync_ = false;
    uint32_t last_throttle_frames_ = 0;
    uint32_t last_predict_frames_ = 0;
    LinuxDirectModeVulkan direct_vk_;
    int64_t last_v2p_lead_us_ = -1;
};

struct Vec3 {
    float x, y, z;
};

struct Quat {
    float w, x, y, z;
};

struct WorldTransform {
    Vec3 pos;
    Quat rot;
};

inline Quat QNorm(Quat q) {
    float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!std::isfinite(n2) || n2 < 1e-8f) return {1.0f, 0.0f, 0.0f, 0.0f};
    float inv = 1.0f / std::sqrt(n2);
    return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

inline Quat QConj(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }

inline Quat QMul(Quat a, Quat b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

inline Vec3 QRot(Quat q, Vec3 v) {
    Quat vq{0.0f, v.x, v.y, v.z};
    Quat r = QMul(QMul(q, vq), QConj(q));
    return {r.x, r.y, r.z};
}

inline Quat QuatFromXyzw(const float r[4]) {
    if (!r) return {1.0f, 0.0f, 0.0f, 0.0f};
    return QNorm({r[3], r[0], r[1], r[2]});
}

inline Quat QSlerp(Quat a, Quat b, float t) {
    float dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (dot < 0.0f) {
        b = {-b.w, -b.x, -b.y, -b.z};
        dot = -dot;
    }
    if (dot > 0.9995f) {
        return QNorm({
            a.w + t * (b.w - a.w),
            a.x + t * (b.x - a.x),
            a.y + t * (b.y - a.y),
            a.z + t * (b.z - a.z),
        });
    }
    float theta = std::acos(std::clamp(dot, -1.0f, 1.0f));
    float sin_t = std::sin(theta);
    float w0 = std::sin((1.0f - t) * theta) / sin_t;
    float w1 = std::sin(t * theta) / sin_t;
    return QNorm({
        w0 * a.w + w1 * b.w,
        w0 * a.x + w1 * b.x,
        w0 * a.y + w1 * b.y,
        w0 * a.z + w1 * b.z,
    });
}

inline vr::HmdMatrix34_t PoseToHmdMatrix34(const Vec3& p, const Quat& q_in) {
    Quat q = QNorm(q_in);
    float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    vr::HmdMatrix34_t m{};
    m.m[0][0] = 1.0f - 2.0f * (yy + zz);
    m.m[0][1] = 2.0f * (xy - wz);
    m.m[0][2] = 2.0f * (xz + wy);
    m.m[0][3] = p.x;
    m.m[1][0] = 2.0f * (xy + wz);
    m.m[1][1] = 1.0f - 2.0f * (xx + zz);
    m.m[1][2] = 2.0f * (yz - wx);
    m.m[1][3] = p.y;
    m.m[2][0] = 2.0f * (xz - wy);
    m.m[2][1] = 2.0f * (yz + wx);
    m.m[2][2] = 1.0f - 2.0f * (xx + yy);
    m.m[2][3] = p.z;
    return m;
}

// Hand gesture switches, set from the GUI/CLI through `hand-gestures.txt` (key=0|1 lines) and
// re-read within a second of a change, so they apply without restarting SteamVR.
struct HandGestureConfig {
    bool smoothing = true;        // whole-hand One Euro smoothing of the wrist and the ray
    bool dashboard = true;        // left palm up + index pinch held 1 s -> SteamVR Dashboard
    bool click_stabilize = true;  // hold the ray where it was while a pinch click closes
    bool fist_grip = true;        // four-finger fist -> grip
};

uint64_t SteadyMs() {
    return uint64_t(std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count());
}

HandGestureConfig CurrentHandGestureConfig() {
    static std::mutex mu;
    static HandGestureConfig cfg;
    static uint64_t last_check = 0;
    static struct timespec last_mtime {};
    static bool announced = false;
    std::lock_guard<std::mutex> lk(mu);
    const uint64_t now = SteadyMs();
    if (announced && now - last_check < 1000) return cfg;
    last_check = now;
    const std::string path = GetDataDir() + "/hand-gestures.txt";
    struct stat st {};
    if (::stat(path.c_str(), &st) != 0) {
        if (!announced) {
            announced = true;
            vr::VRDriverLog()->Log("[pico_hand] no hand-gestures.txt; all hand gestures and smoothing on\n");
        }
        return cfg;
    }
    if (announced && st.st_mtim.tv_sec == last_mtime.tv_sec && st.st_mtim.tv_nsec == last_mtime.tv_nsec) return cfg;
    last_mtime = st.st_mtim;
    HandGestureConfig next;
    if (FILE* f = std::fopen(path.c_str(), "r")) {
        char line[128]{};
        while (std::fgets(line, sizeof(line), f)) {
            int v = 0;
            if (std::sscanf(line, "smoothing=%d", &v) == 1) next.smoothing = v != 0;
            else if (std::sscanf(line, "dashboard=%d", &v) == 1) next.dashboard = v != 0;
            else if (std::sscanf(line, "click_stabilize=%d", &v) == 1) next.click_stabilize = v != 0;
            else if (std::sscanf(line, "fist_grip=%d", &v) == 1) next.fist_grip = v != 0;
        }
        std::fclose(f);
    }
    cfg = next;
    announced = true;
    char msg[200];
    std::snprintf(msg, sizeof(msg),
                  "[pico_hand] gestures: smoothing=%d dashboard=%d click_stabilize=%d fist_grip=%d\n",
                  cfg.smoothing, cfg.dashboard, cfg.click_stabilize, cfg.fist_grip);
    vr::VRDriverLog()->Log(msg);
    return cfg;
}

// Convert OpenXR XR_EXT_hand_tracking 26 world-space joints into SteamVR's 31-bone parent-relative
// skeleton (`vr::VRBoneTransform_t`), verified directly against Valve's `vr_glove_*_model_slim.glb`:
// - Left wrist:  X=+Y_xr, Y=+X_xr, Z=-Z_xr   -> q_wrist_L = {0, +s, +s, 0}
// - Left bone:   X=-Z_xr, Y=-Y_xr, Z=-X_xr   -> q_bone_L  = {0, +s,  0, -s}
// - Right wrist: X=-Y_xr, Y=-X_xr, Z=-Z_xr   -> q_wrist_R = {0, +s, -s, 0}
// - Right bone:  X=+Z_xr, Y=+Y_xr, Z=-X_xr   -> q_bone_R  = {+s, 0, -s, 0}
void BuildOpenVrSkeleton(bool is_left, const float dev_pos[3], const float dev_rot[4],
                         const BridgeHandData& hand, vr::VRBoneTransform_t out[kOpenVrBoneCount]) {
    constexpr float kInvSqrt2 = 0.7071067811865475f;
    const Quat q_wrist_basis = is_left ? Quat{0.0f, kInvSqrt2, kInvSqrt2, 0.0f}
                                       : Quat{0.0f, kInvSqrt2, -kInvSqrt2, 0.0f};
    const Quat q_bone_basis = is_left ? Quat{0.0f, kInvSqrt2, 0.0f, -kInvSqrt2}
                                      : Quat{kInvSqrt2, 0.0f, -kInvSqrt2, 0.0f};

    static constexpr int kParent[kOpenVrBoneCount] = {
        -1, // 0: Root
        0,  // 1: Wrist
        1, 2, 3, 4,         // 2..5:   Thumb 0..3
        1, 6, 7, 8, 9,      // 6..10:  Index 0..4
        1, 11, 12, 13, 14,  // 11..15: Middle 0..4
        1, 16, 17, 18, 19,  // 16..20: Ring 0..4
        1, 21, 22, 23, 24,  // 21..25: Pinky 0..4
        0, 0, 0, 0, 0,      // 26..30: Aux Thumb..Pinky (children of Root)
    };
    static constexpr int kAuxSrc[5] = {5, 10, 15, 20, 25};

    WorldTransform world[kOpenVrBoneCount]{};
    world[0].pos = {dev_pos[0], dev_pos[1], dev_pos[2]};
    world[0].rot = QuatFromXyzw(dev_rot);

    // Joints 1..25 map 1:1 between OpenXR XrHandJointEXT and OpenVR HandSkeletonBone!
    for (size_t b = 1; b <= 25; ++b) {
        const bool valid = ((hand.joint_valid_mask & (1u << b)) != 0);
        if (valid) {
            const float* jp = hand.joint_pos[b];
            world[b].pos = {
                std::isfinite(jp[0]) ? jp[0] : world[kParent[b]].pos.x,
                std::isfinite(jp[1]) ? jp[1] : world[kParent[b]].pos.y,
                std::isfinite(jp[2]) ? jp[2] : world[kParent[b]].pos.z,
            };
            Quat xr_q = QuatFromXyzw(hand.joint_rot[b]);
            world[b].rot = QNorm(QMul(xr_q, (b == 1) ? q_wrist_basis : q_bone_basis));
        } else {
            world[b] = world[kParent[b]];
        }
    }
    for (size_t a = 0; a < 5; ++a) {
        world[26 + a] = world[kAuxSrc[a]];
    }

    // Root bone (0) is identity in device space
    out[0].position = {{0.0f, 0.0f, 0.0f, 1.0f}};
    out[0].orientation = {1.0f, 0.0f, 0.0f, 0.0f};

    // Bones 1..30 are expressed in their immediate parent's local frame
    for (size_t b = 1; b < kOpenVrBoneCount; ++b) {
        const WorldTransform& par = world[kParent[b]];
        const WorldTransform& cur = world[b];
        Quat inv_p = QConj(par.rot);
        Vec3 diff{cur.pos.x - par.pos.x, cur.pos.y - par.pos.y, cur.pos.z - par.pos.z};
        Vec3 lpos = QRot(inv_p, diff);
        Quat lrot = QNorm(QMul(inv_p, cur.rot));
        out[b].position = {{lpos.x, lpos.y, lpos.z, 1.0f}};
        out[b].orientation = {lrot.w, lrot.x, lrot.y, lrot.z};
    }
}

// Build a valid 31-bone OpenVR controller hand skeleton driven by trigger, grip, and thumb touch.
// Uses Valve's OpenVR hand-skeleton bone axes (+X distal on left, -X distal on right, +Z curl)
// and the PICO controller wrist transform relative to /pose/raw from official driver_pico.dll.
void BuildControllerOpenVrSkeleton(bool is_left, float trig, float grip, bool thumb_touch,
                                   vr::VRBoneTransform_t out[kOpenVrBoneCount]) {
    auto rot_z = [](float rad) -> Quat {
        float h = rad * 0.5f;
        return {std::cos(h), 0.0f, 0.0f, std::sin(h)};
    };
    auto set_bone = [&](size_t idx, float px, float py, float pz, Quat q) {
        q = QNorm(q);
        out[idx].position = {{px, py, pz, 1.0f}};
        out[idx].orientation = {q.w, q.x, q.y, q.z};
    };

    const float dir = is_left ? 1.0f : -1.0f;
    const float idx_curl = 0.08f + 0.85f * std::clamp(trig, 0.0f, 1.0f);
    const float grp_curl = 0.08f + 0.90f * std::clamp(grip, 0.0f, 1.0f);
    const float thm_curl = thumb_touch ? 0.55f : 0.10f;

    // 0: Root (identity in /pose/raw controller space)
    set_bone(0, 0.0f, 0.0f, 0.0f, {1.0f, 0.0f, 0.0f, 0.0f});

    // 1: Wrist (PICO controller grip wrist pose relative to /pose/raw)
    if (is_left) {
        set_bone(1, -0.034038f, 0.036503f, 0.164722f,
                 {-0.055147f, -0.078608f, -0.920279f, 0.379296f});
    } else {
        set_bone(1, 0.034038f, 0.036503f, 0.164722f,
                 {-0.055147f, -0.078608f, 0.920279f, -0.379296f});
    }

    // 2..5: Thumb (base, proximal, distal, tip)
    const Quat thumb_meta_q = is_left ? Quat{0.27639f, 0.54119f, 0.18203f, 0.77304f}
                                      : Quat{0.54119f, -0.27639f, 0.77304f, -0.18203f};
    set_bone(2, -0.018f * dir, 0.029f, 0.025f, thumb_meta_q);
    set_bone(3, 0.040f * dir, 0.0f, 0.0f, rot_z(0.15f + thm_curl * 0.50f));
    set_bone(4, 0.033f * dir, 0.0f, 0.0f, rot_z(0.10f + thm_curl * 0.65f));
    set_bone(5, 0.030f * dir, 0.0f, 0.0f, {1.0f, 0.0f, 0.0f, 0.0f});

    // 6..25: Index, Middle, Ring, Pinky (metacarpal + 3 phalanges + tip)
    struct FingerSpec {
        size_t base;
        float mx, my, mz;
        Quat meta_l;
        Quat meta_r;
        float l0, l1, l2, l3;
        float curl;
    };
    const FingerSpec fingers[4] = {
        {6, -0.002f, 0.021f, 0.015f,
         {0.55075f, 0.53106f, -0.35143f, 0.53958f},
         {0.53106f, -0.55075f, 0.53958f, 0.35143f},
         0.074f, 0.043f, 0.028f, 0.023f, idx_curl},
        {11, 0.002f, 0.007f, 0.016f,
         {0.53342f, 0.56175f, -0.41974f, 0.47299f},
         {0.56175f, -0.53342f, 0.47299f, 0.41974f},
         0.071f, 0.043f, 0.033f, 0.026f, grp_curl},
        {16, 0.001f, -0.007f, 0.016f,
         {0.51669f, 0.55014f, -0.49555f, 0.42989f},
         {0.55014f, -0.51669f, 0.42989f, 0.49555f},
         0.066f, 0.040f, 0.028f, 0.022f, grp_curl},
        {21, -0.002f, -0.019f, 0.015f,
         {-0.48576f, -0.51533f, 0.61502f, -0.34675f},
         {0.51533f, -0.48576f, 0.34675f, 0.61502f},
         0.063f, 0.030f, 0.018f, 0.018f, grp_curl},
    };
    for (const auto& f : fingers) {
        set_bone(f.base, f.mx * dir, f.my, f.mz, is_left ? f.meta_l : f.meta_r);
        set_bone(f.base + 1, f.l0 * dir, 0.0f, 0.0f, rot_z(0.15f + f.curl * 0.90f));
        set_bone(f.base + 2, f.l1 * dir, 0.0f, 0.0f, rot_z(0.12f + f.curl * 1.15f));
        set_bone(f.base + 3, f.l2 * dir, 0.0f, 0.0f, rot_z(0.08f + f.curl * 0.80f));
        set_bone(f.base + 4, f.l3 * dir, 0.0f, 0.0f, {1.0f, 0.0f, 0.0f, 0.0f});
    }

    // 26..30: Aux bones (children of Root, matching fingertip transforms in Root space)
    static constexpr int kParent[26] = {
        -1, 0,
        1, 2, 3, 4,
        1, 6, 7, 8, 9,
        1, 11, 12, 13, 14,
        1, 16, 17, 18, 19,
        1, 21, 22, 23, 24,
    };
    static constexpr size_t kAuxSrc[5] = {5, 10, 15, 20, 25};
    WorldTransform fk[26]{};
    fk[0].pos = {0.0f, 0.0f, 0.0f};
    fk[0].rot = {1.0f, 0.0f, 0.0f, 0.0f};
    for (size_t b = 1; b < 26; ++b) {
        const WorldTransform& par = fk[kParent[b]];
        const Vec3 lp{out[b].position.v[0], out[b].position.v[1], out[b].position.v[2]};
        const Quat lq{out[b].orientation.w, out[b].orientation.x, out[b].orientation.y, out[b].orientation.z};
        const Vec3 rp = QRot(par.rot, lp);
        fk[b].pos = {par.pos.x + rp.x, par.pos.y + rp.y, par.pos.z + rp.z};
        fk[b].rot = QNorm(QMul(par.rot, lq));
    }
    for (size_t a = 0; a < 5; ++a) {
        const WorldTransform& tip = fk[kAuxSrc[a]];
        set_bone(26 + a, tip.pos.x, tip.pos.y, tip.pos.z, tip.rot);
    }
}

class PicoControllerDevice : public vr::ITrackedDeviceServerDriver {
public:
    explicit PicoControllerDevice(bool is_left) : is_left_(is_left) {
        pose_ = MakePose(false, nullptr, nullptr, nullptr, nullptr);
        // Physical controllers MUST start disconnected so SteamVR assigns /user/hand/left|right
        // to PicoHandDevice (priority -1) when using bare-hand tracking without controllers!
        pose_.deviceIsConnected = false;
        pose_.poseIsValid = false;
        pose_.result = vr::TrackingResult_Running_OutOfRange;
    }

    vr::EVRInitError Activate(uint32_t unObjectId) override {
        object_id_ = unObjectId;
        prop_container_ = vr::VRProperties()->TrackedDeviceToPropertyContainer(unObjectId);

        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_ModelNumber_String,
                                              is_left_ ? "PICO Controller Left"
                                                       : "PICO Controller Right");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_ManufacturerName_String, "PICO");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_ControllerType_String, "pico_controller");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_InputProfilePath_String,
                                              "{pico_linux}/input/pico_controller_profile.json");
        // Our own copy of the Steam Link model with the official PICO driver's tip (aim) pose,
        // made by the server from the local SteamVR install; else the Steam Link model itself.
        const char* own_model = is_left_ ? "pico_linux_controller_left" : "pico_linux_controller_right";
        const std::string own_json = GetDataDir() + "/driver/resources/rendermodels/" + own_model + "/" +
                                     own_model + ".json";
        const std::string render_model =
            ::access(own_json.c_str(), R_OK) == 0
                ? std::string("{pico_linux}") + own_model
                : std::string(is_left_ ? "{vrlink}pico_4_ultra_controller_left"
                                       : "{vrlink}pico_4_ultra_controller_right");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_RenderModelName_String,
                                              render_model.c_str());
        vr::VRProperties()->SetInt32Property(prop_container_, vr::Prop_ControllerRoleHint_Int32,
                                             is_left_ ? vr::TrackedControllerRole_LeftHand
                                                      : vr::TrackedControllerRole_RightHand);
        // Physical controllers take priority (0) over optical hand tracking (-1) when active.
        vr::VRProperties()->SetInt32Property(prop_container_, vr::Prop_ControllerHandSelectionPriority_Int32, 0);
        vr::VRProperties()->SetUint64Property(prop_container_, vr::Prop_SupportedButtons_Uint64,
                                              0xFFFFFFFFFFFFFFFFULL);
        // No battery until the headset reports a valid reading (see UpdateBatteryProperty).
        last_battery_ = -1.0f;
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_DeviceProvidesBatteryStatus_Bool, false);

        const char* side_str = is_left_ ? "left" : "right";
        auto set_icon = [&](vr::ETrackedDeviceProperty prop, const char* suffix) {
            char buf[128];
            std::snprintf(buf, sizeof(buf), "{vrlink}/icons/%s_pico4u_%s", side_str, suffix);
            vr::VRProperties()->SetStringProperty(prop_container_, prop, buf);
        };
        set_icon(vr::Prop_NamedIconPathDeviceOff_String, "off.png");
        set_icon(vr::Prop_NamedIconPathDeviceSearching_String, "searching.gif");
        set_icon(vr::Prop_NamedIconPathDeviceSearchingAlert_String, "searching.gif");
        set_icon(vr::Prop_NamedIconPathDeviceReady_String, "ready.png");
        set_icon(vr::Prop_NamedIconPathDeviceReadyAlert_String, "info.png");
        set_icon(vr::Prop_NamedIconPathDeviceNotReady_String, "off.png");
        set_icon(vr::Prop_NamedIconPathDeviceStandby_String, "off.png");
        set_icon(vr::Prop_NamedIconPathDeviceAlertLow_String, "ready_low.png");

        auto* inp = vr::VRDriverInput();
        if (is_left_) {
            inp->CreateBooleanComponent(prop_container_, "/input/x/click", &ax_click_);
            inp->CreateBooleanComponent(prop_container_, "/input/x/touch", &ax_touch_);
            inp->CreateBooleanComponent(prop_container_, "/input/y/click", &by_click_);
            inp->CreateBooleanComponent(prop_container_, "/input/y/touch", &by_touch_);
            inp->CreateBooleanComponent(prop_container_, "/input/system/click", &menu_click_);
            inp->CreateBooleanComponent(prop_container_, "/input/system/touch", &menu_touch_);
        } else {
            inp->CreateBooleanComponent(prop_container_, "/input/a/click", &ax_click_);
            inp->CreateBooleanComponent(prop_container_, "/input/a/touch", &ax_touch_);
            inp->CreateBooleanComponent(prop_container_, "/input/b/click", &by_click_);
            inp->CreateBooleanComponent(prop_container_, "/input/b/touch", &by_touch_);
            inp->CreateBooleanComponent(prop_container_, "/input/system/click", &home_click_);
        }
        inp->CreateBooleanComponent(prop_container_, "/input/trigger/click", &trig_click_);
        inp->CreateBooleanComponent(prop_container_, "/input/trigger/touch", &trig_touch_);
        inp->CreateScalarComponent(prop_container_, "/input/trigger/value", &trig_val_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        inp->CreateBooleanComponent(prop_container_, "/input/grip/click", &grip_click_);
        inp->CreateBooleanComponent(prop_container_, "/input/grip/touch", &grip_touch_);
        inp->CreateScalarComponent(prop_container_, "/input/grip/value", &grip_val_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        inp->CreateBooleanComponent(prop_container_, "/input/joystick/click", &joy_click_);
        inp->CreateBooleanComponent(prop_container_, "/input/joystick/touch", &joy_touch_);
        inp->CreateScalarComponent(prop_container_, "/input/joystick/x", &joy_x_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);
        inp->CreateScalarComponent(prop_container_, "/input/joystick/y", &joy_y_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);
        inp->CreateBooleanComponent(prop_container_, "/input/thumbrest/touch", &thumbrest_touch_);
        inp->CreateHapticComponent(prop_container_, "/output/haptic", &haptic_);
        inp->CreateSkeletonComponent(
            prop_container_,
            is_left_ ? "/input/skeleton/left" : "/input/skeleton/right",
            is_left_ ? "/skeleton/hand/left" : "/skeleton/hand/right",
            "/pose/raw",
            vr::VRSkeletalTracking_Estimated,
            nullptr,
            0,
            &skeleton_);
        // Immediately notify SteamVR that physical controllers start disconnected until active.
        vr::VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, pose_, sizeof(vr::DriverPose_t));
        return vr::VRInitError_None;
    }

    void Deactivate() override {
        skeleton_ = vr::k_ulInvalidInputComponentHandle;
        object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    }
    void EnterStandby() override {}
    void* GetComponent(const char*) override { return nullptr; }
    void DebugRequest(const char*, char* buf, uint32_t sz) override {
        if (sz > 0) buf[0] = 0;
    }

    vr::DriverPose_t GetPose() override {
        std::lock_guard<std::mutex> lk(mu_);
        return pose_;
    }

    vr::VRInputComponentHandle_t haptic_handle() const { return haptic_; }

    void UpdateFromBridge(bool ctrl_active, const float pos[3], const float rot[4],
                          const float lin[3], const float ang[3], uint32_t btns,
                          float jx, float jy, float trig, float grip, float battery, const float acc[3]) {
        if (object_id_ == vr::k_unTrackedDeviceIndexInvalid) return;
        UpdateBatteryProperty(prop_container_, battery, last_battery_);

        vr::DriverPose_t p = MakePose(ctrl_active, pos, rot, lin, ang);
        // Like the official driver: the headset's linear acceleration too (angular stays 0).
        if (ctrl_active && acc) {
            for (int i = 0; i < 3; ++i) p.vecAcceleration[i] = std::isfinite(acc[i]) ? acc[i] : 0.0;
        }
        if (!ctrl_active) {
            p.deviceIsConnected = false;
            p.poseIsValid = false;
            p.result = vr::TrackingResult_Running_OutOfRange;
        }
        {
            std::lock_guard<std::mutex> lk(mu_);
            pose_ = p;
        }
        const bool prev_connected = was_connected_;
        // Bridge packets also go out for head poses, buttons and hands, each carrying the last
        // controller pose. SteamVR takes every update as "the pose now" and extrapolates it with
        // the velocity, so re-sending a pose that is a few ms old makes a moving controller jump
        // back and forth. Only a new pose (or a connection change) is submitted, as the official
        // driver does.
        const bool same_pose = ctrl_active && prev_connected &&
                               std::memcmp(pos, last_pos_, sizeof(last_pos_)) == 0 &&
                               std::memcmp(rot, last_rot_, sizeof(last_rot_)) == 0;
        if ((ctrl_active || prev_connected) && !same_pose) {
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, p, sizeof(vr::DriverPose_t));
            was_connected_ = ctrl_active;
            if (ctrl_active) {
                std::memcpy(last_pos_, pos, sizeof(last_pos_));
                std::memcpy(last_rot_, rot, sizeof(last_rot_));
            }
        }

        auto* inp = vr::VRDriverInput();
        if (ctrl_active) {
            inp->UpdateBooleanComponent(ax_click_, (btns & kBtnAXClick) != 0, 0.0);
            inp->UpdateBooleanComponent(ax_touch_, (btns & kBtnAXTouch) != 0, 0.0);
            inp->UpdateBooleanComponent(by_click_, (btns & kBtnBYClick) != 0, 0.0);
            inp->UpdateBooleanComponent(by_touch_, (btns & kBtnBYTouch) != 0, 0.0);
            inp->UpdateBooleanComponent(trig_click_, (btns & kBtnTriggerClick) != 0, 0.0);
            inp->UpdateBooleanComponent(trig_touch_, (btns & kBtnTriggerTouch) != 0, 0.0);
            inp->UpdateScalarComponent(trig_val_, trig, 0.0);
            inp->UpdateBooleanComponent(grip_click_, (btns & kBtnGripClick) != 0, 0.0);
            inp->UpdateBooleanComponent(grip_touch_, grip > 0.1f, 0.0);
            inp->UpdateScalarComponent(grip_val_, grip, 0.0);
            inp->UpdateBooleanComponent(joy_click_, (btns & kBtnRockerClick) != 0, 0.0);
            inp->UpdateBooleanComponent(joy_touch_, (btns & kBtnRockerTouch) != 0, 0.0);
            inp->UpdateScalarComponent(joy_x_, jx, 0.0);
            inp->UpdateScalarComponent(joy_y_, jy, 0.0);
            const bool thumb_t = (btns & (kBtnThumbrestTouch | kBtnRockerTouch | kBtnAXTouch | kBtnBYTouch)) != 0;
            inp->UpdateBooleanComponent(thumbrest_touch_, (btns & kBtnThumbrestTouch) != 0, 0.0);
            if (is_left_) {
                inp->UpdateBooleanComponent(menu_click_, (btns & kBtnMenuClick) != 0, 0.0);
                inp->UpdateBooleanComponent(menu_touch_, (btns & kBtnMenuClick) != 0, 0.0);
            } else {
                inp->UpdateBooleanComponent(home_click_, (btns & kBtnHomeClick) != 0, 0.0);
            }
            if (skeleton_ != vr::k_ulInvalidInputComponentHandle) {
                vr::VRBoneTransform_t bones[kOpenVrBoneCount]{};
                BuildControllerOpenVrSkeleton(is_left_, trig, grip, thumb_t, bones);
                inp->UpdateSkeletonComponent(skeleton_, vr::VRSkeletalMotionRange_WithController,
                                             bones, kOpenVrBoneCount);
                inp->UpdateSkeletonComponent(skeleton_, vr::VRSkeletalMotionRange_WithoutController,
                                             bones, kOpenVrBoneCount);
            }
        } else if (prev_connected) {
            inp->UpdateBooleanComponent(ax_click_, false, 0.0);
            inp->UpdateBooleanComponent(ax_touch_, false, 0.0);
            inp->UpdateBooleanComponent(by_click_, false, 0.0);
            inp->UpdateBooleanComponent(by_touch_, false, 0.0);
            inp->UpdateBooleanComponent(trig_click_, false, 0.0);
            inp->UpdateBooleanComponent(trig_touch_, false, 0.0);
            inp->UpdateScalarComponent(trig_val_, 0.0f, 0.0);
            inp->UpdateBooleanComponent(grip_click_, false, 0.0);
            inp->UpdateBooleanComponent(grip_touch_, false, 0.0);
            inp->UpdateScalarComponent(grip_val_, 0.0f, 0.0);
            inp->UpdateBooleanComponent(joy_click_, false, 0.0);
            inp->UpdateBooleanComponent(joy_touch_, false, 0.0);
            inp->UpdateScalarComponent(joy_x_, 0.0f, 0.0);
            inp->UpdateScalarComponent(joy_y_, 0.0f, 0.0);
            inp->UpdateBooleanComponent(thumbrest_touch_, false, 0.0);
            if (is_left_) {
                inp->UpdateBooleanComponent(menu_click_, false, 0.0);
                inp->UpdateBooleanComponent(menu_touch_, false, 0.0);
            } else {
                inp->UpdateBooleanComponent(home_click_, false, 0.0);
            }
        }
    }

private:
    bool is_left_;
    float last_battery_ = -1.0f;  // < 0: no battery reported to SteamVR
    float last_pos_[3]{};
    float last_rot_[4]{};
    bool was_connected_ = false;
    uint32_t object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    vr::PropertyContainerHandle_t prop_container_ = vr::k_ulInvalidPropertyContainer;
    std::mutex mu_;
    vr::DriverPose_t pose_{};

    vr::VRInputComponentHandle_t ax_click_{}, ax_touch_{}, by_click_{}, by_touch_{};
    vr::VRInputComponentHandle_t trig_click_{}, trig_touch_{}, trig_val_{};
    vr::VRInputComponentHandle_t grip_click_{}, grip_touch_{}, grip_val_{};
    vr::VRInputComponentHandle_t joy_click_{}, joy_touch_{}, joy_x_{}, joy_y_{};
    vr::VRInputComponentHandle_t thumbrest_touch_{};
    vr::VRInputComponentHandle_t menu_click_{}, menu_touch_{}, home_click_{}, haptic_{};
    vr::VRInputComponentHandle_t skeleton_ = vr::k_ulInvalidInputComponentHandle;
};

// Native SteamVR 2.19 Hand Tracking Device (`svl_hand_interaction_augmented`):
// Integrates directly with SteamVR Dashboard native hand tracking, laser pointer (`/pose/tip`),
// pinch/grip/point/system gestures, and full 31-bone OpenVR skeletal input (zero controller
// emulation and zero Xbox gamepad fallback!).
class PicoHandDevice : public vr::ITrackedDeviceServerDriver {
public:
    explicit PicoHandDevice(bool is_left) : is_left_(is_left) {
        pose_ = MakePose(false, nullptr, nullptr, nullptr, nullptr);
        pose_.deviceIsConnected = false;
        pose_.poseIsValid = false;
        pose_.result = vr::TrackingResult_Running_OutOfRange;
    }

    vr::EVRInitError Activate(uint32_t unObjectId) override {
        object_id_ = unObjectId;
        prop_container_ = vr::VRProperties()->TrackedDeviceToPropertyContainer(unObjectId);

        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_ModelNumber_String,
                                              is_left_ ? "PICO Hand Left" : "PICO Hand Right");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_ManufacturerName_String, "PICO");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_ControllerType_String,
                                              "pico_hand");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_InputProfilePath_String,
                                              "{pico_linux}/input/pico_hand_profile.json");
        vr::VRProperties()->SetStringProperty(prop_container_, vr::Prop_RenderModelName_String,
                                              "{vrlink}shuttlecock");
        vr::VRProperties()->SetInt32Property(prop_container_, vr::Prop_ControllerRoleHint_Int32,
                                             is_left_ ? vr::TrackedControllerRole_LeftHand
                                                      : vr::TrackedControllerRole_RightHand);
        vr::VRProperties()->SetInt32Property(prop_container_, vr::Prop_ControllerHandSelectionPriority_Int32, -1);
        // Critical for optical camera-tracked hands: disables aggressive IMU velocity extrapolation!
        vr::VRProperties()->SetBoolProperty(prop_container_, vr::Prop_DeviceHasNoIMU_Bool, true);
        vr::VRProperties()->SetUint64Property(prop_container_, vr::Prop_SupportedButtons_Uint64,
                                              0xFFFFFFFFFFFFFFFFULL);

        const char* side_str = is_left_ ? "left" : "right";
        auto set_icon = [&](vr::ETrackedDeviceProperty prop, const char* suffix) {
            char buf[128];
            std::snprintf(buf, sizeof(buf), "{vrlink}/icons/%s_handtracking_%s", side_str, suffix);
            vr::VRProperties()->SetStringProperty(prop_container_, prop, buf);
        };
        set_icon(vr::Prop_NamedIconPathDeviceOff_String, "off.png");
        set_icon(vr::Prop_NamedIconPathDeviceSearching_String, "searching.gif");
        set_icon(vr::Prop_NamedIconPathDeviceSearchingAlert_String, "searching.gif");
        set_icon(vr::Prop_NamedIconPathDeviceReady_String, "ready.png");
        set_icon(vr::Prop_NamedIconPathDeviceReadyAlert_String, "ready_info.png");
        set_icon(vr::Prop_NamedIconPathDeviceNotReady_String, "off.png");
        set_icon(vr::Prop_NamedIconPathDeviceStandby_String, "off.png");
        set_icon(vr::Prop_NamedIconPathDeviceAlertLow_String, "ready_info.png");

        auto* inp = vr::VRDriverInput();
        inp->CreateScalarComponent(prop_container_, "/input/trigger/value", &trigger_val_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        inp->CreateBooleanComponent(prop_container_, "/input/trigger/click", &trigger_click_);
        inp->CreateBooleanComponent(prop_container_, "/input/trigger/touch", &trigger_touch_);
        auto rc_val = inp->CreateScalarComponent(prop_container_, "/input/index_pinch/value", &index_pinch_,
                                                 vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        auto rc_clk = inp->CreateBooleanComponent(prop_container_, "/input/index_pinch/click", &index_pinch_click_);
        if (auto* log = vr::VRDriverLog()) {
            char msg[160];
            std::snprintf(msg, sizeof(msg),
                          "[pico_linux] PicoHandDevice(%s) Activate: index_pinch val_rc=%d clk_rc=%d\n",
                          is_left_ ? "L" : "R", static_cast<int>(rc_val), static_cast<int>(rc_clk));
            log->Log(msg);
        }
        inp->CreateScalarComponent(prop_container_, "/input/middle_pinch/value", &middle_pinch_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        inp->CreateBooleanComponent(prop_container_, "/input/middle_pinch/click", &middle_pinch_click_);
        inp->CreateScalarComponent(prop_container_, "/input/ring_pinch/value", &ring_pinch_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        inp->CreateBooleanComponent(prop_container_, "/input/ring_pinch/click", &ring_pinch_click_);
        inp->CreateScalarComponent(prop_container_, "/input/pinky_pinch/value", &pinky_pinch_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        inp->CreateBooleanComponent(prop_container_, "/input/pinky_pinch/click", &pinky_pinch_click_);
        inp->CreateScalarComponent(prop_container_, "/input/grip/value", &grip_val_,
                                   vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        inp->CreateBooleanComponent(prop_container_, "/input/grip/click", &grip_click_);
        inp->CreateBooleanComponent(prop_container_, "/input/index_point/touch", &index_point_);
        inp->CreateBooleanComponent(prop_container_, "/input/system/click", &system_click_);
        inp->CreatePoseComponent(prop_container_, "/pose/grip", &pose_grip_);
        inp->CreatePoseComponent(prop_container_, "/pose/handgrip", &pose_handgrip_);
        inp->CreatePoseComponent(prop_container_, "/pose/tip", &pose_tip_);
        inp->CreateHapticComponent(prop_container_, "/output/haptic", &haptic_);
        inp->CreateSkeletonComponent(
            prop_container_,
            is_left_ ? "/input/skeleton/left" : "/input/skeleton/right",
            is_left_ ? "/skeleton/hand/left" : "/skeleton/hand/right",
            "/pose/raw",
            vr::VRSkeletalTracking_Full,
            nullptr,
            0,
            &skeleton_);
        vr::VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, pose_, sizeof(vr::DriverPose_t));
        return vr::VRInitError_None;
    }

    void Deactivate() override {
        skeleton_ = vr::k_ulInvalidInputComponentHandle;
        system_click_ = vr::k_ulInvalidInputComponentHandle;
        pose_grip_ = vr::k_ulInvalidInputComponentHandle;
        pose_handgrip_ = vr::k_ulInvalidInputComponentHandle;
        pose_tip_ = vr::k_ulInvalidInputComponentHandle;
        object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    }
    void EnterStandby() override {}
    void* GetComponent(const char*) override { return nullptr; }
    void DebugRequest(const char*, char* buf, uint32_t sz) override {
        if (sz > 0) buf[0] = 0;
    }

    vr::DriverPose_t GetPose() override {
        std::lock_guard<std::mutex> lk(mu_);
        return pose_;
    }

    void UpdateFromBridge(const BridgeHandData& hand) {
        if (object_id_ == vr::k_unTrackedDeviceIndexInvalid) return;

        // Live hand joints are only reported while the headset's active input device is hands, so
        // they alone decide whether this device is active; the controllers are muted by the bridge
        // loop instead (PICO 4 Ultra keeps their poses valid in hand mode).
        const bool want_active =
            (hand.active != 0) && ((hand.joint_valid_mask & ((1u << 1) | (1u << 0))) != 0);
        if (!want_active) {
            if (was_connected_) {
                vr::DriverPose_t p = MakePose(false, nullptr, nullptr, nullptr, nullptr);
                p.deviceIsConnected = false;
                p.poseIsValid = false;
                p.result = vr::TrackingResult_Running_OutOfRange;
                {
                    std::lock_guard<std::mutex> lk(mu_);
                    pose_ = p;
                }
                vr::VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, p, sizeof(vr::DriverPose_t));
                ReleaseGestures();
                ResetFilters();
                was_connected_ = false;
            }
            return;
        }

        // Hand samples arrive slower than the 180 Hz HMD pose packets that carry them; act only on
        // fresh ones so the filters and gesture timers advance once per measurement.
        if (was_connected_ && std::memcmp(&hand, &last_raw_hand_, sizeof(hand)) == 0) return;
        last_raw_hand_ = hand;
        const HandGestureConfig cfg = CurrentHandGestureConfig();
        if (cfg.smoothing != applied_smoothing_) {
            wrist_filter_.Reset();
            applied_smoothing_ = cfg.smoothing;
        }
        const uint64_t now = SteadyMs();
        auto joint_pose = [&](size_t j) {
            return hg::Pose{{hand.joint_pos[j][0], hand.joint_pos[j][1], hand.joint_pos[j][2]},
                            {hand.joint_rot[j][3], hand.joint_rot[j][0], hand.joint_rot[j][1], hand.joint_rot[j][2]}};
        };

        // Device pose = wrist (joint 1, palm as fallback), smoothed as a whole.
        const size_t root_j = ((hand.joint_valid_mask & (1u << 1)) != 0) ? 1u : 0u;
        hg::Pose raw_wrist = joint_pose(root_j);
        if (!hg::Usable(raw_wrist)) return;
        raw_wrist.rot = hg::Unit(raw_wrist.rot);
        hg::FilteredPose wrist{raw_wrist, {}, {}};
        if (cfg.smoothing) wrist = wrist_filter_.Update(raw_wrist, now);

        // Fingers keep their measured shape and move rigidly with the smoothed wrist.
        const hg::Q to_smoothed = hg::Product(wrist.pose.rot, hg::Conjugate(raw_wrist.rot));
        auto follow_wrist = [&](const hg::Pose& p) {
            return hg::Pose{wrist.pose.pos + hg::Rotate(to_smoothed, p.pos - raw_wrist.pos),
                            hg::Unit(hg::Product(to_smoothed, p.rot))};
        };
        BridgeHandData shaped = hand;
        for (size_t j = 0; j < kHandJointCount; ++j) {
            if ((hand.joint_valid_mask & (1u << j)) == 0) continue;
            hg::Pose jp = joint_pose(j);
            if (!hg::Usable(jp)) continue;
            hg::Pose out = follow_wrist(jp);
            shaped.joint_pos[j][0] = float(out.pos.x);
            shaped.joint_pos[j][1] = float(out.pos.y);
            shaped.joint_pos[j][2] = float(out.pos.z);
            shaped.joint_rot[j][0] = float(out.rot.x);
            shaped.joint_rot[j][1] = float(out.rot.y);
            shaped.joint_rot[j][2] = float(out.rot.z);
            shaped.joint_rot[j][3] = float(out.rot.w);
        }

        // Ray: rigid on the smoothed wrist, like the ray an app such as VRChat derives from the hand
        // pose itself. The headset's aim pose (computed from shoulder and hand, and noisy) only
        // calibrates the ray's offset from the wrist, averaged over ~8 s so it never moves the ray
        // on its own; a stack of extra ray filters only added lag and an acceleration-curve feel.
        bool aim_ok = (hand.aim_valid & 1u) != 0;
        if (aim_ok) {
            hg::Pose aim{{hand.aim_pos[0], hand.aim_pos[1], hand.aim_pos[2]},
                         {hand.aim_rot[3], hand.aim_rot[0], hand.aim_rot[1], hand.aim_rot[2]}};
            aim_ok = hg::Usable(aim) && hg::Length(aim.pos - raw_wrist.pos) < 0.6;
            if (aim_ok) {
                aim.rot = hg::Unit(aim.rot);
                last_aim_raw_ = aim;
                const hg::Q inv = hg::Conjugate(raw_wrist.rot);
                hg::Pose offset{hg::Rotate(inv, aim.pos - raw_wrist.pos), hg::Unit(hg::Product(inv, aim.rot))};
                if (!have_aim_offset_ || !cfg.smoothing) {
                    aim_offset_ = offset;
                } else {
                    const double dt = double(std::min<uint64_t>(now - aim_offset_time_, 100)) / 1000;
                    const double a = 1 - std::exp(-dt / kAimOffsetSeconds);
                    aim_offset_ = {aim_offset_.pos + (offset.pos - aim_offset_.pos) * a,
                                   hg::Slerp(aim_offset_.rot, offset.rot, a)};
                }
                aim_offset_time_ = now;
                have_aim_offset_ = true;
            }
        }
        if (have_aim_offset_) {
            tip_world_ = {wrist.pose.pos + hg::Rotate(wrist.pose.rot, aim_offset_.pos),
                          hg::Unit(hg::Product(wrist.pose.rot, aim_offset_.rot))};
            have_tip_ = true;
        } else if ((hand.joint_valid_mask & 1u) != 0) {
            // Neutral ray from the palm until the first valid aim pose arrives.
            tip_world_ = follow_wrist(joint_pose(0));
            have_tip_ = hg::Usable(tip_world_);
        }
        if (have_tip_) stab_.Record(tip_world_, now);

        // ---- Gestures from the measured (unsmoothed) joints ----
        hg::Joints joints{};
        constexpr uint32_t kFingerJoints = 0x3FFFFFEu;  // joints 1..25
        bool geo_ok = (hand.joint_valid_mask & kFingerJoints) == kFingerJoints;
        for (size_t j = 0; geo_ok && j < kHandJointCount; ++j) {
            joints[j] = {hand.joint_pos[j][0], hand.joint_pos[j][1], hand.joint_pos[j][2]};
            geo_ok = hg::Finite(joints[j]);
        }
        hg::PinchGeometry geo{};
        std::array<double, 4> curls{};
        geo_ok = geo_ok && hg::IndexPinchGeometry(joints, geo) && hg::FingerCurls(joints, curls);

        // Left palm up + index pinch held 1 s -> system button (SteamVR Dashboard).
        bool palm_up = false;
        if (is_left_ && cfg.dashboard) {
            double dot_up = 0, dot_geo = 0;
            const bool geo_dot = geo_ok && hg::PalmUpDot(joints, true, dot_geo);
            bool valid = geo_ok && (hand.joint_valid_mask & 1u) != 0 &&
                         hg::PalmUpDotFromPalmJoint(joint_pose(0).rot, dot_up);
            if (!valid && geo_dot) {
                dot_up = dot_geo;
                valid = true;
            }
            const bool was_up = palm_gate_.up;
            palm_up = palm_gate_.Update(dot_up, valid);
            bool pulse = dash_pinch_.Update(geo, now, valid, palm_up ? kDashboardHoldMs : UINT64_MAX, true,
                                            hg::StrictIndex);
            if (!palm_up) {
                dash_pinch_.pressing = false;
                dash_pinch_.pulseUntil = 0;
                pulse = false;
            }
            if (was_up != palm_up) LogGesture("palm %s (palm_up_dot=%.2f)", palm_up ? "up" : "down", dot_up);
            // While the palm is roughly up, sample what the Dashboard gesture sees.
            if (valid && dot_up > 0.3 && now - last_palm_diag_ >= 300 && palm_diag_count_ < 120) {
                last_palm_diag_ = now;
                ++palm_diag_count_;
                char msg[260];
                std::snprintf(msg, sizeof(msg),
                              "[pico_hand] left palm: up_dot=%.2f geo_dot=%.2f gate=%d index=%.2f other=%.2f "
                              "fist=%d armed=%d holding=%d\n",
                              dot_up, geo_dot ? dot_geo : -9.0, palm_up, geo.indexDistance, geo.otherDistance,
                              geo.fist, dash_pinch_.armed, dash_pinch_.pressing);
                vr::VRDriverLog()->Log(msg);
            }
            SetSystem(pulse);
        } else {
            palm_gate_.Reset();
            dash_pinch_.Reset();
            SetSystem(false);
        }

        // Index pinch -> trigger and index_pinch click. The left hand's pinch is reserved for the
        // Dashboard while its palm faces up.
        float idx_v = 0.0f;
        bool idx_c = false;
        if (geo_ok) {
            if (geo.indexDistance >= hg::clickstab::OnsetDistance) stab_.onsetTime = now;
            // While the palm is up the pinch belongs to the Dashboard; turning the hand back over
            // with the fingers still closed must not click, so the trigger re-arms only after the
            // fingers open.
            if (palm_up) trig_pinch_.Reset();
            trig_pinch_.Update(geo, now, true, 0, false, hg::RelaxedIndex);
            idx_c = trig_pinch_.held && !palm_up;
            // Analog approach below the 0.65 click threshold, so "about to click" bindings
            // (e.g. laser mouse lock) still see the fingers closing.
            const double approach = std::clamp((0.55 - geo.indexDistance) / (0.55 - hg::PressDistance), 0.0, 1.0);
            idx_v = idx_c ? 1.0f : (palm_up ? 0.0f : float(approach * 0.5));
        } else {
            // Joints incomplete: fall back to the headset's own pinch strength.
            trig_pinch_.Reset();
            idx_v = std::clamp(std::max(hand.pinch_index, hand.click_strength), 0.0f, 1.0f);
            idx_c = Latch(idx_latched_, idx_v, 0.65f, 0.45f) && !palm_up;
            if (palm_up) idx_v = 0.0f;
        }
        if (idx_c && !trig_out_) {
            if (cfg.click_stabilize && have_tip_ && stab_.Press(now)) {
                LogGesture("pinch press, ray anchored %llu ms back", (unsigned long long)stab_.lastAnchorAgeMs);
            } else {
                LogGesture("pinch press");
            }
        } else if (!idx_c && trig_out_) {
            stab_.Release(now);
            LogGesture("pinch release");
        }
        trig_out_ = idx_c;

        // Four-finger fist -> grip.
        float grp_v = 0.0f;
        bool grp_c = false;
        if (cfg.fist_grip && geo_ok) {
            grp_c = fist_.Update(curls, now, true);
            grp_v = grp_c ? 1.0f : 0.0f;
            if (grp_c != grip_out_) {
                LogGesture("fist %s (curls %.2f %.2f %.2f %.2f)", grp_c ? "closed" : "open", curls[0], curls[1],
                           curls[2], curls[3]);
            }
        } else {
            fist_.Reset();
            grp_v = std::clamp(std::max(hand.grasp_value, hand.pinch_middle), 0.0f, 1.0f);
            grp_c = Latch(grp_latched_, grp_v, 0.65f, 0.45f);
        }
        grip_out_ = grp_c;

        // ---- Publish ----
        float dev_pos[3] = {float(wrist.pose.pos.x), float(wrist.pose.pos.y), float(wrist.pose.pos.z)};
        float dev_rot[4] = {float(wrist.pose.rot.x), float(wrist.pose.rot.y), float(wrist.pose.rot.z),
                            float(wrist.pose.rot.w)};
        // Linear velocity only: SteamVR's rotation prediction swings the ray (a child of this pose)
        // around the wrist with every bit of angular noise, which reads as a circling ray.
        float lin[3] = {float(wrist.velocity.x), float(wrist.velocity.y), float(wrist.velocity.z)};
        vr::DriverPose_t p = MakePose(true, dev_pos, dev_rot, lin, nullptr);
        {
            std::lock_guard<std::mutex> lk(mu_);
            pose_ = p;
        }
        vr::VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, p, sizeof(vr::DriverPose_t));
        was_connected_ = true;

        auto* inp = vr::VRDriverInput();
        auto to_device = [&](const hg::Pose& world, const hg::Pose& frame) {
            const hg::Q inv = hg::Conjugate(frame.rot);
            hg::V lp = hg::Rotate(inv, world.pos - frame.pos);
            hg::Q lr = hg::Unit(hg::Product(inv, world.rot));
            return PoseToHmdMatrix34(Vec3{float(lp.x), float(lp.y), float(lp.z)},
                                     Quat{float(lr.w), float(lr.x), float(lr.y), float(lr.z)});
        };

        // `/pose/grip` and `/pose/handgrip`: the palm as measured relative to the wrist.
        if ((pose_grip_ != vr::k_ulInvalidInputComponentHandle ||
             pose_handgrip_ != vr::k_ulInvalidInputComponentHandle) &&
            (hand.joint_valid_mask & 1u) != 0) {
            hg::Pose palm = joint_pose(0);
            if (hg::Usable(palm)) {
                vr::HmdMatrix34_t mg = to_device(palm, raw_wrist);
                if (pose_grip_ != vr::k_ulInvalidInputComponentHandle) {
                    inp->UpdatePoseComponent(pose_grip_, &mg, 0.0);
                }
                if (pose_handgrip_ != vr::k_ulInvalidInputComponentHandle) {
                    inp->UpdatePoseComponent(pose_handgrip_, &mg, 0.0);
                }
            }
        }
        // `/pose/tip`: the (anchored while clicking) ray, before the button so a press lands on it.
        if (pose_tip_ != vr::k_ulInvalidInputComponentHandle && have_tip_) {
            const hg::Pose tip_out = stab_.Apply(tip_world_, now);
            vr::HmdMatrix34_t mt = to_device(tip_out, wrist.pose);
            inp->UpdatePoseComponent(pose_tip_, &mt, 0.0);
            NoteRayJitter(aim_ok ? &last_aim_raw_ : nullptr, tip_out, now);
        }

        const float mid_v = std::clamp(hand.pinch_middle, 0.0f, 1.0f);
        const float rng_v = std::clamp(hand.pinch_ring, 0.0f, 1.0f);
        const float pnk_v = std::clamp(hand.pinch_little, 0.0f, 1.0f);
        const bool mid_c = Latch(mid_latched_, mid_v, 0.65f, 0.45f);
        const bool rng_c = Latch(rng_latched_, rng_v, 0.70f, 0.50f);
        const bool pnk_c = Latch(pnk_latched_, pnk_v, 0.70f, 0.50f);

        inp->UpdateScalarComponent(trigger_val_, idx_v, 0.0);
        inp->UpdateBooleanComponent(trigger_click_, idx_c, 0.0);
        // Keep `/input/trigger/touch` active while aiming or pinching so overlays that move a
        // laser cursor on touch keep tracking it.
        inp->UpdateBooleanComponent(trigger_touch_, aim_ok || idx_v >= 0.10f, 0.0);
        inp->UpdateScalarComponent(index_pinch_, idx_v, 0.0);
        inp->UpdateBooleanComponent(index_pinch_click_, idx_c, 0.0);
        inp->UpdateScalarComponent(middle_pinch_, mid_v, 0.0);
        inp->UpdateBooleanComponent(middle_pinch_click_, mid_c, 0.0);
        inp->UpdateScalarComponent(ring_pinch_, rng_v, 0.0);
        inp->UpdateBooleanComponent(ring_pinch_click_, rng_c, 0.0);
        inp->UpdateScalarComponent(pinky_pinch_, pnk_v, 0.0);
        inp->UpdateBooleanComponent(pinky_pinch_click_, pnk_c, 0.0);
        inp->UpdateScalarComponent(grip_val_, grp_v, 0.0);
        inp->UpdateBooleanComponent(grip_click_, grp_c, 0.0);
        inp->UpdateBooleanComponent(index_point_, aim_ok && (idx_v < 0.25f) && (grp_v < 0.25f), 0.0);

        // Full 31-bone OpenVR skeleton, attached to the smoothed wrist.
        if (skeleton_ != vr::k_ulInvalidInputComponentHandle) {
            vr::VRBoneTransform_t bones[kOpenVrBoneCount]{};
            BuildOpenVrSkeleton(is_left_, dev_pos, dev_rot, shaped, bones);
            inp->UpdateSkeletonComponent(skeleton_, vr::VRSkeletalMotionRange_WithoutController,
                                         bones, kOpenVrBoneCount);
            inp->UpdateSkeletonComponent(skeleton_, vr::VRSkeletalMotionRange_WithController,
                                         bones, kOpenVrBoneCount);
        }
    }

private:
    static constexpr uint64_t kDashboardHoldMs = 1000;
    static constexpr double kAimOffsetSeconds = 8.0;

    static bool Latch(bool& st, float v, float hi, float lo) {
        if (st) {
            if (v < lo) st = false;
        } else if (v >= hi) {
            st = true;
        }
        return st;
    }

    void SetSystem(bool down) {
        if (sys_out_ == down || system_click_ == vr::k_ulInvalidInputComponentHandle) return;
        vr::VRDriverInput()->UpdateBooleanComponent(system_click_, down, 0.0);
        sys_out_ = down;
        if (down) LogGesture("palm-up pinch held: Dashboard");
    }

    // Lift every gesture output when the hand is lost, so nothing stays pressed.
    void ReleaseGestures() {
        SetSystem(false);
        if (trig_out_ || grip_out_) {
            auto* inp = vr::VRDriverInput();
            inp->UpdateScalarComponent(trigger_val_, 0.0f, 0.0);
            inp->UpdateBooleanComponent(trigger_click_, false, 0.0);
            inp->UpdateBooleanComponent(index_pinch_click_, false, 0.0);
            inp->UpdateScalarComponent(index_pinch_, 0.0f, 0.0);
            inp->UpdateScalarComponent(grip_val_, 0.0f, 0.0);
            inp->UpdateBooleanComponent(grip_click_, false, 0.0);
        }
        trig_out_ = grip_out_ = false;
    }

    // The first 200 gesture events per hand go to vrserver.txt (enough to check a session).
    __attribute__((format(printf, 2, 3))) void LogGesture(const char* fmt, ...) {
        if (gesture_log_count_ >= 200) return;
        ++gesture_log_count_;
        auto* log = vr::VRDriverLog();
        if (!log) return;
        char body[200];
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(body, sizeof(body), fmt, ap);
        va_end(ap);
        char msg[240];
        std::snprintf(msg, sizeof(msg), "[pico_hand] %s: %s\n", is_left_ ? "left" : "right", body);
        log->Log(msg);
    }

    // Every 2 s (first 60 times): how far the ray direction moved per second, raw aim pose vs
    // what SteamVR gets. Raw much larger than output = the filter is working.
    void NoteRayJitter(const hg::Pose* raw, const hg::Pose& out, uint64_t now) {
        if (have_prev_ray_) {
            if (raw) raw_ray_deg_ += hg::AngleDegrees(raw->rot, prev_raw_ray_.rot);
            out_ray_deg_ += hg::AngleDegrees(out.rot, prev_out_ray_.rot);
        }
        if (raw) prev_raw_ray_ = *raw;
        prev_out_ray_ = out;
        have_prev_ray_ = true;
        if (!ray_window_start_) ray_window_start_ = now;
        if (now - ray_window_start_ < 2000) return;
        const double secs = double(now - ray_window_start_) / 1000;
        if (ray_diag_count_ < 60) {
            ++ray_diag_count_;
            char msg[200];
            std::snprintf(msg, sizeof(msg), "[pico_hand] %s ray: raw %.1f deg/s, output %.1f deg/s\n",
                          is_left_ ? "left" : "right", raw_ray_deg_ / secs, out_ray_deg_ / secs);
            vr::VRDriverLog()->Log(msg);
        }
        ray_window_start_ = now;
        raw_ray_deg_ = out_ray_deg_ = 0;
    }

    void ResetFilters() {
        wrist_filter_.Reset();
        stab_.Reset();
        trig_pinch_.Reset();
        dash_pinch_.Reset();
        palm_gate_.Reset();
        fist_.Reset();
        have_tip_ = false;
        have_aim_offset_ = false;
        have_prev_ray_ = false;
        ray_window_start_ = 0;
        raw_ray_deg_ = out_ray_deg_ = 0;
        last_raw_hand_ = {};
        idx_latched_ = mid_latched_ = rng_latched_ = pnk_latched_ = grp_latched_ = false;
    }

    bool is_left_;
    bool was_connected_ = false;
    uint32_t gesture_log_count_ = 0;
    uint32_t palm_diag_count_ = 0;
    uint64_t last_palm_diag_ = 0;
    bool idx_latched_ = false;
    bool mid_latched_ = false;
    bool rng_latched_ = false;
    bool pnk_latched_ = false;
    bool grp_latched_ = false;
    bool sys_out_ = false, trig_out_ = false, grip_out_ = false;
    bool applied_smoothing_ = true;
    BridgeHandData last_raw_hand_{};
    uint32_t object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    vr::PropertyContainerHandle_t prop_container_ = vr::k_ulInvalidPropertyContainer;
    std::mutex mu_;
    vr::DriverPose_t pose_{};

    hg::PoseFilter wrist_filter_{};
    hg::ClickStabilizer stab_{};
    hg::IndexPinch trig_pinch_{}, dash_pinch_{};
    hg::PalmUpGate palm_gate_{};
    hg::FourFingerGrip fist_{};
    hg::Pose tip_world_{};
    hg::Pose aim_offset_{};
    uint64_t aim_offset_time_ = 0;
    bool have_aim_offset_ = false;
    hg::Pose last_aim_raw_{}, prev_raw_ray_{}, prev_out_ray_{};
    bool have_prev_ray_ = false;
    uint64_t ray_window_start_ = 0;
    double raw_ray_deg_ = 0, out_ray_deg_ = 0;
    uint32_t ray_diag_count_ = 0;
    bool have_tip_ = false;

    vr::VRInputComponentHandle_t trigger_val_{}, trigger_click_{}, trigger_touch_{};
    vr::VRInputComponentHandle_t index_pinch_{}, middle_pinch_{}, ring_pinch_{}, pinky_pinch_{};
    vr::VRInputComponentHandle_t index_pinch_click_{}, middle_pinch_click_{}, ring_pinch_click_{}, pinky_pinch_click_{};
    vr::VRInputComponentHandle_t grip_val_{}, grip_click_{}, index_point_{}, haptic_{};
    vr::VRInputComponentHandle_t system_click_ = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t pose_grip_ = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t pose_handgrip_ = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t pose_tip_ = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t skeleton_ = vr::k_ulInvalidInputComponentHandle;
};

class PicoServerDriverProvider : public vr::IServerTrackedDeviceProvider {
public:
    vr::EVRInitError Init(vr::IVRDriverContext* pDriverContext) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

        uint32_t eye_w = 2592;
        uint32_t eye_h = 2592;
        float fps = 90.0f;
        uint32_t dp_mode = 0;
        uint32_t dp_rotation = 0;
        LoadDriverDisplayConfig(eye_w, eye_h, fps, dp_mode, dp_rotation);

        hmd_ = new PicoHmdDevice(eye_w, eye_h, fps, dp_mode, dp_rotation);
        left_ctrl_ = new PicoControllerDevice(true);
        right_ctrl_ = new PicoControllerDevice(false);
        left_hand_ = new PicoHandDevice(true);
        right_hand_ = new PicoHandDevice(false);

        vr::VRServerDriverHost()->TrackedDeviceAdded("PICO_HMD_LINUX", vr::TrackedDeviceClass_HMD, hmd_);
        vr::VRServerDriverHost()->TrackedDeviceAdded("PICO_CTRL_L_LINUX", vr::TrackedDeviceClass_Controller, left_ctrl_);
        vr::VRServerDriverHost()->TrackedDeviceAdded("PICO_CTRL_R_LINUX", vr::TrackedDeviceClass_Controller, right_ctrl_);
        // Register PICO_HAND_L/R_LINUX lazily when bare-hand tracking actually activates so
        // physical-controller sessions (e.g. VRChat) do not see 4 oculus_touch devices.

        running_.store(true);
        io_thread_ = std::thread(&PicoServerDriverProvider::BridgeLoop, this);
        return vr::VRInitError_None;
    }

    void Cleanup() override {
        running_.store(false);
        {
            // Only shutdown() here — BridgeLoop() exclusively owns closing the fd to prevent double-close!
            std::lock_guard<std::mutex> lk(sock_mu_);
            if (sock_fd_ >= 0) {
                ::shutdown(sock_fd_, SHUT_RDWR);
            }
        }
        if (io_thread_.joinable()) io_thread_.join();
        delete hmd_; hmd_ = nullptr;
        delete left_ctrl_; left_ctrl_ = nullptr;
        delete right_ctrl_; right_ctrl_ = nullptr;
        delete left_hand_; left_hand_ = nullptr;
        delete right_hand_; right_hand_ = nullptr;
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }

    const char* const* GetInterfaceVersions() override { return vr::k_InterfaceVersions; }

    void RunFrame() override {
        if (want_left_hand_add_.exchange(false, std::memory_order_acq_rel) &&
            !left_hand_added_.load(std::memory_order_acquire) && left_hand_) {
            vr::VRServerDriverHost()->TrackedDeviceAdded("PICO_HAND_L_LINUX", vr::TrackedDeviceClass_Controller, left_hand_);
            left_hand_added_.store(true, std::memory_order_release);
        }
        if (want_right_hand_add_.exchange(false, std::memory_order_acq_rel) &&
            !right_hand_added_.load(std::memory_order_acquire) && right_hand_) {
            vr::VRServerDriverHost()->TrackedDeviceAdded("PICO_HAND_R_LINUX", vr::TrackedDeviceClass_Controller, right_hand_);
            right_hand_added_.store(true, std::memory_order_release);
        }
        SendDpStatus();
        vr::VREvent_t ev{};
        while (vr::VRServerDriverHost()->PollNextEvent(&ev, sizeof(ev))) {
            if (ev.eventType == vr::VREvent_Input_HapticVibration) {
                auto& h = ev.data.hapticVibration;
                uint32_t side = 0;
                if (left_ctrl_ && h.componentHandle == left_ctrl_->haptic_handle()) side = 1;
                else if (right_ctrl_ && h.componentHandle == right_ctrl_->haptic_handle()) side = 2;
                if (side != 0) {
                    // Like the official driver (PicoDriverProvider::RunFrame): pulses shorter than
                    // 40 ms become 40 ms and the frequency is at least 5 Hz. SteamVR UI ticks and
                    // legacy TriggerHapticPulse() are a few ms, which the headset's motors (driven
                    // through xrApplyHapticFeedback) do not render perceptibly.
                    const float duration = h.fDurationSeconds < 0.04f ? 0.04f : h.fDurationSeconds;
                    const float frequency = std::max(h.fFrequency, 5.0f);
                    BridgeHapticPacket pkt{kBridgeMagic, side, h.fAmplitude, duration, frequency};
                    std::lock_guard<std::mutex> lk(sock_mu_);
                    if (sock_fd_ >= 0) {
                        ssize_t ignored = ::send(sock_fd_, &pkt, sizeof(pkt), MSG_NOSIGNAL);
                        (void)ignored;
                    }
                }
            }
        }
    }

    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override {}
    void LeaveStandby() override {}

private:
    // Report DP output changes to the GUI (it paces the HMD's DP-VR switch and recovers stuck
    // starts from them); re-sent once a second so a reconnected GUI catches up.
    void SendDpStatus() {
        if (!hmd_) return;
        const uint32_t status = hmd_->DpStatus();
        const uint32_t modesets = hmd_->DpModesets();
        const auto now = std::chrono::steady_clock::now();
        if (status == dp_status_sent_ && modesets == dp_modesets_sent_ && now - dp_status_sent_at_ < std::chrono::seconds(1)) {
            return;
        }
        BridgeDpStatusPacket pkt{kDpStatusMagic, status, modesets, {0, 0}};
        std::lock_guard<std::mutex> lk(sock_mu_);
        if (sock_fd_ < 0) return;
        if (::send(sock_fd_, &pkt, sizeof(pkt), MSG_NOSIGNAL) == static_cast<ssize_t>(sizeof(pkt))) {
            dp_status_sent_ = status;
            dp_modesets_sent_ = modesets;
            dp_status_sent_at_ = now;
        }
    }

    void BridgeLoop() {
        const std::string path = GetBridgeSocketPath();
        while (running_.load()) {
            int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
            if (fd < 0) {
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }
            sockaddr_un addr{};
            addr.sun_family = AF_UNIX;
            std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
            if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
                ::close(fd);
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                continue;
            }
            {
                std::lock_guard<std::mutex> lk(sock_mu_);
                sock_fd_ = fd;
            }

            BridgeTrackingPacket pkt{};
            while (running_.load()) {
                uint8_t* ptr = reinterpret_cast<uint8_t*>(&pkt);
                size_t got = 0;
                while (got < sizeof(pkt)) {
                    ssize_t n = ::recv(fd, ptr + got, sizeof(pkt) - got, 0);
                    if (n <= 0) {
                        got = 0;
                        break;
                    }
                    got += static_cast<size_t>(n);
                }
                if (got != sizeof(pkt)) break;
                if (pkt.magic != kBridgeMagic || pkt.version != kBridgeVersion) continue;

                if (hmd_) hmd_->UpdateFromBridge(pkt);
                // Hands decide the input mode. PICO 4 Ultra keeps the controllers tracked while the
                // headset's active input device is hands, so live hand joints must mute the
                // controllers instead of the controllers gating the hands.
                const uint64_t hand_now_ms = SteadyMs();
                // Pressing a controller is the explicit way back to controllers: suppress the hand
                // for a moment so the first click is never swallowed by the hand hold.
                constexpr uint64_t kControllerOverrideMs = 500;
                if (pkt.left_buttons != 0 || pkt.left_trigger > 0.05f || pkt.left_grip > 0.05f) {
                    left_ctrl_override_until_ = hand_now_ms + kControllerOverrideMs;
                }
                if (pkt.right_buttons != 0 || pkt.right_trigger > 0.05f || pkt.right_grip > 0.05f) {
                    right_ctrl_override_until_ = hand_now_ms + kControllerOverrideMs;
                }
                const bool left_hands = left_hand_prio_.Update(
                    HandDataLive(pkt.left_hand) && hand_now_ms >= left_ctrl_override_until_, hand_now_ms);
                const bool right_hands = right_hand_prio_.Update(
                    HandDataLive(pkt.right_hand) && hand_now_ms >= right_ctrl_override_until_, hand_now_ms);
                if (left_ctrl_) {
                    left_ctrl_->UpdateFromBridge(pkt.left_active != 0 && !left_hands, pkt.left_pos, pkt.left_rot,
                                                 pkt.left_lin_vel, pkt.left_ang_vel, pkt.left_buttons,
                                                 pkt.left_joy_x, pkt.left_joy_y, pkt.left_trigger, pkt.left_grip,
                                                 pkt.left_battery, pkt.left_lin_acc);
                }
                if (right_ctrl_) {
                    right_ctrl_->UpdateFromBridge(pkt.right_active != 0 && !right_hands, pkt.right_pos, pkt.right_rot,
                                                  pkt.right_lin_vel, pkt.right_ang_vel, pkt.right_buttons,
                                                  pkt.right_joy_x, pkt.right_joy_y, pkt.right_trigger, pkt.right_grip,
                                                  pkt.right_battery, pkt.right_lin_acc);
                }
                if (left_hand_) {
                    if (left_hand_added_.load(std::memory_order_acquire)) {
                        left_hand_->UpdateFromBridge(pkt.left_hand);
                    } else if (HandDataLive(pkt.left_hand)) {
                        want_left_hand_add_.store(true, std::memory_order_release);
                    }
                }
                if (right_hand_) {
                    if (right_hand_added_.load(std::memory_order_acquire)) {
                        right_hand_->UpdateFromBridge(pkt.right_hand);
                    } else if (HandDataLive(pkt.right_hand)) {
                        want_right_hand_add_.store(true, std::memory_order_release);
                    }
                }
            }

            left_hand_prio_.Reset();
            right_hand_prio_.Reset();
            {
                std::lock_guard<std::mutex> lk(sock_mu_);
                if (sock_fd_ == fd) sock_fd_ = -1;
            }
            ::close(fd);
        }
    }

    PicoHmdDevice* hmd_ = nullptr;
    PicoControllerDevice* left_ctrl_ = nullptr;
    PicoControllerDevice* right_ctrl_ = nullptr;
    PicoHandDevice* left_hand_ = nullptr;
    PicoHandDevice* right_hand_ = nullptr;
    std::atomic<bool> left_hand_added_{false};
    std::atomic<bool> right_hand_added_{false};
    std::atomic<bool> want_left_hand_add_{false};
    std::atomic<bool> want_right_hand_add_{false};
    hg::HandPriority left_hand_prio_;
    hg::HandPriority right_hand_prio_;
    uint64_t left_ctrl_override_until_ = 0;
    uint64_t right_ctrl_override_until_ = 0;
    std::atomic<bool> running_{false};
    std::thread io_thread_;
    std::mutex sock_mu_;
    int sock_fd_ = -1;
    uint32_t dp_status_sent_ = UINT32_MAX;
    uint32_t dp_modesets_sent_ = UINT32_MAX;
    std::chrono::steady_clock::time_point dp_status_sent_at_{};
};

PicoServerDriverProvider g_provider;

} // namespace

extern "C" __attribute__((visibility("default")))
void* HmdDriverFactory(const char* pInterfaceName, int* pReturnCode) {
    if (std::strcmp(vr::IServerTrackedDeviceProvider_Version, pInterfaceName) == 0) {
        return &g_provider;
    }
    if (pReturnCode) {
        *pReturnCode = vr::VRInitError_Init_InterfaceNotFound;
    }
    return nullptr;
}
