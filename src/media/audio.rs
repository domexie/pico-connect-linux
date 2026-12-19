//! Audio streaming matching `ps_engine::AudioSenderDynamic` & `AudioReceiverDynamic`.
//!
//! Verified from `BuildAudioStreamParam` & `AudioSenderDynamic::SendAudioData`:
//! - Format: PCM (`kPcm = 1`), 48000 Hz, 16-bit signed little-endian (`s16le`), 2 channels (stereo).
//! - Wire framing: raw PCM chunks sent directly over the allocated audio channel.
//! - Linux integration:
//!   - PC -> HMD speaker: by default a null sink ("PICO Headset") is made the default output while
//!     streaming and its monitor is recorded with `pw-cat`, so audio plays only in the headset.
//!     With `keep_pc_output` it instead records the current default sink's monitor (audio plays
//!     on both).
//!   - HMD mic -> PC: a pipe source ("PICO Headset Microphone") fed through a FIFO, made the
//!     default input while streaming unless `keep_pc_mic`.
//!   - Both devices are pipewire-pulse modules (`pactl`) that are never removed at runtime: they
//!     are created on first use, reused afterwards (also by a restarted server), and only removed
//!     by hand (`remove_headset_devices`). Apps whose device disappears (VRChat under Proton) hang.
//!     Sessions only switch the defaults; previous defaults are restored on stop (and on the next
//!     start if the server died while streaming).

use std::os::fd::{AsRawFd, RawFd};
use std::path::Path;
use std::process::Stdio;
use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};

use bytes::Bytes;
use tokio::io::AsyncReadExt;
use tokio::process::Command;
use tokio::sync::{mpsc, watch};
use tracing::{debug, info, warn};

use crate::transport::tcp::PeerSender;
use crate::vr::steamvr_bridge::pico_data_dir;

pub const AUDIO_SAMPLE_RATE: u32 = 48_000;
pub const AUDIO_CHANNELS: u32 = 2;
pub const AUDIO_SAMPLE_DEPTH: u32 = 16;
/// 10 ms frame = 480 samples * 2 ch * 2 bytes = 1920 bytes
pub const AUDIO_FRAME_BYTES: usize = 1920;

/// PipeWire node names of the virtual headset devices.
pub const HEADSET_SPEAKER_NODE: &str = "pico_headset_speaker";
pub const HEADSET_MIC_NODE: &str = "pico_headset_mic";

/// Where streamed audio goes while a session is active.
#[derive(Debug, Clone, Copy, Default)]
pub struct AudioRouting {
    /// Keep playing on the PC's own output too (records the default sink's monitor instead of
    /// switching the default output to the headset).
    pub keep_pc_output: bool,
    /// Keep the PC's default microphone instead of switching it to the headset microphone.
    pub keep_pc_mic: bool,
}

// ---- default device switching (refcounted, crash-safe) -------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum DefaultKind {
    Sink,
    Source,
}

impl DefaultKind {
    fn key(self) -> &'static str {
        match self {
            DefaultKind::Sink => "default.configured.audio.sink",
            DefaultKind::Source => "default.configured.audio.source",
        }
    }
    /// The default WirePlumber actually uses (the configured one if it exists, else its pick).
    fn effective_key(self) -> &'static str {
        match self {
            DefaultKind::Sink => "default.audio.sink",
            DefaultKind::Source => "default.audio.source",
        }
    }
    fn state_key(self) -> &'static str {
        match self {
            DefaultKind::Sink => "sink",
            DefaultKind::Source => "source",
        }
    }
    fn node(self) -> &'static str {
        match self {
            DefaultKind::Sink => HEADSET_SPEAKER_NODE,
            DefaultKind::Source => HEADSET_MIC_NODE,
        }
    }
    fn route(self, routes: &mut Routes) -> &mut DefaultRoute {
        match self {
            DefaultKind::Sink => &mut routes.sink,
            DefaultKind::Source => &mut routes.source,
        }
    }
}

#[derive(Default)]
struct DefaultRoute {
    refs: u32,
    /// None: no switch to undo. Some(None): restore an unset default (JSON null).
    saved: Option<Option<String>>,
}

struct Routes {
    sink: DefaultRoute,
    source: DefaultRoute,
}

fn routes() -> &'static tokio::sync::Mutex<Routes> {
    static R: std::sync::OnceLock<tokio::sync::Mutex<Routes>> = std::sync::OnceLock::new();
    R.get_or_init(|| {
        tokio::sync::Mutex::new(Routes {
            sink: DefaultRoute::default(),
            source: DefaultRoute::default(),
        })
    })
}

fn routing_state_path() -> std::path::PathBuf {
    #[cfg(test)]
    if let Ok(path) = tests::ROUTING_PATH.try_with(Clone::clone) {
        return path;
    }
    pico_data_dir().join("audio-routing.json")
}

type RoutingState = std::collections::BTreeMap<String, Option<String>>;

fn load_routing_state(path: &Path) -> std::io::Result<RoutingState> {
    match std::fs::read(path) {
        Ok(bytes) => serde_json::from_slice(&bytes).map_err(std::io::Error::from),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(RoutingState::new()),
        Err(e) => Err(e),
    }
    .inspect_err(|e| warn!(path = %path.display(), "cannot read saved audio defaults: {e}"))
}

fn save_routing_state(path: &Path, state: &RoutingState) -> std::io::Result<()> {
    if state.is_empty() {
        return match std::fs::remove_file(path) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
            result => result,
        };
    }
    // Publish both devices together only once the complete snapshot is on disk.
    let tmp = path.with_extension(format!("{}.tmp", uuid::Uuid::new_v4()));
    let file = std::fs::File::create_new(&tmp)?;
    let result = (|| {
        serde_json::to_writer_pretty(&file, state)?;
        file.sync_all()?;
        std::fs::rename(&tmp, path)
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(tmp);
    }
    result
}

// Never let a stuck PipeWire utility hold the routing mutex or GUI startup.
// kill_on_drop also covers cancellation during an in-process server restart.
async fn audio_command(
    cmd: &mut Command,
    limit: std::time::Duration,
) -> std::io::Result<std::process::Output> {
    cmd.stdin(Stdio::null()).kill_on_drop(true);
    tokio::time::timeout(limit, cmd.output())
        .await
        .map_err(|_| std::io::Error::new(std::io::ErrorKind::TimedOut, "audio helper timed out"))?
}

async fn metadata(args: &[&str]) -> std::io::Result<std::process::Output> {
    let mut command = Command::new("pw-metadata");
    #[cfg(test)]
    if let Ok(fake) = tests::ROUTING_PATH.try_with(|path| tests::mock_metadata(path)) {
        command = fake;
    }
    let result = audio_command(command.args(args), std::time::Duration::from_millis(800))
        .await
        .and_then(|out| {
            if out.status.success() {
                Ok(out)
            } else {
                Err(std::io::Error::other(format!(
                    "{}: {}",
                    out.status,
                    String::from_utf8_lossy(&out.stderr).trim()
                )))
            }
        });
    if let Err(e) = &result {
        warn!(
            ?args,
            "pw-metadata failed: {e}; preserving audio restore state"
        );
    }
    result
}

async fn get_configured_default(kind: DefaultKind) -> std::io::Result<Option<String>> {
    get_default_entry(kind.key()).await
}

async fn get_default_entry(key: &str) -> std::io::Result<Option<String>> {
    let out = metadata(&["-n", "default", "0", key]).await?;
    let text = String::from_utf8_lossy(&out.stdout);
    let Some(line) = text.lines().find(|l| l.contains(&format!("key:'{key}'"))) else {
        return Ok(None);
    };
    let name = line
        .split("value:'")
        .nth(1)
        .and_then(|v| v.split("' type:").next())
        .and_then(|v| serde_json::from_str::<serde_json::Value>(v).ok())
        .and_then(|v| v.get("name")?.as_str().map(str::to_owned));
    name.map(Some)
        .ok_or_else(|| std::io::Error::other("invalid PipeWire metadata"))
}

async fn set_configured_default(kind: DefaultKind, name: Option<&str>) -> bool {
    match name {
        Some(n) => {
            let value = serde_json::json!({ "name": n }).to_string();
            metadata(&["-n", "default", "0", kind.key(), &value, "Spa:String:JSON"])
                .await
                .is_ok()
        }
        None => {
            // Deleting the key makes PipeWire report it with a NULL value, and SteamVR's
            // vrserver (CVRPipewireAppManager) passes that value straight to strstr() and
            // crashes. Only delete while no vrserver is running; otherwise leave it set.
            if vrserver_running() {
                warn!(
                    key = kind.key(),
                    "no previous default to restore and SteamVR is running; leaving it set \
                     (deleting it crashes vrserver)"
                );
                return false;
            }
            metadata(&["-n", "default", "-d", "0", kind.key()])
                .await
                .is_ok()
        }
    }
}

/// Only a successful acquisition needs a matching release. Otherwise capture the PC default.
async fn acquire_default(kind: DefaultKind) -> bool {
    let mut routes = routes().lock().await;
    let route = kind.route(&mut routes);
    if route.refs > 0 {
        route.refs += 1;
        return true;
    }
    let node = kind.node();
    let Ok(current) = get_configured_default(kind).await else {
        return false;
    };
    if current.as_deref() == Some(node) {
        // Already selected by the user, or a pending restore. Don't claim a stale file.
        route.refs = 1;
        return true;
    }
    route.saved = None;
    // Prefer the effective device over deleting a key (see set_configured_default).
    let previous = match current {
        Some(p) => Some(p),
        None => match get_default_entry(kind.effective_key()).await {
            Ok(prev) => prev.filter(|p| p != node),
            Err(_) => return false,
        },
    };
    let path = routing_state_path();
    let Ok(mut state) = load_routing_state(&path) else {
        return false;
    };
    state.insert(kind.state_key().to_owned(), previous.clone());
    if let Err(e) = save_routing_state(&path, &state) {
        warn!(key = kind.key(), path = %path.display(), "cannot save audio defaults: {e}; leaving device unchanged");
        return false;
    }
    route.saved = Some(previous);
    if !set_configured_default(kind, Some(node)).await {
        // A timed-out helper may have changed the key before it exited.
        restore_default(kind, route).await;
        return false;
    }
    route.refs = 1;
    info!(key = kind.key(), node, previous = ?route.saved, "switched default audio device to headset");
    true
}

async fn release_default(kind: DefaultKind) {
    let mut routes = routes().lock().await;
    let route = kind.route(&mut routes);
    if route.refs == 0 {
        return;
    }
    route.refs -= 1;
    if route.refs == 0 {
        restore_default(kind, route).await;
    }
}

/// The live snapshot, not a possibly missing or stale file, owns the restore decision.
async fn restore_default(kind: DefaultKind, route: &mut DefaultRoute) {
    let Some(saved) = &route.saved else { return };
    let Ok(current) = get_configured_default(kind).await else {
        return;
    };
    if current.as_deref() == Some(kind.node()) {
        if !set_configured_default(kind, saved.as_deref()).await {
            return;
        }
        info!(key = kind.key(), restored = ?saved, "restored default audio device");
    }
    // A user-selected device also ends our ownership. Keep the other device's record intact.
    route.saved = None;
    let path = routing_state_path();
    if let Ok(mut state) = load_routing_state(&path)
        && state.remove(kind.state_key()).is_some()
        && let Err(e) = save_routing_state(&path, &state)
    {
        warn!(key = kind.key(), path = %path.display(), "cannot clear saved audio default: {e}");
    }
}

fn vrserver_running() -> bool {
    std::fs::read_dir("/proc")
        .map(|dir| {
            dir.flatten().any(|e| {
                std::fs::read_to_string(e.path().join("comm"))
                    .is_ok_and(|c| c.trim_end() == "vrserver")
            })
        })
        .unwrap_or(false)
}

/// Restore defaults left switched to the headset devices by a server that exited while
/// streaming. Call once at startup.
pub async fn recover_audio_routing() {
    restore_saved_defaults(false).await;
}

async fn restore_saved_defaults(removing_devices: bool) {
    let mut routes = routes().lock().await;
    let mut state = load_routing_state(&routing_state_path()).ok();
    for kind in [DefaultKind::Sink, DefaultKind::Source] {
        let route = kind.route(&mut routes);
        if route.refs != 0 && !removing_devices {
            continue;
        }
        if route.saved.is_none() {
            let Some(state) = &mut state else { continue };
            // Only manual removal may unset a headset default we didn't switch ourselves.
            route.saved = state
                .remove(kind.state_key())
                .or(removing_devices.then_some(None));
        }
        restore_default(kind, route).await;
    }
}

/// `audio-nodes.txt`: the PipeWire node ids of the headset devices, for the SteamVR driver to
/// report as the HMD's audio devices (`Prop_Audio_Pipewire{Playback,Recording}Node_Int32`).
/// SteamVR plays its own sounds (dashboard, UI) only to the HMD's devices.
fn audio_nodes_path() -> std::path::PathBuf {
    pico_data_dir().join("audio-nodes.txt")
}

/// Look up the headset devices' node ids (`pw-dump`) and write `audio-nodes.txt`. The nodes
/// register asynchronously after `pw-cat` starts, so this retries for a moment.
async fn publish_audio_nodes() {
    let mut ids = (0u64, 0u64);
    for _ in 0..20 {
        tokio::time::sleep(std::time::Duration::from_millis(150)).await;
        let Ok(out) = audio_command(
            &mut Command::new("pw-dump"),
            std::time::Duration::from_secs(2),
        )
        .await
        else {
            return;
        };
        let Ok(objs) = serde_json::from_slice::<Vec<serde_json::Value>>(&out.stdout) else {
            continue;
        };
        let id_of = |name: &str| {
            objs.iter()
                .find(|o| {
                    o["type"].as_str() == Some("PipeWire:Interface:Node")
                        && o["info"]["props"]["node.name"].as_str() == Some(name)
                })
                .and_then(|o| o["id"].as_u64())
                .unwrap_or(0)
        };
        ids = (id_of(HEADSET_SPEAKER_NODE), id_of(HEADSET_MIC_NODE));
        if ids.0 != 0 && ids.1 != 0 {
            break;
        }
    }
    let body = format!(
        "playback={} {HEADSET_SPEAKER_NODE}\nrecording={} {HEADSET_MIC_NODE}\n",
        ids.0, ids.1
    );
    let path = audio_nodes_path();
    let tmp = path.with_extension("tmp");
    if std::fs::write(&tmp, body).is_ok() && std::fs::rename(&tmp, &path).is_ok() {
        info!(
            playback = ids.0,
            recording = ids.1,
            "published headset audio node ids for SteamVR"
        );
    }
}

/// FIFO the headset microphone pipe source reads from.
fn mic_fifo_path() -> std::path::PathBuf {
    pico_data_dir().join("headset-mic.fifo")
}

/// Run `pactl`; stdout on success.
async fn pactl(args: &[&str]) -> Option<String> {
    let out = audio_command(
        Command::new("pactl").args(args),
        std::time::Duration::from_secs(2),
    )
    .await;
    match out {
        Ok(o) if o.status.success() => Some(String::from_utf8_lossy(&o.stdout).into_owned()),
        Ok(o) => {
            warn!(?args, stderr = %String::from_utf8_lossy(&o.stderr).trim(), "pactl failed");
            None
        }
        Err(e) => {
            warn!(?args, "pactl unavailable: {e}");
            None
        }
    }
}

/// Whether a sink or source (`list` = "sinks" / "sources") named `name` exists.
async fn device_exists(list: &str, name: &str) -> bool {
    pactl(&["list", "short", list])
        .await
        .is_some_and(|out| out.lines().any(|l| l.split('\t').nth(1) == Some(name)))
}

/// Serializes creating / removing the headset devices.
fn devices_lock() -> &'static tokio::sync::Mutex<()> {
    static LOCK: std::sync::OnceLock<tokio::sync::Mutex<()>> = std::sync::OnceLock::new();
    LOCK.get_or_init(|| tokio::sync::Mutex::new(()))
}

/// Make sure the "PICO Headset" null sink exists (reused if present, never removed here).
async fn ensure_headset_speaker() -> bool {
    let _g = devices_lock().lock().await;
    if device_exists("sinks", HEADSET_SPEAKER_NODE).await {
        return true;
    }
    let name = format!("sink_name={HEADSET_SPEAKER_NODE}");
    let ok = pactl(&[
        "load-module",
        "module-null-sink",
        &name,
        "rate=48000",
        "channels=2",
        "sink_properties=device.description=\"PICO Headset\"",
    ])
    .await
    .is_some();
    if ok {
        info!(
            node = HEADSET_SPEAKER_NODE,
            "created PICO headset speaker device"
        );
    }
    ok
}

/// Make sure the "PICO Headset Microphone" pipe source exists (reused if present, never removed
/// here); returns the FIFO feeding it.
async fn ensure_headset_mic() -> Option<std::path::PathBuf> {
    let _g = devices_lock().lock().await;
    let fifo = mic_fifo_path();
    let have_fifo = std::fs::metadata(&fifo).is_ok_and(|m| {
        use std::os::unix::fs::FileTypeExt;
        m.file_type().is_fifo()
    });
    if device_exists("sources", HEADSET_MIC_NODE).await {
        if have_fifo {
            return Some(fifo);
        }
        warn!(
            node = HEADSET_MIC_NODE,
            "a headset microphone device without our FIFO exists (another PICO Connect?); adding ours"
        );
    }
    let name = format!("source_name={HEADSET_MIC_NODE}");
    let file = format!("file={}", fifo.display());
    pactl(&[
        "load-module",
        "module-pipe-source",
        &name,
        &file,
        "format=s16le",
        "rate=48000",
        "channels=2",
        "source_properties=device.description=\"PICO Headset Microphone\"",
    ])
    .await?;
    info!(node = HEADSET_MIC_NODE, fifo = %fifo.display(), "created PICO headset microphone device");
    Some(fifo)
}

/// Remove the headset devices (manual only: apps using them lose their device). Defaults that
/// point at them go back to the ones saved when streaming started. Returns how many were removed.
pub async fn remove_headset_devices() -> usize {
    let _g = devices_lock().lock().await;
    restore_saved_defaults(true).await;
    let Some(modules) = pactl(&["list", "short", "modules"]).await else {
        return 0;
    };
    let speaker = format!("sink_name={HEADSET_SPEAKER_NODE}");
    let mic = format!("source_name={HEADSET_MIC_NODE}");
    let mut removed = 0;
    for line in modules.lines() {
        let mut cols = line.split('\t');
        let (Some(id), Some(module), args) = (cols.next(), cols.next(), cols.next().unwrap_or(""))
        else {
            continue;
        };
        let ours = (module == "module-null-sink" && args.split_whitespace().any(|a| a == speaker))
            || (module == "module-pipe-source" && args.split_whitespace().any(|a| a == mic));
        if ours && pactl(&["unload-module", id]).await.is_some() {
            removed += 1;
        }
    }
    info!(removed, "removed PICO headset audio devices");
    removed
}

/// Make a `pw-cat` child die with the server (e.g. when the GUI exits without dropping the
/// runtime).
fn die_with_parent(cmd: &mut Command) {
    // SAFETY: only an async-signal-safe syscall runs between fork and exec.
    unsafe {
        cmd.pre_exec(|| {
            if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0 {
                return Err(std::io::Error::last_os_error());
            }
            Ok(())
        });
    }
}

/// Pipe capacity towards the headset microphone source (~170 ms of audio, above `MIC_QUEUE_MAX`).
const MIC_PIPE_BYTES: libc::c_int = 32768;

/// Most audio queued in the pipe (~100 ms). PipeWire does not run a source nobody records from, so
/// `pw-cat` stops reading; past this, new packets are dropped so a recording app that starts
/// later does not get stale audio.
const MIC_QUEUE_MAX: usize = 19200;

/// Cushion rebuilt whenever the pipe ran dry (~40 ms). The headset delivers its 10 ms packets in
/// bursts up to ~40 ms apart, while `pw-cat` pulls a whole graph quantum (1024 frames, 4 KiB) per
/// cycle; with nothing queued it plays silence in between, heard as a crackling "electric" mic.
const MIC_PREFILL: usize = 7680;

/// Bytes queued in a pipe (`FIONREAD` works on either end).
fn pipe_queued(fd: RawFd) -> Option<usize> {
    let mut n: libc::c_int = 0;
    // SAFETY: FIONREAD writes one c_int.
    (unsafe { libc::ioctl(fd, libc::FIONREAD, &mut n) } == 0).then_some(n.max(0) as usize)
}

/// Jitter buffer in front of the microphone pipe: holds packets back until `MIC_PREFILL` is
/// available after the pipe ran dry, and caps the pipe at `MIC_QUEUE_MAX`.
struct MicQueue {
    fd: RawFd,
    pending: Vec<u8>,
    priming: bool,
}

impl MicQueue {
    fn new(fd: RawFd) -> Self {
        Self {
            fd,
            pending: Vec::with_capacity(MIC_PREFILL + AUDIO_FRAME_BYTES),
            priming: true,
        }
    }

    /// Queue one packet; returns the bytes dropped, or an error if the pipe broke.
    fn push(&mut self, pcm: &[u8]) -> std::io::Result<usize> {
        let queued = pipe_queued(self.fd).unwrap_or(0);
        if !self.priming && queued == 0 {
            self.priming = true;
        }
        if self.priming {
            self.pending.extend_from_slice(pcm);
            if self.pending.len() < MIC_PREFILL {
                return Ok(0);
            }
            self.priming = false;
            let res = write_mic_pcm(self.fd, &self.pending);
            self.pending.clear();
            return res;
        }
        if queued + pcm.len() > MIC_QUEUE_MAX {
            return Ok(pcm.len());
        }
        write_mic_pcm(self.fd, pcm)
    }
}

/// Write PCM to the microphone pipe without ever blocking. Chunks of at most `PIPE_BUF` bytes
/// (a multiple of the 4-byte stereo frame) are written atomically, so a full pipe drops whole
/// chunks and never misaligns samples. Returns the bytes dropped, or an error if the pipe broke.
fn write_mic_pcm(fd: RawFd, pcm: &[u8]) -> std::io::Result<usize> {
    const CHUNK: usize = libc::PIPE_BUF;
    let mut dropped = 0;
    for chunk in pcm.chunks(CHUNK) {
        loop {
            // SAFETY: `chunk` is a valid buffer for its whole length.
            let n = unsafe { libc::write(fd, chunk.as_ptr().cast(), chunk.len()) };
            if n >= 0 {
                break;
            }
            let err = std::io::Error::last_os_error();
            match err.kind() {
                std::io::ErrorKind::Interrupted => continue,
                std::io::ErrorKind::WouldBlock => {
                    dropped += chunk.len();
                    break;
                }
                _ => return Err(err),
            }
        }
    }
    Ok(dropped)
}

/// Spawn desktop audio capture (PC -> HMD speaker) on `channel`.
pub fn spawn_audio_sender(
    sender: PeerSender,
    channel: Arc<AtomicU8>,
    mut stop_rx: watch::Receiver<bool>,
    routing: AudioRouting,
) {
    tokio::spawn(async move {
        let headset_sink = !routing.keep_pc_output
            && ensure_headset_speaker().await
            && acquire_default(DefaultKind::Sink).await;
        let mut cmd = Command::new("pw-cat");
        cmd.args([
            "--record",
            "--raw",
            "--format=s16",
            "--rate=48000",
            "--channels=2",
            "--latency=10ms",
            "-P",
        ]);
        // Record a sink's monitor: the "PICO Headset" sink apps play into, or (keep_pc_output)
        // whatever the PC plays on its default sink, whose speakers keep playing.
        cmd.arg("stream.capture.sink=true");
        if headset_sink {
            cmd.arg(format!("--target={HEADSET_SPEAKER_NODE}"));
        }
        die_with_parent(&mut cmd);
        let child = cmd
            .arg("-")
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .kill_on_drop(true)
            .spawn();

        match child {
            Ok(mut proc) => {
                info!(
                    channel = channel.load(Ordering::Relaxed),
                    headset_only = headset_sink,
                    "started PipeWire desktop audio capture (48kHz s16le 2ch)"
                );
                tokio::spawn(publish_audio_nodes());
                let mut stdout = proc.stdout.take().unwrap();
                let mut buf = vec![0u8; AUDIO_FRAME_BYTES];
                // Frames the transport had no room for are dropped (audio keeps headroom in the
                // control queue for RPC); count them, since drops sound like a dull, gritty stream.
                let (mut sent, mut dropped) = (0u64, 0u64);
                let mut window = std::time::Instant::now();
                let reason = loop {
                    tokio::select! {
                        res = stop_rx.changed() => {
                            if res.is_err() || *stop_rx.borrow() {
                                break "stopped";
                            }
                        }
                        res = stdout.read_exact(&mut buf) => {
                            if let Err(e) = res {
                                debug!("PipeWire audio capture read failed: {e}");
                                break "pw-cat capture ended";
                            }
                            let ch = channel.load(Ordering::Relaxed);
                            match sender.try_send_audio(ch, Bytes::copy_from_slice(&buf)) {
                                Ok(true) => sent += 1,
                                Ok(false) => dropped += 1,
                                Err(_) => break "transport closed",
                            }
                            if window.elapsed() >= std::time::Duration::from_secs(10) {
                                if dropped > 0 {
                                    warn!(channel = ch, sent, dropped, "desktop audio frames dropped in the last 10 s");
                                } else {
                                    debug!(channel = ch, sent, "desktop audio frames sent in the last 10 s");
                                }
                                (sent, dropped) = (0, 0);
                                window = std::time::Instant::now();
                            }
                        }
                    }
                };
                info!(
                    channel = channel.load(Ordering::Relaxed),
                    reason, "PipeWire desktop audio capture stopped"
                );
                if headset_sink {
                    release_default(DefaultKind::Sink).await;
                }
                let _ = proc.kill().await;
                let _ = std::fs::remove_file(audio_nodes_path());
            }
            Err(e) => {
                if headset_sink {
                    release_default(DefaultKind::Sink).await;
                }
                warn!(
                    channel = channel.load(Ordering::Relaxed),
                    "pw-cat unavailable ({e}); audio sender idle"
                );
                while !*stop_rx.borrow() {
                    if stop_rx.changed().await.is_err() {
                        break;
                    }
                }
            }
        }
    });
}

/// Spawn headset microphone receiver (HMD mic -> "PICO Headset Microphone" input device).
pub fn spawn_audio_receiver(
    mut rx: mpsc::Receiver<Bytes>,
    mut stop_rx: watch::Receiver<bool>,
    routing: AudioRouting,
) {
    tokio::spawn(async move {
        // The pipe source is the device apps record from; it is never linked to the PC speakers
        // (no feedback loop). Written with non-blocking `write(2)` (see `write_mic_pcm`): an
        // awaited write would hang once the FIFO fills while nothing records, and this task would
        // then never see `stop_rx`.
        let fifo = match ensure_headset_mic().await {
            Some(path) => {
                use std::os::unix::fs::OpenOptionsExt;
                match std::fs::OpenOptions::new()
                    .write(true)
                    .custom_flags(libc::O_NONBLOCK)
                    .open(&path)
                {
                    Ok(f) => Some(f),
                    Err(e) => {
                        warn!(fifo = %path.display(), "cannot open headset microphone FIFO ({e}); discarding HMD mic PCM");
                        None
                    }
                }
            }
            None => {
                warn!("headset microphone device unavailable; discarding HMD mic PCM");
                None
            }
        };
        let default_input =
            fifo.is_some() && !routing.keep_pc_mic && acquire_default(DefaultKind::Source).await;
        if fifo.is_some() {
            info!(default_input, "started PICO headset microphone source");
        }
        let mut mic_bytes: u64 = 0;
        let mut dropped_bytes: u64 = 0;
        // 10 s window: packets, bytes dropped at the pipe, largest gap between packets.
        let mut win_start = std::time::Instant::now();
        let mut win_pkts: u32 = 0;
        let mut win_dropped: u64 = 0;
        let mut win_max_gap = std::time::Duration::ZERO;
        let mut last_pkt: Option<std::time::Instant> = None;
        let mic_fd = fifo.as_ref().map(|f| f.as_raw_fd());
        if let Some(fd) = mic_fd {
            // SAFETY: plain fcntl call on a FIFO fd we own.
            unsafe {
                libc::fcntl(fd, libc::F_SETPIPE_SZ, MIC_PIPE_BYTES);
            }
        }
        let mut mic_queue = mic_fd.map(MicQueue::new);

        loop {
            tokio::select! {
                res = stop_rx.changed() => {
                    if res.is_err() || *stop_rx.borrow() {
                        break;
                    }
                }
                pkt = rx.recv() => {
                    let Some(pcm) = pkt else { break };
                    if mic_bytes == 0 {
                        info!(bytes = pcm.len(), "first headset microphone audio received");
                    }
                    mic_bytes += pcm.len() as u64;
                    let now = std::time::Instant::now();
                    if let Some(prev) = last_pkt.replace(now) {
                        win_max_gap = win_max_gap.max(now - prev);
                    }
                    win_pkts += 1;
                    if now - win_start >= std::time::Duration::from_secs(10) {
                        info!(
                            packets = win_pkts,
                            dropped_bytes = win_dropped,
                            max_gap_ms = win_max_gap.as_millis() as u64,
                            "headset microphone 10 s stats"
                        );
                        win_start = now;
                        win_pkts = 0;
                        win_dropped = 0;
                        win_max_gap = std::time::Duration::ZERO;
                    }
                    if let Some(q) = mic_queue.as_mut() {
                        match q.push(&pcm) {
                            Ok(n) => {
                                dropped_bytes += n as u64;
                                win_dropped += n as u64;
                            }
                            Err(e) => {
                                debug!("headset microphone pipe closed: {e}");
                                mic_queue = None;
                            }
                        }
                    }
                }
            }
        }
        // The device stays; only the default goes back.
        if default_input {
            release_default(DefaultKind::Source).await;
        }
        drop(mic_queue);
        drop(fifo);
        debug!(
            mic_bytes,
            dropped_bytes, "headset microphone receiver stopped"
        );
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    // Scope both the state file and the metadata helper to this task, never the desktop.
    tokio::task_local! { pub(super) static ROUTING_PATH: std::path::PathBuf; }

    pub(super) fn mock_metadata(path: &Path) -> Command {
        let mut cmd = Command::new("/bin/sh");
        cmd.current_dir(path.parent().unwrap()).args([
            "-c",
            r#"
            case $# in
                4) read -r value < node || exit 1
                   printf "key:'%s' value:'%s' type:'Spa:String:JSON'\n" "$4" "$value" ;;
                6) test ! -f fail && printf '%s\n' "$5" > node ;;
                *) exit 1 ;;
            esac"#,
            "mock-metadata",
        ]);
        cmd
    }

    #[test]
    fn routing_snapshot_is_atomic_and_rejects_invalid_defaults() {
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        fs::create_dir(&dir).unwrap();
        let path = dir.join("state.json");
        let old = dir.join("previous.json");
        let mut state = RoutingState::from([("source".to_owned(), None)]);
        save_routing_state(&path, &state).unwrap();
        fs::hard_link(&path, &old).unwrap();
        state.insert("sink".to_owned(), Some("pc".to_owned()));
        save_routing_state(&path, &state).unwrap();
        assert_eq!(load_routing_state(&path).unwrap(), state);
        assert!(!load_routing_state(&old).unwrap().contains_key("sink"));
        fs::write(&path, r#"{"source":false}"#).unwrap();
        assert!(load_routing_state(&path).is_err());
        fs::remove_dir_all(dir).unwrap();
    }

    #[tokio::test]
    async fn failed_switches_and_live_restores_respect_the_users_device() {
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        fs::create_dir(&dir).unwrap();
        let node = dir.join("node");
        let sink = DefaultKind::Sink;
        let current = async || get_configured_default(sink).await.unwrap().unwrap();
        fs::write(&node, "{\"name\":\"pc\"}\n").unwrap();

        // Existing snapshot readable, but the sibling temporary name exceeds NAME_MAX.
        let long = dir.join("x".repeat(240));
        fs::write(&long, r#"{"sink":"stale"}"#).unwrap();
        ROUTING_PATH
            .scope(long, async {
                assert!(!acquire_default(sink).await);
                assert_eq!(current().await, "pc");
                assert!(set_configured_default(sink, Some(sink.node())).await);
                assert!(acquire_default(sink).await);
                release_default(sink).await;
                assert_eq!(current().await, sink.node());
            })
            .await;

        let path = dir.join("state.json");
        ROUTING_PATH
            .scope(path.clone(), async {
                assert!(set_configured_default(sink, Some("pc")).await);
                fs::write(dir.join("fail"), "").unwrap();
                assert!(!acquire_default(sink).await);
                assert!(!path.exists());
                fs::remove_file(dir.join("fail")).unwrap();
                assert!(acquire_default(sink).await);
                assert!(acquire_default(sink).await);
                fs::remove_file(&path).unwrap();
                release_default(sink).await;
                assert_eq!(current().await, sink.node());
                release_default(sink).await;
                assert_eq!(current().await, "pc");

                assert!(acquire_default(sink).await);
                fs::write(&path, r#"{"sink":"stale"}"#).unwrap();
                release_default(sink).await;
                assert_eq!(current().await, "pc");
                assert!(acquire_default(sink).await);
                assert!(set_configured_default(sink, Some("user")).await);
                release_default(sink).await;
                assert_eq!(current().await, "user");
                assert!(!path.exists());
            })
            .await;
        fs::remove_dir_all(dir).unwrap();
    }

    #[tokio::test]
    async fn stalled_audio_command_does_not_block_startup() {
        use std::time::Duration;
        let result = tokio::time::timeout(
            Duration::from_secs(2),
            audio_command(Command::new("sleep").arg("10"), Duration::from_millis(50)),
        )
        .await
        .expect("helper must be bounded");
        assert_eq!(result.unwrap_err().kind(), std::io::ErrorKind::TimedOut);
        let out = audio_command(&mut Command::new("true"), Duration::from_secs(1))
            .await
            .unwrap();
        assert!(out.status.success());
    }
    #[test]
    fn mic_queue_prefills_then_caps_the_pipe() {
        let mut fds = [0; 2];
        // SAFETY: plain pipe/fcntl calls on fds owned by this test.
        unsafe {
            assert_eq!(libc::pipe2(fds.as_mut_ptr(), libc::O_NONBLOCK), 0);
            libc::fcntl(fds[1], libc::F_SETPIPE_SZ, MIC_PIPE_BYTES);
        }
        let pcm = vec![7u8; AUDIO_FRAME_BYTES];
        let mut q = MicQueue::new(fds[1]);
        // Held back until the cushion is there, then written in one go.
        for _ in 0..MIC_PREFILL / AUDIO_FRAME_BYTES - 1 {
            assert_eq!(q.push(&pcm).unwrap(), 0);
            assert_eq!(pipe_queued(fds[0]), Some(0));
        }
        assert_eq!(q.push(&pcm).unwrap(), 0);
        assert_eq!(pipe_queued(fds[0]), Some(MIC_PREFILL));
        // Nobody reads: the pipe stops growing at the cap.
        let mut dropped = 0;
        for _ in 0..64 {
            dropped += q.push(&pcm).unwrap();
        }
        assert!(dropped > 0);
        let queued = pipe_queued(fds[0]).unwrap();
        assert!(queued <= MIC_QUEUE_MAX && queued + AUDIO_FRAME_BYTES > MIC_QUEUE_MAX);
        // Drained: the next packet starts a new cushion instead of going straight through.
        let mut sink = vec![0u8; MIC_PIPE_BYTES as usize];
        // SAFETY: reading into our own buffer.
        unsafe { libc::read(fds[0], sink.as_mut_ptr().cast(), sink.len()) };
        assert_eq!(q.push(&pcm).unwrap(), 0);
        assert_eq!(pipe_queued(fds[0]), Some(0));
        // SAFETY: closing our own fds.
        unsafe {
            libc::close(fds[0]);
            libc::close(fds[1]);
        }
    }

    #[test]
    fn mic_writes_drop_whole_chunks_instead_of_blocking() {
        let mut fds = [0; 2];
        // SAFETY: plain pipe/fcntl calls on fds owned by this test.
        unsafe {
            assert_eq!(libc::pipe2(fds.as_mut_ptr(), libc::O_NONBLOCK), 0);
            libc::fcntl(fds[1], libc::F_SETPIPE_SZ, MIC_PIPE_BYTES);
        }
        let pcm = vec![7u8; AUDIO_FRAME_BYTES];
        let mut written = 0;
        let mut dropped = 0;
        // Nobody reads: the pipe fills up and later writes must drop, not block.
        for _ in 0..64 {
            let d = write_mic_pcm(fds[1], &pcm).unwrap();
            written += pcm.len() - d;
            dropped += d;
        }
        assert!(written > 0 && written <= MIC_PIPE_BYTES as usize);
        assert!(dropped > 0);
        assert_eq!(written % 4, 0, "stereo s16 frames stay aligned");
        // SAFETY: closing our own fds.
        unsafe {
            libc::close(fds[0]);
            libc::close(fds[1]);
        }
    }
}
