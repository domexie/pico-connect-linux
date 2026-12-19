//! Async Tokio TCP multiplexed transport for PICO Connect with:
//! 1. Low-latency socket tuning (`TCP_NODELAY`, 4 MiB buffers, TCP keepalive, Linux DSCP AF41 QoS / `SO_PRIORITY`)
//! 2. Priority queuing (control/RPC/audio strictly prioritized over bounded lossy video frames)
//! 3. Linux `TCP_INFO` congestion detection + stale queued video purge (`DropQueuedMediaData`) & IDR keyframe resync
//! 4. Official 17-byte `PRC1` transparent TCP reconnect (server-side peek & rebind + client-side 5s recovery window)
//!
//! NOTE (Deferred / Not Yet Implemented):
//! Official `PICOConnect-v20.6.7.8` also includes an optional companion UDP probe (`SessionParam.udp_probe` /
//! `ps_service::UdpProbeSession`) coupled with dynamic encoder bitrate adjustment (`AbrSessionRuntime`).
//! Live mid-stream encoder bitrate reconfiguration + `UdpProbeSession` are intentionally NOT implemented yet;
//! when congestion occurs on TCP Wi-Fi links, this transport relies on `TCP_INFO` + stale video queue purging +
//! IDR keyframe resync while keeping the configured encoder bitrate steady.

use std::collections::{HashMap, VecDeque};
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use bytes::{Bytes, BytesMut};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpStream, tcp::OwnedReadHalf, tcp::OwnedWriteHalf};
use tokio::sync::{Notify, mpsc, watch};
use tracing::{debug, info, trace, warn};
use uuid::Uuid;

use super::framing::{PacketDecoder, encode_packet, encode_reconnect_hello, parse_reconnect_hello};
use super::{CHANNEL_RECONNECT_HELLO, TransportPacket};

const MAX_VIDEO_QUEUE_PACKETS: usize = 8;
const MAX_VIDEO_QUEUE_BYTES: usize = 16 * 1024 * 1024;
const STALE_VIDEO_AGE: Duration = Duration::from_millis(120);
const TCP_INFO_POLL_INTERVAL: Duration = Duration::from_millis(250);
const TCP_PURGE_COOLDOWN: Duration = Duration::from_millis(500);
const SLOW_WRITE_THRESHOLD: Duration = Duration::from_millis(40);
const SLOW_WRITE_LOG_INTERVAL: Duration = Duration::from_secs(1);
// A video frame blocks every channel while being written. Allow more time for
// reliable control/bulk packets, which can be much larger than a typical frame.
const VIDEO_WRITE_TIMEOUT: Duration = Duration::from_secs(2);
const OTHER_WRITE_TIMEOUT: Duration = Duration::from_secs(10);
const VIDEO_STATS_INTERVAL: Duration = Duration::from_secs(5);
const RECOVERY_WINDOW: Duration = Duration::from_secs(5);
const RECONNECT_HELLO_PEEK_TIMEOUT: Duration = Duration::from_millis(150);
const RECONNECT_HELLO_READ_TIMEOUT: Duration = Duration::from_millis(500);
const CLIENT_RECONNECT_ATTEMPT_TIMEOUT: Duration = Duration::from_millis(1500);
const CLIENT_RECONNECT_BACKOFF: Duration = Duration::from_millis(250);

/// Linux kernel `TCP_INFO` telemetry snapshot used for congestion detection on Wi-Fi links.
#[derive(Debug, Clone, Copy, Default)]
pub struct TcpInfoSnapshot {
    pub rtt_us: u32,
    pub unacked: u32,
    pub snd_cwnd: u32,
    pub total_retrans: u32,
}

#[cfg(target_os = "linux")]
pub fn read_tcp_info(fd: std::os::unix::io::RawFd) -> Option<TcpInfoSnapshot> {
    let mut info: libc::tcp_info = unsafe { std::mem::zeroed() };
    let mut len = std::mem::size_of::<libc::tcp_info>() as libc::socklen_t;
    let rc = unsafe {
        libc::getsockopt(
            fd,
            libc::IPPROTO_TCP,
            libc::TCP_INFO,
            (&mut info as *mut libc::tcp_info).cast::<libc::c_void>(),
            &mut len,
        )
    };
    if rc == 0 {
        Some(TcpInfoSnapshot {
            rtt_us: info.tcpi_rtt,
            unacked: info.tcpi_unacked,
            snd_cwnd: info.tcpi_snd_cwnd,
            total_retrans: info.tcpi_total_retrans,
        })
    } else {
        None
    }
}

#[cfg(not(target_os = "linux"))]
pub fn read_tcp_info(_fd: i32) -> Option<TcpInfoSnapshot> {
    None
}

/// Evaluate whether a `TCP_INFO` sample indicates severe Wi-Fi congestion warranting a stale-frame purge.
fn is_tcp_congested(prev: Option<TcpInfoSnapshot>, cur: TcpInfoSnapshot) -> bool {
    let retrans_delta = prev
        .map(|p| cur.total_retrans.saturating_sub(p.total_retrans))
        .unwrap_or(0);
    if retrans_delta >= 8 {
        return true;
    }
    // High RTT (> 45 ms) combined with nearly saturated congestion window (>= 85% in-flight)
    let high_rtt = cur.rtt_us >= 45_000;
    let saturated_cwnd =
        cur.snd_cwnd >= 4 && cur.unacked.saturating_mul(100) >= cur.snd_cwnd.saturating_mul(85);
    high_rtt && saturated_cwnd
}

struct QueuedVideoPacket {
    pkt: TransportPacket,
    enqueued_at: Instant,
}

#[derive(Default)]
struct VideoQueueInner {
    items: VecDeque<QueuedVideoPacket>,
    total_bytes: usize,
}

/// Bounded lossy video queue supporting `DropQueuedMediaData`-style purging & age inspection.
pub struct QueuedVideoQueue {
    inner: Mutex<VideoQueueInner>,
    notify: Notify,
    closed: AtomicBool,
}

impl QueuedVideoQueue {
    pub fn new() -> Self {
        Self {
            inner: Mutex::new(VideoQueueInner::default()),
            notify: Notify::new(),
            closed: AtomicBool::new(false),
        }
    }

    pub fn push(&self, pkt: TransportPacket) -> bool {
        if self.closed.load(Ordering::Acquire) {
            return false;
        }
        let sz = pkt.payload.len();
        let mut g = self.inner.lock().unwrap();
        if g.items.len() >= MAX_VIDEO_QUEUE_PACKETS
            || g.total_bytes.saturating_add(sz) > MAX_VIDEO_QUEUE_BYTES
        {
            return false;
        }
        g.total_bytes += sz;
        g.items.push_back(QueuedVideoPacket {
            pkt,
            enqueued_at: Instant::now(),
        });
        drop(g);
        self.notify.notify_one();
        true
    }

    fn try_pop(&self) -> Option<QueuedVideoPacket> {
        let mut g = self.inner.lock().unwrap();
        let item = g.items.pop_front()?;
        g.total_bytes = g.total_bytes.saturating_sub(item.pkt.payload.len());
        Some(item)
    }

    async fn pop_async(&self) -> Option<QueuedVideoPacket> {
        loop {
            let notified = self.notify.notified();
            tokio::pin!(notified);
            notified.as_mut().enable();
            if let Some(item) = self.try_pop() {
                return Some(item);
            }
            if self.closed.load(Ordering::Acquire) {
                return None;
            }
            notified.await;
        }
    }

    fn backlog(&self) -> (usize, u64) {
        let g = self.inner.lock().unwrap();
        let oldest_ms = g
            .items
            .front()
            .map_or(0, |q| q.enqueued_at.elapsed().as_millis() as u64);
        (g.items.len(), oldest_ms)
    }

    /// Purge all queued video packets (matches official `DropQueuedMediaData`).
    /// Returns `(dropped_packets, dropped_bytes, oldest_age_ms)`.
    pub fn purge_all(&self) -> (usize, usize, u64) {
        let now = Instant::now();
        let mut g = self.inner.lock().unwrap();
        let count = g.items.len();
        if count == 0 {
            return (0, 0, 0);
        }
        let oldest_ms = g
            .items
            .front()
            .map(|q| now.saturating_duration_since(q.enqueued_at).as_millis() as u64)
            .unwrap_or(0);
        let bytes = g.total_bytes;
        g.items.clear();
        g.total_bytes = 0;
        (count, bytes, oldest_ms)
    }

    /// If the head-of-queue video packet is older than `max_age`, purge all queued packets.
    pub fn purge_if_stale(&self, max_age: Duration) -> (usize, usize, u64) {
        let now = Instant::now();
        let mut g = self.inner.lock().unwrap();
        let is_stale = g
            .items
            .front()
            .is_some_and(|q| now.saturating_duration_since(q.enqueued_at) > max_age);
        if !is_stale {
            return (0, 0, 0);
        }
        let count = g.items.len();
        let oldest_ms = g
            .items
            .front()
            .map(|q| now.saturating_duration_since(q.enqueued_at).as_millis() as u64)
            .unwrap_or(0);
        let bytes = g.total_bytes;
        g.items.clear();
        g.total_bytes = 0;
        (count, bytes, oldest_ms)
    }

    pub fn close(&self) {
        self.closed.store(true, Ordering::Release);
        let _ = self.purge_all();
        self.notify.notify_waiters();
    }
}

impl Default for QueuedVideoQueue {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone)]
enum VideoTx {
    Mpsc(mpsc::Sender<TransportPacket>),
    Managed(Arc<QueuedVideoQueue>),
}

/// Handle for sending multiplexed packets to a connected peer (TCP or USB).
/// Uses a dedicated high-priority control/audio queue and a small bounded video queue
/// so congested video never head-of-line blocks KeepAlive, ClockSync, haptics, or audio.
#[derive(Clone)]
pub struct PeerSender {
    ctrl_tx: mpsc::Sender<TransportPacket>,
    video_tx: VideoTx,
    peer_addr: String,
    is_usb: bool,
    resync_rx: Option<watch::Receiver<u64>>,
}

impl PeerSender {
    pub fn new(
        ctrl_tx: mpsc::Sender<TransportPacket>,
        video_tx: mpsc::Sender<TransportPacket>,
        peer_addr: String,
        is_usb: bool,
    ) -> Self {
        Self {
            ctrl_tx,
            video_tx: VideoTx::Mpsc(video_tx),
            peer_addr,
            is_usb,
            resync_rx: None,
        }
    }

    fn new_managed(
        ctrl_tx: mpsc::Sender<TransportPacket>,
        video_queue: Arc<QueuedVideoQueue>,
        peer_addr: String,
        resync_rx: watch::Receiver<u64>,
    ) -> Self {
        Self {
            ctrl_tx,
            video_tx: VideoTx::Managed(video_queue),
            peer_addr,
            is_usb: false,
            resync_rx: Some(resync_rx),
        }
    }

    pub fn peer_addr(&self) -> &str {
        &self.peer_addr
    }

    pub fn is_usb(&self) -> bool {
        self.is_usb
    }

    /// Subscribe to transport keyframe-resync events (fired on `TCP_INFO` congestion purge or
    /// transparent `PRC1` TCP reconnect).
    pub fn subscribe_resync(&self) -> Option<watch::Receiver<u64>> {
        self.resync_rx.clone()
    }

    /// Explicitly drop all queued video frames (`DropQueuedMediaData` equivalent).
    /// Returns `(dropped_packets, dropped_bytes, oldest_age_ms)`.
    pub fn drop_queued_media(&self) -> (usize, usize, u64) {
        match &self.video_tx {
            VideoTx::Managed(q) => q.purge_all(),
            VideoTx::Mpsc(_) => (0, 0, 0),
        }
    }

    /// Send a packet reliably on the high-priority control/RPC queue.
    pub async fn send(&self, channel: u8, payload: Bytes) -> Result<()> {
        self.ctrl_tx
            .send(TransportPacket { channel, payload })
            .await
            .map_err(|_| anyhow::anyhow!("transport control channel closed"))
    }

    /// Non-blocking send on the control queue (for periodic KeepAlive/ClockSync so
    /// `PeerSession::run` can NEVER deadlock draining `in_rx` if USB/TCP OUT stalls).
    /// Returns `Err` only when the transport is closed; `Ok(false)` if congested.
    pub fn try_send_ctrl(&self, channel: u8, payload: Bytes) -> Result<bool> {
        match self.ctrl_tx.try_send(TransportPacket { channel, payload }) {
            Ok(()) => Ok(true),
            Err(mpsc::error::TrySendError::Full(_)) => Ok(false),
            Err(mpsc::error::TrySendError::Closed(_)) => {
                Err(anyhow::anyhow!("transport control channel closed"))
            }
        }
    }

    /// Non-blocking audio send that reserves headroom in `ctrl_tx` for RPC/KeepAlive
    /// (at most 16 queued 10ms audio frames = 160ms max audio latency) so audio bursts
    /// or brief USB OUT pauses can NEVER fill `ctrl_tx` or deadlock `PeerSession::run`.
    pub fn try_send_audio(&self, channel: u8, payload: Bytes) -> Result<bool> {
        if self.ctrl_tx.is_closed() {
            return Err(anyhow::anyhow!("transport control channel closed"));
        }
        // Keep >= 240 of 256 slots free for RPC / KeepAlive / ClockSync.
        if self.ctrl_tx.capacity() < 240 {
            return Ok(false);
        }
        self.try_send_ctrl(channel, payload)
    }

    /// Non-blocking send on the small bounded video queue (drops stale frame under congestion).
    pub fn try_send_video(&self, channel: u8, payload: Bytes) -> bool {
        match &self.video_tx {
            VideoTx::Mpsc(tx) => tx.try_send(TransportPacket { channel, payload }).is_ok(),
            VideoTx::Managed(q) => q.push(TransportPacket { channel, payload }),
        }
    }
}

/// Configure low-latency TCP socket options:
/// - `TCP_NODELAY` (disable Nagle's algorithm)
/// - 4 MiB send/recv buffers
/// - TCP KeepAlive (`idle=5s, interval=2s, retries=3`, matching `ConfigureSocketKeepAlive`)
/// - DSCP AF41 (`0x88`, RFC 8325 WMM Video AC_VI) + `SO_PRIORITY=5` (Linux equivalent of `TcpQosFlow`)
pub fn configure_tcp_stream(stream: &TcpStream) {
    let _ = stream.set_nodelay(true);
    let sock_ref = socket2::SockRef::from(stream);
    let _ = sock_ref.set_send_buffer_size(4 * 1024 * 1024);
    let _ = sock_ref.set_recv_buffer_size(4 * 1024 * 1024);
    let _ = sock_ref.set_keepalive(true);
    #[cfg(any(target_os = "linux", target_os = "android"))]
    {
        let ka = socket2::TcpKeepalive::new()
            .with_time(Duration::from_secs(5))
            .with_interval(Duration::from_secs(2))
            .with_retries(3);
        let _ = sock_ref.set_tcp_keepalive(&ka);

        use std::os::unix::io::AsRawFd;
        let fd = stream.as_raw_fd();
        // DSCP AF41 (34 << 2 = 0x88): maps to Wi-Fi WMM AC_VI (Video) on compliant routers
        let tos: libc::c_int = 34 << 2;
        match stream.local_addr() {
            Ok(SocketAddr::V4(_)) => unsafe {
                let _ = libc::setsockopt(
                    fd,
                    libc::IPPROTO_IP,
                    libc::IP_TOS,
                    (&tos as *const libc::c_int).cast::<libc::c_void>(),
                    std::mem::size_of::<libc::c_int>() as libc::socklen_t,
                );
            },
            Ok(SocketAddr::V6(v6)) => unsafe {
                let _ = libc::setsockopt(
                    fd,
                    libc::IPPROTO_IPV6,
                    libc::IPV6_TCLASS,
                    (&tos as *const libc::c_int).cast::<libc::c_void>(),
                    std::mem::size_of::<libc::c_int>() as libc::socklen_t,
                );
                if v6.ip().to_ipv4_mapped().is_some() {
                    let _ = libc::setsockopt(
                        fd,
                        libc::IPPROTO_IP,
                        libc::IP_TOS,
                        (&tos as *const libc::c_int).cast::<libc::c_void>(),
                        std::mem::size_of::<libc::c_int>() as libc::socklen_t,
                    );
                }
            },
            Err(_) => {}
        }
        // Best-effort Linux egress queueing priority (5 = WMM Video / interactive bulk)
        let prio: libc::c_int = 5;
        unsafe {
            let _ = libc::setsockopt(
                fd,
                libc::SOL_SOCKET,
                libc::SO_PRIORITY,
                (&prio as *const libc::c_int).cast::<libc::c_void>(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            );
        }
    }
}

/// Outcome of an atomic `PRC1` token lookup + rebind/registration in `TcpReconnectRegistry`.
enum RebindOutcome {
    /// Stream was delivered to an existing live session's rebind channel.
    Rebound,
    /// Existing live session's rebind channel is momentarily full; excess socket was dropped.
    Busy,
    /// No live session owned `token`; a new channel was atomically registered under the same lock.
    NewSession {
        stream: TcpStream,
        rebind_tx: mpsc::Sender<TcpStream>,
        rebind_rx: mpsc::Receiver<TcpStream>,
    },
}

/// Shared server-side registry mapping active `PRC1` reconnect tokens -> live TCP transport sessions.
/// Enables zero-interruption socket rebinding when an HMD reconnects within the 5s recovery window
/// (or reconnects proactively while the old socket is half-open after a Wi-Fi roam).
#[derive(Clone, Default)]
pub struct TcpReconnectRegistry {
    sessions: Arc<Mutex<HashMap<u64, mpsc::Sender<TcpStream>>>>,
}

impl TcpReconnectRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    fn unregister(&self, token: u64, tx: &mpsc::Sender<TcpStream>) {
        let mut g = self.sessions.lock().unwrap();
        if g.get(&token).is_some_and(|cur| cur.same_channel(tx)) {
            g.remove(&token);
        }
    }

    /// Atomically rebind `stream` to an existing live session for `token`, or register a new
    /// recoverable session under a single mutex acquisition (preventing TOCTOU duplicate sessions
    /// and ensuring `TrySendError::Full` never overwrites a live session).
    fn rebind_or_register(&self, token: u64, stream: TcpStream) -> RebindOutcome {
        let mut g = self.sessions.lock().unwrap();
        let stream = match g.get(&token) {
            Some(tx) => match tx.try_send(stream) {
                Ok(()) => return RebindOutcome::Rebound,
                Err(mpsc::error::TrySendError::Full(_)) => return RebindOutcome::Busy,
                Err(mpsc::error::TrySendError::Closed(s)) => s,
            },
            None => stream,
        };
        let (rebind_tx, rebind_rx) = mpsc::channel(2);
        g.insert(token, rebind_tx.clone());
        RebindOutcome::NewSession {
            stream,
            rebind_tx,
            rebind_rx,
        }
    }
}

enum ReconnectMode {
    Disabled,
    Server {
        token: u64,
        registry: TcpReconnectRegistry,
        rebind_tx: mpsc::Sender<TcpStream>,
        rebind_rx: mpsc::Receiver<TcpStream>,
    },
    Client {
        addr: SocketAddr,
        token: u64,
    },
}

enum SocketLoopExit {
    NetworkError,
    Rebound(TcpStream),
}

async fn write_reconnect_hello(stream: &mut TcpStream, token: u64, budget: Duration) -> Result<()> {
    let hello = encode_reconnect_hello(token);
    tokio::time::timeout(budget, stream.write_all(&hello))
        .await
        .context("PRC1 hello write timed out")??;
    Ok(())
}

/// Peek a newly accepted server TCP socket for the optional 17-byte `PRC1` reconnect hello
/// (matching `ps_base::TransportServerTcp3::PeekReconnectHello`).
///
/// - If the first byte is NOT `0xFE` (`CHANNEL_RECONNECT_HELLO`), returns immediately with `Ok(None)`
///   without consuming any bytes.
/// - If the first byte IS `0xFE`, reads and validates the 17-byte `PRC1` frame and returns `Ok(Some(token))`.
/// - If no bytes arrive within 150ms, returns `Ok(None)` so normal handshake proceeds without stalling.
pub async fn peek_reconnect_hello(stream: &mut TcpStream) -> Result<Option<u64>> {
    let mut first = [0u8; 1];
    match tokio::time::timeout(RECONNECT_HELLO_PEEK_TIMEOUT, stream.peek(&mut first)).await {
        Ok(Ok(0)) => anyhow::bail!("TCP peer closed before sending data"),
        Ok(Ok(_)) => {
            if first[0] != CHANNEL_RECONNECT_HELLO {
                return Ok(None);
            }
        }
        Ok(Err(e)) => return Err(e.into()),
        Err(_) => return Ok(None),
    }

    let mut frame = [0u8; 17];
    tokio::time::timeout(RECONNECT_HELLO_READ_TIMEOUT, stream.read_exact(&mut frame))
        .await
        .context("timed out reading 17-byte PRC1 reconnect hello")?
        .context("failed reading 17-byte PRC1 reconnect hello")?;

    let len = u32::from_be_bytes([frame[1], frame[2], frame[3], frame[4]]);
    if len != 12 {
        anyhow::bail!("invalid PRC1 reconnect hello length: {len}");
    }
    let token =
        parse_reconnect_hello(&frame[5..17]).context("invalid PRC1 reconnect hello payload")?;
    Ok(Some(token))
}

/// Accept a server TCP socket with `PRC1` reconnect-hello inspection and session rebinding.
///
/// - Returns `Ok(None)` if the socket was transparently rebound to an existing live `PeerSession`
///   (caller should NOT spawn a new `PeerSession`).
/// - Returns `Ok(Some((sender, rx)))` for a brand-new session.
pub async fn accept_tcp_with_reconnect(
    mut stream: TcpStream,
    peer_addr: SocketAddr,
    registry: TcpReconnectRegistry,
) -> Result<Option<(PeerSender, mpsc::Receiver<TransportPacket>)>> {
    let token = peek_reconnect_hello(&mut stream).await?;
    if let Some(tok) = token {
        if tok == 0 {
            debug!(
                peer = %peer_addr,
                "[reconnect-diag][server] ignoring zero PRC1 token; running session without reconnect rebind"
            );
            return Ok(Some(spawn_tcp_transport_internal(
                stream,
                peer_addr,
                ReconnectMode::Disabled,
            )));
        }
        match registry.rebind_or_register(tok, stream) {
            RebindOutcome::Rebound => {
                info!(
                    peer = %peer_addr,
                    token = format_args!("{tok:#018x}"),
                    "[reconnect-diag][server] transparently rebound TCP socket to existing session"
                );
                return Ok(None);
            }
            RebindOutcome::Busy => {
                warn!(
                    peer = %peer_addr,
                    token = format_args!("{tok:#018x}"),
                    "[reconnect-diag][server] reconnect burst dropped (rebind queue busy for active session)"
                );
                return Ok(None);
            }
            RebindOutcome::NewSession {
                stream: s,
                rebind_tx,
                rebind_rx,
            } => {
                debug!(
                    peer = %peer_addr,
                    token = format_args!("{tok:#018x}"),
                    "[reconnect-diag][server] creating new recoverable TCP session"
                );
                let pair = spawn_tcp_transport_internal(
                    s,
                    peer_addr,
                    ReconnectMode::Server {
                        token: tok,
                        registry,
                        rebind_tx,
                        rebind_rx,
                    },
                );
                return Ok(Some(pair));
            }
        }
    }

    Ok(Some(spawn_tcp_transport_internal(
        stream,
        peer_addr,
        ReconnectMode::Disabled,
    )))
}

/// Split a `TcpStream` into a `PeerSender` and an incoming `mpsc::Receiver<TransportPacket>`
/// with DSCP QoS, TCP keepalive, `TCP_INFO` congestion purging, and keyframe resync.
pub fn spawn_tcp_transport(
    stream: TcpStream,
    peer_addr: SocketAddr,
) -> (PeerSender, mpsc::Receiver<TransportPacket>) {
    spawn_tcp_transport_internal(stream, peer_addr, ReconnectMode::Disabled)
}

/// Dial an HMD's TCP service port with automatic 17-byte `PRC1` reconnect hello & 5s transparent recovery.
pub async fn connect_tcp(
    addr: SocketAddr,
) -> Result<(PeerSender, mpsc::Receiver<TransportPacket>)> {
    connect_tcp_with_recovery(addr, true).await
}

/// Older peers require a channel-0 RPC first and never negotiate a recovery token.
pub(crate) async fn connect_tcp_with_recovery(
    addr: SocketAddr,
    enable_prc1: bool,
) -> Result<(PeerSender, mpsc::Receiver<TransportPacket>)> {
    let mut stream = TcpStream::connect(addr)
        .await
        .with_context(|| format!("connecting to PICO HMD at {addr}"))?;
    configure_tcp_stream(&stream);
    if !enable_prc1 {
        info!(peer = %addr, "Wi-Fi RPC-first handshake (PRC1 disabled)");
        return Ok(spawn_tcp_transport(stream, addr));
    }
    let token = generate_reconnect_token();
    write_reconnect_hello(&mut stream, token, CLIENT_RECONNECT_ATTEMPT_TIMEOUT)
        .await
        .with_context(|| format!("sending initial PRC1 reconnect hello to {addr}"))?;
    debug!(
        peer = %addr,
        token = format_args!("{token:#018x}"),
        "[reconnect-diag][client] sent initial PRC1 reconnect hello"
    );
    Ok(spawn_tcp_transport_internal(
        stream,
        addr,
        ReconnectMode::Client { addr, token },
    ))
}

fn generate_reconnect_token() -> u64 {
    let b = *Uuid::new_v4().as_bytes();
    let v = u64::from_be_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]);
    if v == 0 { 1 } else { v }
}

fn bump_resync(resync_tx: &watch::Sender<u64>) {
    let next = resync_tx.borrow().wrapping_add(1);
    let _ = resync_tx.send(next);
}

#[cfg(target_os = "linux")]
fn write_half_raw_fd(w: &OwnedWriteHalf) -> std::os::unix::io::RawFd {
    use std::os::unix::io::AsRawFd;
    w.as_ref().as_raw_fd()
}

#[cfg(not(target_os = "linux"))]
fn write_half_raw_fd(_w: &OwnedWriteHalf) -> i32 {
    -1
}

#[derive(Default)]
struct VideoWriteStats {
    packets: u64,
    wire_bytes: u64,
    queue_total: Duration,
    queue_max: Duration,
    write_total: Duration,
    write_max: Duration,
    slow_writes: u64,
}

impl VideoWriteStats {
    fn record(&mut self, bytes: usize, wait: Duration, write: Duration) {
        self.packets += 1;
        self.wire_bytes += bytes as u64;
        self.queue_total += wait;
        self.queue_max = self.queue_max.max(wait);
        self.write_total += write;
        self.write_max = self.write_max.max(write);
        self.slow_writes += u64::from(write >= SLOW_WRITE_THRESHOLD);
    }

    fn report(&self, peer: &str, elapsed: Duration) {
        if self.packets == 0 {
            return;
        }
        info!(
            peer,
            window_ms = elapsed.as_millis() as u64,
            packets = self.packets,
            wire_bytes = self.wire_bytes,
            mbps = self.wire_bytes as f64 * 8e-6 / elapsed.as_secs_f64(),
            queue_avg_us = self.queue_total.as_micros() as u64 / self.packets,
            queue_max_us = self.queue_max.as_micros() as u64,
            write_avg_us = self.write_total.as_micros() as u64 / self.packets,
            write_max_us = self.write_max.as_micros() as u64,
            slow_writes = self.slow_writes,
            "TCP video write stats"
        );
    }
}

async fn run_writer_half(
    mut writer: OwnedWriteHalf,
    mut ctrl_rx: mpsc::Receiver<TransportPacket>,
    video_queue: Arc<QueuedVideoQueue>,
    resync_tx: watch::Sender<u64>,
    mut cancel_rx: watch::Receiver<bool>,
    peer_addr: String,
) -> (mpsc::Receiver<TransportPacket>, bool) {
    let raw_fd = write_half_raw_fd(&writer);
    let mut frame_buf = BytesMut::with_capacity(64 * 1024);
    let mut tcp_tick = tokio::time::interval(TCP_INFO_POLL_INTERVAL);
    tcp_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    let mut prev_info: Option<TcpInfoSnapshot> = None;
    let mut last_purge: Option<Instant> = None;
    let mut last_slow_write_log: Option<Instant> = None;
    let mut stats = VideoWriteStats::default();
    let mut stats_started = Instant::now();
    let mut session_closed = false;

    loop {
        let (pkt, video_wait) = tokio::select! {
            biased;
            res = cancel_rx.changed() => {
                if res.is_err() || *cancel_rx.borrow() {
                    break;
                }
                continue;
            }
            c = ctrl_rx.recv() => match c {
                Some(p) => (p, None),
                None => {
                    session_closed = true;
                    break;
                }
            },
            _ = tcp_tick.tick() => {
                let elapsed = stats_started.elapsed();
                if elapsed >= VIDEO_STATS_INTERVAL {
                    stats.report(&peer_addr, elapsed);
                    stats = VideoWriteStats::default();
                    stats_started = Instant::now();
                }
                // 1. Drop stale queued video if head-of-queue aged past 120ms
                let (stale_cnt, stale_bytes, oldest_ms) = video_queue.purge_if_stale(STALE_VIDEO_AGE);
                if stale_cnt > 0 {
                    warn!(
                        peer = %peer_addr,
                        dropped = stale_cnt,
                        bytes = stale_bytes,
                        oldest_age_ms = oldest_ms,
                        resync_reason = "tcp_stale_queue",
                        tcp_info = ?read_tcp_info(raw_fd),
                        "[ABR] purged stale queued video frames"
                    );
                    last_purge = Some(Instant::now());
                    bump_resync(&resync_tx);
                    continue;
                }
                // 2. Poll Linux kernel TCP_INFO for RTT/cwnd saturation or retransmit spikes
                if let Some(cur) = read_tcp_info(raw_fd) {
                    let cooldown_ok = last_purge.is_none_or(|t| t.elapsed() >= TCP_PURGE_COOLDOWN);
                    if is_tcp_congested(prev_info, cur) && cooldown_ok {
                        let (cnt, bytes, oldest) = video_queue.purge_all();
                        if cnt > 0 {
                            warn!(
                                peer = %peer_addr,
                                rtt_ms = cur.rtt_us / 1000,
                                unacked = cur.unacked,
                                cwnd = cur.snd_cwnd,
                                retrans = cur.total_retrans,
                                dropped = cnt,
                                bytes,
                                oldest_age_ms = oldest,
                                resync_reason = "tcp_congestion_purge",
                                "[ABR] TCP_INFO congestion detected; purged queued media & requesting keyframe"
                            );
                            last_purge = Some(Instant::now());
                            bump_resync(&resync_tx);
                        }
                    }
                    prev_info = Some(cur);
                }
                continue;
            }
            v = video_queue.pop_async() => match v {
                Some(q) => {
                    let wait = q.enqueued_at.elapsed();
                    if wait > STALE_VIDEO_AGE {
                        let (extra, extra_bytes, _) = video_queue.purge_all();
                        warn!(
                            peer = %peer_addr,
                            dropped = extra + 1,
                            bytes = extra_bytes + q.pkt.payload.len(),
                            oldest_age_ms = wait.as_millis() as u64,
                            channel = q.pkt.channel,
                            resync_reason = "tcp_stale_queue",
                            tcp_info = ?read_tcp_info(raw_fd),
                            "[ABR] dropped stale video frame(s) & requesting keyframe"
                        );
                        last_purge = Some(Instant::now());
                        bump_resync(&resync_tx);
                        continue;
                    }
                    (q.pkt, Some(wait))
                }
                None => {
                    session_closed = true;
                    break;
                }
            },
        };

        frame_buf.clear();
        if let Err(e) = encode_packet(pkt.channel, &pkt.payload, &mut frame_buf) {
            warn!(peer = %peer_addr, "encode error: {e}");
            continue;
        }
        trace!(
            peer = %peer_addr,
            channel = pkt.channel,
            len = pkt.payload.len(),
            "TCP TX"
        );

        let write_timeout = if video_wait.is_some() {
            VIDEO_WRITE_TIMEOUT
        } else {
            OTHER_WRITE_TIMEOUT
        };
        let write_started = Instant::now();
        // write_all may already have emitted a prefix. Never reuse this socket
        // after cancellation or timeout; the supervisor must replace both halves.
        let write_res = tokio::select! {
            biased;
            _ = cancel_rx.wait_for(|&cancel| cancel) => {
                debug!(peer = %peer_addr, "[reconnect-diag] cancelled in-flight TCP write");
                break;
            }
            res = tokio::time::timeout(write_timeout, writer.write_all(&frame_buf)) => match res {
                Ok(result) => result,
                Err(_) => {
                    let (video_queue_depth, oldest_age_ms) = video_queue.backlog();
                    warn!(
                        peer = %peer_addr,
                        channel = pkt.channel,
                        bytes = frame_buf.len(),
                        write_ms = write_started.elapsed().as_millis() as u64,
                        video_wait_ms = video_wait.map(|d| d.as_millis() as u64),
                        video_queue_depth,
                        oldest_age_ms,
                        tcp_info = ?read_tcp_info(raw_fd),
                        "[reconnect-diag] TCP write timed out; closing socket"
                    );
                    break;
                }
            },
        };
        let write_elapsed = write_started.elapsed();
        if write_elapsed >= SLOW_WRITE_THRESHOLD
            && last_slow_write_log.is_none_or(|t| t.elapsed() >= SLOW_WRITE_LOG_INTERVAL)
        {
            last_slow_write_log = Some(Instant::now());
            let (video_queue_depth, oldest_age_ms) = video_queue.backlog();
            warn!(
                peer = %peer_addr,
                channel = pkt.channel,
                bytes = frame_buf.len(),
                write_ms = write_elapsed.as_millis() as u64,
                video_wait_ms = video_wait.map(|d| d.as_millis() as u64),
                video_queue_depth,
                oldest_age_ms,
                tcp_info = ?read_tcp_info(raw_fd),
                error = ?write_res.as_ref().err(),
                "slow TCP write"
            );
        }
        if let Err(e) = write_res {
            debug!(peer = %peer_addr, "TCP write error: {e}");
            break;
        }
        if let Some(wait) = video_wait {
            stats.record(frame_buf.len(), wait, write_elapsed);
        }
    }

    if session_closed {
        let _ = writer.shutdown().await;
    }
    (ctrl_rx, session_closed)
}

async fn run_reader_half(
    mut reader: OwnedReadHalf,
    in_tx: mpsc::Sender<TransportPacket>,
    mut cancel_rx: watch::Receiver<bool>,
    peer_addr: String,
) -> (mpsc::Sender<TransportPacket>, bool) {
    let mut dec = PacketDecoder::new();
    let mut tmp = vec![0u8; 64 * 1024];
    let mut session_closed = false;

    loop {
        let read_res = tokio::select! {
            biased;
            res = cancel_rx.changed() => {
                if res.is_err() || *cancel_rx.borrow() {
                    break;
                }
                continue;
            }
            _ = in_tx.closed() => {
                debug!(peer = %peer_addr, "TCP session dropped receiver, closing reader");
                session_closed = true;
                break;
            }
            res = reader.read(&mut tmp) => res,
        };

        match read_res {
            Ok(0) => {
                debug!(peer = %peer_addr, "TCP peer closed connection");
                break;
            }
            Ok(n) => {
                dec.push(&tmp[..n]);
                loop {
                    match dec.decode_next() {
                        Ok(Some(pkt)) => {
                            if pkt.channel == CHANNEL_RECONNECT_HELLO {
                                if let Ok(token) = parse_reconnect_hello(&pkt.payload) {
                                    debug!(
                                        peer = %peer_addr,
                                        token = format_args!("{token:#018x}"),
                                        "received PRC1 reconnect hello"
                                    );
                                }
                                continue;
                            }
                            trace!(
                                peer = %peer_addr,
                                channel = pkt.channel,
                                len = pkt.payload.len(),
                                "TCP RX"
                            );
                            let send_res = tokio::select! {
                                biased;
                                _ = cancel_rx.wait_for(|&c| c) => {
                                    return (in_tx, false);
                                }
                                res = in_tx.send(pkt) => res,
                            };
                            if send_res.is_err() {
                                return (in_tx, true);
                            }
                        }
                        Ok(None) => break,
                        Err(e) => {
                            warn!(peer = %peer_addr, "TCP framing error: {e}");
                            return (in_tx, false);
                        }
                    }
                }
            }
            Err(e) => {
                debug!(peer = %peer_addr, "TCP read error: {e}");
                break;
            }
        }
    }

    (in_tx, session_closed)
}

fn spawn_tcp_transport_internal(
    stream: TcpStream,
    peer_addr: SocketAddr,
    mut mode: ReconnectMode,
) -> (PeerSender, mpsc::Receiver<TransportPacket>) {
    let (ctrl_tx, mut ctrl_rx) = mpsc::channel::<TransportPacket>(256);
    let video_queue = Arc::new(QueuedVideoQueue::new());
    let (in_tx, in_rx) = mpsc::channel::<TransportPacket>(256);
    let (resync_tx, resync_rx) = watch::channel(0u64);
    let addr_str = peer_addr.to_string();

    let vq_sup = Arc::clone(&video_queue);
    let addr_sup = addr_str.clone();
    tokio::spawn(async move {
        let mut cur_stream = stream;
        let mut cur_in_tx = in_tx;
        let mut fast_fail_streak: u32 = 0;

        loop {
            let conn_started_at = Instant::now();
            configure_tcp_stream(&cur_stream);
            let (reader, writer) = cur_stream.into_split();
            let (cancel_tx, cancel_rx) = watch::channel(false);

            let mut w_handle = tokio::spawn(run_writer_half(
                writer,
                ctrl_rx,
                Arc::clone(&vq_sup),
                resync_tx.clone(),
                cancel_rx.clone(),
                addr_sup.clone(),
            ));
            let mut r_handle = tokio::spawn(run_reader_half(
                reader,
                cur_in_tx,
                cancel_rx,
                addr_sup.clone(),
            ));

            // Wait until reader exits, writer exits, OR a proactive server-side PRC1 rebind arrives
            let exit_reason: SocketLoopExit;
            let (w_res, r_res) = match &mut mode {
                ReconnectMode::Server { rebind_rx, .. } => {
                    tokio::select! {
                        w = &mut w_handle => {
                            let _ = cancel_tx.send(true);
                            let r = r_handle.await;
                            exit_reason = SocketLoopExit::NetworkError;
                            (w, r)
                        }
                        r = &mut r_handle => {
                            let _ = cancel_tx.send(true);
                            let w = w_handle.await;
                            exit_reason = SocketLoopExit::NetworkError;
                            (w, r)
                        }
                        Some(new_stream) = rebind_rx.recv() => {
                            let _ = cancel_tx.send(true);
                            let w = w_handle.await;
                            let r = r_handle.await;
                            exit_reason = SocketLoopExit::Rebound(new_stream);
                            (w, r)
                        }
                    }
                }
                _ => {
                    tokio::select! {
                        w = &mut w_handle => {
                            let _ = cancel_tx.send(true);
                            let r = r_handle.await;
                            exit_reason = SocketLoopExit::NetworkError;
                            (w, r)
                        }
                        r = &mut r_handle => {
                            let _ = cancel_tx.send(true);
                            let w = w_handle.await;
                            exit_reason = SocketLoopExit::NetworkError;
                            (w, r)
                        }
                    }
                }
            };

            let (returned_ctrl, w_closed) = match w_res {
                Ok(pair) => pair,
                Err(_) => break,
            };
            let (returned_in, r_closed) = match r_res {
                Ok(pair) => pair,
                Err(_) => break,
            };
            ctrl_rx = returned_ctrl;
            cur_in_tx = returned_in;

            if w_closed || r_closed || cur_in_tx.is_closed() {
                break;
            }

            if conn_started_at.elapsed() < Duration::from_millis(500) {
                fast_fail_streak = fast_fail_streak.saturating_add(1);
            } else {
                fast_fail_streak = 0;
            }
            if fast_fail_streak >= 3 && matches!(mode, ReconnectMode::Client { .. }) {
                warn!(
                    peer = %addr_sup,
                    streak = fast_fail_streak,
                    "[reconnect-diag][client] peer immediately rejected PRC1 reconnect repeatedly; closing stale session"
                );
                break;
            }

            // Purge stale queued video frames before any reconnect attempt (matches DropQueuedMediaData)
            let (dropped, dropped_bytes, oldest_ms) = vq_sup.purge_all();
            if dropped > 0 {
                debug!(
                    peer = %addr_sup,
                    dropped,
                    bytes = dropped_bytes,
                    oldest_age_ms = oldest_ms,
                    "[reconnect-diag] purged queued video frames on socket transition"
                );
            }

            match exit_reason {
                SocketLoopExit::Rebound(new_stream) => {
                    info!(
                        peer = %addr_sup,
                        resync_reason = "tcp_reconnect",
                        "[reconnect-diag][server] switched live session to proactive rebound socket"
                    );
                    cur_stream = new_stream;
                    bump_resync(&resync_tx);
                    continue;
                }
                SocketLoopExit::NetworkError => {}
            }

            // Enter 5-second transparent recovery window (official TransportClientTcp3 / TransportSessionTcp3)
            match &mut mode {
                ReconnectMode::Disabled => break,
                ReconnectMode::Server {
                    token, rebind_rx, ..
                } => {
                    warn!(
                        peer = %addr_sup,
                        token = format_args!("{:#018x}", *token),
                        "[reconnect-diag][server] transient TCP error, waiting up to 5s for PRC1 rebind"
                    );
                    let recovered = tokio::select! {
                        _ = cur_in_tx.closed() => None,
                        res = tokio::time::timeout(RECOVERY_WINDOW, rebind_rx.recv()) => {
                            res.ok().flatten()
                        }
                    };
                    if let Some(new_stream) = recovered {
                        info!(
                            peer = %addr_sup,
                            token = format_args!("{:#018x}", *token),
                            resync_reason = "tcp_reconnect",
                            "[reconnect-diag][server] transparent TCP recovery succeeded"
                        );
                        cur_stream = new_stream;
                        bump_resync(&resync_tx);
                        continue;
                    } else {
                        warn!(
                            peer = %addr_sup,
                            token = format_args!("{:#018x}", *token),
                            "[reconnect-diag][server] 5s recovery window expired, closing session"
                        );
                        break;
                    }
                }
                ReconnectMode::Client { addr, token } => {
                    warn!(
                        peer = %addr,
                        token = format_args!("{:#018x}", *token),
                        "[reconnect-diag][client] transient TCP error, attempting PRC1 reconnect within 5s"
                    );
                    let deadline = tokio::time::Instant::now() + RECOVERY_WINDOW;
                    let mut reconnected: Option<TcpStream> = None;
                    while tokio::time::Instant::now() < deadline && !cur_in_tx.is_closed() {
                        let remain =
                            deadline.saturating_duration_since(tokio::time::Instant::now());
                        let attempt_timeout = remain.min(CLIENT_RECONNECT_ATTEMPT_TIMEOUT);
                        if attempt_timeout.is_zero() {
                            break;
                        }
                        let dial = tokio::select! {
                            _ = cur_in_tx.closed() => break,
                            res = tokio::time::timeout(attempt_timeout, TcpStream::connect(*addr)) => res,
                        };
                        match dial {
                            Ok(Ok(mut s)) => {
                                configure_tcp_stream(&s);
                                let budget = deadline
                                    .saturating_duration_since(tokio::time::Instant::now())
                                    .min(CLIENT_RECONNECT_ATTEMPT_TIMEOUT);
                                if write_reconnect_hello(&mut s, *token, budget).await.is_ok() {
                                    reconnected = Some(s);
                                    break;
                                }
                            }
                            Ok(Err(e)) => {
                                debug!(peer = %addr, "reconnect attempt failed: {e}");
                            }
                            Err(_) => {
                                debug!(peer = %addr, "reconnect attempt timed out");
                            }
                        }
                        let sleep_dur = CLIENT_RECONNECT_BACKOFF
                            .min(deadline.saturating_duration_since(tokio::time::Instant::now()));
                        if sleep_dur.is_zero() {
                            break;
                        }
                        tokio::select! {
                            _ = cur_in_tx.closed() => break,
                            _ = tokio::time::sleep(sleep_dur) => {}
                        }
                    }

                    if let Some(new_stream) = reconnected {
                        info!(
                            peer = %addr,
                            token = format_args!("{:#018x}", *token),
                            resync_reason = "tcp_reconnect",
                            "[reconnect-diag][client] transparent TCP reconnect succeeded"
                        );
                        cur_stream = new_stream;
                        bump_resync(&resync_tx);
                        continue;
                    } else {
                        warn!(
                            peer = %addr,
                            token = format_args!("{:#018x}", *token),
                            "[reconnect-diag][client] 5s recovery budget exhausted, closing session"
                        );
                        break;
                    }
                }
            }
        }

        // Clean teardown: unregister reconnect token and close video queue
        if let ReconnectMode::Server {
            token,
            registry,
            rebind_tx,
            ..
        } = mode
        {
            registry.unregister(token, &rebind_tx);
        }
        vq_sup.close();
    });

    (
        PeerSender::new_managed(ctrl_tx, video_queue, addr_str, resync_rx),
        in_rx,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::net::TcpListener;

    #[test]
    fn video_stats_accumulate_completed_writes() {
        let mut stats = VideoWriteStats::default();
        stats.record(500, Duration::from_millis(4), Duration::from_millis(1));
        stats.record(800, Duration::from_millis(2), SLOW_WRITE_THRESHOLD);
        assert_eq!(stats.packets, 2);
        assert_eq!(stats.wire_bytes, 1300);
        assert_eq!(stats.slow_writes, 1);
        assert_eq!(stats.queue_total, Duration::from_millis(6));
        assert_eq!(stats.queue_max, Duration::from_millis(4));
        assert_eq!(
            stats.write_total,
            SLOW_WRITE_THRESHOLD + Duration::from_millis(1)
        );
        assert_eq!(stats.write_max, SLOW_WRITE_THRESHOLD);
    }

    #[tokio::test]
    async fn stalled_partial_video_write_exits_for_recovery_without_consuming_control() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let mut client = TcpStream::connect(addr).await.unwrap();
        let (server, _) = listener.accept().await.unwrap();
        socket2::SockRef::from(&server)
            .set_send_buffer_size(4096)
            .unwrap();
        socket2::SockRef::from(&client)
            .set_recv_buffer_size(4096)
            .unwrap();
        let (_reader, writer) = server.into_split();
        let (ctrl_tx, ctrl_rx) = mpsc::channel(1);
        let (resync_tx, _resync_rx) = watch::channel(0);
        let (_cancel_tx, cancel_rx) = watch::channel(false);
        let queue = Arc::new(QueuedVideoQueue::new());
        assert!(queue.push(TransportPacket {
            channel: 2,
            payload: Bytes::from(vec![1; 2 * 1024 * 1024]),
        }));
        let task = tokio::spawn(run_writer_half(
            writer,
            ctrl_rx,
            queue,
            resync_tx,
            cancel_rx,
            addr.to_string(),
        ));
        // Read only the channel byte so the rest of the frame stalls mid-write.
        let channel = tokio::time::timeout(Duration::from_secs(1), client.read_u8())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(channel, 2);
        ctrl_tx
            .try_send(TransportPacket {
                channel: 1,
                payload: Bytes::new(),
            })
            .unwrap();
        let (mut remaining, closed) =
            tokio::time::timeout(VIDEO_WRITE_TIMEOUT + Duration::from_secs(1), task)
                .await
                .unwrap()
                .unwrap();
        assert!(!closed, "supervisor should attempt recovery");
        assert_eq!(remaining.try_recv().unwrap().channel, 1);
    }

    #[test]
    fn tcp_info_congestion_heuristic_detects_retrans_and_saturation() {
        let base = TcpInfoSnapshot {
            rtt_us: 8_000,
            unacked: 4,
            snd_cwnd: 32,
            total_retrans: 10,
        };
        let healthy = TcpInfoSnapshot {
            rtt_us: 12_000,
            unacked: 10,
            snd_cwnd: 32,
            total_retrans: 12,
        };
        assert!(!is_tcp_congested(Some(base), healthy));

        let retrans_spike = TcpInfoSnapshot {
            rtt_us: 15_000,
            unacked: 8,
            snd_cwnd: 32,
            total_retrans: 20, // delta = 10 >= 8
        };
        assert!(is_tcp_congested(Some(base), retrans_spike));

        let cwnd_saturated = TcpInfoSnapshot {
            rtt_us: 55_000, // 55ms RTT
            unacked: 29,
            snd_cwnd: 32, // 90.6% in-flight
            total_retrans: 10,
        };
        assert!(is_tcp_congested(Some(base), cwnd_saturated));
    }

    #[test]
    fn queued_video_queue_purge_all_and_stale() {
        let q = QueuedVideoQueue::new();
        for i in 0..4u8 {
            assert!(q.push(TransportPacket {
                channel: 3,
                payload: Bytes::from(vec![i; 1024]),
            }));
        }
        assert_eq!(q.backlog().0, 4);
        let (cnt, bytes, _) = q.purge_all();
        assert_eq!(q.backlog(), (0, 0));
        assert_eq!(cnt, 4);
        assert_eq!(bytes, 4096);
        assert!(q.try_pop().is_none());
    }

    #[tokio::test]
    async fn transparent_prc1_reconnect_preserves_session() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let registry = TcpReconnectRegistry::new();

        // Spawn server accept loop using accept_tcp_with_reconnect
        let reg_srv = registry.clone();
        let (srv_sess_tx, mut srv_sess_rx) = mpsc::channel(4);
        let srv_task = tokio::spawn(async move {
            loop {
                let Ok((stream, peer)) = listener.accept().await else {
                    break;
                };
                let r = reg_srv.clone();
                let stx = srv_sess_tx.clone();
                tokio::spawn(async move {
                    if let Ok(Some(pair)) = accept_tcp_with_reconnect(stream, peer, r).await {
                        let _ = stx.send(pair).await;
                    }
                });
            }
        });

        // Client connects with initial PRC1 token
        let token = 0x1122_3344_5566_7788u64;
        let mut c1 = TcpStream::connect(addr).await.unwrap();
        c1.write_all(&encode_reconnect_hello(token)).await.unwrap();
        let mut wire = BytesMut::new();
        encode_packet(0, b"msg-before-drop", &mut wire).unwrap();
        c1.write_all(&wire).await.unwrap();

        let (srv_sender, mut srv_rx) =
            tokio::time::timeout(Duration::from_secs(2), srv_sess_rx.recv())
                .await
                .unwrap()
                .unwrap();
        let mut resync_rx = srv_sender.subscribe_resync().unwrap();
        let p1 = tokio::time::timeout(Duration::from_secs(2), srv_rx.recv())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(&p1.payload[..], b"msg-before-drop");

        // Simulate abrupt Wi-Fi drop on client socket #1
        drop(c1);
        tokio::time::sleep(Duration::from_millis(80)).await;

        // Client reconnects on a brand-new TCP socket with the SAME PRC1 token
        let mut c2 = TcpStream::connect(addr).await.unwrap();
        c2.write_all(&encode_reconnect_hello(token)).await.unwrap();
        wire.clear();
        encode_packet(0, b"msg-after-reconnect", &mut wire).unwrap();
        c2.write_all(&wire).await.unwrap();

        // Same existing session receives post-reconnect packet & triggers keyframe resync!
        let p2 = tokio::time::timeout(Duration::from_secs(2), srv_rx.recv())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(&p2.payload[..], b"msg-after-reconnect");
        assert!(*resync_rx.borrow_and_update() >= 1);

        // Server reply also arrives on client socket #2
        srv_sender
            .send(0, Bytes::from_static(b"reply-on-c2"))
            .await
            .unwrap();
        let mut dec = PacketDecoder::new();
        let mut buf = [0u8; 256];
        let n = tokio::time::timeout(Duration::from_secs(2), c2.read(&mut buf))
            .await
            .unwrap()
            .unwrap();
        dec.push(&buf[..n]);
        let reply = dec.decode_next().unwrap().unwrap();
        assert_eq!(&reply.payload[..], b"reply-on-c2");

        // No second PeerSession was created
        assert!(srv_sess_rx.try_recv().is_err());

        drop(c2);
        drop(srv_rx);
        srv_task.abort();
    }

    #[tokio::test]
    async fn rpc_first_dial_starts_with_connect_peer_service() {
        use crate::proto::ps_rpc::{ConnectPeerServiceReq, Request};
        use crate::session::{PeerSession, ServerConfig};
        use crate::vr::session::VrTrackingHub;
        use prost::Message;

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let (tx, rx) = connect_tcp_with_recovery(addr, false).await.unwrap();
        let (mut socket, _) = listener.accept().await.unwrap();
        let session = PeerSession::new(ServerConfig::default(), tx, VrTrackingHub::new())
            .with_rpc_first_dial(true);
        let task = tokio::spawn(session.run(rx, true));
        tokio::time::timeout(Duration::from_secs(3), async {
            assert_eq!(socket.read_u8().await.unwrap(), 0);
            let len = socket.read_u32().await.unwrap() as usize;
            assert!((2..=65536).contains(&len));
            let mut payload = vec![0; len];
            socket.read_exact(&mut payload).await.unwrap();
            assert_eq!(payload[0], 0x30);
            let rpc = Request::decode(&payload[1..]).unwrap();
            assert_eq!(rpc.cmd_id, 101);
            let req = ConnectPeerServiceReq::decode(&rpc.body[..]).unwrap();
            assert!(req.device_info.is_some() && req.service_info.is_some());
            assert!(!req.connection_id.is_empty());
        })
        .await
        .unwrap();
        task.abort();
    }

    #[tokio::test]
    async fn client_connect_tcp_recovers_transparently_with_prc1() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        // Accept initial connection, verify PRC1 + first msg, then forcibly close it,
        // then accept the automatic reconnect socket with the SAME PRC1 token!
        let srv = tokio::spawn(async move {
            let (mut s1, _) = listener.accept().await.unwrap();
            let tok1 = peek_reconnect_hello(&mut s1)
                .await
                .unwrap()
                .expect("initial PRC1 token");
            let mut dec = PacketDecoder::new();
            let mut buf = [0u8; 256];
            let n = s1.read(&mut buf).await.unwrap();
            dec.push(&buf[..n]);
            let p1 = dec.decode_next().unwrap().unwrap();
            assert_eq!(&p1.payload[..], b"hello-1");
            // Drop socket #1 to trigger client-side 5s transparent recovery
            drop(s1);

            let (mut s2, _) = tokio::time::timeout(Duration::from_secs(3), listener.accept())
                .await
                .unwrap()
                .unwrap();
            let tok2 = peek_reconnect_hello(&mut s2)
                .await
                .unwrap()
                .expect("reconnect PRC1 token");
            assert_eq!(tok1, tok2);

            let mut wire = BytesMut::new();
            encode_packet(0, b"welcome-back", &mut wire).unwrap();
            s2.write_all(&wire).await.unwrap();
            tokio::time::sleep(Duration::from_millis(100)).await;
        });

        let (client_tx, mut client_rx) = connect_tcp(addr).await.unwrap();
        let mut resync_rx = client_tx.subscribe_resync().unwrap();
        client_tx
            .send(0, Bytes::from_static(b"hello-1"))
            .await
            .unwrap();

        let back = tokio::time::timeout(Duration::from_secs(3), client_rx.recv())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(&back.payload[..], b"welcome-back");
        assert!(*resync_rx.borrow_and_update() >= 1);

        drop(client_rx);
        srv.await.unwrap();
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn linux_tcp_qos_and_tcp_info_work_on_loopback() {
        use std::os::unix::io::AsRawFd;
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let accept_task = tokio::spawn(async move { listener.accept().await.unwrap() });
        let client = TcpStream::connect(addr).await.unwrap();
        let (_server, _) = accept_task.await.unwrap();

        configure_tcp_stream(&client);
        let info =
            read_tcp_info(client.as_raw_fd()).expect("TCP_INFO should succeed on Linux socket");
        assert!(info.snd_cwnd > 0);
    }
}
