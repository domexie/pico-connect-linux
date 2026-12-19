//! Unprivileged end of pico-kms-helper's private KMS2 socket. No DRM device or
//! elevated credentials are ever passed into the GStreamer process.
use std::{
    env, io, mem,
    os::fd::{AsRawFd, FromRawFd, IntoRawFd, OwnedFd},
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use gst::{glib::translate::*, prelude::*};
use gstreamer as gst;
use gstreamer_video as video;
use socket2::{Domain, Socket, Type};

#[link(name = "gstallocators-1.0")]
unsafe extern "C" {
    fn gst_dmabuf_allocator_new() -> *mut gst::ffi::GstAllocator;
    fn gst_dmabuf_allocator_alloc(
        allocator: *mut gst::ffi::GstAllocator,
        fd: libc::c_int,
        size: usize,
    ) -> *mut gst::ffi::GstMemory;
}

pub(super) fn valid_connector(name: &str) -> bool {
    name.strip_prefix("eDP-")
        .and_then(|n| n.parse::<u32>().ok())
        .is_some_and(|n| n > 0 && name == format!("eDP-{n}"))
}

pub fn attach(pipeline: &gst::Element) -> Result<()> {
    let Some(src) = pipeline
        .downcast_ref::<gst::Bin>()
        .and_then(|bin| bin.by_name("pico_kms_src"))
    else {
        return Ok(());
    };
    ensure!(
        src.factory().is_some_and(|f| f.name() == "appsrc"),
        "pico_kms_src must be appsrc"
    );
    let connector = env::var("PICO_KMS_CONNECTOR")?;
    ensure!(
        valid_connector(&connector),
        "KMS needs an internal eDP-N connector"
    );
    let size = env::var("PICO_KMS_SIZE")?;
    let fps: i32 = env::var("PICO_KMS_FPS")?.parse()?;
    ensure!((30..=120).contains(&fps), "invalid KMS FPS");
    let exe = env::current_exe()?;
    let dir = exe.parent().context("missing executable directory")?;
    let helper = dir.join("pico-kms-helper");
    ensure!(
        (dir.ends_with("release") || dir.ends_with("bin"))
            && helper
                .symlink_metadata()
                .with_context(|| format!("locate KMS helper at {}", helper.display()))?
                .is_file(),
        "expected a standalone pico-kms-helper beside the executable in release/ or bin/"
    );
    thread::Builder::new()
        .name("kms-import".into())
        .spawn(move || {
            if let Err(err) = capture(&src, &helper, &connector, &size, fps) {
                gst::element_error!(
                    src,
                    gst::ResourceError::Read,
                    ("KMS DMA-BUF import failed: {err:#}")
                );
            }
        })?;
    Ok(())
}

fn capture(
    src: &gst::Element,
    helper: &std::path::Path,
    connector: &str,
    size: &str,
    fps: i32,
) -> Result<()> {
    // Live appsrc enters PLAYING before the whole pipeline finishes preroll.
    let start = Instant::now();
    while src.current_state() != gst::State::Playing {
        ensure!(
            start.elapsed() < Duration::from_secs(3),
            "appsrc did not enter PLAYING"
        );
        thread::sleep(Duration::from_millis(10));
    }
    // Older GStreamer releases can still capture through PipeWire. Decline
    // before prompting for elevated access when DMA_DRM is unavailable.
    let format = "DMA_DRM"
        .parse()
        .context("GStreamer lacks DMA_DRM support")?;
    let renderer = super::cursor::Renderer::new();
    let (rx, tx) = Socket::pair(Domain::UNIX, Type::SEQPACKET, None)?;
    rx.set_read_timeout(Some(Duration::from_millis(200)))?;
    // NixOS installs setuid wrappers outside the store. Do not resolve the
    // authentication program through a user-controlled PATH.
    let pkexec = ["/usr/bin/pkexec", "/run/wrappers/bin/pkexec"]
        .into_iter()
        .find(|path| std::path::Path::new(path).is_file())
        .context("pkexec missing; install polkit or enable security.polkit on NixOS")?;
    let mut child = Command::new(pkexec)
        .arg("--disable-internal-agent")
        .arg(helper)
        .args(["--connector", connector, "--cursor"])
        .stdin(Stdio::null())
        .stdout(Stdio::from(OwnedFd::from(tx)))
        .spawn()
        .context("launch pico-kms-helper via pkexec")?;
    let result = stream(src, &rx, size, fps, format, renderer);
    // Closing the peer also stops a privileged helper we cannot signal. Never
    // wait indefinitely for a policy authentication dialog to be dismissed.
    drop(rx);
    for _ in 0..10 {
        if let Ok(Some(status)) = child.try_wait() {
            return result.with_context(|| format!("pico-kms-helper: {status}"));
        }
        thread::sleep(Duration::from_millis(10));
    }
    if child.kill().is_ok() {
        let _ = child.wait();
    }
    result
}

pub(super) struct Frame {
    pub(super) header: [u8; 80],
    pub(super) planes: Vec<OwnedFd>,
}

struct Input {
    packet: Vec<u8>,
    cursor: Option<super::cursor::CursorImage>,
    skipped: u64,
    updates: u64,
}

impl Input {
    fn new() -> Self {
        Self {
            packet: vec![0; 32 + 128 * 128 * 4],
            cursor: None,
            skipped: 0,
            updates: 0,
        }
    }

    fn read_cursor(&mut self, n: usize) -> Result<()> {
        ensure!(n >= 32, "short KCU1 header");
        let word = |i: usize| u32::from_le_bytes(self.packet[i..i + 4].try_into().unwrap());
        let (flags, width, height) = (word(4), word(16), word(20));
        ensure!(flags & !7 == 0, "invalid KCU1 flags");
        if flags & 1 == 0 {
            ensure!(n == 32, "unexpected hidden cursor payload");
            self.cursor = None;
            return Ok(());
        }
        ensure!(
            (1..=128).contains(&width) && (1..=128).contains(&height),
            "invalid cursor dimensions"
        );
        let pixels = if flags & 2 != 0 {
            ensure!(
                n == 32 + (width * height * 4) as usize,
                "invalid cursor bitmap"
            );
            std::sync::Arc::from(&self.packet[32..n])
        } else {
            ensure!(n == 32, "unexpected cursor payload");
            let Some(old) = &self.cursor else {
                return Ok(());
            };
            ensure!(
                (width, height) == (old.width, old.height),
                "cursor size changed without pixels"
            );
            old.pixels.clone()
        };
        // CRTC positions already describe the top-left, not the pointer hotspot.
        self.cursor = Some(super::cursor::CursorImage {
            x: word(8) as i32,
            y: word(12) as i32,
            width,
            height,
            pixels,
        });
        Ok(())
    }
}

enum Packet {
    Cursor,
    Video(Frame),
}

fn receive(rx: &Socket, flags: i32, input: &mut Input) -> Result<Option<Packet>> {
    let header = &mut input.packet;
    // cmsghdr alignment is required even for the first control message.
    let mut control = [0usize; 8];
    let mut iov = libc::iovec {
        iov_base: header.as_mut_ptr().cast(),
        iov_len: header.len(),
    };
    let mut msg: libc::msghdr = unsafe { mem::zeroed() };
    msg.msg_iov = &mut iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control.as_mut_ptr().cast();
    msg.msg_controllen = mem::size_of_val(&control);
    let n = unsafe { libc::recvmsg(rx.as_raw_fd(), &mut msg, libc::MSG_CMSG_CLOEXEC | flags) };
    if n < 0 {
        let e = io::Error::last_os_error();
        return match e.kind() {
            io::ErrorKind::Interrupted | io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut => {
                Ok(None)
            }
            _ => Err(e.into()),
        };
    }
    // Take ownership before checking payload/truncation, even on invalid packets.
    let mut planes = Vec::with_capacity(4);
    unsafe {
        let mut c = libc::CMSG_FIRSTHDR(&msg);
        while !c.is_null() {
            if (*c).cmsg_level == libc::SOL_SOCKET && (*c).cmsg_type == libc::SCM_RIGHTS {
                let count =
                    ((*c).cmsg_len - libc::CMSG_LEN(0) as usize) / mem::size_of::<libc::c_int>();
                let data = libc::CMSG_DATA(c).cast::<libc::c_int>();
                for i in 0..count {
                    planes.push(OwnedFd::from_raw_fd(*data.add(i)));
                }
            }
            c = libc::CMSG_NXTHDR(&msg, c);
        }
    }
    ensure!(n != 0, "pico-kms-helper disconnected");
    ensure!(
        msg.msg_flags & (libc::MSG_TRUNC | libc::MSG_CTRUNC) == 0,
        "truncated KMS message"
    );
    if n >= 4 && &header[..4] == b"KCU1" {
        ensure!(planes.is_empty(), "unexpected cursor descriptors");
        input.read_cursor(n as usize)?;
        return Ok(Some(Packet::Cursor));
    }
    ensure!(n == 80 && &header[..4] == b"KMS2", "invalid KMS2 packet");
    let header: [u8; 80] = header[..80].try_into().unwrap();
    let frame = Frame { header, planes };
    ensure!(
        (1..=4).contains(&frame.u32(16)) && frame.u32(16) as usize == frame.planes.len(),
        "invalid KMS2 plane count"
    );
    ensure!(&header[12..16] != b"NV12", "helper must supply native RGB");
    for fd in &frame.planes {
        let flags = unsafe { libc::fcntl(fd.as_raw_fd(), libc::F_GETFL) };
        ensure!(
            flags >= 0 && flags & libc::O_ACCMODE == libc::O_RDONLY,
            "expected read-only DMA-BUF"
        );
    }
    Ok(Some(Packet::Video(frame)))
}

impl Frame {
    pub(super) fn u32(&self, at: usize) -> u32 {
        u32::from_le_bytes(self.header[at..at + 4].try_into().unwrap())
    }
    pub(super) fn u64(&self, at: usize) -> u64 {
        u64::from_le_bytes(self.header[at..at + 8].try_into().unwrap())
    }

    fn caps(&self, size: &str, fps: i32) -> Result<gst::Caps> {
        let (w, h) = (self.u32(4), self.u32(8));
        ensure!(
            (1..=32768).contains(&w) && (1..=32768).contains(&h) && format!("{w}x{h}") == size,
            "KMS framebuffer {w}x{h} does not match {size}"
        );
        let code = std::str::from_utf8(&self.header[12..16])?;
        ensure!(
            matches!(code, "XR30" | "AR30" | "XR24" | "AR24" | "NV12"),
            "unsupported KMS fourcc {code:?}"
        );
        let drm = match self.u64(24) {
            0 => code.to_owned(),
            0x00ff_ffff_ffff_ffff => {
                anyhow::bail!("KMS implicit modifier cannot be imported safely")
            }
            modifier => format!("{code}:0x{modifier:016x}"),
        };
        Ok(gst::Caps::builder("video/x-raw")
            .features(["memory:DMABuf"])
            .field("format", "DMA_DRM")
            .field("drm-format", drm)
            .field("width", w as i32)
            .field("height", h as i32)
            .field("framerate", gst::Fraction::new(fps, 1))
            .build())
    }

    fn buffer(self, allocator: &gst::Allocator, format: video::VideoFormat) -> Result<gst::Buffer> {
        let mut buffer = gst::Buffer::new();
        let buf = buffer.get_mut().unwrap();
        let mut offsets = [0usize; 4];
        let mut strides = [0i32; 4];
        let mut objects = Vec::with_capacity(4);
        let count = self.planes.len();
        let (w, h) = (self.u32(4), self.u32(8));
        buf.set_offset(self.u64(32));
        for (i, fd) in self.planes.iter().enumerate() {
            let raw = fd.as_raw_fd();
            let mut stat: libc::stat = unsafe { mem::zeroed() };
            ensure!(
                unsafe { libc::fstat(raw, &mut stat) } == 0,
                "cannot stat DMA-BUF"
            );

            let key = (stat.st_dev, stat.st_ino);
            // VideoMeta uses offsets across concatenated GstMemory objects. DCC
            // can share the same object with the color plane at another offset.
            let (_, base, len) = if let Some(&obj) = objects.iter().find(|&&(id, _, _)| id == key) {
                obj
            } else {
                let len = unsafe { libc::lseek(raw, 0, libc::SEEK_END) };
                ensure!(
                    len > 0 && unsafe { libc::lseek(raw, 0, libc::SEEK_SET) } == 0,
                    "cannot size KMS DMA-BUF"
                );
                let len = usize::try_from(len)?;
                let obj = (key, buf.size(), len);
                let owned = fd.try_clone()?;
                unsafe {
                    let ptr = gst_dmabuf_allocator_alloc(
                        allocator.to_glib_none().0,
                        owned.as_raw_fd(),
                        len,
                    );
                    ensure!(!ptr.is_null(), "GStreamer rejected KMS DMA-BUF");
                    let _ = owned.into_raw_fd(); // allocator closes on final unref
                    (*ptr).mini_object.flags |= gst::ffi::GST_MEMORY_FLAG_READONLY;
                    buf.append_memory(from_glib_full(ptr));
                }
                objects.push(obj);
                obj
            };
            let pitch = i32::try_from(self.u32(48 + 8 * i))?;
            let offset = self.u32(52 + 8 * i) as usize;
            ensure!(
                pitch > 0
                    && offset < len
                    && if &self.header[12..16] == b"NV12" {
                        pitch >= w as i32
                    } else {
                        i != 0 || pitch >= (w * 4) as i32
                    },
                "invalid KMS plane {i} pitch/offset"
            );
            offsets[i] = base.checked_add(offset).context("KMS offset overflow")?;
            strides[i] = pitch;
        }
        video::VideoMeta::add_full(
            buf,
            video::VideoFrameFlags::empty(),
            format,
            w,
            h,
            &offsets[..count],
            &strides[..count],
        )?;
        Ok(buffer)
    }
}

// Scanout buffers are reused on later flips. Encoding a backlog would both
// increase latency and associate a newer picture with an old VBlank timestamp.
fn newest(rx: &Socket, input: &mut Input) -> Result<Option<Frame>> {
    let mut latest = None;
    // KCU1 and KMS2 share one socket. A position update is not EAGAIN:
    // stopping there replays historical coordinates over reused scanout buffers.
    // Consume every shape delta in order, but import only the freshest framebuffer.
    for i in 0..512 {
        let flags = if i == 0 { 0 } else { libc::MSG_DONTWAIT };
        match receive(rx, flags, input)? {
            Some(Packet::Video(frame)) => {
                if latest.replace(frame).is_some() {
                    input.skipped += 1;
                }
            }
            Some(Packet::Cursor) => input.updates += 1,
            None => return Ok(latest),
        }
    }
    // Still backlogged: let the outer loop check its stop/deadline before draining more.
    Ok(None)
}
fn stream(
    src: &gst::Element,
    rx: &Socket,
    size: &str,
    fps: i32,
    format: video::VideoFormat,
    mut renderer: super::cursor::Renderer,
) -> Result<()> {
    let allocator: gst::Allocator = unsafe { Option::from_glib_full(gst_dmabuf_allocator_new()) }
        .context("missing DMA-BUF allocator")?;
    let mut deadline = Instant::now() + Duration::from_secs(30);
    let mut layout = None;
    let mut vpp = None;
    let mut output_modifier = None;
    let mut epoch = 0;
    let mut previous = 0;
    let mut input = Input::new();
    let mut interval = Instant::now();
    let mut samples = 0u64;
    let mut total_us = 0u64;
    let mut max_us = 0u64;
    while src.current_state() == gst::State::Playing {
        ensure!(Instant::now() < deadline, "timed out waiting for KMS frame");
        let Some(mut frame) = newest(rx, &mut input)? else {
            continue;
        };
        deadline = Instant::now() + Duration::from_secs(2);
        let vblank = frame.u64(40);
        let started = Instant::now();
        let header: [u8; 32] = frame.header[..32].try_into().unwrap();
        if let Some(old) = layout {
            ensure!(old == header, "KMS mode or DRM layout changed");
        } else {
            let caps = frame.caps(size, fps)?;
            eprintln!(
                "gst-pipeline: KMS import {caps}, {} planes",
                frame.planes.len()
            );
            vpp = Some(super::kms_vpp::Vpp::new(frame.u32(4), frame.u32(8))?);
            layout = Some(header);
            // Sample once: arrival jitter must not change the VBlank cadence.
            let mut t = libc::timespec {
                tv_sec: 0,
                tv_nsec: 0,
            };
            if unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut t) } != 0 {
                return Err(io::Error::last_os_error()).context("read KMS monotonic clock");
            }
            let now = t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64;
            epoch = now
                .checked_sub(
                    src.current_running_time()
                        .context("missing appsrc running time")?
                        .nseconds(),
                )
                .context("invalid appsrc clock")?;
        }
        ensure!(vblank > previous, "non-monotonic KMS VBlank");
        previous = vblank;
        if let Some(vpp) = &mut vpp {
            let cursor = renderer.update(input.cursor.clone());
            if let Some(c) = &cursor {
                let drawn = vpp.convert_with_cursor(&mut frame, Some(c))?;
                if !drawn
                    && c.x < frame.u32(4) as i32
                    && c.y < frame.u32(8) as i32
                    && c.x > -(c.width as i32)
                    && c.y > -(c.height as i32)
                {
                    anyhow::bail!(
                        "VA cursor composition unavailable; reverting to embedded PipeWire capture"
                    );
                }
            } else {
                vpp.convert(&mut frame)?;
            }
            if output_modifier != Some(frame.u64(24)) {
                let caps = frame.caps(size, fps)?;
                eprintln!("gst-pipeline: KMS VPP output {caps}");
                src.set_property("caps", &caps);
                output_modifier = Some(frame.u64(24));
            }
        }
        let mut buffer = frame.buffer(&allocator, format)?;
        let buf = buffer.get_mut().unwrap();
        buf.set_pts(gst::ClockTime::from_nseconds(vblank.saturating_sub(epoch)));
        buf.set_duration(gst::ClockTime::SECOND / fps as u64);
        let elapsed = started.elapsed().as_micros() as u64;
        samples += 1;
        total_us += elapsed;
        max_us = max_us.max(elapsed);
        if interval.elapsed() >= Duration::from_secs(10) {
            eprintln!(
                "gst-pipeline: KMS import frames={samples} skipped={} cursor_updates={} conversion_avg_us={} conversion_max_us={max_us}",
                input.skipped,
                input.updates,
                total_us / samples
            );
            samples = 0;
            total_us = 0;
            max_us = 0;
            input.skipped = 0;
            input.updates = 0;
            interval = Instant::now();
        }
        let flow = src.emit_by_name::<gst::FlowReturn>("push-buffer", &[&buffer]);
        flow.into_result().context("appsrc rejected KMS frame")?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_only_canonical_edp_connector_names() {
        assert!(valid_connector("eDP-2"));
        assert!(valid_connector("eDP-10"));
        for name in [
            "DP-1",
            "card0-eDP-1",
            "eDP-0",
            "eDP-",
            "eDP-+1",
            "eDP-02",
            "eDP-1/..",
            "eDP-1\n",
        ] {
            assert!(!valid_connector(name), "{name}");
        }
    }

    #[test]
    fn cursor_updates_are_independent_of_video() -> Result<()> {
        let (rx, tx) = Socket::pair(Domain::UNIX, Type::SEQPACKET, None)?;
        let mut input = Input::new();
        let mut packet = b"KCU1".to_vec();
        for v in [3i32, -1, 5, 1, 1, 0, 0] {
            packet.extend(v.to_le_bytes());
        }
        packet.extend([1, 2, 3, 255]);
        tx.send(&packet)?;
        assert!(newest(&rx, &mut input)?.is_none());
        let c = input.cursor.as_ref().unwrap();
        assert_eq!((c.x, c.y), (-1, 5));
        let pixels = c.pixels.clone();
        packet.truncate(32);
        packet[4] = 1;
        packet[8..12].copy_from_slice(&42i32.to_le_bytes());
        tx.send(&packet)?;
        assert!(newest(&rx, &mut input)?.is_none());
        let c = input.cursor.as_ref().unwrap();
        assert_eq!(c.x, 42);
        assert!(std::sync::Arc::ptr_eq(&pixels, &c.pixels));
        packet[4] = 0;
        tx.send(&packet)?;
        assert!(newest(&rx, &mut input)?.is_none());
        assert!(input.cursor.is_none());
        packet[4] = 3;
        tx.send(&packet)?;
        assert!(newest(&rx, &mut input).is_err());
        Ok(())
    }

    #[test]
    fn shared_dcc_planes_keep_offsets_and_modifier() -> Result<()> {
        gst::init()?;
        let (rx, tx) = Socket::pair(Domain::UNIX, Type::SEQPACKET, None)?;
        // A regular read-only file suffices to test transport and metadata;
        // no GPU access, pixel mapping, or pkexec is involved.
        let file = std::fs::File::open(env::current_exe()?)?;
        let mut header = [0u8; 80];
        header[..4].copy_from_slice(b"KMS2");
        header[12..16].copy_from_slice(b"XR30");
        header[24..32].copy_from_slice(&0x0200000440517901u64.to_le_bytes());
        for (at, value) in [
            (4, 64u32),
            (8, 64),
            (16, 2),
            (48, 256),
            (56, 64),
            (60, 16384),
        ] {
            header[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }
        let mut control = [0usize; 8];
        let mut iov = libc::iovec {
            iov_base: header.as_mut_ptr().cast(),
            iov_len: header.len(),
        };
        unsafe {
            let mut msg: libc::msghdr = mem::zeroed();
            msg.msg_iov = &mut iov;
            msg.msg_iovlen = 1;
            msg.msg_control = control.as_mut_ptr().cast();
            msg.msg_controllen = libc::CMSG_SPACE(8) as usize;
            let c = libc::CMSG_FIRSTHDR(&msg);
            (*c).cmsg_level = libc::SOL_SOCKET;
            (*c).cmsg_type = libc::SCM_RIGHTS;
            (*c).cmsg_len = libc::CMSG_LEN(8) as usize;
            libc::CMSG_DATA(c)
                .cast::<[i32; 2]>()
                .write([file.as_raw_fd(); 2]);
            assert_eq!(libc::sendmsg(tx.as_raw_fd(), &msg, 0), 80);
            // Mouse motion on every VBlank must not prevent dropping stale video.
            let mut cursor = b"KCU1".to_vec();
            for v in [3u32, 0, 0, 1, 1, 0, 0] {
                cursor.extend(v.to_le_bytes());
            }
            cursor.extend([1, 2, 3, 255]);
            for x in 1u32..=40 {
                cursor[8..12].copy_from_slice(&x.to_le_bytes());
                tx.send(&cursor)?;
                cursor.truncate(32);
                cursor[4] = 1;
                header[32..40].copy_from_slice(&u64::from(x).to_le_bytes());
                assert_eq!(libc::sendmsg(tx.as_raw_fd(), &msg, 0), 80);
            }
            header[32..40].copy_from_slice(&42u64.to_le_bytes());
            assert_eq!(libc::sendmsg(tx.as_raw_fd(), &msg, 0), 80);
        }
        let mut input = Input::new();
        let frame = newest(&rx, &mut input)?.unwrap();
        assert_eq!(frame.u64(32), 42);
        let latest = input.cursor.as_ref().unwrap();
        assert_eq!(latest.x, 40);
        assert_eq!(input.skipped, 41);
        assert_eq!(input.updates, 40);
        assert_eq!(&*latest.pixels, &[1, 2, 3, 255]);
        drop(tx);
        assert!(receive(&rx, 0, &mut input).is_err());
        assert!(frame.caps("32x64", 90).is_err());
        let caps = frame.caps("64x64", 90)?;
        assert_eq!(
            caps.structure(0).unwrap().get::<&str>("drm-format")?,
            "XR30:0x0200000440517901"
        );
        let allocator: gst::Allocator = unsafe { from_glib_full(gst_dmabuf_allocator_new()) };
        // CI also runs on GStreamer 1.20. The same two-plane metadata can
        // be tested there even though the DMA_DRM format arrived in 1.24.
        let format = if gst::version() < (1, 24, 0, 0) {
            video::VideoFormat::Nv12
        } else {
            "DMA_DRM".parse()?
        };
        let buffer = frame.buffer(&allocator, format)?;
        assert_eq!(buffer.n_memory(), 1);
        let meta = buffer.meta::<video::VideoMeta>().unwrap();
        assert_eq!(meta.offset(), &[0, 16384]);
        assert_eq!(meta.stride(), &[256, 64]);
        Ok(())
    }
}
