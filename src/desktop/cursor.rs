//! The headset knows the pointer position only during headset input. A style
//! event carries no position or pixels, so never hide a PC-driven pointer just
//! because its shape is recognisable.
use std::{
    collections::HashMap,
    io,
    os::{
        fd::{AsRawFd, FromRawFd},
        unix::net::UnixDatagram,
    },
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

#[derive(Clone)]
pub(super) struct CursorImage {
    pub x: i32,
    pub y: i32,
    pub width: u32,
    pub height: u32,
    pub pixels: Arc<[u8]>,
}

const HOST: u8 = 0;
const HIDDEN: u8 = 255;
const FD_KEY: &str = "PICO_CURSOR_SOCKET";

#[derive(Default)]
struct Endpoint {
    socket: Option<UnixDatagram>,
    style: u8,
    sent: Option<u8>,
}

#[derive(Default, Clone)]
pub(crate) struct Link(Arc<Mutex<Endpoint>>);

impl Link {
    // One private datagram pair per encoder generation; never mix messages
    // with the GDP, PipeWire or keyframe pipes. Only the child inherits its end.
    pub(super) fn attach(&self, cmd: &mut tokio::process::Command) -> io::Result<UnixDatagram> {
        let (local, remote) = UnixDatagram::pair()?;
        local.set_nonblocking(true)?;
        remote.set_nonblocking(true)?;
        let fd = remote.as_raw_fd();
        cmd.env(FD_KEY, fd.to_string());
        // SAFETY: caller holds remote through spawn. KMS does not dup a portal fd.
        unsafe {
            cmd.pre_exec(move || {
                if libc::fcntl(fd, libc::F_SETFD, 0) < 0 {
                    return Err(io::Error::last_os_error());
                }
                Ok(())
            });
        }
        *self.0.lock().unwrap() = Endpoint {
            socket: Some(local),
            ..Default::default()
        };
        Ok(remote)
    }

    pub(super) fn detach(&self) {
        *self.0.lock().unwrap() = Endpoint::default();
    }
}

#[derive(Default)]
pub(crate) struct Controller {
    links: HashMap<String, Link>,
    focus: Option<String>,
    in_region: Option<bool>,
    last_motion: Option<Instant>,
    sent: u8,
}

impl Controller {
    pub fn register(&mut self, display: &str) -> Link {
        let link = Link::default();
        self.links.insert(display.to_owned(), link.clone());
        link
    }

    pub fn remove(&mut self, display: &str) {
        self.links.remove(display);
        if self.focus.as_deref() == Some(display) || self.links.is_empty() {
            self.reset_focus();
        }
    }

    pub fn clear(&mut self) {
        self.links.clear();
        self.reset_focus();
        // Keep `sent` until the reset actually enters the control queue.
    }

    pub fn needs_poll(&self) -> bool {
        self.sent != 0 || !self.links.is_empty()
    }

    pub fn reset_focus(&mut self) {
        self.focus = None;
        self.last_motion = None;
        self.in_region = None;
    }

    pub fn region(&mut self, active: bool) {
        if !active {
            self.reset_focus();
        }
        self.in_region = Some(active);
    }

    pub fn motion(&mut self, display: &str, action: i32) {
        if action == 10 {
            if self.focus.as_deref() == Some(display) {
                self.reset_focus();
            }
        } else if matches!(action, 0 | 2 | 7 | 9 | 11) && self.links.contains_key(display) {
            if self.focus.as_deref() != Some(display) {
                self.focus = Some(display.to_owned());
            }
            self.last_motion = Some(Instant::now());
        }
    }

    // Don't infer a pointer lock from a stationary mouse. A hidden DRM plane
    // reports style zero. Without region notifications, expire stale HMD input.
    pub fn poll(&mut self, pch: bool, mut publish: impl FnMut(i32) -> bool) {
        let focused = !pch
            && self.in_region != Some(false)
            && self
                .last_motion
                .is_some_and(|t| t.elapsed() < Duration::from_millis(750));
        let mut desired = 0;
        for (id, link) in &self.links {
            let mut ep = link.0.lock().unwrap();
            let mut buf = [0; 2];
            if let Some(sock) = &ep.socket {
                let mut style = ep.style;
                while let Ok(1) = sock.recv(&mut buf) {
                    if buf[0] <= 11 {
                        style = buf[0];
                    }
                }
                ep.style = style;
                if focused && self.focus.as_ref() == Some(id) {
                    desired = style;
                }
            }
        }
        if self.sent != desired && publish(i32::from(desired)) {
            tracing::info!(style = desired, "desktop cursor style changed");
            self.sent = desired;
        }
        for (id, link) in &self.links {
            let mut ep = link.0.lock().unwrap();
            let mode = if pch {
                HIDDEN
            } else if desired == self.sent && self.focus.as_ref() == Some(id) {
                desired
            } else {
                HOST
            };
            if ep.sent != Some(mode) && ep.socket.as_ref().is_some_and(|s| s.send(&[mode]).is_ok())
            {
                ep.sent = Some(mode);
            }
        }
    }
}

#[derive(Default)]
pub(super) struct Renderer {
    socket: Option<UnixDatagram>,
    previous: Option<CursorImage>,
    style: u8,
    reported: Option<u8>,
    mode: u8,
}

impl Renderer {
    pub fn new() -> Self {
        let socket = std::env::var(FD_KEY)
            .ok()
            .and_then(|s| s.parse::<i32>().ok())
            .filter(|fd| *fd >= 3)
            .and_then(|fd| {
                // SAFETY: duplicate, never take ownership of an externally supplied fd.
                let copy = unsafe { libc::fcntl(fd, libc::F_DUPFD_CLOEXEC, 3) };
                if copy < 0 {
                    return None;
                }
                let sock = unsafe { UnixDatagram::from_raw_fd(copy) };
                sock.peer_addr().ok()?;
                // Never pass this session channel to pkexec or its helper.
                if unsafe { libc::fcntl(fd, libc::F_SETFD, libc::FD_CLOEXEC) } < 0 {
                    return None;
                }
                sock.set_nonblocking(true).ok()?;
                Some(sock)
            });
        Self {
            socket,
            ..Default::default()
        }
    }

    pub fn update(&mut self, image: Option<CursorImage>) -> Option<CursorImage> {
        let changed = match (&self.previous, &image) {
            (Some(a), Some(b)) => {
                a.width != b.width || a.height != b.height || !Arc::ptr_eq(&a.pixels, &b.pixels)
            }
            (None, None) => false,
            _ => true,
        };
        if changed {
            self.style = image.as_ref().map_or(0, |i| {
                super::cursor_shape::classify(i.width, i.height, &i.pixels) as u8
            });
            self.previous = image.clone();
        }
        if let Some(socket) = &self.socket {
            if self.reported != Some(self.style) && socket.send(&[self.style]).is_ok() {
                self.reported = Some(self.style);
            }
            let mut byte = [0];
            while let Ok(1) = socket.recv(&mut byte) {
                self.mode = byte[0];
            }
        }
        if self.mode == HIDDEN || (self.mode != HOST && self.mode == self.style) {
            None
        } else {
            image
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn private_socket_survives_encoder_exec() {
        const CHILD: &str = "PICO_TEST_CURSOR_CHILD";
        if std::env::var_os(CHILD).is_some() {
            let renderer = Renderer::new();
            renderer.socket.unwrap().send(&[4]).unwrap();
            let fd: i32 = std::env::var(FD_KEY).unwrap().parse().unwrap();
            assert_eq!(unsafe { libc::fcntl(fd, libc::F_GETFD) }, libc::FD_CLOEXEC);
            return;
        }
        let mut cmd = tokio::process::Command::new(std::env::current_exe().unwrap());
        cmd.arg("--exact")
            .arg("desktop::cursor::tests::private_socket_survives_encoder_exec")
            .env(CHILD, "1");
        let mut ctl = Controller::default();
        let link = ctl.register("1");
        let remote = link.attach(&mut cmd).unwrap();
        let mut child = cmd.spawn().unwrap();
        drop(remote);
        assert!(child.wait().await.unwrap().success());
        ctl.motion("1", 7);
        ctl.poll(false, |_| true);
        assert_eq!(ctl.sent, 4);
        ctl.clear();
        assert!(ctl.needs_poll());
        ctl.poll(false, |s| s == 0);
        assert!(!ctl.needs_poll());
    }

    #[test]
    fn handover_requires_position_and_a_queued_style() {
        let mut ctl = Controller::default();
        let link = ctl.register("1");
        let mut cmd = tokio::process::Command::new("true");
        let sock = link.attach(&mut cmd).unwrap();
        let mut mode = [0];
        sock.send(&[4]).unwrap();
        ctl.poll(false, |_| panic!("PC pointer has no HMD position"));
        sock.recv(&mut mode).unwrap();
        assert_eq!(mode, [HOST]);
        ctl.motion("1", 9);
        ctl.poll(false, |_| false);
        assert!(sock.recv(&mut mode).is_err());
        ctl.poll(false, |s| s == 4);
        sock.recv(&mut mode).unwrap();
        assert_eq!(mode, [4]);
        ctl.poll(false, |_| panic!("unchanged style"));
        ctl.poll(true, |s| s == 0);
        sock.recv(&mut mode).unwrap();
        assert_eq!(mode, [HIDDEN]);
        ctl.reset_focus();
        ctl.poll(false, |_| panic!("already reset"));
        sock.recv(&mut mode).unwrap();
        assert_eq!(mode, [HOST]);
    }

    #[test]
    fn unknown_shapes_and_hidden_planes_do_not_leave_a_local_pointer() {
        let mut ctl = Controller::default();
        let link = ctl.register("a");
        let mut cmd = tokio::process::Command::new("true");
        let sock = link.attach(&mut cmd).unwrap();
        let image = CursorImage {
            x: 0,
            y: 0,
            width: 1,
            height: 1,
            pixels: Arc::from([0, 0, 0, 255]),
        };
        let mut renderer = Renderer {
            socket: Some(sock),
            previous: Some(image.clone()),
            style: 2,
            ..Default::default()
        };
        ctl.motion("a", 7);
        assert!(renderer.update(Some(image.clone())).is_some());
        ctl.poll(false, |s| s == 2);
        assert!(renderer.update(Some(image.clone())).is_none());
        renderer.style = 0;
        assert!(renderer.update(Some(image)).is_some());
        ctl.poll(false, |s| s == 0);
        assert_eq!(ctl.sent, 0);
        assert!(renderer.update(None).is_none());
    }

    #[test]
    fn display_changes_and_region_exit_restore_host() {
        let mut ctl = Controller::default();
        let a = ctl.register("a");
        let b = ctl.register("b");
        let mut cmd = tokio::process::Command::new("true");
        let sa = a.attach(&mut cmd).unwrap();
        let sb = b.attach(&mut cmd).unwrap();
        sa.send(&[1]).unwrap();
        sb.send(&[3]).unwrap();
        ctl.motion("a", 9);
        ctl.poll(false, |_| true);
        assert_eq!(ctl.sent, 1);
        ctl.motion("b", 7);
        ctl.poll(false, |_| true);
        assert_eq!(ctl.sent, 3);
        ctl.region(false);
        ctl.poll(false, |_| true);
        assert_eq!(ctl.sent, 0);
        ctl.region(true);
        ctl.motion("b", 9);
        ctl.last_motion = Some(Instant::now() - Duration::from_secs(1));
        ctl.poll(false, |_| true);
        assert_eq!(ctl.sent, 0);
    }
}
