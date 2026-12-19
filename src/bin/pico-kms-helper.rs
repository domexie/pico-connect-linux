//! One explicitly authorized, local eDP capture session. No commands from the peer,
//! device paths, modesetting, installed privileges or persistent authorization.
use std::{
    ffi::{CStr, CString, c_char, c_void},
    fs::{self, File, OpenOptions},
    io,
    mem::{size_of, size_of_val, zeroed},
    os::{
        fd::{AsRawFd, FromRawFd, OwnedFd, RawFd},
        unix::fs::OpenOptionsExt,
    },
    ptr,
    time::{Duration, Instant},
};

type Result<T> = io::Result<T>;
const OUT: RawFd = libc::STDOUT_FILENO;
const FRAME_SIZE: usize = 80;
const MAX_SESSION: Duration = Duration::from_secs(4 * 3600);

fn require(ok: bool, reason: &'static str) -> Result<()> {
    if ok {
        Ok(())
    } else {
        Err(io::Error::other(reason))
    }
}

// Only the used prefixes of libdrm's allocated structs. All allocation and
// deallocation stays in libdrm. The DRM device is never sent to the client.
#[repr(C)]
struct Connector {
    id: u32,
    encoder: u32,
    kind: u32,
    index: u32,
    connection: u32,
}
#[repr(C)]
struct Encoder {
    id: u32,
    kind: u32,
    crtc: u32,
}
#[repr(C)]
struct Crtc {
    id: u32,
    fb: u32,
    x: u32,
    y: u32,
    width: u32,
    height: u32,
    valid: i32,
}
#[repr(C)]
struct Fb {
    id: u32,
    width: u32,
    height: u32,
    format: u32,
    modifier: u64,
    flags: u32,
    handles: [u32; 4],
    pitches: [u32; 4],
    offsets: [u32; 4],
}

#[link(name = "libdrm.so.2", kind = "dylib", modifiers = "+verbatim")]
unsafe extern "C" {
    fn drmSetClientCap(fd: i32, cap: u64, value: u64) -> i32;
    fn drmModeGetPlaneResources(fd: i32) -> *mut Planes;
    fn drmModeFreePlaneResources(p: *mut Planes);
    fn drmModeGetProperty(fd: i32, id: u32) -> *mut Property;
    fn drmModeFreeProperty(p: *mut Property);
    fn drmModeGetConnectorCurrent(fd: i32, id: u32) -> *mut Connector;
    fn drmModeFreeConnector(c: *mut Connector);
    fn drmModeGetEncoder(fd: i32, id: u32) -> *mut Encoder;
    fn drmModeFreeEncoder(e: *mut Encoder);
    fn drmModeGetCrtc(fd: i32, id: u32) -> *mut Crtc;
    fn drmModeFreeCrtc(c: *mut Crtc);
    fn drmModeGetFB2(fd: i32, id: u32) -> *mut Fb;
    fn drmModeFreeFB2(f: *mut Fb);
    fn drmCloseBufferHandle(fd: i32, handle: u32) -> i32;
    fn drmPrimeHandleToFD(fd: i32, handle: u32, flags: u32, out: *mut i32) -> i32;
    fn drmCrtcQueueSequence(
        fd: i32,
        crtc: u32,
        flags: u32,
        seq: u64,
        queued: *mut u64,
        data: u64,
    ) -> i32;
    fn drmIsMaster(fd: i32) -> i32;
    fn drmGetCap(fd: i32, cap: u64, value: *mut u64) -> i32;
}

// SAFETY: p and free must be a matching libdrm pair; T is a plain C prefix.
unsafe fn take<T>(p: *mut T, free: unsafe extern "C" fn(*mut T)) -> Result<T> {
    if p.is_null() {
        return Err(io::Error::last_os_error());
    }
    unsafe {
        let v = p.read();
        free(p);
        Ok(v)
    }
}

#[link(name = "libsystemd.so.0", kind = "dylib", modifiers = "+verbatim")]
unsafe extern "C" {
    fn sd_seat_get_active(seat: *const c_char, session: *mut *mut c_char, uid: *mut u32) -> i32;
    fn sd_session_get_type(session: *const c_char, kind: *mut *mut c_char) -> i32;
    fn sd_bus_open_system(bus: *mut *mut c_void) -> i32;
    fn sd_bus_unref(bus: *mut c_void) -> *mut c_void;
    fn sd_bus_set_method_call_timeout(bus: *mut c_void, usec: u64) -> i32;
    fn sd_bus_path_encode(prefix: *const c_char, id: *const c_char, path: *mut *mut c_char) -> i32;
    fn sd_bus_get_property_trivial(
        bus: *mut c_void,
        dest: *const c_char,
        path: *const c_char,
        interface: *const c_char,
        name: *const c_char,
        error: *mut c_void,
        kind: c_char,
        value: *mut c_void,
    ) -> i32;
}

fn sd(rc: i32) -> Result<()> {
    if rc < 0 {
        Err(io::Error::from_raw_os_error(-rc))
    } else {
        Ok(())
    }
}

fn string_from_sd(get: impl FnOnce(*mut *mut c_char) -> i32) -> Result<CString> {
    let mut p = ptr::null_mut();
    sd(get(&mut p))?;
    require(!p.is_null(), "missing logind data")?;
    unsafe {
        let s = CStr::from_ptr(p).to_owned();
        libc::free(p.cast());
        Ok(s)
    }
}

struct Session {
    uid: u32,
    id: CString,
    path: CString,
    bus: *mut c_void,
}
impl Drop for Session {
    fn drop(&mut self) {
        unsafe {
            sd_bus_unref(self.bus);
        }
    }
}
impl Session {
    fn active(uid: u32) -> Result<CString> {
        let mut owner = u32::MAX;
        let id =
            string_from_sd(|p| unsafe { sd_seat_get_active(c"seat0".as_ptr(), p, &mut owner) })?;
        require(owner == uid, "seat0 is not owned by caller")?;
        Ok(id)
    }
    fn open(uid: u32) -> Result<Self> {
        let id = Self::active(uid)?;
        let kind = string_from_sd(|p| unsafe { sd_session_get_type(id.as_ptr(), p) })?;
        require(
            matches!(kind.as_bytes(), b"wayland" | b"x11"),
            "not a graphical session",
        )?;
        let path = string_from_sd(|p| unsafe {
            sd_bus_path_encode(c"/org/freedesktop/login1/session".as_ptr(), id.as_ptr(), p)
        })?;
        let mut bus = ptr::null_mut();
        sd(unsafe { sd_bus_open_system(&mut bus) })?;
        let session = Self { uid, id, path, bus };
        sd(unsafe { sd_bus_set_method_call_timeout(bus, 500_000) })?;
        session.check()?;
        Ok(session)
    }
    fn check(&self) -> Result<()> {
        let mut locked: i32 = 1;
        sd(unsafe {
            sd_bus_get_property_trivial(
                self.bus,
                c"org.freedesktop.login1".as_ptr(),
                self.path.as_ptr(),
                c"org.freedesktop.login1.Session".as_ptr(),
                c"LockedHint".as_ptr(),
                ptr::null_mut(),
                b'b' as c_char,
                ptr::from_mut(&mut locked).cast(),
            )
        })?;
        require(
            locked == 0 && Self::active(self.uid)? == self.id,
            "session locked or switched",
        )
    }
}

fn caller() -> Result<(u32, String, bool)> {
    let mut args = std::env::args_os().skip(1);
    require(
        args.next().is_some_and(|s| s == "--connector"),
        "expected --connector eDP-N [--cursor]",
    )?;
    let connector = args
        .next()
        .and_then(|s| s.into_string().ok())
        .ok_or_else(|| io::Error::other("missing eDP connector name"))?;
    let cursor = match args.next() {
        None => false,
        Some(arg) if arg == "--cursor" && args.next().is_none() => true,
        _ => return Err(io::Error::other("expected --connector eDP-N [--cursor]")),
    };
    require(
        unsafe { libc::getuid() == 0 && libc::geteuid() == 0 },
        "run explicitly via pkexec",
    )?;
    let uid = std::env::var("PKEXEC_UID")
        .ok()
        .and_then(|s| s.parse::<u32>().ok())
        .filter(|u| *u > 0)
        .ok_or_else(|| io::Error::other("missing pkexec caller"))?;
    let mut peer: libc::ucred = unsafe { zeroed() };
    let mut kind = 0i32;
    let mut domain = 0i32;
    for (key, value, mut len) in [
        (
            libc::SO_TYPE,
            ptr::from_mut(&mut kind).cast(),
            size_of::<i32>() as u32,
        ),
        (
            libc::SO_DOMAIN,
            ptr::from_mut(&mut domain).cast(),
            size_of::<i32>() as u32,
        ),
        (
            libc::SO_PEERCRED,
            ptr::from_mut(&mut peer).cast(),
            size_of::<libc::ucred>() as u32,
        ),
    ] {
        if unsafe { libc::getsockopt(OUT, libc::SOL_SOCKET, key, value, &mut len) } != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    require(
        domain == libc::AF_UNIX && kind == libc::SOCK_SEQPACKET && peer.uid == uid && peer.pid > 0,
        "invalid local receiver",
    )?;
    let mut poll = libc::pollfd {
        fd: OUT,
        events: libc::POLLIN | libc::POLLRDHUP,
        revents: 0,
    };
    require(
        unsafe { libc::poll(&mut poll, 1, 0) } == 0,
        "receiver already closed or sent unexpected data",
    )?;
    Ok((uid, connector, cursor))
}

// Pin the topology as well as the eDP connector and encoder route. Never follow
// a CRTC reassignment. Sysfs names come solely from the kernel, not the caller.
fn topology() -> Result<Vec<(String, String)>> {
    let mut outputs = Vec::new();
    for entry in fs::read_dir("/sys/class/drm")? {
        let entry = entry?;
        let name = entry.file_name().to_string_lossy().into_owned();
        if name.starts_with("card") && name.contains('-') {
            outputs.push((name, fs::read_to_string(entry.path().join("status"))?));
        }
    }
    outputs.sort();
    Ok(outputs)
}

#[derive(PartialEq, Debug)]
struct Route {
    encoder: u32,
    crtc: u32,
    width: u32,
    height: u32,
}
// The requested connector is only a constraint. Path components and DRM
// identifiers must come from sysfs, never from a privileged command argument.
fn single_panel<'a>(
    outputs: &'a [(String, String)],
    expected: &str,
) -> Result<(&'a str, &'a str, u32)> {
    let mut connected = outputs
        .iter()
        .filter(|(_, status)| status.trim() == "connected");
    let (name, _) = connected
        .next()
        .ok_or_else(|| io::Error::other("no connected display"))?;
    require(
        connected.next().is_none(),
        "KMS requires exactly one connected display",
    )?;
    let (card, connector) = name
        .split_once('-')
        .ok_or_else(|| io::Error::other("invalid DRM connector name"))?;
    require(
        card.strip_prefix("card")
            .is_some_and(|n| !n.is_empty() && n.bytes().all(|c| c.is_ascii_digit())),
        "invalid DRM card name",
    )?;
    let index = connector
        .strip_prefix("eDP-")
        .and_then(|n| n.parse::<u32>().ok())
        .filter(|&n| n > 0 && connector == format!("eDP-{n}"))
        .ok_or_else(|| {
            io::Error::other("the only connected display must be an internal eDP panel")
        })?;
    require(
        connector == expected,
        "connected eDP panel does not match authorized connector",
    )?;
    Ok((name, card, index))
}

struct Display {
    card: File,
    connector: u32,
    panel_index: u32,
    route: Route,
    outputs: Vec<(String, String)>,
}
impl Display {
    fn open(expected: &str) -> Result<Self> {
        let outputs = topology()?;
        let (name, card_name, panel_index) = single_panel(&outputs, expected)?;
        let connector = fs::read_to_string(format!("/sys/class/drm/{name}/connector_id"))?
            .trim()
            .parse()
            .map_err(io::Error::other)?;
        let card = OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NOFOLLOW)
            .open(format!("/dev/dri/{card_name}"))?;
        let fd = card.as_raw_fd();
        let mut monotonic = 0;
        require(
            unsafe {
                drmIsMaster(fd) == 0 && drmGetCap(fd, 6, &mut monotonic) == 0 && monotonic == 1
            },
            "need non-master DRM and monotonic timestamps",
        )?;
        let (route, _) = Self::current(fd, connector, panel_index)?;
        Ok(Self {
            card,
            connector,
            panel_index,
            route,
            outputs,
        })
    }
    fn current(fd: RawFd, connector: u32, panel_index: u32) -> Result<(Route, u32)> {
        let c = unsafe {
            take(
                drmModeGetConnectorCurrent(fd, connector),
                drmModeFreeConnector,
            )
        }?;
        require(
            c.id == connector
                && c.kind == 14
                && c.index == panel_index
                && c.connection == 1
                && c.encoder != 0,
            "authorized eDP connector inactive or reassigned",
        )?;
        let e = unsafe { take(drmModeGetEncoder(fd, c.encoder), drmModeFreeEncoder) }?;
        require(e.crtc != 0, "no eDP CRTC")?;
        // GETCRTC's fb_id is the CRTC primary plane, not an overlay or cursor.
        let r = unsafe { take(drmModeGetCrtc(fd, e.crtc), drmModeFreeCrtc) }?;
        require(
            r.valid != 0 && r.fb != 0 && r.x == 0 && r.y == 0,
            "inactive or cropped eDP primary plane",
        )?;
        Ok((
            Route {
                encoder: e.id,
                crtc: r.id,
                width: r.width,
                height: r.height,
            },
            r.fb,
        ))
    }
    fn primary(&self) -> Result<u32> {
        let (route, fb) = Self::current(self.card.as_raw_fd(), self.connector, self.panel_index)?;
        require(route == self.route, "eDP route changed")?;
        Ok(fb)
    }
    fn vblank(&self, peer: RawFd) -> Result<(u64, u64)> {
        let fd = self.card.as_raw_fd();
        let mut queued = 0;
        // RELATIVE | NEXT_ON_MISS. Exactly one outstanding event on this file.
        if unsafe { drmCrtcQueueSequence(fd, self.route.crtc, 3, 1, &mut queued, 0) } != 0 {
            return Err(io::Error::last_os_error());
        }
        let mut polls = [
            libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: peer,
                events: libc::POLLIN | libc::POLLRDHUP,
                revents: 0,
            },
        ];
        let n = unsafe { libc::poll(polls.as_mut_ptr(), 2, 1000) };
        if polls[1].revents & (libc::POLLHUP | libc::POLLRDHUP) != 0 {
            return Err(io::ErrorKind::BrokenPipe.into());
        }
        require(
            n == 1 && polls[0].revents == libc::POLLIN,
            "VBlank timed out or receiver sent unexpected data",
        )?;
        let mut ev = [0u64; 4];
        let len = unsafe { libc::read(fd, ev.as_mut_ptr().cast(), size_of_val(&ev)) };
        require(
            len == 32
                && ev[0].to_ne_bytes()[..4] == 3u32.to_ne_bytes()
                && ev[0].to_ne_bytes()[4..] == 32u32.to_ne_bytes()
                && (ev[2] as i64) > 0
                && ev[3] >= queued,
            "invalid DRM sequence event",
        )?;
        Ok((ev[3], ev[2]))
    }
}

struct Frame<'a> {
    card: &'a File,
    fb: Fb,
}
impl Drop for Frame<'_> {
    fn drop(&mut self) {
        // GETFB2 creates new handles, but planes can share one; close once.
        for (i, &handle) in self.fb.handles.iter().enumerate() {
            if handle != 0 && !self.fb.handles[..i].contains(&handle) {
                unsafe {
                    drmCloseBufferHandle(self.card.as_raw_fd(), handle);
                }
            }
        }
    }
}
impl Fb {
    fn packet(&self, route: &Route, seq: u64, ns: u64) -> Result<([u8; FRAME_SIZE], usize)> {
        require(
            self.width > 0
                && self.height > 0
                && self.width == route.width
                && self.height == route.height,
            "non-native primary framebuffer size",
        )?;
        require(
            matches!(
                &self.format.to_le_bytes(),
                b"XR30" | b"AR30" | b"XR24" | b"AR24"
            ),
            "unsupported RGB format",
        )?;
        let n = self.handles.iter().take_while(|&&h| h != 0).count();
        require(
            n > 0
                && self.handles[n..].iter().all(|&h| h == 0)
                && self.pitches[..n].iter().all(|&p| p != 0),
            "missing GEM handles or invalid planes",
        )?;
        let modifier = if self.flags & 2 != 0 {
            self.modifier
        } else {
            0x00ff_ffff_ffff_ffff
        };
        let mut bytes = [0; FRAME_SIZE];
        bytes[..4].copy_from_slice(b"KMS2");
        for (dst, v) in
            bytes[4..20]
                .chunks_exact_mut(4)
                .zip([self.width, self.height, self.format, n as u32])
        {
            dst.copy_from_slice(&v.to_le_bytes());
        }
        for (dst, v) in bytes[24..48].chunks_exact_mut(8).zip([modifier, seq, ns]) {
            dst.copy_from_slice(&v.to_le_bytes());
        }
        for (i, dst) in bytes[48..].chunks_exact_mut(8).take(n).enumerate() {
            dst[..4].copy_from_slice(&self.pitches[i].to_le_bytes());
            dst[4..].copy_from_slice(&self.offsets[i].to_le_bytes());
        }
        Ok((bytes, n))
    }
}
impl Frame<'_> {
    fn export(&self, n: usize) -> Result<Vec<OwnedFd>> {
        self.fb.handles[..n]
            .iter()
            .map(|&h| {
                let mut raw = -1;
                if unsafe {
                    drmPrimeHandleToFD(self.card.as_raw_fd(), h, libc::O_CLOEXEC as u32, &mut raw)
                } != 0
                {
                    return Err(io::Error::last_os_error());
                }
                let fd = unsafe { OwnedFd::from_raw_fd(raw) };
                require(
                    unsafe { libc::fcntl(raw, libc::F_GETFL) } & libc::O_ACCMODE == libc::O_RDONLY,
                    "driver did not provide read-only DMA-BUF",
                )?;
                Ok(fd)
            })
            .collect()
    }
}

fn send(socket: RawFd, bytes: &[u8; FRAME_SIZE], fds: &[OwnedFd]) -> Result<()> {
    require((1..=4).contains(&fds.len()), "invalid fd count")?;
    let mut iov = libc::iovec {
        iov_base: bytes.as_ptr().cast_mut().cast(),
        iov_len: bytes.len(),
    };
    let mut control = [0usize; 8];
    let mut msg: libc::msghdr = unsafe { zeroed() };
    msg.msg_iov = &mut iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control.as_mut_ptr().cast();
    let len = (fds.len() * size_of::<RawFd>()) as u32;
    unsafe {
        msg.msg_controllen = libc::CMSG_SPACE(len) as usize;
        assert!(msg.msg_controllen <= size_of_val(&control));
        let c = libc::CMSG_FIRSTHDR(&msg);
        (*c).cmsg_level = libc::SOL_SOCKET;
        (*c).cmsg_type = libc::SCM_RIGHTS;
        (*c).cmsg_len = libc::CMSG_LEN(len) as usize;
        for (i, fd) in fds.iter().enumerate() {
            libc::CMSG_DATA(c)
                .cast::<RawFd>()
                .add(i)
                .write(fd.as_raw_fd());
        }
        let sent = libc::sendmsg(socket, &msg, libc::MSG_DONTWAIT | libc::MSG_NOSIGNAL);
        if sent < 0 {
            return Err(io::Error::last_os_error());
        }
        require(sent as usize == bytes.len(), "short seqpacket write")
    }
}

#[repr(C)]
struct Planes {
    count: u32,
    ids: *const u32,
}
#[repr(C)]
struct Property {
    id: u32,
    flags: u32,
    name: [u8; 32],
}
#[repr(C)]
struct PlaneQuery {
    ids: u64,
    values: u64,
    count: u32,
    plane: u32,
    kind: u32,
}

// Read all atomic plane properties in one ioctl, including signed CRTC_X/Y
// (drmModeGetPlane's legacy position fields are not populated by the kernel).
fn properties(fd: RawFd, plane: u32) -> Result<impl Iterator<Item = (u32, u64)>> {
    let mut ids = [0u32; 128];
    let mut values = [0u64; 128];
    let mut query = PlaneQuery {
        ids: ids.as_mut_ptr() as u64,
        values: values.as_mut_ptr() as u64,
        count: ids.len() as u32,
        plane,
        kind: 0xeeeeeeee, // DRM_MODE_OBJECT_PLANE
    };
    let request = libc::_IOWR::<PlaneQuery>(b'd' as u32, 0xb9);
    if unsafe { libc::ioctl(fd, request, &mut query) } != 0 {
        let error = io::Error::last_os_error();
        return Err(io::Error::new(
            error.kind(),
            format!("query DRM plane {plane}: {error}"),
        ));
    }
    require(
        (1..=ids.len()).contains(&(query.count as usize)),
        "invalid DRM plane property count",
    )?;
    Ok(ids.into_iter().zip(values).take(query.count as usize))
}

struct CursorPlane {
    id: u32,
    fields: [u32; 14],
}
impl CursorPlane {
    fn discover(fd: RawFd) -> Result<Vec<Self>> {
        // Per-file client capabilities only; no modesetting or master access.
        if unsafe { drmSetClientCap(fd, 3, 1) } != 0 {
            return Err(io::Error::other(format!(
                "enable atomic DRM properties: {}",
                io::Error::last_os_error()
            )));
        }
        unsafe { drmSetClientCap(fd, 6, 1) }; // optional virtual cursor hotspots
        let p = unsafe { drmModeGetPlaneResources(fd) };
        if p.is_null() {
            return Err(io::Error::other(format!(
                "enumerate DRM planes: {}",
                io::Error::last_os_error()
            )));
        }
        let ids = unsafe {
            let ids = if (1..=256).contains(&(*p).count) && !(*p).ids.is_null() {
                std::slice::from_raw_parts((*p).ids, (*p).count as usize).to_vec()
            } else {
                vec![]
            };
            drmModeFreePlaneResources(p);
            ids
        };
        require(!ids.is_empty(), "invalid DRM plane list")?;
        let names = [
            "type",
            "CRTC_ID",
            "FB_ID",
            "CRTC_X",
            "CRTC_Y",
            "CRTC_W",
            "CRTC_H",
            "SRC_X",
            "SRC_Y",
            "SRC_W",
            "SRC_H",
            "HOTSPOT_X",
            "HOTSPOT_Y",
            "rotation",
        ];
        let mut planes = Vec::new();
        'plane: for id in ids {
            let mut fields = [0; 14];
            for (key, value) in properties(fd, id)? {
                let prop = unsafe { take(drmModeGetProperty(fd, key), drmModeFreeProperty) }?;
                let name = prop.name.split(|&b| b == 0).next().unwrap_or_default();
                if let Some(i) = names.iter().position(|s| s.as_bytes() == name) {
                    if i == 0 && value != 2 {
                        continue 'plane;
                    } // DRM_PLANE_TYPE_CURSOR
                    fields[i] = key;
                }
            }
            require(
                !fields[..11].contains(&0),
                "missing required DRM cursor plane properties",
            )?;
            planes.push(Self { id, fields });
        }
        Ok(planes)
    }

    // Only a successful query showing an inactive or off-screen plane means
    // hidden. A failed ioctl or missing field must count toward fallback.
    fn state(&self, display: &Display) -> Result<Option<(u32, Cursor)>> {
        self.decode(
            &display.route,
            properties(display.card.as_raw_fd(), self.id)?,
        )
    }

    fn decode(
        &self,
        route: &Route,
        props: impl Iterator<Item = (u32, u64)>,
    ) -> Result<Option<(u32, Cursor)>> {
        let mut fields = [None; 14];
        for (id, value) in props {
            if let Some(i) = self.fields.iter().position(|&k| k != 0 && k == id) {
                fields[i] = Some(value as u32);
            }
        }
        let [
            Some(2),
            Some(crtc),
            Some(fb),
            Some(x),
            Some(y),
            Some(w),
            Some(h),
            Some(sx),
            Some(sy),
            Some(sw),
            Some(sh),
            hx,
            hy,
            rotation,
        ] = fields
        else {
            return Err(io::Error::other(
                "missing or changed DRM cursor plane properties",
            ));
        };
        let (x, y) = (x as i32, y as i32);
        if crtc != route.crtc
            || fb == 0
            || x as i64 + w as i64 <= 0
            || y as i64 + h as i64 <= 0
            || x as i64 >= route.width as i64
            || y as i64 >= route.height as i64
        {
            return Ok(None);
        }
        require(
            (self.fields[13] == 0 || rotation == Some(1))
                && (1..=256).contains(&w)
                && (1..=256).contains(&h)
                && sx == 0
                && sy == 0
                && sw == w << 16
                && sh == h << 16,
            "unsupported DRM cursor geometry",
        )?;
        let hot = hx.zip(hy).filter(|&(a, b)| a < w && b < h);
        Ok(Some((
            fb,
            Cursor {
                x,
                y,
                w,
                h,
                hot,
                pixels: vec![],
            },
        )))
    }

    fn sample(&self, display: &Display) -> Result<Option<Cursor>> {
        let Some((id, geometry)) = self.state(display)? else {
            return Ok(None);
        };
        let cursor = self.read_pixels(display, id, geometry);
        // A flip while reading is not a hide event. Keep the last good sprite
        // until the next coherent sample, never transmit the stale bitmap.
        require(
            self.state(display)?.is_some_and(|(fb, _)| fb == id),
            "DRM cursor changed during read",
        )?;
        cursor
            .map(Some)
            .ok_or_else(|| io::Error::other("unsupported or unreadable bound hardware cursor"))
    }

    fn read_pixels(&self, display: &Display, id: u32, mut cursor: Cursor) -> Option<Cursor> {
        let card = &display.card;
        let fb = unsafe { take(drmModeGetFB2(card.as_raw_fd(), id), drmModeFreeFB2) }.ok()?;
        let frame = Frame { card, fb };
        let fb = &frame.fb;
        if fb.id != id
            || (fb.width, fb.height) != (cursor.w, cursor.h)
            || !matches!(&fb.format.to_le_bytes(), b"AR24" | b"AB24")
            || (fb.flags & 2 != 0 && fb.modifier != 0)
            || fb.handles[0] == 0
            || fb.handles[1..] != [0; 3]
            || fb.offsets[0] != 0
            || !(cursor.w * 4..=4096).contains(&fb.pitches[0])
        {
            return None;
        }
        let dma = frame.export(1).ok()?;
        let pitch = fb.pitches[0] as usize;
        let len = pitch * cursor.h as usize;
        let fd = dma[0].as_raw_fd();
        // Never pass the cursor GEM object or its unused bytes to the peer.
        if unsafe { libc::lseek(fd, 0, libc::SEEK_END) } < len as libc::off_t {
            return None;
        }
        let map = unsafe {
            libc::mmap(
                ptr::null_mut(),
                len,
                libc::PROT_READ,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };
        if map == libc::MAP_FAILED {
            return None;
        }
        let sync =
            |flags: u64| unsafe { libc::ioctl(fd, libc::_IOW::<u64>(b'b' as u32, 0), &flags) == 0 };
        let ok = sync(1) && {
            // Copy before parsing: the compositor can update this buffer in place.
            let mut data = vec![0u8; len];
            unsafe { ptr::copy_nonoverlapping(map.cast::<u8>(), data.as_mut_ptr(), len) };
            sync(5) && cursor.unpack(&data, pitch, fb.format == u32::from_le_bytes(*b"AB24"))
        };
        unsafe { libc::munmap(map, len) };
        if !ok {
            return None;
        }
        Some(cursor)
    }
}

#[derive(Default, PartialEq)]
struct Cursor {
    x: i32,
    y: i32,
    w: u32,
    h: u32,
    hot: Option<(u32, u32)>,
    pixels: Vec<u8>,
}
impl Cursor {
    fn unpack(&mut self, data: &[u8], pitch: usize, swap: bool) -> bool {
        // Larger hardware slots are often padded with transparency. Never
        // truncate a visible shape or send an oversized seqpacket.
        let (w, h) = (self.w.min(128), self.h.min(128));
        let mut visible = false;
        for (y, row) in data.chunks_exact(pitch).enumerate() {
            for (x, p) in row[..self.w as usize * 4].chunks_exact(4).enumerate() {
                if y >= h as usize || x >= w as usize {
                    if p[3] != 0 {
                        return false;
                    }
                } else if p[3] == 0 {
                    self.pixels.extend_from_slice(&[0; 4]);
                } else {
                    visible = true;
                    if swap {
                        self.pixels.extend_from_slice(&[p[2], p[1], p[0], p[3]]);
                    } else {
                        self.pixels.extend_from_slice(p);
                    }
                }
            }
        }
        self.w = w;
        self.h = h;
        self.hot = self.hot.filter(|&(x, y)| x < w && y < h);
        if !visible {
            *self = Self::default();
        }
        true
    }

    fn packet(&self, last: &Self) -> Vec<u8> {
        let shape = (self.w, self.h, &self.pixels) != (last.w, last.h, &last.pixels);
        let flags = if self.pixels.is_empty() {
            0
        } else {
            1 | ((shape as u32) << 1) | ((self.hot.is_some() as u32) << 2)
        };
        let (hx, hy) = self.hot.unwrap_or_default();
        let mut bytes = b"KCU1".to_vec();
        for v in [flags, self.x as u32, self.y as u32, self.w, self.h, hx, hy] {
            bytes.extend_from_slice(&v.to_le_bytes());
        }
        if shape {
            bytes.extend_from_slice(&self.pixels);
        }
        bytes
    }
}

#[derive(Default)]
struct CaptureStats {
    last_seq: Option<u64>,
    last_fb: Option<u32>,
    primary_changes: u64,
    frames: u64,
    skipped: u64,
    flips: u64,
    cursor_total: Duration,
    cursor_max: Duration,
    cursor_eagain: u64,
    video_eagain: u64,
}

impl CaptureStats {
    fn record(&mut self, seq: u64, cursor_time: Duration) {
        if let Some(prev) = self.last_seq.replace(seq) {
            self.skipped += seq.saturating_sub(prev).saturating_sub(1);
        }
        self.frames += 1;
        self.cursor_total += cursor_time;
        self.cursor_max = self.cursor_max.max(cursor_time);
    }

    fn report(&mut self, elapsed: Duration) {
        let sent = self.frames - self.flips - self.video_eagain;
        eprintln!(
            "KMS helper: {:.1} fps, vblanks={} seq_skipped={} flip_drops={} cursor_us(avg/max)={}/{} cursor_eagain={} video_eagain={} primary_changes={}",
            sent as f64 / elapsed.as_secs_f64(),
            self.frames,
            self.skipped,
            self.flips,
            self.cursor_total.as_micros() / self.frames.max(1) as u128,
            self.cursor_max.as_micros(),
            self.cursor_eagain,
            self.video_eagain,
            self.primary_changes,
        );
        // Keep the previous sequence to count gaps across reporting windows.
        *self = Self {
            last_seq: self.last_seq,
            last_fb: self.last_fb,
            ..Self::default()
        };
    }
}

fn main() -> Result<()> {
    let (uid, connector, cursor) = caller()?;
    let session = Session::open(uid)?;
    let display = Display::open(&connector)?;
    let planes = if cursor {
        CursorPlane::discover(display.card.as_raw_fd())?
    } else {
        vec![]
    };
    let mut last_cursor = Cursor::default();
    let mut cursor_failures = 0;
    let start = Instant::now();
    let mut last_send = start;
    let mut stats = CaptureStats::default();
    let mut window = start;
    while start.elapsed() < MAX_SESSION {
        let elapsed = window.elapsed();
        if elapsed >= Duration::from_secs(10) {
            stats.report(elapsed);
            window = Instant::now();
        }
        require(
            last_send.elapsed() < Duration::from_secs(2),
            "capture stalled",
        )?;
        let (seq, ns) = match display.vblank(OUT) {
            Err(e) if e.kind() == io::ErrorKind::BrokenPipe => return Ok(()),
            result => result?,
        };
        // Keep cursor DMA-BUF synchronization outside the primary flip window.
        let cursor_start = Instant::now();
        let sample = planes.iter().find_map(|p| p.sample(&display).transpose());
        stats.record(
            seq,
            if cursor {
                cursor_start.elapsed()
            } else {
                Duration::ZERO
            },
        );
        let id = display.primary()?;
        let fb = unsafe { take(drmModeGetFB2(display.card.as_raw_fd(), id), drmModeFreeFB2) }?;
        let frame = Frame {
            card: &display.card,
            fb,
        };
        let (bytes, n) = frame.fb.packet(&display.route, seq, ns)?;
        let fds = frame.export(n)?;
        drop(frame);
        require(topology()? == display.outputs, "display hotplug")?;
        session.check()?;
        let current = match sample.transpose() {
            Ok(c) => {
                cursor_failures = 0;
                Some(c.unwrap_or_default())
            }
            Err(e) => {
                cursor_failures += 1;
                if cursor_failures >= 30 {
                    eprintln!("KMS: {e} for 30 consecutive frames; use PipeWire");
                    return Err(e);
                }
                // No update on a transient failure: never tell the receiver
                // the cursor disappeared unless the DRM state confirms it.
                None
            }
        };
        if display.primary()? != id {
            stats.flips += 1;
            continue;
        } // flipped during export
        if cursor
            && let Some(current) = current
            && (current != last_cursor || last_send == start)
        {
            let packet = current.packet(&last_cursor);
            let sent = unsafe {
                libc::send(
                    OUT,
                    packet.as_ptr().cast(),
                    packet.len(),
                    libc::MSG_DONTWAIT | libc::MSG_NOSIGNAL,
                )
            };
            // Keep the last successfully delivered shape on backpressure and
            // retry next vblank. A cursor error must not stop video capture.
            if sent == packet.len() as isize {
                last_cursor = current;
            } else if sent < 0 && io::Error::last_os_error().kind() == io::ErrorKind::WouldBlock {
                stats.cursor_eagain += 1;
            }
        }
        match send(OUT, &bytes, &fds) {
            Ok(()) => {
                last_send = Instant::now();
                if stats.last_fb.replace(id).is_some_and(|old| old != id) {
                    stats.primary_changes += 1;
                }
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => stats.video_eagain += 1,
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn capture_stats_preserve_sequence_across_windows() {
        let mut stats = CaptureStats::default();
        stats.record(121, Duration::from_micros(9));
        stats.record(124, Duration::from_micros(3));
        assert_eq!((stats.frames, stats.skipped), (2, 2));
        assert_eq!(
            (stats.cursor_total.as_micros(), stats.cursor_max.as_micros()),
            (12, 9)
        );
        stats.flips = 1;
        stats.video_eagain = 1;
        stats.cursor_eagain = 1;
        stats.report(Duration::from_secs(10));
        stats.record(126, Duration::ZERO);
        assert_eq!((stats.frames, stats.skipped), (1, 1));
        assert_eq!(
            (stats.flips, stats.video_eagain, stats.cursor_eagain),
            (0, 0, 0)
        );
        assert_eq!(stats.cursor_max, Duration::ZERO);
    }

    #[test]
    fn cursor_packets() {
        let mut c = Cursor {
            x: -1,
            y: 42,
            w: 2,
            h: 1,
            hot: Some((1, 0)),
            pixels: vec![],
        };
        assert!(c.unpack(&[1, 2, 3, 255, 9, 9, 9, 0, 8, 8, 8, 8], 12, true));
        let hidden = Cursor::default();
        let packet = c.packet(&hidden);
        assert_eq!(&packet[..8], b"KCU1\x07\0\0\0");
        assert_eq!(&packet[8..12], &(-1i32).to_le_bytes());
        assert_eq!(&packet[32..], &[3, 2, 1, 255, 0, 0, 0, 0]);
        let moved = Cursor {
            x: 1,
            pixels: c.pixels.clone(),
            ..c
        };
        assert_eq!(moved.packet(&c).len(), 32);
        assert_eq!(moved.packet(&c)[4], 5);
        assert_eq!(hidden.packet(&c)[4..], [0; 28]);
    }

    #[test]
    fn cursor_query_errors_are_not_hidden_planes() {
        let plane = CursorPlane {
            id: 51,
            fields: std::array::from_fn(|i| i as u32 + 1),
        };
        let route = Route {
            encoder: 2,
            crtc: 3,
            width: 640,
            height: 480,
        };
        let values = [2, 3, 31, 10, 20, 24, 24, 0, 0, 24 << 16, 24 << 16, 0, 0, 1];
        let decode =
            |v: &[u64]| plane.decode(&route, plane.fields.into_iter().zip(v.iter().copied()));
        assert!(properties(-1, plane.id).is_err());
        assert!(decode(&values[..10]).is_err());
        assert!(decode(&values[..13]).is_err());
        let (id, c) = decode(&values).unwrap().unwrap();
        assert_eq!((id, c.x, c.y), (31, 10, 20));
        for (key, value) in [(1, 0), (2, 0), (3, 640), (4, 480)] {
            let mut hidden = values;
            hidden[key] = value;
            assert!(decode(&hidden).unwrap().is_none());
        }
        for (key, value) in [(0, 1), (5, 512), (8, 2), (13, 2)] {
            let mut invalid = values;
            invalid[key] = value;
            assert!(decode(&invalid).is_err());
        }
    }

    #[test]
    fn cursor_bounds() {
        let slot = || Cursor {
            w: 256,
            h: 256,
            ..Cursor::default()
        };
        let mut data = vec![0; 256 * 256 * 4];
        let mut transparent = slot();
        assert!(transparent.unpack(&data, 1024, false));
        assert!(transparent == Cursor::default());
        data[3] = 255;
        let mut c = slot();
        assert!(c.unpack(&data, 1024, false));
        assert_eq!(c.packet(&Cursor::default()).len(), 65568);
        data[128 * 4 + 3] = 255;
        assert!(!slot().unpack(&data, 1024, false));
    }

    #[test]
    fn kms2_layout_and_validation() {
        let route = Route {
            encoder: 1,
            crtc: 88,
            width: 2560,
            height: 1600,
        };
        let mut fb = Fb {
            id: 1,
            width: 2560,
            height: 1600,
            format: u32::from_le_bytes(*b"XR30"),
            modifier: 0x0200000440517901,
            flags: 2,
            handles: [5, 5, 0, 0],
            pitches: [10240, 256, 0, 0],
            offsets: [0, 16384000, 0, 0],
        };
        let (b, n) = fb.packet(&route, 42, 123).unwrap();
        assert_eq!(n, 2);
        assert_eq!(&b[..4], b"KMS2");
        assert_eq!(&b[12..16], b"XR30");
        assert_eq!(&b[24..32], &fb.modifier.to_le_bytes());
        assert_eq!(&b[40..48], &123u64.to_le_bytes());
        assert_eq!(&b[60..64], &16384000u32.to_le_bytes());
        fb.handles = [1, 0, 2, 0];
        assert!(fb.packet(&route, 42, 123).is_err());
        fb.handles = [0; 4];
        assert!(fb.packet(&route, 42, 123).is_err());
        fb.handles[0] = 1;
        fb.format = u32::from_le_bytes(*b"NV12");
        assert!(fb.packet(&route, 42, 123).is_err());
    }
    #[test]
    fn seqpacket_disconnect() {
        let mut pair = [-1; 2];
        assert_eq!(
            unsafe { libc::socketpair(libc::AF_UNIX, libc::SOCK_SEQPACKET, 0, pair.as_mut_ptr()) },
            0
        );
        let (tx, rx) = unsafe { (OwnedFd::from_raw_fd(pair[0]), OwnedFd::from_raw_fd(pair[1])) };
        let fds = [
            File::open(std::env::current_exe().unwrap()).unwrap().into(),
            File::open(std::env::current_exe().unwrap()).unwrap().into(),
        ];
        send(tx.as_raw_fd(), &[7; FRAME_SIZE], &fds).unwrap();
        let mut buf = [0u8; FRAME_SIZE];
        let mut control = [0usize; 8];
        let mut iov = libc::iovec {
            iov_base: buf.as_mut_ptr().cast(),
            iov_len: buf.len(),
        };
        let mut msg: libc::msghdr = unsafe { zeroed() };
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control.as_mut_ptr().cast();
        msg.msg_controllen = size_of_val(&control);
        unsafe {
            assert_eq!(
                libc::recvmsg(rx.as_raw_fd(), &mut msg, libc::MSG_CMSG_CLOEXEC),
                FRAME_SIZE as isize
            );
            assert_eq!(msg.msg_flags & libc::MSG_CTRUNC, 0);
            let c = libc::CMSG_FIRSTHDR(&msg);
            assert!(!c.is_null());
            assert_eq!((*c).cmsg_type, libc::SCM_RIGHTS);
            assert_eq!((*c).cmsg_len, libc::CMSG_LEN(8) as usize);
            for i in 0..2 {
                let fd = OwnedFd::from_raw_fd(libc::CMSG_DATA(c).cast::<RawFd>().add(i).read());
                assert_eq!(
                    libc::fcntl(fd.as_raw_fd(), libc::F_GETFL) & libc::O_ACCMODE,
                    libc::O_RDONLY
                );
            }
        }
        assert_eq!(buf, [7; FRAME_SIZE]);
        drop(rx);
        assert!(send(tx.as_raw_fd(), &buf, &fds).is_err());
    }
    #[test]
    fn matches_only_the_authorized_single_internal_panel() {
        let connected = |name: &str| (name.to_owned(), "connected\n".to_owned());
        let mut outputs = vec![
            connected("card12-eDP-2"),
            ("card1-DP-1".into(), "disconnected\n".into()),
        ];
        assert_eq!(
            single_panel(&outputs, "eDP-2").unwrap(),
            ("card12-eDP-2", "card12", 2)
        );
        assert!(single_panel(&outputs, "eDP-1").is_err());
        assert!(single_panel(&outputs, "../eDP-2").is_err());
        assert!(single_panel(&outputs[1..], "eDP-2").is_err());
        outputs.push(connected("card1-HDMI-A-1"));
        assert!(single_panel(&outputs, "eDP-2").is_err());
        outputs[2] = connected("card1-eDP-2");
        assert!(single_panel(&outputs, "eDP-2").is_err());
        for bad in [
            "card-eDP-2",
            "cardX-eDP-2",
            "card1-HDMI-A-1",
            "card2-eDP-+2",
            "card1-eDP-2-1",
            "card1-eDP-0",
        ] {
            let name = bad.split_once('-').unwrap().1;
            assert!(single_panel(&[connected(bad)], name).is_err(), "{bad}");
        }
    }

    #[test]
    #[ignore = "requires active local unlocked eDP panel and PICO_KMS_CONNECTOR; no framebuffer export"]
    fn unprivileged_probe() {
        let session = Session::open(unsafe { libc::getuid() }).unwrap();
        let display = Display::open(&std::env::var("PICO_KMS_CONNECTOR").unwrap()).unwrap();
        let planes = CursorPlane::discover(display.card.as_raw_fd()).unwrap();
        eprintln!(
            "cursor planes={} active={}",
            planes.len(),
            planes
                .iter()
                .any(|plane| plane.state(&display).unwrap().is_some())
        );
        let first = display.vblank(-1).unwrap();
        let second = display.vblank(-1).unwrap();
        assert!(first.0 < second.0 && first.1 < second.1);
        session.check().unwrap();
        eprintln!(
            "{:?} fb={} vblank={:?}",
            display.route,
            display.primary().unwrap(),
            second
        );
    }
}
