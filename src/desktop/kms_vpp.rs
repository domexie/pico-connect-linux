//! Import tiled KMS RGB with all its DCC planes. The VA driver, not the CPU,
//! resolves compression and produces a new NV12 DMA-BUF for GStreamer.
use super::{cursor::CursorImage, kms_client::Frame};

const BGRA: u32 = u32::from_le_bytes(*b"BGRA");
const BGRX: u32 = u32::from_le_bytes(*b"BGRX");
const AR24: u32 = u32::from_le_bytes(*b"AR24");
const XR24: u32 = u32::from_le_bytes(*b"XR24");
const RGB32: u32 = 0x00020000;
use anyhow::{Context, Result, ensure};
use std::{
    ffi::{CStr, c_void},
    fs::File,
    os::fd::{AsRawFd, FromRawFd, OwnedFd},
    ptr::null_mut,
};

type Display = *mut c_void;
const PRIME2: u32 = 0x40000000;
const NV12: u32 = u32::from_le_bytes(*b"NV12");
const AR30: u32 = u32::from_le_bytes(*b"AR30");
const XR30: u32 = u32::from_le_bytes(*b"XR30");
const RGB10: u32 = 0x00200000;
const YUV420: u32 = 1;
const INVALID: u32 = u32::MAX;

#[repr(C)]
#[derive(Default, Copy, Clone)]
struct Object {
    fd: i32,
    size: u32,
    modifier: u64,
}
#[repr(C)]
#[derive(Default, Copy, Clone)]
struct Layer {
    drm_format: u32,
    count: u32,
    index: [u32; 4],
    offset: [u32; 4],
    pitch: [u32; 4],
}
#[repr(C)]
#[derive(Default)]
struct Prime {
    fourcc: u32,
    width: u32,
    height: u32,
    count: u32,
    objects: [Object; 4],
    layers_count: u32,
    layers: [Layer; 4],
}
// VASurfaceAttrib with VAGenericValue's integer/pointer union.
#[repr(C)]
struct Attr {
    kind: i32,
    flags: u32,
    ty: i32,
    value: usize,
}
impl Attr {
    fn int(kind: i32, value: u32) -> Self {
        Self {
            kind,
            flags: 2,
            ty: 1,
            value: value as usize,
        }
    }
}
// VAProcPipelineParameterBuffer (libva 2.x LP64). All optional fields must
// be zero for full-surface conversion with no blending or additional filters.
#[repr(C)]
struct Params {
    surface: u32,
    source: *const Rect,
    color: u32,
    dest: *const Rect,
    filters_and_refs: [u8; 64],
    blend: *const Blend,
    rest: [u8; 120],
}
impl Params {
    fn new(surface: u32) -> Self {
        Self {
            surface,
            ..unsafe { std::mem::zeroed() }
        }
    }
}
#[repr(C)]
struct Blend {
    flags: u32,
    alpha: f32,
    luma: [f32; 2],
}
#[repr(C)]
#[derive(Debug, PartialEq)]
struct Rect {
    x: i16,
    y: i16,
    w: u16,
    h: u16,
}
fn regions(image: &CursorImage, width: u32, height: u32) -> Option<(Rect, Rect)> {
    let axis = |pos: i32, len: u32, limit: u32| {
        let src = pos.saturating_neg().max(0) as u32;
        let dst = pos.max(0) as u32;
        let size = len.checked_sub(src)?.min(limit.checked_sub(dst)?);
        (size > 0).then_some((
            i16::try_from(src).ok()?,
            i16::try_from(dst).ok()?,
            u16::try_from(size).ok()?,
        ))
    };
    let (sx, x, w) = axis(image.x, image.width, width)?;
    let (sy, y, h) = axis(image.y, image.height, height)?;
    Some((Rect { x: sx, y: sy, w, h }, Rect { x, y, w, h }))
}
#[repr(C)]
#[derive(Default)]
struct Image {
    id: u32,
    format: [u32; 12],
    buffer: u32,
    width: u16,
    height: u16,
    size: u32,
    planes: u32,
    pitch: [u32; 3],
    offset: [u32; 3],
    rest: [u32; 7],
}
const _: () = assert!(size_of::<Image>() == 120 && std::mem::offset_of!(Params, blend) == 96);
const _: () =
    assert!(size_of::<Prime>() == 312 && size_of::<Attr>() == 24 && size_of::<Params>() == 224);

#[link(name = "libva-drm.so.2", kind = "dylib", modifiers = "+verbatim")]
unsafe extern "C" {
    fn vaGetDisplayDRM(fd: i32) -> Display;
}
#[link(name = "libva.so.2", kind = "dylib", modifiers = "+verbatim")]
unsafe extern "C" {
    fn vaInitialize(d: Display, major: *mut i32, minor: *mut i32) -> i32;
    fn vaTerminate(d: Display) -> i32;
    fn vaErrorStr(status: i32) -> *const libc::c_char;
    fn vaCreateConfig(
        d: Display,
        profile: i32,
        entry: i32,
        attrs: *mut c_void,
        n: i32,
        out: *mut u32,
    ) -> i32;
    fn vaDestroyConfig(d: Display, id: u32) -> i32;
    fn vaCreateContext(
        d: Display,
        config: u32,
        w: i32,
        h: i32,
        flags: i32,
        targets: *mut u32,
        n: i32,
        out: *mut u32,
    ) -> i32;
    fn vaDestroyContext(d: Display, id: u32) -> i32;
    fn vaCreateSurfaces(
        d: Display,
        format: u32,
        w: u32,
        h: u32,
        out: *mut u32,
        n: u32,
        attrs: *mut Attr,
        len: u32,
    ) -> i32;
    fn vaDestroySurfaces(d: Display, ids: *mut u32, n: i32) -> i32;
    fn vaCreateBuffer(
        d: Display,
        context: u32,
        ty: i32,
        size: u32,
        n: u32,
        data: *mut c_void,
        id: *mut u32,
    ) -> i32;
    fn vaDestroyBuffer(d: Display, id: u32) -> i32;
    fn vaDeriveImage(d: Display, surface: u32, image: *mut Image) -> i32;
    fn vaDestroyImage(d: Display, id: u32) -> i32;
    fn vaMapBuffer(d: Display, id: u32, data: *mut *mut u8) -> i32;
    fn vaUnmapBuffer(d: Display, id: u32) -> i32;
    fn vaBeginPicture(d: Display, context: u32, surface: u32) -> i32;
    fn vaRenderPicture(d: Display, context: u32, buffers: *mut u32, n: i32) -> i32;
    fn vaEndPicture(d: Display, context: u32) -> i32;
    fn vaSyncSurface(d: Display, surface: u32) -> i32;
    fn vaExportSurfaceHandle(
        d: Display,
        surface: u32,
        ty: u32,
        flags: u32,
        desc: *mut Prime,
    ) -> i32;
}
fn check(status: i32, op: &str) -> Result<()> {
    if status != 0 {
        let msg = unsafe { CStr::from_ptr(vaErrorStr(status)) }.to_string_lossy();
        anyhow::bail!("{op}: {msg} ({status})");
    }
    Ok(())
}

pub(super) struct Vpp {
    _device: File,
    d: Display,
    config: u32,
    context: u32,
    width: u32,
    height: u32,
    import_code: u32,
}
struct Surface<'a>(&'a Vpp, u32);
impl Drop for Surface<'_> {
    fn drop(&mut self) {
        unsafe {
            vaDestroySurfaces(self.0.d, &mut self.1, 1);
        }
    }
}
impl Drop for Vpp {
    fn drop(&mut self) {
        unsafe {
            if self.context != INVALID {
                vaDestroyContext(self.d, self.context);
            }
            if self.config != INVALID {
                vaDestroyConfig(self.d, self.config);
            }
            vaTerminate(self.d);
        }
    }
}
impl Vpp {
    pub(super) fn new(width: u32, height: u32) -> Result<Self> {
        let path =
            std::env::var("PICO_VAAPI_DEVICE").unwrap_or_else(|_| "/dev/dri/renderD128".into());
        let file = File::options()
            .read(true)
            .write(true)
            .open(&path)
            .with_context(|| format!("open VA device {path}"))?;
        unsafe {
            let d = vaGetDisplayDRM(file.as_raw_fd());
            ensure!(!d.is_null(), "vaGetDisplayDRM failed for {path}");
            let mut va = Self {
                _device: file,
                d,
                config: INVALID,
                context: INVALID,
                width,
                height,
                import_code: 0,
            };
            check(vaInitialize(d, &mut 0, &mut 0), "vaInitialize")?;
            // VAProfileNone / VAEntrypointVideoProc
            check(
                vaCreateConfig(d, -1, 10, null_mut(), 0, &mut va.config),
                "vaCreateConfig(VPP)",
            )?;
            check(
                vaCreateContext(
                    d,
                    va.config,
                    width as i32,
                    height as i32,
                    1,
                    null_mut(),
                    0,
                    &mut va.context,
                ),
                "vaCreateContext(VPP)",
            )?;
            Ok(va)
        }
    }
    fn surface(&self, rt: u32, attrs: &mut [Attr]) -> Result<Surface<'_>> {
        self.sized_surface(rt, attrs, self.width, self.height)
    }
    fn sized_surface(
        &self,
        rt: u32,
        attrs: &mut [Attr],
        width: u32,
        height: u32,
    ) -> Result<Surface<'_>> {
        let mut id = INVALID;
        check(
            unsafe {
                vaCreateSurfaces(
                    self.d,
                    rt,
                    width,
                    height,
                    &mut id,
                    1,
                    attrs.as_mut_ptr(),
                    attrs.len() as u32,
                )
            },
            "vaCreateSurfaces",
        )?;
        Ok(Surface(self, id))
    }
    fn import(&self, desc: &mut Prime, code: u32) -> Result<Surface<'_>> {
        let (rt, va_code) = match code {
            XR24 => (RGB32, BGRX),
            AR24 => (RGB32, BGRA),
            _ => (RGB10, code),
        };
        desc.fourcc = va_code;
        desc.layers[0].drm_format = code;
        self.surface(
            rt,
            &mut [
                Attr::int(1, va_code),
                Attr::int(6, PRIME2),
                Attr {
                    kind: 7,
                    flags: 2,
                    ty: 3,
                    value: std::ptr::from_mut(desc) as usize,
                },
            ],
        )
    }
    fn upload(&self, cursor: &CursorImage) -> Result<Surface<'_>> {
        let (w, h) = (cursor.width, cursor.height);
        ensure!(
            w > 0 && h > 0 && w <= 4096 && h <= 4096 && cursor.pixels.len() == (w * h * 4) as usize,
            "invalid cursor bitmap"
        );
        let surface = self.sized_surface(RGB32, &mut [Attr::int(1, BGRA)], w, h)?;
        let mut image = Image::default();
        unsafe {
            check(
                vaDeriveImage(self.d, surface.1, &mut image),
                "derive cursor image",
            )?;
            let result = (|| -> Result<()> {
                let row = w as usize * 4;
                let pitch = image.pitch[0] as usize;
                let start = image.offset[0] as usize;
                ensure!(
                    image.format[0] == BGRA
                        && pitch >= row
                        && start + (h as usize - 1) * pitch + row <= image.size as usize,
                    "invalid VA cursor layout"
                );
                let mut data = null_mut();
                check(vaMapBuffer(self.d, image.buffer, &mut data), "map cursor")?;
                if !data.is_null() {
                    for (i, line) in cursor.pixels.chunks_exact(row).enumerate() {
                        data.add(start + i * pitch)
                            .copy_from_nonoverlapping(line.as_ptr(), row);
                    }
                }
                check(vaUnmapBuffer(self.d, image.buffer), "unmap cursor")?;
                ensure!(!data.is_null(), "empty VA cursor mapping");
                Ok(())
            })();
            vaDestroyImage(self.d, image.id);
            result?;
        }
        Ok(surface)
    }
    fn params(&self, params: &mut Params) -> Result<u32> {
        let (d, c) = (self.d, self.context);
        let mut id = INVALID;
        unsafe {
            check(
                vaCreateBuffer(
                    d,
                    c,
                    41,
                    size_of::<Params>() as u32,
                    1,
                    std::ptr::from_mut(params).cast(),
                    &mut id,
                ),
                "vaCreateBuffer(VPP)",
            )?;
        }
        Ok(id)
    }
    fn render(
        &self,
        input: &Surface<'_>,
        output: &Surface<'_>,
        overlay: Option<&mut Params>,
    ) -> Result<()> {
        let (d, c) = (self.d, self.context);
        let mut id = self.params(&mut Params::new(input.1))?;
        unsafe {
            let mut second = INVALID;
            let result = (|| -> Result<()> {
                if let Some(params) = overlay {
                    second = self.params(params)?;
                }
                check(vaBeginPicture(d, c, output.1), "vaBeginPicture")?;
                let mut render = vaRenderPicture(d, c, &mut id, 1);
                if render == 0 && second != INVALID {
                    render = vaRenderPicture(d, c, &mut second, 1);
                }
                let end = vaEndPicture(d, c);
                check(render, "vaRenderPicture")?;
                check(end, "vaEndPicture")
            })();
            if second != INVALID {
                vaDestroyBuffer(d, second);
            }
            vaDestroyBuffer(d, id);
            result?;
            check(vaSyncSurface(d, output.1), "vaSyncSurface")
        }
    }
    fn export(&self, surface: &Surface<'_>) -> Result<(Prime, Vec<OwnedFd>)> {
        let mut out = Prime::default();
        // READ_ONLY | COMPOSED_LAYERS. Each exported object owns one new fd.
        check(
            unsafe { vaExportSurfaceHandle(self.d, surface.1, PRIME2, 1 | 8, &mut out) },
            "vaExportSurfaceHandle",
        )?;
        let fds: Vec<_> = out
            .objects
            .iter()
            .take(out.count as usize)
            .filter(|obj| obj.fd >= 0)
            .map(|obj| unsafe { OwnedFd::from_raw_fd(obj.fd) })
            .collect();
        ensure!(
            fds.len() == out.count as usize && !fds.is_empty() && out.layers_count == 1,
            "invalid VA PRIME export"
        );
        Ok((out, fds))
    }
    pub(super) fn convert(&mut self, frame: &mut Frame) -> Result<()> {
        self.convert_with_cursor(frame, None).map(|_| ())
    }
    fn composite(
        &self,
        input: &Surface<'_>,
        output: &Surface<'_>,
        cursor: &CursorImage,
        (src, dst): (Rect, Rect),
    ) -> Result<()> {
        let sprite = self.upload(cursor)?;
        let blend = Blend {
            flags: 2,
            alpha: 1.0,
            luma: [0.0; 2],
        };
        let mut layer = Params::new(sprite.1);
        layer.source = &src;
        layer.dest = &dst;
        layer.blend = &blend;
        // Submit both layers in one VA picture. The intermediate BGRA surface
        // costs a full-frame write/read and a second GPU sync on AMD.
        if self.render(input, output, Some(&mut layer)).is_ok() {
            return Ok(());
        }
        // Some drivers only support blending into RGB targets.
        let rgb = self.surface(RGB32, &mut [Attr::int(1, BGRA)])?;
        self.render(input, &rgb, Some(&mut layer))?;
        self.render(&rgb, output, None)
    }
    pub(super) fn convert_with_cursor(
        &mut self,
        frame: &mut Frame,
        cursor: Option<&CursorImage>,
    ) -> Result<bool> {
        let mut desc = Prime::input(frame)?;
        let fallback = match desc.fourcc {
            XR24 => AR24,
            XR30 => AR30,
            other => other,
        };
        let code = if self.import_code == fallback {
            fallback
        } else {
            desc.fourcc
        };
        // The base layer has blending disabled; the unused X bits can be treated as A.
        let input = match self.import(&mut desc, code) {
            Err(e) if code != fallback => {
                eprintln!("gst-pipeline: XRGB import failed ({e}), trying ARGB with same modifier");
                self.import(&mut desc, fallback)
                    .context("ARGB DCC import")?
            }
            result => result.context("KMS PRIME2 import")?,
        };
        // Do not recycle an output while a downstream GstMemory may still refer
        // to it. A fresh allocation is pinned by the exported DMA-BUF after sync.
        let output = self
            .surface(YUV420, &mut [Attr::int(1, NV12)])
            .context("allocate NV12")?;
        let visible = cursor.and_then(|c| regions(c, self.width, self.height).map(|r| (c, r)));
        let mut blended = false;
        if let Some((cursor, rects)) = visible {
            match self.composite(&input, &output, cursor, rects) {
                Ok(()) => blended = true,
                Err(e) => {
                    static WARN: std::sync::Once = std::sync::Once::new();
                    WARN.call_once(|| eprintln!("gst-pipeline: VA cursor unavailable: {e:#}"));
                }
            }
        }
        if !blended {
            self.render(&input, &output, None)?;
        }
        let (out, fds) = self.export(&output)?;
        drop(output);
        drop(input);
        self.import_code = desc.layers[0].drm_format;
        let layer = &out.layers[0];
        ensure!(
            out.fourcc == NV12
                && layer.drm_format == NV12
                && layer.count == 2
                && (out.width, out.height) == (self.width, self.height),
            "unexpected VA NV12 layout: {}x{} {} planes",
            out.width,
            out.height,
            layer.count
        );
        let modifier = out.objects[0].modifier;
        frame.planes.clear();
        for i in 0..2 {
            let index = layer.index[i] as usize;
            ensure!(
                index < fds.len() && out.objects[index].modifier == modifier,
                "inconsistent VA plane modifiers"
            );
            frame.planes.push(fds[index].try_clone()?);
            frame.header[48 + 8 * i..52 + 8 * i].copy_from_slice(&layer.pitch[i].to_le_bytes());
            frame.header[52 + 8 * i..56 + 8 * i].copy_from_slice(&layer.offset[i].to_le_bytes());
        }
        frame.header[12..16].copy_from_slice(b"NV12");
        frame.header[16..20].copy_from_slice(&2u32.to_le_bytes());
        frame.header[24..32].copy_from_slice(&modifier.to_le_bytes());
        Ok(blended)
    }
}
impl Prime {
    fn input(frame: &Frame) -> Result<Self> {
        let mut desc = Self {
            fourcc: frame.u32(12),
            width: frame.u32(4),
            height: frame.u32(8),
            layers_count: 1,
            ..Default::default()
        };
        let layer = &mut desc.layers[0];
        layer.count = frame.planes.len() as u32;
        let mut keys = Vec::with_capacity(4);
        for (i, fd) in frame.planes.iter().enumerate() {
            let raw = fd.as_raw_fd();
            let mut stat: libc::stat = unsafe { std::mem::zeroed() };
            ensure!(
                unsafe { libc::fstat(raw, &mut stat) } == 0,
                "cannot stat KMS object"
            );
            let key = (stat.st_dev, stat.st_ino);
            let index = if let Some(j) = keys.iter().position(|k| *k == key) {
                j
            } else {
                let len = unsafe { libc::lseek(raw, 0, libc::SEEK_END) };
                ensure!(
                    len > 0 && unsafe { libc::lseek(raw, 0, libc::SEEK_SET) } == 0,
                    "cannot size KMS object"
                );
                let j = keys.len();
                keys.push(key);
                desc.objects[j] = Object {
                    fd: raw,
                    size: u32::try_from(len)?,
                    modifier: frame.u64(24),
                };
                j
            };
            layer.index[i] = index as u32;
            layer.offset[i] = frame.u32(52 + 8 * i);
            layer.pitch[i] = frame.u32(48 + 8 * i);
            ensure!(
                layer.offset[i] < desc.objects[index].size
                    && layer.pitch[i] > 0
                    && (i != 0 || layer.pitch[i] >= desc.width * 4),
                "invalid DCC plane {i}"
            );
        }
        desc.count = keys.len() as u32;
        Ok(desc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cursor_clip() {
        let mut c = CursorImage {
            x: -8,
            y: 90,
            width: 32,
            height: 32,
            pixels: vec![0; 4096].into(),
        };
        assert_eq!(
            regions(&c, 100, 100),
            Some((
                Rect {
                    x: 8,
                    y: 0,
                    w: 24,
                    h: 10
                },
                Rect {
                    x: 0,
                    y: 90,
                    w: 24,
                    h: 10
                }
            ))
        );
        for x in [i32::MIN, -32, 100, i32::MAX] {
            c.x = x;
            assert!(regions(&c, 100, 100).is_none());
        }
    }

    #[test]
    #[ignore = "needs VA VPP with RGB blending"]
    fn cursor_pixels() -> Result<()> {
        let va = Vpp::new(256, 256)?;
        let input = va.upload(&CursorImage {
            x: 0,
            y: 0,
            width: 256,
            height: 256,
            pixels: [40, 40, 40, 255].repeat(256 * 256).into(),
        })?;
        let output = va.surface(YUV420, &mut [Attr::int(1, NV12)])?;
        let mut pixels = [128, 128, 128, 128].repeat(64 * 64);
        pixels[..64 * 32 * 4].fill(0);
        for row in pixels[64 * 32 * 4..].chunks_exact_mut(64 * 4) {
            for pixel in row[32 * 4..].chunks_exact_mut(4) {
                pixel.copy_from_slice(&[0, 0, 255, 255]);
            }
        }
        let c = CursorImage {
            x: 32,
            y: 32,
            width: 64,
            height: 64,
            pixels: pixels.into(),
        };
        va.composite(&input, &output, &c, regions(&c, 256, 256).unwrap())?;
        unsafe {
            let mut img = Image::default();
            check(vaDeriveImage(va.d, output.1, &mut img), "derive output")?;
            let mut data = null_mut();
            check(vaMapBuffer(va.d, img.buffer, &mut data), "map output")?;
            assert!(!data.is_null() && img.format[0] == NV12);
            assert!(img.offset[0] as usize + img.pitch[0] as usize * 80 + 48 < img.size as usize);
            let sample = |y| *data.add((img.offset[0] + img.pitch[0] * y + 48u32) as usize);
            let (outside, transparent, mixed) = (sample(16u32), sample(48u32), sample(80u32));
            assert!(img.planes == 2 && img.pitch[0] >= 256 && img.pitch[1] >= 256);
            let uv = img.offset[1] as usize + img.pitch[1] as usize * 40 + 80;
            assert!(uv + 1 < img.size as usize);
            let (u, v) = (*data.add(uv), *data.add(uv + 1));
            vaUnmapBuffer(va.d, img.buffer);
            vaDestroyImage(va.d, img.id);
            assert!(
                (38..=53).contains(&outside)
                    && outside.abs_diff(transparent) <= 2
                    && (135..=152).contains(&mixed),
                "Y: {outside}, {transparent}, {mixed}"
            );
            assert!(
                (80..=110).contains(&u) && v >= 230,
                "opaque red UV: {u}, {v}"
            );
        }
        Ok(())
    }

    #[test]
    #[ignore = "requires AMD GBM with display DCC and VA VPP"]
    fn dcc_render_node() -> Result<()> {
        // Reproduce the internal panel's layout on an independent BO. This
        // exercises PRIME import without a display, KMS privileges or capture.
        #[link(name = "libgbm.so.1", kind = "dylib", modifiers = "+verbatim")]
        unsafe extern "C" {
            fn gbm_create_device(fd: i32) -> *mut c_void;
            fn gbm_device_destroy(d: *mut c_void);
            fn gbm_bo_create_with_modifiers2(
                d: *mut c_void,
                w: u32,
                h: u32,
                format: u32,
                mods: *const u64,
                n: u32,
                flags: u32,
            ) -> *mut c_void;
            fn gbm_bo_get_fd_for_plane(bo: *mut c_void, i: i32) -> i32;
            fn gbm_bo_get_stride_for_plane(bo: *mut c_void, i: i32) -> u32;
            fn gbm_bo_get_offset(bo: *mut c_void, i: i32) -> u32;
            fn gbm_bo_get_plane_count(bo: *mut c_void) -> i32;
            fn gbm_bo_get_modifier(bo: *mut c_void) -> u64;
            fn gbm_bo_destroy(bo: *mut c_void);
        }
        let mut va = Vpp::new(2560, 1600)?;
        let mut frame = Frame {
            header: [0; 80],
            planes: Vec::new(),
        };
        unsafe {
            let d = gbm_create_device(va._device.as_raw_fd());
            ensure!(!d.is_null(), "gbm_create_device");
            let bo = gbm_bo_create_with_modifiers2(d, 2560, 1600, XR30, &0x0200000440517901, 1, 4);
            let result = (|| -> Result<()> {
                ensure!(!bo.is_null(), "GBM cannot allocate DCC");
                ensure!(gbm_bo_get_plane_count(bo) == 3, "expected 3 planes");
                for (at, n) in [(4, 2560), (8, 1600), (12, XR30), (16, 3)] {
                    frame.header[at..at + 4].copy_from_slice(&n.to_le_bytes());
                }
                frame.header[24..32].copy_from_slice(&gbm_bo_get_modifier(bo).to_le_bytes());
                for i in 0..3 {
                    let fd = gbm_bo_get_fd_for_plane(bo, i);
                    ensure!(fd >= 0, "GBM export failed");
                    frame.planes.push(OwnedFd::from_raw_fd(fd));
                    let at = 48 + 8 * i as usize;
                    frame.header[at..at + 4]
                        .copy_from_slice(&gbm_bo_get_stride_for_plane(bo, i).to_le_bytes());
                    frame.header[at + 4..at + 8]
                        .copy_from_slice(&gbm_bo_get_offset(bo, i).to_le_bytes());
                }
                Ok(())
            })();
            if !bo.is_null() {
                gbm_bo_destroy(bo);
            }
            gbm_device_destroy(d);
            result?;
        }
        assert_eq!(Prime::input(&frame)?.count, 1);
        // Exercise the actual laptop path: compressed 10-bit scanout, a
        // partially clipped hardware cursor and the VA encoder's NV12 input.
        let cursor = CursorImage {
            x: -4,
            y: 1580,
            width: 128,
            height: 128,
            pixels: [64, 64, 64, 128].repeat(128 * 128).into(),
        };
        let mut overlay = Frame {
            header: frame.header,
            planes: frame
                .planes
                .iter()
                .map(OwnedFd::try_clone)
                .collect::<std::io::Result<_>>()?,
        };
        assert!(va.convert_with_cursor(&mut overlay, Some(&cursor))?);
        assert_eq!(overlay.u32(12), NV12);
        // Alternate the order to share GPU frequency changes across both cases.
        // Time the whole import, conversion, synchronization and PRIME export.
        let mut moving = cursor;
        let mut samples = [Vec::new(), Vec::new()];
        for i in 0..132 {
            moving.x = i * 17;
            moving.y = i * 11;
            for draw in [i % 2 == 0, i % 2 != 0] {
                let mut copy = Frame {
                    header: frame.header,
                    planes: frame
                        .planes
                        .iter()
                        .map(OwnedFd::try_clone)
                        .collect::<std::io::Result<_>>()?,
                };
                let start = std::time::Instant::now();
                let drawn = va.convert_with_cursor(&mut copy, draw.then_some(&moving))?;
                let ms = start.elapsed().as_secs_f64() * 1000.0;
                assert_eq!(drawn, draw);
                assert_eq!(copy.u32(12), NV12);
                if i >= 12 {
                    samples[draw as usize].push(ms);
                }
            }
        }
        for (draw, times) in samples.iter_mut().enumerate() {
            times.sort_by(f64::total_cmp);
            let n = times.len();
            eprintln!(
                "XR30 DCC 2560x1600 cursor={draw} n={n} avg={:.3} p50={:.3} p95={:.3} max={:.3} ms",
                times.iter().sum::<f64>() / n as f64,
                times[n / 2],
                times[n * 95 / 100],
                times[n - 1]
            );
        }
        va.convert(&mut frame)?;
        assert_eq!(frame.u32(12), NV12);
        assert_eq!(frame.planes.len(), 2);
        eprintln!("DCC -> NV12 {:#018x}", frame.u64(24));
        Ok(())
    }

    #[test]
    #[ignore = "needs a VA render node supporting RGB10 and VPP"]
    fn render_node_round_trip() -> Result<()> {
        round_trip(RGB10, AR30, XR30)
    }

    #[test]
    #[ignore = "needs VA RGB32 PRIME import and VPP"]
    fn cursor_rgb32_round_trip() -> Result<()> {
        round_trip(RGB32, BGRA, XR24)?;
        round_trip(RGB32, BGRA, AR24)
    }

    fn round_trip(rt: u32, format: u32, drm: u32) -> Result<()> {
        let mut va = Vpp::new(2560, 1600)?;
        let rgb = va.surface(rt, &mut [Attr::int(1, format)])?;
        let (desc, fds) = va.export(&rgb)?;
        drop(rgb);
        let layer = &desc.layers[0];
        let mut frame = Frame {
            header: [0; 80],
            planes: Vec::new(),
        };
        for (at, n) in [
            (4, desc.width),
            (8, desc.height),
            (12, drm),
            (16, layer.count),
        ] {
            frame.header[at..at + 4].copy_from_slice(&n.to_le_bytes());
        }
        frame.header[24..32].copy_from_slice(&desc.objects[0].modifier.to_le_bytes());
        for i in 0..layer.count as usize {
            frame.planes.push(fds[layer.index[i] as usize].try_clone()?);
            frame.header[48 + 8 * i..52 + 8 * i].copy_from_slice(&layer.pitch[i].to_le_bytes());
            frame.header[52 + 8 * i..56 + 8 * i].copy_from_slice(&layer.offset[i].to_le_bytes());
        }
        if rt == RGB32 {
            let cursor = CursorImage {
                x: -4,
                y: 20,
                width: 64,
                height: 64,
                pixels: vec![255; 64 * 64 * 4].into(),
            };
            assert!(va.convert_with_cursor(&mut frame, Some(&cursor))?);
        } else {
            va.convert(&mut frame)?;
        }
        assert_eq!(frame.u32(12), NV12);
        assert_eq!(frame.planes.len(), 2);
        eprintln!(
            "VA {:#018x} -> {:#018x}, pitches {}/{}",
            desc.objects[0].modifier,
            frame.u64(24),
            frame.u32(48),
            frame.u32(56)
        );
        Ok(())
    }
}
