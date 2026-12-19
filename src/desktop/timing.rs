//! Per-AU timing for the private helper → GDP pipe. Never map pixel memory.
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use crate::stream_clock::{FrameTiming, now_ns};
use gst::prelude::*;
use gstreamer as gst;

// Only the two unused buffer offsets are private. Keep GDP PTS, DTS, duration,
// and the actual payload intact. Tag 01 identifies CLOCK_MONOTONIC (the old
// Unix format used 10); each of the two durations fits in 31 bits (~2.15s).
const TAG: u64 = 1 << 62;
const MASK: u64 = (1 << 31) - 1;

impl FrameTiming {
    pub(super) fn offsets(self) -> Option<(u64, u64)> {
        let before = u64::try_from(self.start_ns.checked_sub(self.capture_ns)?).ok()?;
        let encode = u64::try_from(self.finish_ns.checked_sub(self.start_ns)?).ok()?;
        (before <= MASK && encode <= MASK && self.capture_ns > 0)
            .then_some((self.start_ns as u64, TAG | (before << 31) | encode))
    }

    pub(super) fn from_gdp(header: &[u8]) -> Option<Self> {
        let start_ns = i64::from_be_bytes(header.get(26..34)?.try_into().ok()?);
        let packed = u64::from_be_bytes(header.get(34..42)?.try_into().ok()?);
        let before = ((packed >> 31) & MASK) as i64;
        if packed >> 62 != TAG >> 62 || start_ns <= before {
            return None;
        }
        Some(Self {
            capture_ns: start_ns - before,
            start_ns,
            finish_ns: start_ns.checked_add((packed & MASK) as i64)?,
        })
    }
}

// HEVC encoders can shift PTS by hours to make DTS nonnegative. The segment
// moves with it; match on running time, NOT raw PTS or dequeue order.
fn running_pts(pad: &gst::Pad, buffer: &gst::BufferRef) -> Option<u64> {
    let segment = pad.sticky_event::<gst::event::Segment>(0)?;
    let segment = segment.segment().downcast_ref::<gst::ClockTime>()?;
    Some(segment.to_running_time(buffer.pts()?)?.nseconds())
}

#[derive(Default)]
struct Pending(VecDeque<(u64, FrameTiming)>);

impl Pending {
    fn push(&mut self, key: u64, frame: FrameTiming) {
        if self.0.back().is_some_and(|(last, _)| *last >= key) {
            self.0.clear();
        }
        if self.0.len() >= 64 {
            self.0.pop_front();
        }
        self.0.push_back((key, frame));
    }

    fn take(&mut self, key: u64) -> Option<FrameTiming> {
        // Both desktop encoders have B-frames disabled. Drop skipped inputs.
        let index = self.0.iter().position(|(k, _)| *k == key)?;
        self.0.drain(..=index).next_back().map(|(_, frame)| frame)
    }
}

pub(super) fn attach(pipeline: &gst::Element) {
    let Some(bin) = pipeline.downcast_ref::<gst::Bin>() else {
        return;
    };
    let children = bin.children();
    let Some(pay) = children
        .iter()
        .find(|e| e.factory().is_some_and(|f| f.name() == "gdppay"))
    else {
        return;
    };
    let Some(encoder) = children.iter().find(|e| {
        e.name() == "pico_encoder"
            || e.factory()
                .is_some_and(|f| f.klass().contains("Encoder/Video"))
    }) else {
        return;
    };
    let (Some(input), Some(output), Some(sink)) = (
        encoder.static_pad("sink"),
        encoder.static_pad("src"),
        pay.static_pad("sink"),
    ) else {
        return;
    };
    let pending = Arc::new(Mutex::new(Pending::default()));
    let encoded = Arc::new(Mutex::new(Pending::default()));
    let starts = pending.clone();
    let weak = pipeline.downgrade();
    input.add_probe(gst::PadProbeType::BUFFER, move |pad, info| {
        if let Some(key) = info.buffer().and_then(|b| running_pts(pad, b))
            && let Some(clock) = weak.upgrade().and_then(|p| p.current_running_time())
            && let Some(age) = clock.nseconds().checked_sub(key).filter(|&ns| ns <= MASK)
        {
            let start_ns = now_ns();
            starts.lock().unwrap_or_else(|e| e.into_inner()).push(
                key,
                FrameTiming {
                    capture_ns: start_ns - age as i64,
                    start_ns,
                    finish_ns: 0,
                },
            );
        }
        gst::PadProbeReturn::Ok
    });
    let finishes = encoded.clone();
    output.add_probe(gst::PadProbeType::BUFFER, move |pad, info| {
        let finish_ns = now_ns();
        if let Some(key) = info.buffer().and_then(|b| running_pts(pad, b))
            && let Some(mut frame) = pending.lock().unwrap_or_else(|e| e.into_inner()).take(key)
        {
            frame.finish_ns = finish_ns;
            finishes
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .push(key, frame);
        }
        gst::PadProbeReturn::Ok
    });
    sink.add_probe(gst::PadProbeType::BUFFER, move |pad, info| {
        if let Some(buf) = info.buffer_mut()
            && let Some(key) = running_pts(pad, buf)
            && let Some(frame) = encoded.lock().unwrap_or_else(|e| e.into_inner()).take(key)
            && let Some((start, packed)) = frame.offsets()
        {
            let buf = buf.make_mut();
            buf.set_offset(start);
            buf.set_offset_end(packed);
        }
        gst::PadProbeReturn::Ok
    });
}

#[derive(Default)]
pub(super) struct StageStats {
    samples: u64,
    missing: u64,
    sums: [u64; 3],
    maxima: [u64; 3],
}

impl StageStats {
    pub(super) fn record(&mut self, frame: Option<FrameTiming>, received_ns: i64) {
        let Some(f) = frame.filter(|f| f.finish_ns <= received_ns) else {
            self.missing += 1;
            return;
        };
        self.samples += 1;
        let times = [
            f.start_ns - f.capture_ns,
            f.finish_ns - f.start_ns,
            received_ns - f.finish_ns,
        ];
        for (i, ns) in times.into_iter().enumerate() {
            self.sums[i] += ns as u64;
            self.maxima[i] = self.maxima[i].max(ns as u64);
        }
    }

    pub(super) fn report(&self, display_id: &str) {
        let avg = self
            .sums
            .map(|ns| ns as f64 / self.samples.max(1) as f64 / 1e6);
        let max = self.maxima.map(|ns| ns as f64 / 1e6);
        tracing::info!(
            display = display_id,
            samples = self.samples,
            missing = self.missing,
            capture_to_encoder_avg_ms = avg[0],
            capture_to_encoder_max_ms = max[0],
            encode_avg_ms = avg[1],
            encode_max_ms = max[1],
            encoder_to_reader_avg_ms = avg[2],
            encoder_to_reader_max_ms = max[2],
            "desktop stream stage timing"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skipped_inputs_restart_and_invalid_samples_do_not_skew_stats() {
        let mut pending = Pending::default();
        let frame = FrameTiming {
            capture_ns: 23_000_000_000,
            start_ns: 23_002_000_000,
            finish_ns: 23_005_000_000,
        };
        pending.push(100, frame);
        pending.push(200, frame);
        assert!(pending.take(180).is_none());
        assert_eq!(pending.take(200), Some(frame));
        assert!(pending.take(100).is_none());
        pending.push(300, frame);
        pending.push(0, frame);
        assert!(pending.take(300).is_none());
        assert!(
            FrameTiming {
                finish_ns: frame.start_ns - 1,
                ..frame
            }
            .offsets()
            .is_none()
        );
        assert!(
            FrameTiming {
                finish_ns: frame.start_ns + 3_000_000_000,
                ..frame
            }
            .offsets()
            .is_none()
        );
        let mut stats = StageStats::default();
        stats.record(None, frame.finish_ns);
        stats.record(Some(frame), frame.finish_ns + 400_000);
        assert_eq!((stats.samples, stats.missing), (1, 1));
        assert_eq!(stats.sums, [2_000_000, 3_000_000, 400_000]);
    }

    #[test]
    fn gdp_accepts_short_uptime_and_rejects_old_or_invalid_clocks() {
        let frame = FrameTiming {
            capture_ns: 10,
            start_ns: 20,
            finish_ns: 25,
        };
        let (start, packed) = frame.offsets().unwrap();
        let read = |t: u64, p: u64| {
            let mut header = [0; 42];
            header[26..34].copy_from_slice(&t.to_be_bytes());
            header[34..42].copy_from_slice(&p.to_be_bytes());
            FrameTiming::from_gdp(&header)
        };
        assert_eq!(read(start, packed), Some(frame));
        assert!(read(10, packed).is_none());
        assert!(read(u64::MAX, u64::MAX).is_none());
        assert!(read(i64::MAX as u64, packed).is_none());
        assert!(read(1_800_000_000_000_000_000, (2 << 62) | (packed & !TAG)).is_none());
    }

    #[test]
    #[ignore = "requires GStreamer x265enc, h265parse and gdppay"]
    fn live_hevc_segment_offset_survives_gdp() {
        gst::init().unwrap();
        let pipeline = gst::parse::launch("videotestsrc is-live=true num-buffers=5 ! video/x-raw,width=160,height=120,framerate=30/1 ! x265enc name=pico_encoder speed-preset=ultrafast tune=zerolatency option-string=pools=none ! h265parse ! video/x-h265,stream-format=byte-stream,alignment=au ! gdppay ! fakesink name=out sync=false").unwrap();
        attach(&pipeline);
        let out = pipeline
            .downcast_ref::<gst::Bin>()
            .unwrap()
            .by_name("out")
            .unwrap();
        let samples = Arc::new(Mutex::new(Vec::new()));
        let seen = samples.clone();
        out.static_pad("sink")
            .unwrap()
            .add_probe(gst::PadProbeType::BUFFER, move |_, info| {
                let data = info.buffer().unwrap().map_readable().unwrap();
                if data.get(4..6) == Some(&[0, 1]) {
                    seen.lock().unwrap().push(FrameTiming::from_gdp(&data));
                }
                gst::PadProbeReturn::Ok
            });
        let before = now_ns();
        pipeline.set_state(gst::State::Playing).unwrap();
        let msg = pipeline.bus().unwrap().timed_pop_filtered(
            gst::ClockTime::from_seconds(5),
            &[gst::MessageType::Eos, gst::MessageType::Error],
        );
        pipeline.set_state(gst::State::Null).unwrap();
        assert_eq!(msg.unwrap().type_(), gst::MessageType::Eos);
        let frames = samples.lock().unwrap();
        assert_eq!(frames.len(), 5);
        let after = now_ns();
        for frame in frames.iter() {
            let f = frame.expect("missing GDP monotonic timestamps");
            assert!(before <= f.capture_ns && f.capture_ns <= f.start_ns);
            assert!(f.start_ns <= f.finish_ns && f.finish_ns <= after);
        }
        assert!(
            frames
                .windows(2)
                .all(|f| f[0].unwrap().capture_ns < f[1].unwrap().capture_ns)
        );
    }
}
