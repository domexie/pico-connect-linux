//! One host timebase for media helpers, packet timestamps and ClockSync RPCs.
//! A process-local Instant origin would differ between the GUI and GST child.

pub(crate) fn now_ns() -> i64 {
    let mut ts = std::mem::MaybeUninit::<libc::timespec>::uninit();
    // SAFETY: clock_gettime initializes the entire timespec on success. Never
    // substitute wall time: that would silently change the wire clock domain.
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, ts.as_mut_ptr()) };
    assert_eq!(rc, 0, "CLOCK_MONOTONIC unavailable");
    let ts = unsafe { ts.assume_init() };
    ts.tv_sec as i64 * 1_000_000_000 + ts.tv_nsec as i64
}

pub(crate) fn now_us() -> i64 {
    now_ns() / 1_000
}

pub(crate) fn now_ms() -> i64 {
    now_us() / 1_000
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct FrameTiming {
    pub capture_ns: i64,
    pub start_ns: i64,
    pub finish_ns: i64,
}

impl FrameTiming {
    pub(crate) fn at(ns: i64) -> Self {
        Self {
            capture_ns: ns,
            start_ns: ns,
            finish_ns: ns,
        }
    }
}

/// Per video stream, not per read, encoder process, or statistics window.
#[derive(Default)]
pub(crate) struct StreamTiming(FrameTiming);

impl StreamTiming {
    pub(crate) fn resolve(&mut self, sample: Option<FrameTiming>, now: i64) -> FrameTiming {
        let mut frame = sample
            .filter(|f| f.finish_ns <= now)
            .unwrap_or_else(|| FrameTiming::at(now));
        // A frame without metadata is stamped at packetization. The next real
        // capture may predate it, especially when both AUs arrived in one read.
        // Clamp only the affected fields until the measured times catch up.
        frame.capture_ns = frame
            .capture_ns
            .max(self.0.capture_ns.saturating_add(1))
            .min(now);
        frame.start_ns = frame.start_ns.max(self.0.start_ns).max(frame.capture_ns);
        frame.finish_ns = frame.finish_ns.max(self.0.finish_ns).max(frame.start_ns);
        self.0 = frame;
        frame
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stream_timing_mixes_missing_and_measured_frames_without_going_backwards() {
        let mut clock = StreamTiming::default();
        let measured = FrameTiming {
            capture_ns: 10_000_000,
            start_ns: 12_000_000,
            finish_ns: 16_000_000,
        };
        assert_eq!(clock.resolve(Some(measured), 20_000_000), measured);
        let missing = clock.resolve(None, 35_000_000);
        let delayed = FrameTiming {
            capture_ns: 21_000_000,
            start_ns: 23_000_000,
            finish_ns: 36_000_000,
        };
        let corrected = clock.resolve(Some(delayed), 37_000_000);
        assert!(corrected.capture_ns > missing.capture_ns);
        assert!(corrected.capture_ns <= corrected.start_ns);
        assert!(corrected.start_ns <= corrected.finish_ns);
        assert_eq!(corrected.finish_ns, delayed.finish_ns);
        // Old inputs affect neither other streams nor future good samples.
        let mut sibling = StreamTiming::default();
        assert_eq!(sibling.resolve(Some(delayed), 37_000_000), delayed);
        let future = FrameTiming::at(i64::MAX);
        assert_eq!(
            clock.resolve(Some(future), 38_000_000),
            FrameTiming::at(38_000_000)
        );
        let recovered = FrameTiming::at(42_000_000);
        assert_eq!(clock.resolve(Some(recovered), 44_000_000), recovered);
    }

    #[test]
    fn media_and_rpc_share_the_same_clock_across_exec() {
        const START: &str = "PICO_TEST_MONOTONIC_START_NS";
        if let Ok(start) = std::env::var(START) {
            let before = start.parse::<i64>().unwrap();
            let us = now_us();
            let ms = now_ms();
            let after = now_ns();
            assert!(before > 0 && before / 1_000 <= us && us / 1_000 <= ms);
            assert!(ms <= after / 1_000_000 && after - before < 60_000_000_000);
            return;
        }
        let status = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "stream_clock::tests::media_and_rpc_share_the_same_clock_across_exec",
            ])
            .env(START, now_ns().to_string())
            .status()
            .unwrap();
        assert!(status.success());
    }
}
