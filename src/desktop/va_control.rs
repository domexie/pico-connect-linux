//! Coalesce keyframe requests and confirm VA recovery from the encoded access units.
use std::time::{Duration, Instant};

use tokio::sync::watch;

use crate::proto::ps_rpc::video_codec_config::VideoCodecType;

/// Require an independently decodable IDR, not just a non-delta flag or a header.
pub(super) fn is_recovery_frame(codec: VideoCodecType, au: &[u8]) -> bool {
    let (mut vps, mut sps, mut pps) = (false, false, false);
    for start in au.windows(4).filter(|w| w[..3] == [0, 0, 1]) {
        match codec {
            VideoCodecType::KH265 => match (start[3] >> 1) & 63 {
                32 => vps = true,
                33 => sps = true,
                34 => pps = true,
                19 | 20 => return vps && sps && pps,
                0..=31 => return false,
                _ => {}
            },
            VideoCodecType::KH264 => match start[3] & 31 {
                7 => sps = true,
                8 => pps = true,
                5 => return sps && pps,
                1..=4 => return false,
                _ => {}
            },
            _ => return false,
        }
    }
    false
}

/// Encoders without a reliable force-key-unit control must not forward frames
/// referencing a lost picture. Give in-band IDRs a chance before respawning.
#[derive(Default)]
pub(super) struct ReferenceGate {
    broken_since: Option<Instant>,
}

impl ReferenceGate {
    pub fn lost(&mut self, now: Instant) {
        self.broken_since.get_or_insert(now);
    }

    pub fn allow(&mut self, codec: VideoCodecType, au: &[u8]) -> bool {
        if self.broken_since.is_none() {
            return true;
        }
        if is_recovery_frame(codec, au) {
            self.broken_since = None;
            return true;
        }
        false
    }

    pub fn needs_restart(&self, now: Instant) -> bool {
        self.broken_since
            .is_some_and(|since| now.duration_since(since) >= Recovery::SPACING)
    }
}

#[derive(Default)]
enum State {
    #[default]
    Idle,
    Uncontrolled(ReferenceGate),
    QueueFull,
    Scheduled(Instant),
    Pending {
        since: Instant,
        missed: u32,
    },
}

#[derive(Default)]
pub(super) struct Recovery {
    state: State,
    last_request: Option<Instant>,
    last_independent: Option<Instant>,
    losses: Option<watch::Receiver<u64>>,
    broken_chain: bool,
}

#[derive(Debug, PartialEq)]
pub(super) enum Outcome {
    Continue,
    Recovered(Duration),
    Timeout,
    Restart,
}

impl Recovery {
    pub fn new(controlled: bool, mut losses: Option<watch::Receiver<u64>>) -> Self {
        // A fresh encoder starts with an IDR; ignore earlier transport purges.
        if let Some(rx) = &mut losses {
            rx.mark_unchanged();
        }
        Self {
            state: if controlled {
                State::Idle
            } else {
                State::Uncontrolled(ReferenceGate::default())
            },
            losses,
            ..Default::default()
        }
    }

    // Bound bursts to two forced IDRs per second. A single 500–800 KiB IDR can
    // occupy the socket long enough to cause another purge on a busy Wi-Fi link.
    const SPACING: Duration = Duration::from_millis(500);

    pub fn request(&mut self, now: Instant) {
        if matches!(self.state, State::Idle | State::QueueFull) {
            // Only an actual force event starts the cooldown. Neither a lost AU nor a
            // repeated request can move the deadline or bypass an in-flight recovery.
            self.state = State::Scheduled(
                self.last_request
                    .map_or(now, |last| now.max(last + Self::SPACING)),
            );
        }
    }

    pub fn due(&self) -> Option<Instant> {
        match self.state {
            State::Scheduled(at) => Some(at),
            _ => None,
        }
    }

    pub fn sent(&mut self, now: Instant) {
        self.last_request = Some(now);
        self.state = State::Pending {
            since: now,
            missed: 0,
        };
    }

    /// A purge can remove an IDR *after* enqueue. Don't feed the decoder P frames
    /// referencing missing pictures while waiting out the ForceKeyUnit cooldown.
    pub fn discontinuity(&mut self, now: Instant) {
        self.broken_chain = true;
        self.request(now);
    }

    /// None means deliberately withheld, not a second queue rejection. Still count
    /// encoder output toward the existing timeout if ForceKeyUnit is ignored.
    pub fn deliver(
        &mut self,
        codec: VideoCodecType,
        au: &[u8],
        now: Instant,
        send: impl FnOnce() -> bool,
    ) -> (Option<bool>, Outcome) {
        let purged = self
            .losses
            .as_mut()
            .is_some_and(|rx| rx.borrow_and_update().has_changed());
        if let State::Uncontrolled(gate) = &mut self.state {
            if purged {
                gate.lost(now);
            }
            if !gate.allow(codec, au) {
                return (
                    None,
                    if gate.needs_restart(now) {
                        Outcome::Restart
                    } else {
                        Outcome::Continue
                    },
                );
            }
            let queued = send();
            if !queued {
                gate.lost(now);
            }
            return (Some(queued), Outcome::Continue);
        }
        if purged {
            self.discontinuity(now);
        }
        let idr = is_recovery_frame(codec, au);
        if self.broken_chain && !idr {
            self.request(now);
            return (None, self.missed(now));
        }
        if !send() {
            self.broken_chain = true;
            self.state = State::QueueFull;
            return (Some(false), Outcome::Continue);
        }
        if idr {
            self.broken_chain = false;
            self.last_independent = Some(now);
            if let State::Pending { since, .. } = std::mem::take(&mut self.state) {
                return (Some(true), Outcome::Recovered(now.duration_since(since)));
            }
        } else if now.duration_since(*self.last_independent.get_or_insert(now))
            >= Duration::from_secs(5)
        {
            // Some VA encoders produce only non-IDR intra pictures at the GOP boundary.
            self.request(now);
        }
        (Some(true), self.missed(now))
    }

    fn missed(&mut self, now: Instant) -> Outcome {
        if let State::Pending { since, missed } = &mut self.state {
            // A static desktop can stop producing frames; elapsed time alone is not a failure.
            *missed += 1;
            if *missed >= 12 && now.duration_since(*since) >= Duration::from_millis(350) {
                return Outcome::Timeout;
            }
        }
        Outcome::Continue
    }

    #[cfg(test)]
    fn observe(&mut self, codec: VideoCodecType, au: &[u8], queued: bool, now: Instant) -> Outcome {
        self.deliver(codec, au, now, || queued).1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use VideoCodecType::{KH264, KH265};
    const IDR: &[u8] = &[
        0, 0, 0, 1, 64, 1, 0, 0, 1, 66, 1, 0, 0, 1, 68, 1, 0, 0, 1, 38, 1,
    ];
    const DELTA: &[u8] = &[0, 0, 1, 2, 1];

    #[test]
    fn refresh_only_after_missing_independent_frames() {
        let mut state = Recovery::default();
        let t = Instant::now();
        let at = |s| t + Duration::from_secs(s);
        state.observe(KH265, DELTA, true, t);
        state.observe(KH265, IDR, true, at(4));
        state.observe(KH265, DELTA, true, at(8));
        assert_eq!(state.due(), None);
        state.observe(KH265, DELTA, true, at(9));
        state.observe(KH265, DELTA, true, at(10));
        assert_eq!(state.due(), Some(at(9)));
        state.observe(KH265, IDR, true, at(11));
        assert_eq!(state.due(), None);
        state.observe(KH265, DELTA, true, at(16));
        assert_eq!(state.due(), Some(at(16)));
    }

    #[test]
    fn only_new_transport_purges_block_va_and_restart_only_without_control() {
        let t = Instant::now();
        for controlled in [true, false] {
            let (tx, rx) = watch::channel(0);
            tx.send(1).unwrap();
            let mut state = Recovery::new(controlled, Some(rx));
            assert_eq!(state.deliver(KH265, DELTA, t, || true).0, Some(true));
            tx.send(2).unwrap();
            assert_eq!(state.deliver(KH265, DELTA, t, || panic!()).0, None);
            assert_eq!(state.due(), controlled.then_some(t));
            let later = t + Recovery::SPACING;
            let expected = if controlled {
                Outcome::Continue
            } else {
                Outcome::Restart
            };
            assert_eq!(
                state.deliver(KH265, DELTA, later, || panic!()),
                (None, expected)
            );
            assert_eq!(state.deliver(KH265, IDR, later, || true).0, Some(true));
            assert_eq!(state.deliver(KH265, DELTA, later, || true).0, Some(true));
        }
    }

    #[test]
    fn fallback_drops_dependents_and_bounds_restart_delay() {
        let mut gate = ReferenceGate::default();
        let at = Instant::now();
        assert!(gate.allow(KH265, DELTA));
        gate.lost(at);
        gate.lost(at + Duration::from_millis(450));
        assert!(!gate.allow(KH265, DELTA));
        assert!(!gate.allow(KH265, &IDR[6..]));
        assert!(!gate.needs_restart(at + Duration::from_millis(499)));
        assert!(gate.needs_restart(at + Duration::from_millis(500)));
        assert!(gate.allow(KH265, IDR));
        assert!(gate.allow(KH265, DELTA));
        assert!(!gate.needs_restart(at + Duration::from_secs(1)));
    }

    #[test]
    fn only_idrs_with_parameter_sets_recover() {
        assert!(is_recovery_frame(KH265, IDR));
        assert!(!is_recovery_frame(KH265, &IDR[6..]));
        assert!(!is_recovery_frame(KH265, DELTA));
        assert!(is_recovery_frame(
            KH264,
            &[0, 0, 1, 103, 0, 0, 1, 104, 0, 0, 0, 1, 101]
        ));
        assert!(!is_recovery_frame(KH264, &[0, 0, 1, 101]));
    }

    #[test]
    fn duplicate_requests_coalesce_and_displays_are_independent() {
        let t = Instant::now();
        let mut a = Recovery::default();
        let mut b = Recovery::default();
        a.request(t);
        a.sent(t);
        a.request(t);
        assert_eq!(a.due(), None);
        b.request(t);
        assert_eq!(
            a.observe(KH265, IDR, true, t),
            Outcome::Recovered(Duration::ZERO)
        );
        a.request(t);
        assert_eq!(a.due(), Some(t + Recovery::SPACING));
        assert_eq!(b.due(), Some(t));
        a.observe(KH265, IDR, true, t);
        assert_eq!(a.due(), None);
    }

    #[test]
    fn queue_loss_rearms_without_claiming_recovery() {
        let t = Instant::now();
        let mut state = Recovery::default();
        assert_eq!(state.observe(KH265, IDR, false, t), Outcome::Continue);
        assert_eq!(state.due(), None);
        let cleared = t + Duration::from_millis(10);
        state.request(cleared);
        assert_eq!(state.due(), Some(cleared));
        state.sent(cleared);
        assert_eq!(
            state.observe(KH265, IDR, true, cleared),
            Outcome::Recovered(Duration::ZERO)
        );
    }

    #[test]
    fn repeated_purges_cannot_form_an_idr_feedback_loop() {
        let t = Instant::now();
        let mut state = Recovery::default();
        state.sent(t);
        for elapsed in [15, 150, 300, 490] {
            let now = t + Duration::from_millis(elapsed);
            state.observe(KH265, IDR, false, now);
            state.request(now);
            assert_eq!(state.due(), Some(t + Recovery::SPACING));
        }
        state.sent(t + Recovery::SPACING);
        let now = t + Duration::from_secs(2);
        // Only an IDR reaches the queue while the reference chain is broken.
        state.observe(KH265, IDR, false, now);
        state.request(now);
        assert_eq!(state.due(), Some(now));
    }

    #[test]
    fn queue_reopening_without_a_purge_requests_one_fresh_idr() {
        let t = Instant::now();
        let mut state = Recovery::default();
        state.observe(KH265, DELTA, false, t);
        assert_eq!(state.due(), None);
        // Don't probe the reopened queue with an undecodable delta.
        assert_eq!(state.deliver(KH265, DELTA, t, || panic!()).0, None);
        assert_eq!(state.deliver(KH265, DELTA, t, || panic!()).0, None);
        assert_eq!(state.due(), Some(t));
        state.observe(KH265, IDR, true, t);
        assert_eq!(state.due(), None);
    }

    #[test]
    fn purge_or_rejected_idr_blocks_deltas_until_an_independent_frame_is_queued() {
        let t = Instant::now();
        let mut state = Recovery::default();
        state.discontinuity(t);
        state.sent(t);
        for au in [DELTA, &IDR[6..]] {
            assert_eq!(
                state.deliver(KH265, au, t, || panic!("broken chain")).0,
                None
            );
        }
        assert_eq!(state.deliver(KH265, IDR, t, || false).0, Some(false));
        assert_eq!(state.deliver(KH265, DELTA, t, || panic!()).0, None);
        assert_eq!(state.due(), Some(t + Recovery::SPACING));
        assert_eq!(state.deliver(KH265, IDR, t, || true).0, Some(true));
        assert_eq!(state.deliver(KH265, DELTA, t, || true).0, Some(true));
        state.discontinuity(t);
        state.sent(t);
        for _ in 0..11 {
            state.deliver(KH265, DELTA, t, || panic!());
        }
        let after = t + Duration::from_secs(1);
        assert_eq!(
            state.deliver(KH265, DELTA, after, || panic!()).1,
            Outcome::Timeout
        );
    }
    #[test]
    fn timeout_requires_output_not_just_elapsed_time() {
        let t = Instant::now();
        let mut state = Recovery::default();
        state.sent(t);
        let after_pause = t + Duration::from_secs(10);
        for _ in 0..11 {
            assert_eq!(
                state.observe(KH265, DELTA, true, after_pause),
                Outcome::Continue
            );
        }
        assert_eq!(
            state.observe(KH265, DELTA, true, after_pause),
            Outcome::Timeout
        );
    }
}
