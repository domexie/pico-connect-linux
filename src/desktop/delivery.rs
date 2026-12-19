//! Delivery observations shared by all desktop encoders. Only accepted frames count.
use std::time::{Duration, Instant};
use tokio::sync::watch;

use crate::media::encoder::annexb_is_keyframe;
use crate::proto::ps_rpc::video_codec_config::VideoCodecType;
use crate::transport::tcp::PeerSender;

#[derive(Default, Clone, Copy)]
pub(crate) struct DeliveryStatus {
    pub gap: Option<Instant>,
    pub active: Option<Instant>,
}

pub(super) struct Delivery<'a> {
    status: &'a watch::Sender<DeliveryStatus>,
    losses: Option<watch::Receiver<u64>>,
    last: Option<Instant>,
    broken: Option<Instant>,
    window: Instant,
    delivered: u32,
}

pub(super) enum Action {
    Send,
    Withhold,
    Restart,
}

impl<'a> Delivery<'a> {
    pub fn new(sender: &PeerSender, status: &'a watch::Sender<DeliveryStatus>) -> Self {
        let mut losses = sender.subscribe_resync();
        if let Some(rx) = &mut losses {
            rx.mark_unchanged();
        }
        status.send_replace(DeliveryStatus::default());
        Self {
            status,
            losses,
            last: None,
            broken: None,
            window: Instant::now(),
            delivered: 0,
        }
    }

    pub fn classify(&mut self, codec: VideoCodecType, au: &[u8]) -> Action {
        if self.status.is_closed() {
            return Action::Send;
        }
        let now = Instant::now();
        if let Some(rx) = &mut self.losses
            && rx.has_changed().unwrap_or(false)
        {
            rx.mark_unchanged();
            self.broken.get_or_insert(now);
        }
        self.action(codec, au, now)
    }

    fn action(&mut self, codec: VideoCodecType, au: &[u8], now: Instant) -> Action {
        let Some(since) = self.broken else {
            return Action::Send;
        };
        // IVF/AV1 has no Annex-B NAL units. Preserve the normal AV1 path rather
        // than treating every independent AV1 frame as a lost reference.
        if annexb_is_keyframe(codec, au) != Some(false) {
            self.broken = None;
            Action::Send
        } else if now.duration_since(since) >= Duration::from_millis(500) {
            Action::Restart
        } else {
            Action::Withhold
        }
    }

    pub fn record(&mut self, accepted: bool) {
        if self.status.is_closed() {
            return;
        }
        let now = Instant::now();
        if accepted {
            self.success(now);
        } else {
            self.broken.get_or_insert(now);
        }
    }

    fn success(&mut self, now: Instant) {
        if self
            .last
            .replace(now)
            .is_some_and(|last| now.duration_since(last) >= Duration::from_millis(250))
        {
            self.status.send_modify(|s| s.gap = Some(now));
        }
        self.delivered += 1;
        let elapsed = now.duration_since(self.window);
        if elapsed >= Duration::from_millis(500) {
            let active = f64::from(self.delivered) >= 12.0 * elapsed.as_secs_f64();
            self.status
                .send_modify(|s| s.active = active.then_some(now));
            self.delivered = 0;
            self.window = now;
        }
    }
}

// Do not consume and discard a request for a new binding during the cooldown
// following the previous decoder's IDR. Coalesce without extending the deadline.
#[derive(Default)]
pub(super) struct Keyframes {
    last: Option<Instant>,
    pub due: Option<Instant>,
}

impl Keyframes {
    pub fn request(&mut self, now: Instant) {
        self.due.get_or_insert_with(|| {
            self.last
                .map_or(now, |last| now.max(last + Duration::from_millis(250)))
        });
    }
    pub fn sent(&mut self, now: Instant) {
        self.last = Some(now);
        self.due = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use VideoCodecType::{KAv1, KH264};

    #[test]
    fn the_new_binding_gets_an_idr_after_cooldown() {
        let mut req = Keyframes::default();
        let now = Instant::now();
        req.sent(now);
        req.request(now + Duration::from_millis(10));
        req.request(now + Duration::from_millis(240));
        assert_eq!(req.due, Some(now + Duration::from_millis(250)));
        req.sent(req.due.unwrap());
        assert!(req.due.is_none());
    }

    #[test]
    fn fallback_reports_activity_and_resumes_on_independent_frames() {
        let (tx, rx) = watch::channel(DeliveryStatus::default());
        let now = Instant::now();
        let mut d = Delivery {
            status: &tx,
            losses: None,
            last: None,
            broken: Some(now),
            window: now,
            delivered: 0,
        };
        assert!(matches!(
            d.action(KH264, &[0, 0, 1, 1], now),
            Action::Withhold
        ));
        assert!(matches!(d.action(KH264, &[0, 0, 1, 5], now), Action::Send));
        for i in 0..=10 {
            d.success(now + Duration::from_millis(i * 50));
        }
        assert!(rx.borrow().active.is_some());
        assert!(rx.borrow().gap.is_none());
        d.success(now + Duration::from_secs(2));
        assert!(rx.borrow().active.is_none());
        assert!(rx.borrow().gap.is_some());
        d.broken = Some(now);
        assert!(matches!(
            d.action(KAv1, &[0x12, 0, 0x0a], now + Duration::from_secs(1)),
            Action::Send
        ));
        d.broken = Some(now);
        assert!(matches!(
            d.action(KH264, &[0, 0, 1, 1], now + Duration::from_secs(1)),
            Action::Restart
        ));
    }
}
