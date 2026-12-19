//! Controller pose diagnostics: how often poses arrive, how old they are, and in which frame
//! the headset reports velocities. Logged every 5 s per hand while poses arrive.

use std::time::{Duration, Instant};

use tracing::info;

use crate::vr::session::PoseSnapshot;

const REPORT_EVERY: Duration = Duration::from_secs(5);

/// Running min / max / sum of one quantity.
#[derive(Debug, Default, Clone, Copy)]
struct Agg {
    n: u32,
    sum: f64,
    min: f64,
    max: f64,
}

impl Agg {
    fn add(&mut self, v: f64) {
        if !v.is_finite() {
            return;
        }
        if self.n == 0 {
            self.min = v;
            self.max = v;
        } else {
            self.min = self.min.min(v);
            self.max = self.max.max(v);
        }
        self.n += 1;
        self.sum += v;
    }
    fn avg(&self) -> f64 {
        if self.n == 0 {
            f64::NAN
        } else {
            self.sum / f64::from(self.n)
        }
    }
    fn show(&self) -> String {
        if self.n == 0 {
            "-".into()
        } else {
            format!("{:.2}/{:.2}/{:.2}", self.avg(), self.min, self.max)
        }
    }
}

#[derive(Debug, Default)]
pub struct ControllerPoseStats {
    window_start: Option<Instant>,
    poses: u32,
    duplicates: u32,
    prev: Option<(PoseSnapshot, Instant)>,
    /// Headset sample spacing (ms) from pose timestamps.
    sample_dt_ms: Agg,
    /// Arrival spacing on the PC (ms).
    arrival_dt_ms: Agg,
    /// Pose timestamp minus the estimated headset clock "now" (ms): < 0 old, > 0 predicted.
    age_ms: Agg,
    /// Reported angular velocity vs. the measured rotation, as world / local frame (rad/s).
    ang_err_world: Agg,
    ang_err_local: Agg,
    ang_measured: Agg,
    /// Reported linear velocity vs. the measured position change (m/s).
    lin_err: Agg,
    lin_measured: Agg,
}

impl ControllerPoseStats {
    /// Record one pose; `clock_offset_us` is headset clock minus PC monotonic clock.
    pub fn observe(&mut self, hand: &str, pose: &PoseSnapshot, clock_offset_us: i64) {
        if !pose.active {
            return;
        }
        let now = Instant::now();
        let start = *self.window_start.get_or_insert(now);
        let hmd_now_ns =
            i128::from(crate::stream_clock::now_ns()) + i128::from(clock_offset_us) * 1000;
        if let Some((prev, prev_at)) = &self.prev {
            if prev.timestamp_ns == pose.timestamp_ns {
                self.duplicates += 1;
                return;
            }
            let dt = (pose.timestamp_ns - prev.timestamp_ns) as f64 * 1e-9;
            self.sample_dt_ms.add(dt * 1e3);
            self.arrival_dt_ms
                .add(now.saturating_duration_since(*prev_at).as_secs_f64() * 1e3);
            if dt > 0.0005 && dt < 0.1 {
                let (w, l) = measured_angular_velocity(prev.orientation, pose.orientation, dt);
                let reported = pose.angular_velocity.map(f64::from);
                self.ang_err_world.add(dist(reported, w));
                self.ang_err_local.add(dist(reported, l));
                self.ang_measured.add(norm(w));
                let v = [0, 1, 2].map(|i| f64::from(pose.position[i] - prev.position[i]) / dt);
                self.lin_err
                    .add(dist(pose.linear_velocity.map(f64::from), v));
                self.lin_measured.add(norm(v));
            }
        }
        self.age_ms
            .add((i128::from(pose.timestamp_ns) - hmd_now_ns) as f64 * 1e-6);
        self.poses += 1;
        self.prev = Some((pose.clone(), now));

        let elapsed = now.saturating_duration_since(start);
        if elapsed >= REPORT_EVERY {
            info!(
                hand,
                rate_hz = format!("{:.1}", f64::from(self.poses) / elapsed.as_secs_f64()),
                duplicates = self.duplicates,
                sample_dt_ms = self.sample_dt_ms.show(),
                arrival_dt_ms = self.arrival_dt_ms.show(),
                ts_minus_now_ms = self.age_ms.show(),
                ang_measured = self.ang_measured.show(),
                ang_err_world = self.ang_err_world.show(),
                ang_err_local = self.ang_err_local.show(),
                lin_measured = self.lin_measured.show(),
                lin_err = self.lin_err.show(),
                "controller pose stats (avg/min/max)"
            );
            let prev = self.prev.take();
            *self = Self {
                prev,
                ..Self::default()
            };
        }
    }
}

fn norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    norm([a[0] - b[0], a[1] - b[1], a[2] - b[2]])
}

/// Angular velocity (rad/s) turning `q1` into `q2` over `dt`, expressed in the world frame and
/// in the body (local) frame. Quaternions are `[x, y, z, w]`.
fn measured_angular_velocity(q1: [f32; 4], q2: [f32; 4], dt: f64) -> ([f64; 3], [f64; 3]) {
    let a = q1.map(f64::from);
    let b = q2.map(f64::from);
    let inv = |q: [f64; 4]| [-q[0], -q[1], -q[2], q[3]];
    let mul = |p: [f64; 4], q: [f64; 4]| {
        [
            p[3] * q[0] + p[0] * q[3] + p[1] * q[2] - p[2] * q[1],
            p[3] * q[1] - p[0] * q[2] + p[1] * q[3] + p[2] * q[0],
            p[3] * q[2] + p[0] * q[1] - p[1] * q[0] + p[2] * q[3],
            p[3] * q[3] - p[0] * q[0] - p[1] * q[1] - p[2] * q[2],
        ]
    };
    let to_rate = |d: [f64; 4]| {
        // Shortest rotation, small-angle safe: axis * angle / dt.
        let d = if d[3] < 0.0 { d.map(|c| -c) } else { d };
        let s = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if s < 1e-12 {
            return [0.0; 3];
        }
        let angle = 2.0 * s.atan2(d[3]);
        [0, 1, 2].map(|i| d[i] / s * angle / dt)
    };
    (to_rate(mul(b, inv(a))), to_rate(mul(inv(a), b)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measured_angular_velocity_tells_world_from_local_frame() {
        // Body yawed 90 degrees about world Y, then pitching about its own X axis: in the world
        // frame that rotation is about -Z... check both frames against a known case.
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let q1 = [0.0, h as f32, 0.0, h as f32]; // 90 deg about Y
        // Small rotation of 0.01 rad about the body's X axis: q2 = q1 * dq.
        let e = 0.005f64;
        let dq = [e.sin(), 0.0, 0.0, e.cos()];
        let mul = |p: [f64; 4], q: [f64; 4]| {
            [
                p[3] * q[0] + p[0] * q[3] + p[1] * q[2] - p[2] * q[1],
                p[3] * q[1] - p[0] * q[2] + p[1] * q[3] + p[2] * q[0],
                p[3] * q[2] + p[0] * q[1] - p[1] * q[0] + p[2] * q[3],
                p[3] * q[3] - p[0] * q[0] - p[1] * q[1] - p[2] * q[2],
            ]
        };
        let q2 = mul(q1.map(f64::from), dq).map(|c| c as f32);
        let (world, local) = measured_angular_velocity(q1, q2, 0.01);
        assert!((local[0] - 1.0).abs() < 1e-3, "local {local:?}");
        // Body X after a 90 degree yaw about Y points along world -Z.
        assert!((world[2] + 1.0).abs() < 1e-3, "world {world:?}");
    }
}
