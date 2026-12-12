//! Motion-related correction of board rays, sampled strictly before exposure.
use crate::race_cam_features::{VisualFrame, undistort_pixel};
use std::sync::LazyLock;

const CAPACITY: usize = 96;

struct Profile {
    window_s: f64,
    lag_s: f64,
    pitch_deg_per_mps2: f64,
    roll_deg_per_mps2: f64,
    max_angle_deg: f64,
}
static PROFILE: LazyLock<Option<Profile>> = LazyLock::new(|| {
    let c: serde_json::Value =
        serde_json::from_str(include_str!("../../config/race-camera-motion.json")).ok()?;
    Some(Profile {
        window_s: c["window_ms"].as_f64()? * 0.001,
        lag_s: c["lag_ms"].as_f64()? * 0.001,
        pitch_deg_per_mps2: c["pitch_deg_per_forward_mps2"].as_f64()?,
        roll_deg_per_mps2: c["roll_deg_per_left_mps2"].as_f64()?,
        max_angle_deg: c["max_angle_deg"].as_f64()?,
    })
});

#[derive(Debug, Clone, Copy)]
pub(crate) struct ExposureTilt {
    pitch: f64,
    roll: f64,
}
#[derive(Clone, Copy, Default)]
struct Acceleration {
    at_ms: u64,
    forward: f64,
    left: f64,
}
pub(crate) struct ExposureHistory {
    samples: [Acceleration; CAPACITY],
    count: usize,
    next: usize,
}
impl Default for ExposureHistory {
    fn default() -> Self {
        Self {
            samples: [Acceleration::default(); CAPACITY],
            count: 0,
            next: 0,
        }
    }
}
impl ExposureHistory {
    pub(crate) fn clear(&mut self) {
        self.count = 0;
        self.next = 0;
    }
    pub(crate) fn push(&mut self, at_ms: u64, forward: f64, left: f64) {
        if !(forward.is_finite() && left.is_finite()) {
            return;
        }
        let last = (self.next + CAPACITY - 1) % CAPACITY;
        if self.count > 0 && at_ms < self.samples[last].at_ms {
            self.clear();
        }
        self.samples[self.next] = Acceleration {
            at_ms,
            forward,
            left,
        };
        self.next = (self.next + 1) % CAPACITY;
        self.count = (self.count + 1).min(CAPACITY);
    }
    pub(crate) fn at(&self, exposure_s: f64) -> Option<ExposureTilt> {
        let profile = PROFILE.as_ref()?;
        let end = exposure_s - profile.lag_s;
        if !end.is_finite() {
            return None;
        }
        let mut forward = [0.; CAPACITY];
        let mut left = [0.; CAPACITY];
        let mut n = 0;
        for offset in 0..self.count {
            let sample = self.samples[(self.next + CAPACITY - 1 - offset) % CAPACITY];
            let at = sample.at_ms as f64 * 0.001;
            if at > end {
                continue;
            }
            if at < end - profile.window_s {
                break;
            }
            if n == 0 && end - at >= 0.060 {
                return None;
            }
            forward[n] = sample.forward;
            left[n] = sample.left;
            n += 1;
        }
        if n < 3 {
            return None;
        }
        let angle = |samples: &mut [f64], gain: f64| {
            samples.sort_unstable_by(f64::total_cmp);
            let median = (samples[(n - 1) / 2] + samples[n / 2]) * 0.5;
            let a = median.signum() * (median.abs() - 0.20).clamp(0., 4.);
            (gain * a)
                .clamp(-profile.max_angle_deg, profile.max_angle_deg)
                .to_radians()
        };
        Some(ExposureTilt {
            pitch: angle(&mut forward[..n], profile.pitch_deg_per_mps2),
            roll: angle(&mut left[..n], profile.roll_deg_per_mps2),
        })
    }
}

pub(crate) fn sparse_wall_weight(raw: &[Option<f64>], coherent: &[Option<f64>; 360]) -> f64 {
    let valid = raw.iter().filter(|r| r.is_some()).count();
    if valid >= 270 {
        return 0.;
    }
    let far = coherent
        .iter()
        .filter(|r| r.is_some_and(|d| d > 1.25))
        .count();
    ((0.75 - valid as f64 / 360.) / 0.40).clamp(0., 1.) * ((24. - far as f64) / 16.).clamp(0., 1.)
}

impl ExposureTilt {
    pub(crate) fn rectify_walls(self, frame: &mut VisualFrame, weight: f64) -> bool {
        if weight <= 0. || (self.pitch == 0. && self.roll == 0.) {
            return false;
        }
        let (sp, cp) = self.pitch.sin_cos();
        let (sr, cr) = self.roll.sin_cos();
        let rectify = |x: f64, y: f64| {
            let xr = cr * x + sr * y;
            let yr = cr * y - sr * x;
            let z = cp + sp * yr;
            ((xr / z) as f32, ((cp * yr - sp) / z) as f32)
        };
        let weight = weight as f32;
        let blend = |raw: f32, corrected: f32| {
            if weight == 1. {
                corrected
            } else {
                raw + weight * (corrected - raw)
            }
        };
        for col in frame.cols.iter_mut().filter(|col| col.valid) {
            let (x, y) = rectify(f64::from(col.xn), f64::from(col.yn));
            let (xt, yt) = undistort_pixel(f64::from(col.u), f64::from(col.v_top));
            col.xn = blend(col.xn, x);
            col.yn = blend(col.yn, y);
            col.yn_top = blend(col.yn_top, rectify(xt, yt).1);
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn later_imu_is_excluded_and_disconnect_clears_samples() {
        let mut h = ExposureHistory::default();
        for t in (200..=500).step_by(10) {
            h.push(t, 0.8, -1.0);
        }
        let original = h.at(0.50).unwrap();
        for t in (510..=650).step_by(10) {
            h.push(t, -4., 4.);
        }
        let late = h.at(0.50).unwrap();
        assert_eq!((original.pitch, original.roll), (late.pitch, late.roll));
        assert!(original.pitch > 0. && original.roll > 0.);
        h.clear();
        assert!(h.at(0.50).is_none());
    }
    #[test]
    fn complete_scan_and_distant_coherent_walls_keep_original_rays() {
        let mut cloud = [Some(0.40); 360];
        assert_eq!(sparse_wall_weight(&cloud, &cloud), 0.);
        cloud[35..].fill(None);
        assert_eq!(sparse_wall_weight(&cloud, &cloud), 1.);
        cloud[..24].fill(Some(1.7));
        assert_eq!(sparse_wall_weight(&cloud, &cloud), 0.);
        cloud[16..24].fill(None);
        assert_eq!(sparse_wall_weight(&cloud, &cloud), 0.5);
    }
}
