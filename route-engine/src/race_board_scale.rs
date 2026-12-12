//! Passive local camera range calibration against contiguous measured LiDAR planes.
use super::{BOARD_TOP_H_M, CAM_HEIGHT_M, Pose2, Ray, VisualFrame, lens_at_cam_time};
use crate::race_cam_features::{NUM_COLS, WallColObs};

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Scale {
    height: f64,
    frames: u16,
    last_frame: Option<i64>,
}
fn slopes(c: &WallColObs, p: f64) -> Option<(f64, f64)> {
    if !c.valid || c.confidence < 0.43 || c.v_bot > 458. || c.v_top < 28. || c.v_bot - c.v_top < 26.
    {
        return None;
    }
    let (sp, cp) = p.sin_cos();
    let t = f64::from(c.yn_top);
    let b = f64::from(c.yn);
    let span = (sp - t * cp) / (cp + t * sp) - (sp - b * cp) / (cp + b * sp);
    (span > 0.042 && span < 1.45).then_some((f64::from(c.xn) / (cp + b * sp), span))
}
impl Scale {
    pub fn height(&self) -> Option<f64> {
        (self.frames >= 2).then_some(self.height)
    }
    #[allow(clippy::too_many_arguments)]
    pub fn observe(
        &mut self,
        obs: &VisualFrame,
        beams: &[Ray],
        age: f64,
        speed: f64,
        yaw: f64,
        cam_yaw: f64,
        pitch: f64,
    ) {
        if self.last_frame == Some(obs.frame) || age.abs() > 0.22 || beams.len() < 9 {
            return;
        }
        self.last_frame = Some(obs.frame);
        let (x, y, h, _, _) = lens_at_cam_time(
            Pose2 {
                x_m: 0.,
                y_m: 0.,
                yaw_rad: 0.,
            },
            cam_yaw,
            age,
            speed,
            yaw,
        );
        let (sh, ch) = h.sin_cos();
        let mut depths = [f64::INFINITY; NUM_COLS];
        let ratios = obs.cols.map(|v| slopes(&v, pitch));
        for ray in beams.windows(7) {
            if ray[6].bin - ray[0].bin > 8 {
                continue;
            }
            let to_xy = |r: &Ray| (r.ox + r.dx * r.range, r.oy + r.dy * r.range);
            let (a, b) = (to_xy(&ray[0]), to_xy(&ray[6]));
            let (vx, vy) = (b.0 - a.0, b.1 - a.1);
            let len = vx.hypot(vy);
            if !(0.072..=0.88).contains(&len) {
                continue;
            }
            let (nx, ny) = (-vy / len, vx / len);
            if ray[1..6].iter().any(|r| {
                let p = to_xy(r);
                (nx * (p.0 - a.0) + ny * (p.1 - a.1)).abs() > 0.022
            }) {
                continue;
            }
            let horizontal = |p: (f64, f64)| {
                let (dx, dy) = (p.0 - x, p.1 - y);
                let f = dx * ch + dy * sh;
                (f, (-dy * ch + dx * sh) / f)
            };
            let (fa, ua) = horizontal(a);
            let (fb, ub) = horizontal(b);
            if fa.min(fb) < 0.32 || fa.max(fb) > 5.0 || ua.min(ub) > 1.12 || ua.max(ub) < -1.12 {
                continue;
            }
            let (lo, hi) = (ua.min(ub), ua.max(ub));
            for (k, z) in ratios.iter().enumerate() {
                let Some((u, _)) = *z else {
                    continue;
                };
                if u < lo || u > hi {
                    continue;
                }
                let denom = nx * (ch + sh * u) + ny * (sh - ch * u);
                if denom.abs() < 0.27 {
                    continue;
                }
                let f = (nx * (a.0 - x) + ny * (a.1 - y)) / denom;
                if (0.32..=5.).contains(&f) {
                    depths[k] = depths[k].min(f);
                }
            }
        }
        let mut values = [0.; NUM_COLS];
        let mut n = 0usize;
        for (k, z) in ratios.iter().enumerate() {
            let Some((_, span)) = z else {
                continue;
            };
            let height = depths[k] * span;
            if !(0.25..=0.565).contains(&height) {
                continue;
            }
            values[n] = height;
            n += 1;
        }
        if n < 5 {
            return;
        }
        let v = &mut values[..n];
        v.sort_unstable_by(f64::total_cmp);
        if v[3 * n / 4] - v[n / 4] > 0.046 {
            return;
        }
        let med = v[n / 2];
        let alpha = 1. / (f64::from(self.frames) + 1.).min(14.);
        self.height += alpha * (med - self.height);
        self.frames = self.frames.saturating_add(1);
    }
    /// Optional optical estimate from visible top and foot across multiple depths.
    /// The known lens height sets metric scale. Never used if the solution is ill conditioned.
    fn optical(obs: &VisualFrame, pitch: f64, zbot: f64) -> Option<f64> {
        let mut v = [0.; NUM_COLS];
        let mut n = 0;
        let (sp, cp) = pitch.sin_cos();
        for c in &obs.cols {
            let Some((_, s)) = slopes(c, pitch) else {
                continue;
            };
            let y = f64::from(c.yn);
            let tan = (y * cp - sp) / (cp + y * sp);
            if !(0.085..=0.49).contains(&tan) {
                continue;
            }
            let a = (CAM_HEIGHT_M - zbot) * s / tan;
            if !(0.27..=0.54).contains(&a) {
                continue;
            }
            v[n] = a;
            n += 1;
        }
        if n < 7 {
            return None;
        }
        v[..n].sort_unstable_by(f64::total_cmp);
        (v[3 * n / 4] - v[n / 4] < 0.052).then_some(v[n / 2])
    }
    pub fn effective_height(&self, frame: &VisualFrame, pitch: f64, rail: f64) -> f64 {
        self.height()
            .or_else(|| Self::optical(frame, pitch, rail))
            .unwrap_or(BOARD_TOP_H_M)
    }
}
