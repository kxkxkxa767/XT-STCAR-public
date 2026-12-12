//! Coherent short planar returns can support the range of an observed RGB edge outside the scan radius.
use super::{CAM_HEIGHT_M, Pose2, Ray, VisualFrame, lens_at_cam_time};
use crate::race_cam_features::board_image::Boundary;
#[derive(Clone, Copy, Debug, Default)]
struct Plane {
    nx: f64,
    ny: f64,
    d: f64,
    lo: f64,
    hi: f64,
    noise: f64,
    center: (f64, f64),
    angle_sigma: f64,
}
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct LocalPlanes {
    short_only: bool,
    plane: [Plane; 10],
    n: usize,
}
#[derive(Clone, Copy)]
struct VisualNormal {
    x: f64,
    y: f64,
    angle_sigma: f64,
}
fn surface_normal(frame: &VisualFrame, edge: &Boundary, pitch: f64) -> Option<VisualNormal> {
    let (sp, cp) = pitch.sin_cos();
    let slope = |v: f64| (sp - v * cp) / (cp + v * sp);
    let mut az = [0.; 10];
    let mut scale = [0.; 10];
    let mut count = 0;
    for z in &frame.cols {
        let gap = f64::from(edge.u - z.u) * f64::from(edge.near_side);
        if !z.valid
            || !(14.0..=102.).contains(&gap)
            || z.confidence < 0.43
            || z.v_top < 27.
            || z.v_bot > 458.
        {
            continue;
        }
        let base = f64::from(z.yn);
        let q = slope(f64::from(z.yn_top)) - slope(base);
        if !(0.07..1.20).contains(&q) {
            continue;
        }
        az[count] = f64::from(z.xn) / (cp + base * sp);
        scale[count] = q;
        count += 1;
    }
    if count < 5 {
        return None;
    }
    let mut gradients = [0.; 45];
    let mut k = 0;
    for i in 0..count {
        for j in i + 1..count {
            let span = az[i] - az[j];
            if span.abs() > 0.045 {
                gradients[k] = (scale[i] - scale[j]) / span;
                k += 1;
            }
        }
    }
    if k < 6 {
        return None;
    }
    gradients[..k].sort_unstable_by(f64::total_cmp);
    let rate = 0.5 * (gradients[k / 2] + gradients[(k - 1) / 2]);
    let mut offsets = [0.; 10];
    for i in 0..count {
        offsets[i] = scale[i] - rate * az[i];
    }
    offsets[..count].sort_unstable_by(f64::total_cmp);
    let base = 0.5 * (offsets[count / 2] + offsets[(count - 1) / 2]);
    let length = base.hypot(rate);
    let spread = (offsets[3 * count / 4] - offsets[count / 4]).max(0.003);
    let width = (az[count - 1] - az[0]).abs();
    if spread > 0.032 || width < 0.10 || length < 0.10 {
        return None;
    }
    let angle_sigma = (spread / (width * length)).clamp(0.02, 0.14);
    Some(VisualNormal {
        x: base / length,
        y: -rate / length,
        angle_sigma,
    })
}

impl LocalPlanes {
    pub fn measured(rays: &[Ray], age: f64, speed: f64, omega: f64, cam_yaw: f64) -> Self {
        let (ox, oy, yaw, _, _) = lens_at_cam_time(
            Pose2 {
                x_m: 0.,
                y_m: 0.,
                yaw_rad: 0.,
            },
            cam_yaw,
            age,
            speed,
            omega,
        );
        let (s, c) = yaw.sin_cos();
        let xy = |r: &Ray| {
            let x = r.ox + r.range * r.dx - ox;
            let y = r.oy + r.range * r.dy - oy;
            (c * x + s * y, c * y - s * x)
        };
        let mut result = Self {
            short_only: true,
            ..Default::default()
        };
        let mut a = 0;
        while a + 5 < rays.len() {
            let mut b = a + 1;
            let mut last = xy(&rays[a]);
            let first = last;
            while b < rays.len() {
                let q = xy(&rays[b]);
                let lim = 0.058 + 0.032 * rays[b - 1].range;
                if rays[b].bin - rays[b - 1].bin > 3
                    || (q.0 - last.0).hypot(q.1 - last.1) > lim
                    || (q.0 - first.0).hypot(q.1 - first.1) > 0.68
                {
                    break;
                }
                last = q;
                b += 1;
            }
            if b - a >= 6 {
                let count = (b - a) as f64;
                let mut center = (0., 0.);
                for r in &rays[a..b] {
                    let (x, y) = xy(r);
                    center.0 += x / count;
                    center.1 += y / count;
                }
                let (mut xx, mut yy, mut xyc) = (0., 0., 0.);
                for r in &rays[a..b] {
                    let (x, y) = xy(r);
                    let (dx, dy) = (x - center.0, y - center.1);
                    xx += dx * dx;
                    yy += dy * dy;
                    xyc += dx * dy;
                }
                let theta = (2. * xyc).atan2(xx - yy) * 0.5;
                let (ty, tx) = theta.sin_cos();
                let (nx, ny) = (-ty, tx);
                let d = nx * center.0 + ny * center.1;
                let (mut lo, mut hi, mut sq) = (f64::INFINITY, f64::NEG_INFINITY, 0.);
                for r in &rays[a..b] {
                    let (x, y) = xy(r);
                    let along = tx * x + ty * y;
                    lo = lo.min(along);
                    hi = hi.max(along);
                    sq += (nx * x + ny * y - d).powi(2);
                }
                let noise = (sq / count).sqrt();
                if hi - lo >= 0.095 && noise < 0.012 && d.abs() > 0.11 && hi - lo > 9. * noise {
                    if hi - lo > 0.13
                        && rays[a..b].iter().filter(|r| r.range > 0.69).take(6).count() >= 6
                    {
                        result.short_only = false;
                    }
                    let v = Plane {
                        nx,
                        ny,
                        d,
                        lo,
                        hi,
                        noise,
                        center,
                        angle_sigma: ((noise * noise + 0.00010) / (xx + yy).max(0.0001))
                            .sqrt()
                            .clamp(0.007, 0.18),
                    };
                    if result.n < 10 {
                        result.plane[result.n] = v;
                        result.n += 1;
                    } else if let Some((k, worst)) = result
                        .plane
                        .iter()
                        .enumerate()
                        .min_by(|(_, x), (_, y)| (x.hi - x.lo).total_cmp(&(y.hi - y.lo)))
                        && v.hi - v.lo > worst.hi - worst.lo
                    {
                        result.plane[k] = v;
                    }
                }
            }
            a = if b - a >= 7 { b - 2 } else { b };
        }
        result
    }
    /// Positive evidence that one measured plane spans both image rays. Empty bearings provide no veto.
    pub fn continues_at(&self, edge: &Boundary, pitch: f64, height: f64) -> bool {
        let (sp, cp) = pitch.sin_cos();
        let b = f64::from(edge.xn) / (cp + sp * f64::from(edge.yn));
        let low = f64::from(edge.bottom_yn);
        let high = low - f64::from(edge.height_span);
        let elevation = |y: f64| (sp - y * cp) / (cp + y * sp);
        let dz = elevation(high) - elevation(low);
        if dz < 0.065 {
            return false;
        }
        let visual = height / dz;
        self.plane[..self.n].iter().any(|p| {
            let den = p.nx - p.ny * b;
            if den.abs() < 0.21 || p.noise > 0.010 {
                return false;
            }
            let f = p.d / den;
            if f <= 0.3 || f > visual * 1.22 + 0.08 {
                return false;
            }
            let at = p.ny * f + p.nx * b * f;
            let side_distance = (at - p.lo).min(p.hi - at);
            if side_distance < 0.06 {
                return false;
            }
            let bearing_at = |t: f64| {
                let x = p.nx * p.d + p.ny * t;
                let y = p.ny * p.d - p.nx * t;
                if x < 0.18 {
                    return None;
                }
                Some(-y / x)
            };
            let (Some(a), Some(z)) = (bearing_at(p.lo), bearing_at(p.hi)) else {
                return false;
            };
            let pad = 0.030 * (1. + b * b);
            b > a.min(z) + pad && b < a.max(z) - pad
        })
    }

    pub fn edge_range(&self, frame: &VisualFrame, e: &Boundary, pitch: f64) -> Option<(f64, f64)> {
        let (sp, cp) = pitch.sin_cos();
        let horiz = |x: f64, y: f64| x / (cp + sp * y);
        let el = |y: f64| (sp - y * cp) / (cp + y * sp);
        let bearing = horiz(e.xn.into(), e.yn.into());
        let mut best = f64::INFINITY;
        let mut fbest = 0.0f64;
        // A short nearby arc extrapolated to a distant edge is sensitive to tiny angle errors.
        // For a planar face, inverse depth is linear in horizontal bearing. The slope of the
        // observed top-to-foot separation gives its normal without a known panel length or height.
        let normal = if self.short_only && self.n > 0 {
            surface_normal(frame, e, pitch)
        } else {
            None
        };

        let mut other = None;
        for &raw in &self.plane[..self.n] {
            let mut p = raw;
            let den = raw.nx - raw.ny * bearing;
            let raw_forward = raw.d / den;
            let at = raw.ny * raw_forward + raw.nx * bearing * raw_forward;
            let extension = (at - raw.hi).max(raw.lo - at).max(0.);
            let nearby = raw.center.0.hypot(raw.center.1) < 0.69
                && extension > 0.30
                && raw_forward.is_finite()
                && raw_forward > 0.4;
            if nearby && let Some(v) = normal {
                let dot = raw.nx * v.x + raw.ny * v.y;
                if dot.abs() > 0.965 {
                    let w = (raw.angle_sigma.powi(2)
                        / (raw.angle_sigma.powi(2) + v.angle_sigma.powi(2)))
                    .clamp(0., 0.80);
                    let nx = raw.nx + w * (v.x * dot.signum() - raw.nx);
                    let ny = raw.ny + w * (v.y * dot.signum() - raw.ny);
                    let norm = nx.hypot(ny);
                    p.nx = nx / norm;
                    p.ny = ny / norm;
                    p.d = p.nx * raw.center.0 + p.ny * raw.center.1;
                    let a = p.ny * raw.center.0 - p.nx * raw.center.1;
                    let b = raw.ny * raw.center.0 - raw.nx * raw.center.1;
                    p.lo += a - b;
                    p.hi += a - b;
                }
            }
            let intersect = |b: f64| -> Option<(f64, f64)> {
                let den = p.nx - p.ny * b;
                if den.abs() < 0.14 {
                    return None;
                }
                let f = p.d / den;
                if !(0.3..=4.1).contains(&f) {
                    return None;
                }
                let along = p.ny * f + p.nx * b * f;
                let extra = (along - p.hi).max(p.lo - along).max(0.);
                (extra <= (0.33 + 3.2 * (p.hi - p.lo)).min(1.55)).then_some((f, extra))
            };
            let Some((depth, extension)) = intersect(bearing) else {
                continue;
            };
            let mut heights = [0.; 10];
            let mut bases = [0.; 10];
            let mut n = 0;
            for col in &frame.cols {
                let gap = (f64::from(e.u) - f64::from(col.u)) * f64::from(e.near_side);
                if !(14.0..=95.0).contains(&gap)
                    || !col.valid
                    || col.v_top < 27.
                    || col.v_bot > 458.
                    || col.confidence < 0.43
                {
                    continue;
                }
                let Some((f, _)) = intersect(horiz(col.xn.into(), col.yn.into())) else {
                    continue;
                };
                let b = el(col.yn.into());
                let t = el(col.yn_top.into());
                let height = f * (t - b);
                let base = CAM_HEIGHT_M + f * b;
                if !(0.26..=0.57).contains(&height) || !(-0.055..=0.115).contains(&base) {
                    continue;
                }
                heights[n] = height;
                bases[n] = base;
                n += 1;
            }
            if n < 4 {
                continue;
            }
            heights[..n].sort_unstable_by(f64::total_cmp);
            bases[..n].sort_unstable_by(f64::total_cmp);
            let spread = heights[3 * n / 4] - heights[n / 4];
            let foot_spread = bases[3 * n / 4] - bases[n / 4];
            if spread > 0.043 || foot_spread > 0.042 {
                continue;
            }
            let score =
                spread + foot_spread + 0.055 * extension / (p.hi - p.lo + 0.10) + 2. * p.noise;
            if score < best {
                if fbest > 0. && (fbest - depth).abs() > 0.18 * depth {
                    other = Some(best);
                }
                best = score;
                fbest = depth;
            } else if (fbest - depth).abs() > 0.18 * depth {
                other = Some(other.map_or(score, |v: f64| v.min(score)));
            }
        }
        (fbest > 0. && other.is_none_or(|v| v > 1.5 * best + 0.018)).then_some((fbest, best))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::race_cam_features::{CAM_AHEAD_LIDAR_M, WallColObs};
    #[test]
    fn a_lidar_plane_measured_on_both_sides_vetoes_a_painted_join() {
        let front = 1.20;
        let beams: Vec<_> = (2..32)
            .map(|bin| {
                let (dy, dx) = (-(bin as f64).to_radians()).sin_cos();
                Ray {
                    bin,
                    dx,
                    dy,
                    ox: 0.,
                    oy: 0.,
                    range: front / dx,
                }
            })
            .collect();
        let planes = LocalPlanes::measured(&beams, 0., 0., 0., 0.);
        let forward = front - CAM_AHEAD_LIDAR_M;
        let seam = Boundary {
            u: 492.,
            xn: 0.34,
            yn: 0.,
            near_side: -1,
            confidence: 1.,
            height_span: (0.4 / forward) as f32,
            bottom_yn: (CAM_HEIGHT_M / forward) as f32,
        };
        assert!(planes.continues_at(&seam, 0., 0.40));
        let missed_foreground = Boundary {
            height_span: 1.10,
            ..seam
        };
        assert!(!planes.continues_at(&missed_foreground, 0., 0.40));
    }

    #[test]
    fn near_cloud_estimates_range_only_on_the_visible_side_of_the_actual_plane() {
        let side = 0.25_f64;
        let mut beams = Vec::new();
        for bin in 0..360 {
            let (dy, dx) = (-(bin as f64).to_radians()).sin_cos();
            if dy > 0.0 {
                let r = side / dy;
                if r <= 0.5 {
                    beams.push(Ray {
                        bin,
                        dx,
                        dy,
                        range: r,
                        ox: 0.,
                        oy: 0.,
                    });
                }
            }
        }
        let planes = LocalPlanes::measured(&beams, 0., 0., 0., 0.);
        let mut frame = VisualFrame::default();
        let x = 0.88;
        let slope = -side / x;
        let central = (350. + 426. * slope) as f32;
        for (k, col) in frame.cols.iter_mut().enumerate() {
            let u = (8 + 10 * k) as f64;
            let ratio = (u - 350.) / 426.;
            if ratio >= slope {
                continue;
            }
            let f = -side / ratio;
            let yb = CAM_HEIGHT_M / f;
            let yt = (CAM_HEIGHT_M - 0.40) / f;
            *col = WallColObs {
                valid: true,
                u: u as f32,
                v_top: (228. + 424. * yt) as f32,
                v_bot: (228. + 424. * yb) as f32,
                xn: ratio as f32,
                yn: yb as f32,
                yn_top: yt as f32,
                confidence: 0.95,
                has_rail: false,
            };
        }
        let edge = Boundary {
            u: central,
            xn: slope as f32,
            yn: 0.,
            near_side: 1,
            confidence: 1.,
            height_span: (0.40 / x) as f32,
            bottom_yn: (CAM_HEIGHT_M / x) as f32,
        };
        let (actual, _) = planes
            .edge_range(&frame, &edge, 0.)
            .expect("visible planar support");
        assert!((actual - x).abs() < 0.015 && actual + CAM_AHEAD_LIDAR_M > 0.5);
        assert!(!planes.continues_at(&edge, 0., 0.40));
        assert!(
            LocalPlanes::default()
                .edge_range(&frame, &edge, 0.)
                .is_none()
        );
    }
}
