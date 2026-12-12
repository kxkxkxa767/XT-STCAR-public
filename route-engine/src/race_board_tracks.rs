//! Measured ends of planar barriers. Bearings in the image never presume a panel length.
use super::{Pose2, Ray};
use crate::race_field_map::Field;

const CAPACITY: usize = 12;
#[derive(Clone, Copy, Debug, Default)]
struct Track {
    x: f64,
    y: f64,
    tx: f64,
    ty: f64, // tangent pointing into the measured board
    last_at: f64,
    first_at: f64,
    count: u16,
    spread: f64,
}
#[derive(Clone, Debug)]
pub(super) struct BoardTracks {
    tracks: [Track; CAPACITY],
    last_photo: Option<i64>,
    last_view: [Option<(f64, f64, f64)>; 2],
}
impl Default for BoardTracks {
    fn default() -> Self {
        Self {
            tracks: [Track::default(); CAPACITY],
            last_photo: None,
            last_view: [None; 2],
        }
    }
}
fn end(ray: Ray) -> (f64, f64) {
    (ray.ox + ray.dx * ray.range, ray.oy + ray.dy * ray.range)
}
fn ray_step(i: usize, dir: isize, len: usize) -> usize {
    (i as isize + dir).rem_euclid(len as isize) as usize
}
fn adjacent(a: usize, b: usize) -> bool {
    matches!(a.abs_diff(b), 1 | 359)
}
impl BoardTracks {
    fn remember(&mut self, at: f64, x: f64, y: f64, tx: f64, ty: f64) {
        if let Some(t) = self
            .tracks
            .iter_mut()
            .filter(|t| t.count > 0 && t.tx * tx + t.ty * ty > 0.88)
            .filter_map(|t| {
                let d = (t.x - x).hypot(t.y - y);
                (d < 0.23).then_some((d, t))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, t)| t)
        {
            if at - t.last_at < 0.055 {
                return;
            }
            let w = 1. / (f64::from(t.count) + 1.).min(9.);
            let d = (t.x - x).hypot(t.y - y);
            t.spread = (1. - w) * t.spread + w * d;
            t.x += w * (x - t.x);
            t.y += w * (y - t.y);
            t.tx += w * (tx - t.tx);
            t.ty += w * (ty - t.ty);
            let n = t.tx.hypot(t.ty);
            t.tx /= n;
            t.ty /= n;
            t.count = t.count.saturating_add(1);
            t.last_at = at;
            return;
        }
        let slot = self
            .tracks
            .iter_mut()
            .filter(|t| t.count == 0 || (at - t.last_at > 0.8 && t.count < 3))
            .min_by_key(|t| t.count);
        if let Some(t) = slot {
            *t = Track {
                x,
                y,
                tx,
                ty,
                first_at: at,
                last_at: at,
                count: 1,
                spread: 0.,
            };
        }
    }
    // Called only under the existing two-axis, low-residual LiDAR calibration path.
    pub fn observe(&mut self, field: &Field, pose: Pose2, at: f64, beams: &[Ray]) {
        let n = beams.len();
        if n < 20 {
            return;
        }
        let (s, c) = pose.yaw_rad.sin_cos();
        for i in 0..n {
            let j = (i + 1) % n;
            let (a, b) = (beams[i], beams[j]);
            if !adjacent(a.bin, b.bin)
                || (a.range - b.range).abs() < 0.24 + 0.04 * a.range.min(b.range)
            {
                continue;
            }
            let (near, far, dir) = if a.range < b.range {
                (i, j, -1)
            } else {
                (j, i, 1)
            };
            let rn = beams[near];
            let rf = beams[far];
            if !(0.25..=6.2).contains(&rn.range) {
                continue;
            }
            let far2 = beams[ray_step(far, -dir, n)];
            if !adjacent(far2.bin, rf.bin) || far2.range < rn.range + 0.21 {
                continue;
            }
            let origin = end(rn);
            let mut points = [(0., 0.); 32];
            points[0] = origin;
            let mut count = 1;
            let mut k = near;
            while count < points.len() {
                let h = ray_step(k, dir, n);
                let r = beams[h];
                let q = end(r);
                let last = points[count - 1];
                if !adjacent(beams[k].bin, r.bin)
                    || (q.0 - last.0).hypot(q.1 - last.1) > 0.07 + 0.05 * beams[k].range
                {
                    break;
                }
                points[count] = q;
                count += 1;
                k = h;
                if (q.0 - origin.0).hypot(q.1 - origin.1) > 0.65 {
                    break;
                }
            }
            if count < 6 {
                continue;
            }
            let tail = points[count - 1];
            let (mut tx, mut ty) = (tail.0 - origin.0, tail.1 - origin.1);
            let span = tx.hypot(ty);
            if span < 0.30 {
                continue;
            }
            tx /= span;
            ty /= span;
            let (nx, ny) = (-ty, tx);
            let normal_d = |(x, y): (f64, f64)| nx * (x - origin.0) + ny * (y - origin.1);
            if points[..count]
                .iter()
                .filter(|&&q| normal_d(q).abs() > 0.028)
                .count()
                * 8
                > count
            {
                continue;
            }
            let den = nx * rf.dx + ny * rf.dy;
            if den.abs() < 0.12 {
                continue;
            }
            let dist = -normal_d((rf.ox, rf.oy)) / den;
            if dist <= 0.10 || dist > rf.range - 0.19 {
                continue;
            }
            let (x2, y2) = (rf.ox + dist * rf.dx, rf.oy + dist * rf.dy);
            if (x2 - origin.0).hypot(y2 - origin.1) > 0.18 {
                continue;
            }
            let (mx, my) = ((origin.0 + x2) * 0.5, (origin.1 + y2) * 0.5);
            let (x, y) = (pose.x_m + c * mx - s * my, pose.y_m + s * mx + c * my);
            let (vx, vy) = (c * tx - s * ty, s * tx + c * ty);
            // Only associate to a measured point on a mapped barrier plane. Do not use its nominal endpoints.
            let same_plane = field.walls.iter().any(|wall| {
                let (cross, normal) = if wall.vertical { (x, vx) } else { (y, vy) };
                (cross - wall.fixed).abs() < 0.15 && normal.abs() < 0.24
            });
            if same_plane {
                self.remember(at, x, y, vx, vy);
            }
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub fn calibrate_image(
        &mut self,
        obs: &crate::race_cam_features::VisualFrame,
        field: &Field,
        lens: (f64, f64, f64, f64, f64),
        planes: &super::planes::LocalPlanes,
        pitch: f64,
        at: f64,
        relative: &mut Option<RelativeRange>,
    ) {
        if self.last_photo == Some(obs.frame) {
            return;
        }
        self.last_photo = Some(obs.frame);
        let (x, y, yaw, _, _) = lens;
        let (s, c) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let mut targets = [None; 2];
        let mut multiple = [false; 2];
        for edge in &obs.observed_boards.edges[..obs.observed_boards.num_edges as usize] {
            let Some((f, uncertainty)) = planes.edge_range(obs, edge, pitch) else {
                continue;
            };
            if f > 3.4 || uncertainty > 0.19 {
                continue;
            }
            let b = f64::from(edge.xn) / (cp + f64::from(edge.yn) * sp);
            if planes.continues_at(edge, pitch, 0.40) {
                // A measured continuous face cannot teach the map a new end at a visible seam.
                continue;
            }
            RelativeRange::record(relative, f, b.atan(), uncertainty);
            let normal = s - b * c;
            let wx = x + f * (c + b * s);
            let wy = y + f * normal;
            for (i, (wall, dir, nominal)) in [
                (&field.walls[4], -1., field.walls[4].hi),
                (&field.walls[5], 1., field.walls[5].lo),
            ]
            .into_iter()
            .enumerate()
            {
                let side = if dir * normal < 0. { 1 } else { -1 };
                if normal.abs() < 0.13
                    || edge.near_side != side
                    || (wy - wall.fixed).abs() > 0.115
                    || (wx - nominal).abs() > 0.78
                {
                    continue;
                }
                multiple[i] |= targets[i].is_some();
                targets[i] = Some((wx, wy, dir));
            }
        }
        for (i, v) in targets.into_iter().enumerate() {
            let Some((wx, wy, dir)) = v else {
                continue;
            };
            if multiple[i]
                || self.last_view[i].is_some_and(|(cx, cy, old): (f64, f64, f64)| {
                    (x - cx).hypot(y - cy) < 0.13 && (yaw - old).sin().abs() < 0.065
                })
            {
                continue;
            }
            self.remember(at, wx, wy, dir, 0.);
            self.last_view[i] = Some((x, y, yaw));
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct RelativeRange {
    pub forward: f64,
    pub bearing_rad: f64,
    quality: f64,
}
impl RelativeRange {
    fn record(slot: &mut Option<Self>, forward: f64, bearing_rad: f64, quality: f64) {
        if slot.is_none_or(|old| quality < old.quality) {
            *slot = Some(Self {
                forward,
                bearing_rad,
                quality,
            });
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Sightings {
    last: [Option<EndView>; 2],
}

#[derive(Clone, Copy, Debug)]
struct EndView {
    at: f64,
    frame: i64,
    position_x: f64,
    lens_x: f64,
    bearing: f64,
    hits: u8,
    first_at: f64,
    first_x: f64,
    first_y: f64,
    first_ray: f64,
    quiet: Option<QuietView>,
}
#[derive(Clone, Copy, Debug)]
struct QuietView {
    at: f64,
    bearing: f64,
    position_x: f64,
    lens_x: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) enum RangeSource {
    Lidar,
    Parallax,
    Stationary,
}
impl RangeSource {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Lidar => "lidar_plane",
            Self::Parallax => "two_views",
            Self::Stationary => "stationary_view",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LongitudinalFix {
    pub x: f64,
    pub sigma: f64,
    pub deadband: f64,
    pub source: RangeSource,
}
#[derive(Clone, Copy)]
struct EndObservation {
    position_x: f64,
    range: f64,
    bearing: f64,
    sigma: f64,
    plane_y: f64,
    measured_range: bool,
    measured_position: bool,
}
impl Sightings {
    #[allow(clippy::too_many_arguments)]
    pub fn observe(
        &mut self,
        store: &BoardTracks,
        field: &Field,
        obs: &crate::race_cam_features::VisualFrame,
        lens: (f64, f64, f64, f64, f64),
        pitch: f64,
        rail: f64,
        height: f64,
        at: f64,
        planes: &super::planes::LocalPlanes,
        neutral: bool,
        last_brake_at: Option<f64>,
        relative: &mut Option<RelativeRange>,
    ) -> Option<LongitudinalFix> {
        let (x, y, yaw, _, _) = lens;
        let (s, c) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let mut best = [None; 2];
        let mut first = [f64::INFINITY; 2];
        let mut second = [f64::INFINITY; 2];
        for edge in &obs.observed_boards.edges[..obs.observed_boards.num_edges as usize] {
            let raw_range = planes.edge_range(obs, edge, pitch);
            if raw_range.is_none() && !(0.105..=1.35).contains(&edge.height_span) {
                continue;
            }
            let bottom = f64::from(edge.bottom_yn);
            let top = bottom - f64::from(edge.height_span);
            let elevation = |q: f64| (sp - q * cp) / (cp + q * sp);
            let extent = elevation(top) - elevation(bottom);
            if extent <= 0.075 && raw_range.is_none() {
                continue;
            }
            let estimated = height / extent.max(0.03);
            let measured = raw_range.filter(|(f, _)| {
                extent <= 0.075 || (f - estimated).abs() < 0.32 + 0.20 * estimated
            });
            let range = measured.map_or(estimated, |(d, _)| d);
            let foot = super::CAM_HEIGHT_M + range * elevation(bottom);
            if !(0.38..=3.8).contains(&range) || (measured.is_none() && (foot - rail).abs() > 0.063)
            {
                continue;
            }
            let bearing = f64::from(edge.xn) / (cp + f64::from(edge.yn) * sp);
            if let Some((forward, quality)) = measured {
                RelativeRange::record(relative, forward, bearing.atan(), quality);
            }
            let dx = range * (c + bearing * s);
            let dy = range * (s - bearing * c);
            for (id, (wall, dir, nominal)) in [
                (&field.walls[4], -1., field.walls[4].hi),
                (&field.walls[5], 1., field.walls[5].lo),
            ]
            .into_iter()
            .enumerate()
            {
                let measured_position = store
                    .tracks
                    .iter()
                    .filter(|t| {
                        t.count >= 3
                            && t.last_at - t.first_at >= 0.16
                            && t.spread < 0.10
                            && t.tx * dir > 0.85
                            && (t.y - wall.fixed).abs() < 0.16
                            && (t.x - nominal).abs() < 0.80
                    })
                    .min_by(|a, b| (a.x - nominal).abs().total_cmp(&(b.x - nominal).abs()));
                let end_x = measured_position.map_or(nominal, |t| t.x);
                let end_y = measured_position.map_or(wall.fixed, |t| t.y);
                let normal = s - bearing * c;
                let cross_error = y + dy - end_y;
                let signed_side = if dir * normal < 0. { 1 } else { -1 };
                if edge.near_side != signed_side
                    || cross_error.abs() > 0.13 + 0.047 * range
                    || dy.abs() < 0.20
                {
                    continue;
                }
                // The lateral position supplies an independent estimate when the painted height is uncertain.
                let distance = if measured.is_none() && normal.abs() > 0.18 {
                    let lateral_range = (end_y - y) / normal;
                    let shape_variance = (0.09 + 0.095 * range).powi(2);
                    let side_variance = (0.075 / normal.abs()).powi(2);
                    range
                        + shape_variance / (shape_variance + side_variance)
                            * (lateral_range - range).clamp(-0.28 * range, 0.28 * range)
                } else {
                    range
                };
                let position_x = end_x - distance * (c + bearing * s);
                if (position_x - x).abs() > 1.50 {
                    continue;
                }
                let dist = range * (1. + bearing * bearing).sqrt();
                let hidden = field.walls[..4].iter().any(|wall| {
                    let (origin, direction) = if wall.vertical {
                        (position_x, dx / dist)
                    } else {
                        (y, dy / dist)
                    };
                    if direction.abs() < 0.02 {
                        return false;
                    }
                    let hit = (wall.fixed - origin) / direction;
                    hit > 0.1 && hit + 0.19 < dist
                });
                if hidden {
                    continue;
                }
                let cost = cross_error.abs() / (0.07 + 0.03 * range)
                    + 0.65 * (foot - rail).abs() / 0.06
                    + 0.12 * (position_x - x).abs();
                if cost >= first[id] {
                    second[id] = second[id].min(cost);
                    continue;
                }
                second[id] = first[id];
                first[id] = cost;
                best[id] = Some(EndObservation {
                    position_x,
                    range,
                    bearing,
                    plane_y: end_y,
                    sigma: measured_position.map_or(0.18, |t| t.spread.max(0.055)) + 0.065 * range,
                    measured_range: measured.is_some(),
                    measured_position: measured_position.is_some(),
                });
            }
        }
        let mut fix = None;
        for (id, observation) in best.into_iter().enumerate() {
            let Some(shot) = observation else {
                continue;
            };
            if second[id] - first[id] < 0.40 {
                continue;
            }
            if let Some(value) =
                self.update(id, shot, obs.frame, at, x, y, yaw, neutral, last_brake_at)
            {
                if fix.is_some() {
                    return None;
                }
                fix = Some(value);
            }
        }
        fix
    }

    #[allow(clippy::too_many_arguments)]
    fn update(
        &mut self,
        id: usize,
        shot: EndObservation,
        frame: i64,
        at: f64,
        x: f64,
        y: f64,
        yaw: f64,
        neutral: bool,
        last_brake_at: Option<f64>,
    ) -> Option<LongitudinalFix> {
        let previous = self.last[id];
        if previous.is_some_and(|v| v.frame == frame) {
            return None;
        }
        let old = previous.filter(|v| {
            at > v.at
                && at - v.at < 0.58
                && ((shot.position_x - v.position_x) - (x - v.lens_x)).abs()
                    < 0.17 + 0.60 * (at - v.at)
        });
        let hits = old.map_or(1, |v| v.hits.saturating_add(1));
        let ray = yaw - shot.bearing.atan();
        // A constant-curvature camera baseline cannot be carried through an ESC braking pulse.
        // Keep the current metric plane measurement and rebuild parallax from newer exposures.
        let motion_base = old.filter(|v| last_brake_at.is_none_or(|last| v.first_at > last));
        let (first_at, first_x, first_y, first_ray) = motion_base.map_or((at, x, y, ray), |v| {
            (v.first_at, v.first_x, v.first_y, v.first_ray)
        });
        let quiet = old
            .filter(|v| {
                neutral
                    && (v.bearing - shot.bearing).abs() <= 0.030
                    && (v.position_x - shot.position_x).abs() <= 0.11
            })
            .map(|v| {
                let initial = QuietView {
                    at: v.at,
                    bearing: v.bearing,
                    position_x: v.position_x,
                    lens_x: v.lens_x,
                };
                v.quiet
                    .filter(|q| {
                        (q.bearing - shot.bearing).abs() <= 0.034
                            && (q.position_x - shot.position_x).abs() <= 0.12
                    })
                    .unwrap_or(initial)
            });
        self.last[id] = Some(EndView {
            at,
            frame,
            position_x: shot.position_x,
            lens_x: x,
            bearing: shot.bearing,
            hits,
            first_at,
            first_x,
            first_y,
            first_ray,
            quiet,
        });
        if hits < 2 {
            return None;
        }
        let difference = (shot.position_x - x).abs();
        let stationary = quiet.filter(|v| at - v.at >= 0.17);
        // A range to a movable or freshly cut end only constrains the difference between
        // the car and the end. Use a registered site coordinate for a rolling absolute fix.
        // A stationary, repeated view can still resolve gross drift around the survey prior.
        if !shot.measured_position && stationary.is_none() {
            return None;
        }
        let source = if shot.measured_range {
            RangeSource::Lidar
        } else if stationary.is_some() {
            RangeSource::Stationary
        } else {
            // Translation and a change in *world* bearing are both necessary: yawing in place
            // cannot provide metric parallax. The intersecting rays must meet the visible plane.
            if hits < 3
                || !(0.12..1.05).contains(&(at - first_at))
                || (x - first_x).hypot(y - first_y) <= 0.16
            {
                return None;
            }
            let (s1, c1) = first_ray.sin_cos();
            let (s2, c2) = ray.sin_cos();
            let det = c1 * s2 - s1 * c2;
            if det.abs() <= 0.050 {
                return None;
            }
            let depth = ((x - first_x) * s1 - (y - first_y) * c1) / det;
            let forward = depth / (1. + shot.bearing * shot.bearing).sqrt();
            if depth <= 0.25
                || (y + depth * s2 - shot.plane_y).abs() >= 0.13 + 0.025 * forward
                || (forward - shot.range).abs() >= 0.14 + 0.15 * shot.range
            {
                return None;
            }
            if difference
                <= if shot.measured_position {
                    0.23_f64.max(1.25 * shot.sigma)
                } else {
                    0.34_f64.max(1.25 * shot.sigma)
                }
            {
                return None;
            }
            RangeSource::Parallax
        };
        let threshold = if stationary.is_some_and(|v| (x - v.lens_x).abs() > 0.20) {
            0.15
        } else if shot.measured_range && shot.measured_position {
            0.15_f64.max(shot.sigma)
        } else if shot.measured_range {
            0.23_f64.max(shot.sigma)
        } else {
            0.32_f64.max(1.2 * shot.sigma)
        };
        if difference <= threshold {
            return None;
        }
        let deadband = if !shot.measured_range {
            0.17
        } else if shot.measured_position {
            0.025
        } else {
            0.10
        };
        Some(LongitudinalFix {
            x: shot.position_x,
            sigma: shot.sigma,
            deadband,
            source,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn an_unregistered_cut_end_is_relative_while_driving() {
        let mut views = Sightings::default();
        let shot = EndObservation {
            position_x: 1.25,
            range: 1.4,
            bearing: -0.32,
            sigma: 0.20,
            plane_y: 0.9,
            measured_range: true,
            measured_position: false,
        };
        for i in 0..6 {
            assert!(
                views
                    .update(0, shot, i, i as f64 * 0.1, 1.9, 0.45, 0., false, None)
                    .is_none()
            );
        }
        let mut last = None;
        for i in 6..12 {
            last = views.update(0, shot, i, i as f64 * 0.1, 1.9, 0.45, 0., true, None);
        }
        assert!(last.is_some());
    }
    #[test]
    fn triangulation_requires_a_motion_baseline_after_an_electronic_brake_pulse() {
        for braking in [false, true] {
            let mut views = Sightings::default();
            let mut final_fix = None;
            for (i, x) in [1.3, 1.55, 1.86].into_iter().enumerate() {
                let range = 3.2 - x;
                let shot = EndObservation {
                    position_x: x - 0.60,
                    range,
                    bearing: -0.45 / range,
                    sigma: 0.20,
                    plane_y: 0.90,
                    measured_range: false,
                    measured_position: true,
                };
                let at = i as f64 * 0.14;
                final_fix = views.update(
                    0,
                    shot,
                    i as i64,
                    at,
                    x,
                    0.45,
                    0.,
                    false,
                    braking.then_some(at),
                );
            }
            assert_eq!(final_fix.is_some(), !braking);
        }
    }
    #[test]
    fn a_single_view_or_rotation_in_place_cannot_apply_a_surveyed_tip() {
        let mut views = Sightings::default();
        let mut shot = EndObservation {
            position_x: 1.3,
            range: 1.8,
            bearing: -0.25,
            sigma: 0.20,
            plane_y: 0.9,
            measured_range: false,
            measured_position: false,
        };
        assert!(
            views
                .update(0, shot, 1, 0.0, 1.9, 0.45, 0., false, None)
                .is_none()
        );
        assert!(
            views
                .update(0, shot, 1, 0.12, 1.9, 0.45, 0., false, None)
                .is_none()
        );
        for i in 2..8 {
            let yaw = 0.03 * i as f64;
            shot.bearing = (yaw + (-0.25_f64).atan()).tan();
            assert!(
                views
                    .update(0, shot, i, 0.10 * i as f64, 1.9, 0.45, yaw, false, None)
                    .is_none()
            );
        }
    }

    #[test]
    fn uncertain_small_offsets_leave_the_estimator_alone_and_neutral_is_optional() {
        let mut views = Sightings::default();
        let mut shot = EndObservation {
            position_x: 1.85,
            range: 1.4,
            bearing: -0.32,
            sigma: 0.20,
            plane_y: 0.9,
            measured_range: true,
            measured_position: true,
        };
        for i in 0..4 {
            assert!(
                views
                    .update(0, shot, i, i as f64 * 0.1, 1.9, 0.45, 0., false, None)
                    .is_none()
            );
        }
        shot.position_x = 2.2;
        assert!(
            views
                .update(0, shot, 5, 0.5, 1.9, 0.45, 0., false, None)
                .is_none()
        );
        assert!(
            views
                .update(0, shot, 6, 0.6, 1.9, 0.45, 0., false, None)
                .is_some()
        );
    }
    #[test]
    fn reliable_lidar_learns_shortened_and_extended_dividers() {
        let field = crate::race_field_map::FIELD.as_ref().unwrap();
        let pose = Pose2 {
            x_m: 1.75,
            y_m: 0.38,
            yaw_rad: 0.,
        };
        for tip in [2.73, 3.56] {
            let mut rays = Vec::new();
            for bin in 0..360 {
                let (dy, dx) = (-(bin as f64).to_radians()).sin_cos();
                let mut range = 12.0_f64;
                for (vertical, fixed, lo, hi) in [
                    (true, 0., 0., 4.),
                    (true, 8., 0., 4.),
                    (false, 0., 0., 8.),
                    (false, 4., 0., 8.),
                    (false, 0.9, 0., tip),
                ] {
                    let (origin, axis, other, step) = if vertical {
                        (pose.x_m, dx, pose.y_m, dy)
                    } else {
                        (pose.y_m, dy, pose.x_m, dx)
                    };
                    if axis.abs() < 1e-6 {
                        continue;
                    }
                    let t = (fixed - origin) / axis;
                    let along = other + t * step;
                    if t > 0.03 && (lo..=hi).contains(&along) {
                        range = range.min(t);
                    }
                }
                rays.push(Ray {
                    bin,
                    dx,
                    dy,
                    ox: 0.,
                    oy: 0.,
                    range,
                });
            }
            let mut ends = BoardTracks::default();
            for i in 0..5 {
                ends.observe(field, pose, 0.1 * i as f64, &rays);
            }
            assert!(
                ends.tracks.iter().any(|v| v.count >= 3
                    && (v.x - tip).abs() < 0.065
                    && (v.y - 0.9).abs() < 0.035
                    && v.tx < -0.9),
                "measured tip {tip}"
            );
            let mut absent = BoardTracks::default();
            let near: Vec<_> = rays.iter().copied().filter(|v| v.range < 0.54).collect();
            for i in 0..5 {
                absent.observe(field, pose, 0.1 * i as f64, &near);
            }
            assert!(absent.tracks.iter().all(|v| v.count == 0));
        }
    }
}
