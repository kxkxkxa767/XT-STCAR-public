//! Race lamps are located from the finish-straight opening. The front wheel
//! crossing starts the timeout; the car stops inside the zone before release.
//! The console reference continues to track the original post-based lamp.

use crate::dict;
use crate::helpers::*;
use crate::maneuver::*;
use crate::py::*;
use crate::race_light::{LightRoll, at_predicted_beam, station_pair};
use crate::race_light_brake::BrakeModel;

// 2026-09-23 tape reference: the front wheel was 1.00 m from the wall
// with the lidar at 1.19 m. This is the leading wheel reference, not an axle centre.
const FRONT_WHEEL_REFERENCE_M: f64 = 0.19;
const REAR_CLEARANCE_TARGET_M: f64 = 0.06;
const LIGHT_RESTART_MPS: f64 = 0.15;
const NEAR_POST_EDGE_M: f64 = 0.04; // measured close to both boards at the static gantry pose
const VISIBLE_LIGHT_STOP_GAP_M: f64 = 0.46; // nose to gantry; the projected rear must also clear the beam
// y69: a coast before the beam is revoked once the renewed stop is this far past the visible
// point. Coasting before the beam, renew peaked .70-1.40 m in the runs that stopped short or
// re-pushed (y59 .92, y60 .98, y61 .76, y63 .80, y63-2 .71, y68 1.40 from a cut at seq 162) and at
// most .59 m in the good stops (y64 .44, y66 .59, y67 .47).
const LIGHT_COAST_REVOKE_BAND_M: f64 = 0.15;
// After an observed red, the detector publication threshold accepts a weak green.
const RACE_GREEN_AFTER_RED_MIN_SCORE: f64 = 0.25;
// The race clock starts at the existing photoelectric beam crossing.
pub(crate) const DEFAULT_RACE_LIGHT_WAIT_S: f64 = 10.0;

/// _thin_posts(ranges): isolated thin posts (car frame, left +), nearest first.
pub fn thin_posts(ranges: &[V]) -> Vec<(f64, f64)> {
    post_runs(ranges, LIGHT_POST_STEP_M, LIGHT_POST_JUMP_M)
}

fn post_runs(ranges: &[V], step: f64, jump: f64) -> Vec<(f64, f64)> {
    let mut posts = Vec::new();
    visit_posts(ranges, step, jump, false, |p, _| posts.push(p));
    posts.sort_by(|a, b| (a.0 * a.0 + a.1 * a.1).total_cmp(&(b.0 * b.0 + b.1 * b.1)));
    posts
}

fn visit_posts(ranges: &[V], step: f64, jump: f64, allow_missing_background: bool, mut visit: impl FnMut((f64, f64), f64)) {
    let n = ranges.len() as i64;
    let at = |i: i64| &ranges[i as usize];
    let joined = |a: i64, b: i64| at(a).is_num() && at(b).is_num() && (at(a).f() - at(b).f()).abs() <= step;
    for start in 0..n {
        if !at(start).is_num() || joined(imod(start - 1, n), start) {
            continue;
        }
        let mut run = vec![start];
        while run.len() <= LIGHT_POST_MAX_BINS && joined(*run.last().unwrap(), imod(run.last().unwrap() + 1, n)) {
            run.push(imod(run.last().unwrap() + 1, n));
        }
        if run.len() > LIGHT_POST_MAX_BINS {
            continue;
        }
        let (before_i, after_i) = (imod(run[0] - 1, n), imod(run.last().unwrap() + 1, n));
        if std::iter::once(&before_i).chain(run.iter()).chain(std::iter::once(&after_i)).any(|&i| i == 0 || i == n - 1) {
            continue;
        }
        let far = run.iter().map(|&i| at(i).f()).fold(at(run[0]).f(), pmax);
        let (before, after) = (at(before_i), at(after_i));
        let edge = match (before.of(), after.of()) {
            (Some(left), Some(right)) if left.min(right) >= far + jump => left.min(right) - far,
            // Only the independently matched pair beside the car may use an isolated
            // near cluster when sunlight removes its background. A single missing ray
            // never becomes a measurement.
            (left, right) if allow_missing_background && run.len() >= 2
                && (left.is_none() || right.is_none())
                && left.into_iter().chain(right).all(|d| d >= far + jump) => 0.,
            _ => continue,
        };
        let points: Vec<(f64, f64)> =
            run.iter().map(|&i| (at(i).f() * dcos(i as usize), -at(i).f() * dsin(i as usize))).collect();
        if points.iter().any(|&a| points.iter().any(|&b| dist(a, b) > LIGHT_POST_MAX_EXTENT_M)) {
            continue;
        }
        let count = points.len() as f64;
        visit((fsum_py(points.iter().map(|p| p.0)) / count, fsum_py(points.iter().map(|p| p.1)) / count),
              edge);
    }
}

/// _light_leg_matches(posts, legs, reach, side): (leg index, post) pairs in
/// assignment order, one post per leg and one leg per post, nearest in lateral
/// first, in one along window for the gantry.
pub fn light_leg_matches(posts: &[(f64, f64)], legs: &[(f64, f64)], reach: f64, side: f64) -> Vec<(usize, (f64, f64))> {
    let low = legs.iter().map(|leg| leg.0).fold(legs[0].0, pmin) - reach;
    let high = legs.iter().map(|leg| leg.0).fold(legs[0].0, pmax) + LIGHT_LEG_ALONG_M;
    let mut candidates: Vec<(f64, f64, usize, usize)> = Vec::new();
    for (k, leg) in legs.iter().enumerate() {
        for (j, post) in posts.iter().enumerate() {
            if (post.1 - leg.1).abs() <= side && low <= post.0 && post.0 <= high {
                candidates.push(((post.1 - leg.1).abs(), (post.0 - leg.0).abs(), k, j));
            }
        }
    }
    candidates.sort_by(|a, b| {
        a.0.partial_cmp(&b.0).unwrap().then(a.1.partial_cmp(&b.1).unwrap()).then(a.2.cmp(&b.2)).then(a.3.cmp(&b.3))
    });
    let mut matches: Vec<(usize, (f64, f64))> = Vec::new();
    let mut used: Vec<usize> = Vec::new();
    for (_, _, k, j) in candidates {
        if !matches.iter().any(|(mk, _)| *mk == k) && !used.contains(&j) {
            matches.push((k, posts[j]));
            used.push(j);
        }
    }
    matches
}

/// The posts in the lane frame (along, lateral) for compass heading ``heading``.
fn lane_posts(ranges: &[V], heading: f64) -> Vec<(f64, f64)> {
    project_posts(thin_posts(ranges), heading)
}

fn project_posts(posts: Vec<(f64, f64)>, heading: f64) -> Vec<(f64, f64)> {
    let u = ((-heading).pcos(), (-heading).psin());
    posts.into_iter().map(|(x, y)| (x * u.0 + y * u.1, y * u.0 - x * u.1)).collect()
}

fn legs_v(legs: &[(f64, f64)]) -> V {
    V::list(legs.iter().map(|&leg| V::from(leg)).collect())
}

fn legs_of(v: &V) -> Vec<(f64, f64)> {
    v.l().iter().map(|leg| (leg.at(0).f(), leg.at(1).f())).collect()
}

/// `(d.get(key) or []) + [item]`.
fn appended(d: &V, key: &str, item: V) -> V {
    let mut items = if d.get(key).truthy() { d.get(key).l().to_vec() } else { Vec::new() };
    items.push(item);
    V::list(items)
}

struct Gantry {
    along_m: f64,
    legs: Vec<(f64, f64)>,
    basis: &'static str,
    beam_along: Option<f64>,
}

fn two_legs(pair: crate::race_light::StationPair) -> Gantry {
    Gantry { along_m: pair.along(), legs: pair.legs.to_vec(), basis: "two_legs", beam_along: pair.beam_along }
}

impl Maneuver {
    /// _light_stop_active().
    pub fn light_stop_active(&self) -> bool {
        self.light_approaching() || self.light_stop_state == Some("waiting")
    }

    pub fn light_approaching(&self) -> bool {
        matches!(self.light_stop_state, Some("divider_approach" | "approach"))
    }

    /// Include the delayed ACK of a completed/cancelled light brake without
    /// permitting another brake command or changing the terminal controller.
    pub fn light_brake_ack_expected(&self) -> bool {
        self.race_inputs.is_some() && matches!(self.route_stage, "light_entry" | "light_lane")
            && self.race_light_brake.has_braked()
    }

    /// _light_entry_coast_ack_dropped(): a centre ACK proven at neutral
    /// authorizes right in the light entry only while its light stop lasts.
    pub fn light_entry_coast_ack_dropped(&mut self) {
        if self.route_stage == "light_entry"
            && !self.light_stop_active()
            && !self.released_light_entry()
            && self._route_center_ack.is_dict()
            && !self._route_center_ack.get("transfer_coast").is_true()
            && eq_i(self._route_center_ack.get("motor"), NEUTRAL)
        {
            self._route_center_ack = V::None;
        }
    }

    /// Pure-Rust crosswalk detector observation in `start_lane`.
    /// A stripe observation feeds the stationary plan and the moving distance estimate.
    pub fn rust_crosswalk_observe(&mut self, obs: &crate::race_crosswalk_vision::RustCrosswalkObs, captured_program_s: f64) {
        if self.race_inputs.is_none() || self.route_stage != "start_lane" {
            return;
        }
        if matches!(self.crosswalk_state, Some("waiting" | "done" | "released" | "passed")) {
            return;
        }
        if self.last_rust_cw_frame == Some(obs.frame) {
            return;
        }
        self.last_rust_cw_frame = Some(obs.frame);
        self.light_vision = true;
        self.race_crosswalk_stop.push_direct_fix(
            captured_program_s,
            obs.front_to_edge_m,
            obs.pitch_rad,
            obs.gap_to_crosswalk_m,
            obs.pitch_source,
        );
        // Keep the signed frame convention used by existing crosswalk odometry logs.
        let synthetic_id = -(obs.frame + 1);
        self._crosswalk_raw.push(V::list(vec![
            V::Int(synthetic_id),
            V::Float(captured_program_s),
            V::Float(obs.score),
            V::None,
            V::Float(obs.front_to_edge_m),
        ]));
        let n = self._crosswalk_raw.len();
        if n > 8 {
            self._crosswalk_raw.drain(..n - 8);
        }
    }

    /// _light_observe(control): the newest frame of control['light'], once per frame.
    pub fn light_observe(&mut self, control: &V, now: f64) {
        let light = if control.is_dict() { control.get("light").clone() } else { V::None };
        if !light.is_dict() {
            return;
        }
        self.light_vision = true;
        let (frame, captured) = (light.get("frame"), light.get("captured_at"));
        if !frame.is_int() || !captured.is_num() {
            return;
        }
        let score = |v: &V| if v.is_num() { v.clone() } else { V::Float(0.) };
        let (red, green) = (score(light.get("red")), score(light.get("green")));
        if self._light_frames.last().is_some_and(|f| py_eq(f.at(0), frame)) {
            return;
        }
        if self.race_program && matches!(self.route_stage, "light_entry" | "light_lane")
            && let Some([u,top,bottom]) = light.get("housing_edges_px").ol()
            && let Some(u) = u.of() {
            self.race_light.housing.latest = Some(crate::race_lamp_range::Sighting {
                frame:frame.i(), at:captured.f(), edges:crate::race_lamp_range::Edges {u,top:top.of(),bottom:bottom.of()}
            });
        }
        if self.race_program && light.has("housing_lip_y") && self.light_motor_stage()
            && (0. ..=LIGHT_FRAME_MAX_AGE_S).contains(&(now-captured.f())) {
            let two_edges = matches!(light.get("housing_edges_px").ol(), Some([_, top, bottom])
                if top.of().is_some() && bottom.of().is_some());
            let readable = red.f() >= LIGHT_RED_MIN_SCORE || green.f() >= LIGHT_GREEN_MIN_SCORE || two_edges;
            self.race_light.trim.view(captured.f(), light.get("housing_lip_y").of(), readable);
        }
        let (crosswalk, row, metres) = (light.get("crosswalk"), light.get("crosswalk_row"), light.get("crosswalk_m"));
        if self.race_inputs.is_none() && self.route_stage == "start_lane" && crosswalk.is_num() && crosswalk.f() >= CROSSWALK_SEEN_SCORE {
            // round y5: placed on the start lane's next scan (crosswalk_observe);
            // round y11: with the camera model's distance
            let row = if row.is_num() { row.clone() } else { V::None };
            let metres = if metres.is_num() { metres.clone() } else { V::None };
            self._crosswalk_raw.push(V::list(vec![frame.clone(), captured.clone(), crosswalk.clone(), row, metres]));
            let n = self._crosswalk_raw.len();
            if n > 8 {
                self._crosswalk_raw.drain(..n - 8);
            }
        }
        self._light_frames.push(V::list(vec![frame.clone(), captured.clone(), red.clone(), green.clone()]));
        let n = self._light_frames.len();
        let keep = LIGHT_GREEN_FRAMES.max(LIGHT_RED_GONE_FRAMES) + 2;
        if n > keep {
            self._light_frames.drain(..n - keep);
        }
        // Geometry owns the approach and the clock. Colour frames only supply
        // evidence for release after a stop; seeing red cannot cut motor power.
        let colour_since = if self.race_inputs.is_some() { self.race_light.beam_at } else { self._light_gantry_since };
        if self.light_stop_active() && colour_since.is_some_and(|at| captured.f() >= at)
            && (self.race_inputs.is_none() || (0.0..=LIGHT_FRAME_MAX_AGE_S).contains(&(now - captured.f()))) {
            if red.f() >= LIGHT_RED_MIN_SCORE {
                self._light_red_frames += 1;
                if self._light_red_at.is_none() {
                    self._light_red_at = Some(captured.f());
                }
            }
            if red.f() >= LIGHT_RED_MIN_SCORE || green.f() >= LIGHT_RED_MIN_SCORE {
                self._light_seen = true;
            }
            if self.light_stop_state == Some("waiting")
                && captured.f() >= self._light_wait_since.unwrap()
                && red.f() >= LIGHT_GREEN_MIN_SCORE
            {
                self._light_stop_red_frames += 1;
            }
        }
    }

    /// _light_lane_band(lane): (low, high) lateral the gantry legs may stand at.
    fn light_lane_band(lane: &V) -> Option<(f64, f64)> {
        if !lane.is_dict() {
            return None;
        }
        let outer = lane.idx("outer_lateral_m").f();
        let inner = lane.idx("inner_lateral_m");
        let inner = if inner.is_some() { inner.f() } else { outer - LIGHT_LANE_MAX_WIDTH_M };
        Some((inner - LIGHT_GANTRY_EDGE_M, outer + LIGHT_GANTRY_EDGE_M))
    }

    /// Both stations come from one revolution. Only returns near a side board
    /// or a tracked leg use the shallow edge measured in the static gantry scan.
    fn race_station_posts(&self, scan: &V, heading: f64, lane: &V, allow_missing_background: bool) -> Vec<(f64, f64)> {
        let known = self._light_line.get("legs").ol().unwrap_or(&[]);
        let band = Self::light_lane_band(lane).or_else(|| {
            let first = known.first()?.at(1).f();
            let (lo, hi) =
                known.iter().fold((first, first), |(lo, hi), leg| (lo.min(leg.at(1).f()), hi.max(leg.at(1).f())));
            Some((lo - LIGHT_LEG_LATERAL_M, hi + LIGHT_LEG_LATERAL_M))
        });
        let (Some((lo, hi)), Some(ranges)) = (band, scan.get("ranges").ol()) else { return Vec::new() };
        let outer = lane.get("outer_lateral_m").of();
        let inner = lane.get("inner_lateral_m").of();
        let (sin, cos) = heading.sin_cos();
        let mut posts = Vec::new();
        visit_posts(ranges, LIGHT_POST_STEP_M, NEAR_POST_EDGE_M, allow_missing_background, |(x, y), edge| {
            // Bring this physical post to the scan timestamp before pairing it
            // with another station or with the deskewed map pose.
            let i=(-y.atan2(x).to_degrees().round() as i64).rem_euclid(360);
            let age=scan.get("point_age_ms").ol().and_then(|a|a.get(i as usize)).and_then(V::of).unwrap_or(0.).clamp(0.,150.)/1000.;
            let speed=self.field_map.body_speed(scan).unwrap_or(0.);
            let yaw=self.race_inputs.and_then(|i|i.yaw_rate).unwrap_or(0.);
            let (s,c)=if age==0. {(sin,cos)}else{(heading-yaw*age).sin_cos()};
            let (sm,cm)=(heading-0.5*yaw*age).sin_cos();
            let (along,left)=(x*c-y*s-speed*age*cm,x*s+y*c-speed*age*sm);
            if !(lo..=hi).contains(&left) {
                return;
            }
            let on_side = |d: f64| (-LIGHT_GANTRY_EDGE_M..=LIGHT_LEG_INSIDE_M.1).contains(&d);
            let near_side = outer.is_some_and(|v| on_side(v - left))
                || inner.is_some_and(|v| on_side(left - v))
                || known.iter().any(|leg| (leg.at(1).f() - left).abs() <= LIGHT_LEG_LATERAL_M);
            if edge >= LIGHT_POST_JUMP_M
                || (along.abs() <= LIGHT_SENSOR_TO_GANTRY_M + FRONT_BODY_EXTENT_M && near_side)
            {
                posts.push((along, left));
            }
        });
        posts
    }

    fn race_single_leg(posts: &[(f64, f64)], heading: f64, lane: &V, reference: Option<f64>) -> Option<Gantry> {
        if heading.abs() > light_gantry_max_heading_rad() {
            return None;
        }
        let outer = lane.get("outer_lateral_m").of()?;
        let inner = lane.get("inner_lateral_m").of();
        let inside = |d: f64| (LIGHT_LEG_INSIDE_M.0..=LIGHT_LEG_INSIDE_M.1).contains(&d);
        let score = |x: f64| reference.map_or(x, |r| (x - r).abs());
        let p = posts
            .iter()
            .copied()
            .filter(|&(x, y)| {
                (FRONT_BODY_EXTENT_M..=LIGHT_GANTRY_REACH_M).contains(&x)
                    && (inside(outer - y) || inner.is_some_and(|v| inside(y - v)))
            })
            .min_by(|a, b| score(a.0).total_cmp(&score(b.0)))?;
        Some(Gantry { along_m: p.0, legs: vec![p], basis: "one_leg_inside_a_board", beam_along: None })
    }

    /// _light_gantry(scan, heading, lane): the nearest gantry ahead.
    fn light_gantry(&self, scan: &V, heading: f64, lane: &V) -> Option<Gantry> {
        let band = Self::light_lane_band(lane)?;
        if !scan.get("ranges").is_list() {
            return None;
        }
        let legs: Vec<(f64, f64)> = lane_posts(scan.idx("ranges").l(), heading)
            .into_iter()
            .filter(|&(along, lateral)| {
                FRONT_BODY_EXTENT_M < along && along <= LIGHT_GANTRY_REACH_M
                    && band.0 <= lateral && lateral <= band.1
            })
            .collect();
        let mut best: Option<(f64, Vec<(f64, f64)>)> = None;
        for (i, &a) in legs.iter().enumerate() {
            for &b in &legs[i + 1..] {
                if LIGHT_GANTRY_SPAN_M.0 <= (a.1 - b.1).abs()
                    && (a.1 - b.1).abs() <= LIGHT_GANTRY_SPAN_M.1
                    && (a.0 - b.0).abs() <= LIGHT_GANTRY_ALONG_DIFF_M
                    && best.as_ref().is_none_or(|bst| pmin(a.0, b.0) < bst.0)
                {
                    best = Some((pmin(a.0, b.0), if a.1 >= b.1 { vec![a, b] } else { vec![b, a] }));
                }
            }
        }
        if let Some((along_m, legs)) = best {
            return Some(Gantry { along_m, legs, basis: "two_legs", beam_along: None });
        }
        if heading.abs() > light_gantry_max_heading_rad() {
            return None;
        }
        let outer = lane.idx("outer_lateral_m").f();
        let sides = (outer - LIGHT_LEG_INSIDE_M.1, outer - LIGHT_LEG_INSIDE_M.0);
        let inner = lane.idx("inner_lateral_m");
        for &(along, lateral) in &legs {
            if along <= LIGHT_GANTRY_REACH_M && ((sides.0 <= lateral && lateral <= sides.1)
                || (inner.is_some()
                    && inner.f() + LIGHT_LEG_INSIDE_M.0 <= lateral
                    && lateral <= inner.f() + LIGHT_LEG_INSIDE_M.1))
                && best.as_ref().is_none_or(|bst| along < bst.0)
            {
                best = Some((along, vec![(along, lateral)]));
            }
        }
        best.map(|(along_m, legs)| Gantry { along_m, legs, basis: "one_leg_inside_a_board", beam_along: None })
    }

    /// _light_leg_followed(posts, legs, along_m, since): (line along, legs moved).
    fn light_leg_followed(posts: &[(f64, f64)], legs: &[(f64, f64)], along_m: f64, since: f64) -> Option<(f64, Vec<(f64, f64)>)> {
        let reach = LANE_MAX_CLOSING_MPS * since + LIGHT_LEG_ALONG_M;
        let side = LIGHT_LEG_LATERAL_M + LIGHT_LEG_LATERAL_MPS * since;
        // the leg nearest its own lateral (the first assignment)
        let (k, (along, lateral)) = *light_leg_matches(posts, legs, reach, side).first()?;
        let (moved, sideways) = (along - legs[k].0, lateral - legs[k].1);
        Some((along_m + moved, legs.iter().map(|leg| (leg.0 + moved, leg.1 + sideways)).collect()))
    }

    /// _light_line_held(at, now): the line from its last measurement, or None.
    /// _light_center_offset(legs, lane, current): the gantry's centre less the
    /// lane's centre (left +), bounded; ``current`` without two legs or the lane.
    fn light_center_offset(legs: &[(f64, f64)], lane: &V, current: f64) -> f64 {
        if legs.len() != 2 || !lane.is_dict() {
            return current;
        }
        let shift = (legs[0].1 + legs[1].1) / 2. - lane.idx("center_lateral_m").f();
        pmax(-LIGHT_CENTER_MAX_SHIFT_M, pmin(LIGHT_CENTER_MAX_SHIFT_M, shift))
    }

    fn light_line_held(&self, at: f64, now: f64) -> Option<f64> {
        let line = &self._light_line;
        let dt = at - line.idx("at_s").f();
        let v0 = if line.idx("speed_mps").is_some() { line.idx("speed_mps").f() } else { LANE_SPEED_UNKNOWN_MPS };
        let coasting = self.lane_motor == NEUTRAL && self._power_cmd_at.is_none_or(|cmd| now - cmd >= ESC_LAG_S);
        let (travel, limit);
        if coasting {
            let decel = self.lane_decels().1;
            let stop_s = v0 / decel;
            let moving = pmin(dt, stop_s);
            travel = v0 * moving - decel * moving * moving / 2.;
            let in_zone = line.idx("along_m").f() - FRONT_BODY_EXTENT_M <= LIGHT_STOP_ZONE_GAP_M;
            limit = if in_zone { stop_s + LIGHT_LINE_HOLD_S } else { LIGHT_LINE_HOLD_S };
        } else {
            (travel, limit) = (v0 * dt, LIGHT_LINE_HOLD_S);
        }
        if dt > limit { None } else { Some(line.idx("along_m").f() - travel) }
    }

    /// _light_line_ahead(scan, heading, lane, now): lidar to the light line along the axis.
    pub(super) fn light_line_ahead(&mut self, scan: &V, heading: f64, lane: &V, now: f64) -> Option<f64> {
        let at = scan.idx("at_ms").i() as f64 / 1000.;
        let race = self.race_inputs.is_some();
        let measured_divider = self
            .race_inputs
            .and_then(|input| self.race_light.project(scan, heading, now, input));
        let divider = measured_divider.or_else(|| {
            self.use_field_guidance()
                .then(|| self.field_map.finish_divider_ahead(scan))
                .flatten()
        });
        let board = measured_divider
            .zip(self.race_light.landmark())
            .map(|(d, (_, offset))| d + offset)
            .or_else(|| self.lane_front_range(scan));
        // Only the gantry association prior moves with the fixture. The measured
        // divider and end-wall ranges above keep their original physical origins.
        let divider = self.race_light.housing.ahead(self.field_map.finish_divider_ahead(scan),None,None)
            .map(|(d,_)|d).or(divider);
        let last_plane = self._light_line.get("along_m").of();
        let transported = last_plane.zip(board).zip(self._light_line.get("board_m").of())
            .map(|((line,wall),last_wall)| line+wall-last_wall);
        let spacing_known = self._light_line.get("station_spacing_m").is_num();
        let tracked = transported.or(last_plane);
        let expected = if spacing_known { tracked.or(divider) } else { divider.or(tracked) };
        let mut race_posts = race.then(|| self.race_station_posts(scan, heading, lane, false));
        let observed_pair = race_posts.as_ref().and_then(|posts| station_pair(posts,expected));
        let current_gate = observed_pair.filter(|p| p.beam_along.is_some()).map(|p| p.along()).or(expected);
        if let Some(posts) = &mut race_posts {
            posts.retain(|&(x,_)| !at_predicted_beam(x,current_gate));
        }
        if self._light_line.is_none() {
            let mut gantry = match &race_posts {
                Some(posts) => observed_pair.map(two_legs).or_else(|| Self::race_single_leg(posts,heading,lane,expected)),
                None => self.light_gantry(scan, heading, lane),
            };
            if let (Some(g), Some(rearm)) = (&gantry, self._light_rearm_min_m)
                && g.along_m < rearm
            {
                gantry = None; // the posts of a stop that was not at the light
            }
            // both legs of the last pair, followed, before one leg alone
            if gantry.as_ref().is_none_or(|g| g.legs.len() == 1)
                && let Some(last) = self._light_gantry_seen.last()
                && ["two_legs", "leg_followed"].contains(&last.idx("basis").s())
            {
                let legacy_posts;
                let posts = match &race_posts {
                    Some(p) => p.as_slice(),
                    None => { legacy_posts = lane_posts(scan.idx("ranges").l(), heading); &legacy_posts }
                };
                let followed = Self::light_leg_followed(
                    posts,
                    &legs_of(last.idx("legs")),
                    last.idx("along_m").f(),
                    at - last.idx("at_s").f(),
                );
                if let Some((along_m, legs)) = followed {
                    gantry = Some(Gantry { along_m, legs, basis: "leg_followed", beam_along: None });
                }
            }
            let gantry = gantry?;
            if let Some(last) = self._light_gantry_seen.last() {
                let dt = at - last.idx("at_s").f();
                let closer = last.idx("along_m").f() - gantry.along_m;
                if !(0. < dt
                    && dt <= LIGHT_GANTRY_STEP_S
                    && -LIGHT_LEG_ALONG_M <= closer
                    && closer <= LANE_MAX_CLOSING_MPS * dt + LIGHT_LEG_ALONG_M)
                {
                    self._light_gantry_seen.clear();
                }
            }
            let mut sighting = dict! {
                "at_s" => at, "received_at" => scan.idx("received_at").clone(), "seq" => scan.idx("seq").clone(),
                "along_m" => gantry.along_m, "legs" => legs_v(&gantry.legs), "board_m" => board,
                "basis" => gantry.basis,
            };
            if let Some(beam) = gantry.beam_along {
                sighting.set("station_spacing_m", gantry.along_m - beam);
            }
            self._light_gantry_seen.push(sighting);
            let seen = &self._light_gantry_seen;
            let tail = |count: usize| &seen[seen.len().saturating_sub(count)..];
            let paired = seen.len() >= LIGHT_GANTRY_PAIR_CONFIRM
                && tail(LIGHT_GANTRY_PAIR_CONFIRM).iter().any(|row| row.idx("basis").s() == "two_legs");
            if !paired
                && (seen.len() < LIGHT_GANTRY_CONFIRM
                    || tail(LIGHT_GANTRY_CONFIRM).iter().any(|row| row.idx("basis").s() != "one_leg_inside_a_board"))
            {
                return None;
            }
            let near = gantry.along_m;
            self._light_line = dict! {
                "along_m" => near, "at_s" => at, "source" => "legs", "confirmed_seq" => scan.idx("seq").clone(),
                "legs" => legs_v(&gantry.legs), "speed_mps" => V::None, "board_m" => board,
                "leg_offsets_m" => V::list(gantry.legs.iter().map(|leg| V::Float(leg.0 - near)).collect()),
            };
            if let Some(spacing) = tail(LIGHT_GANTRY_PAIR_CONFIRM).iter().rev().find_map(|r| r.get("station_spacing_m").of()) {
                self._light_line.set("station_spacing_m", spacing);
            }
            if race {
                self._light_line.set("measured_both_stations", gantry.beam_along.is_some());
                let identity = if self._light_line.has("station_spacing_m") {
                    "two_stations"
                } else if gantry.legs.len() == 2 && divider.is_some_and(|d| (d-near).abs() <= LIGHT_LINE_JUMP_M) {
                    "divider_and_pair"
                } else {
                    "provisional"
                };
                self._light_line.set("station_identity", identity);
            }
            self._light_center_shift_m = Self::light_center_offset(&gantry.legs, lane, 0.);
            return Some(near);
        }
        let mut line = self._light_line.clone();
        let posts = race_posts.unwrap_or_else(|| lane_posts(scan.idx("ranges").l(), heading));
        if let Some(pair) = observed_pair {
            let gate = pair.along();
            let corrects_beam = tracked.is_some_and(|last| at_predicted_beam(last, Some(gate)))
                && divider.is_some_and(|p| (p-gate).abs() <= LIGHT_LINE_JUMP_M);
            if pair.beam_along.is_some() || corrects_beam {
                line.update(&dict! {
                    "along_m" => gate, "legs" => legs_v(&pair.legs),
                    "leg_offsets_m" => V::list(pair.legs.iter().map(|leg| V::Float(leg.0-gate)).collect()),
                    "at_s" => at, "source" => "legs", "board_m" => board, "speed_mps" => self.race_light.last_speed.map(|v| v.1)
                });
                line.set("measured_both_stations", pair.beam_along.is_some());
                if let Some(beam) = pair.beam_along {
                    line.set("station_spacing_m", gate-beam);
                    line.set("station_identity", "two_stations");
                } else {
                    line.set("station_identity", "divider_and_pair");
                }
                self._light_center_shift_m = Self::light_center_offset(&pair.legs,lane,self._light_center_shift_m);
                self._light_line = line;
                return Some(gate);
            }
        }
        let since = pmax(0., at - line.idx("at_s").f());
        let reach = LANE_MAX_CLOSING_MPS * since + LIGHT_LEG_ALONG_M;
        let side = LIGHT_LEG_LATERAL_M + LIGHT_LEG_LATERAL_MPS * since;
        let mut legs = legs_of(line.idx("legs"));
        let offsets: Vec<f64> = line.idx("leg_offsets_m").l().iter().map(|o| o.f()).collect();
        let (mut matched, mut near, mut shifts): (Vec<usize>, Option<f64>, Vec<f64>) = (Vec::new(), None, Vec::new());
        let matches = light_leg_matches(&posts, &legs, reach, side);
        for k in 0..legs.len() {
            let leg = legs[k];
            if let Some(&(_, m)) = matches.iter().find(|(mk, _)| *mk == k) {
                matched.push(k);
                shifts.push(m.1 - leg.1);
                legs[k] = m;
                let value = m.0 - offsets[k];
                near = Some(match near {
                    None => value,
                    Some(n) => pmin(n, value),
                });
            }
        }
        let Some(near) = near else {
            if !spacing_known && transported.is_some_and(|x| at_predicted_beam(x,divider)) {
                self._light_line.set("source", "divider_after_beam");
                return divider;
            }
            // the last leg measurement stays the reference
            let reference = line.idx("board_m");
            if let Some(board) = board
                && reference.is_some()
                && -LIGHT_LINE_JUMP_M <= reference.f() - board
                && reference.f() - board <= LANE_MAX_CLOSING_MPS * since + LIGHT_LINE_JUMP_M
            {
                let value = line.idx("along_m").f() - (reference.f() - board);
                self._light_line.set("source", "board_odometry");
                return Some(value);
            }
            let held = self.light_line_held(at, now);
            self._light_line.set("source", if held.is_none() { V::None } else { V::from("held") });
            return held;
        };
        let moved = near - line.idx("along_m").f();
        let sideways = if shifts.is_empty() { 0. } else { fsum_py(shifts.iter().copied()) / shifts.len() as f64 };
        for (k, leg) in legs.iter_mut().enumerate() {
            if !matched.contains(&k) {
                leg.0 += moved; // an unseen leg moves with the line
                leg.1 += sideways;
            }
        }
        if legs.len() == 1
            && let Some(pair) = if race { observed_pair.map(two_legs) } else { self.light_gantry(scan, heading, lane) }
            && pair.basis == "two_legs"
            && pair.legs.contains(&legs[0])
        {
            // a line on one leg takes the pair that leg is part of now
            legs = pair.legs;
            matched = vec![0, 1];
        }
        let mut near = near;
        if legs.len() == 2 && matched.len() == 2 {
            // The race plane passes through the pair's midpoint.
            near = if race { (legs[0].0 + legs[1].0)*0.5 } else { pmin(legs[0].0, legs[1].0) };
            if line.get("station_identity").os() == Some("provisional")
                && divider.is_some_and(|d| (d-near).abs() <= LIGHT_LINE_JUMP_M) {
                line.set("station_identity", "divider_and_pair");
            }
            line.set("leg_offsets_m", V::list(legs.iter().map(|leg| V::Float(leg.0 - near)).collect()));
            self._light_center_shift_m = Self::light_center_offset(&legs, lane, self._light_center_shift_m);
        }
        let held_speed = if self.race_inputs.is_some() { self.race_light.last_speed } else { self.finish.last_speed };
        line.update(&dict! {
            "along_m" => near, "at_s" => at, "source" => "legs", "board_m" => board,
            "speed_mps" => match held_speed {
                Some(h) if now - h.0 <= LANE_SPEED_HOLD_S => V::Float(h.1),
                _ => V::None,
            },
        });
        line.set("legs", legs_v(&legs));
        if race { line.set("measured_both_stations", false); }
        self._light_line = line;
        Some(near)
    }

    /// The beam spans the lane. Use the first front tyre that can actually
    /// intersect that segment as the car straightens into it.
    pub(crate) fn wheel_gap_to_lamp(ahead: f64, heading: f64, lane: &V, light_line: &V) -> Option<f64> {
        let bounds = lane
            .get("outer_lateral_m")
            .of()
            .and_then(|outer| {
                let inner = lane.get("inner_lateral_m").of().or_else(|| lane.get("width_m").of().map(|w| outer - w))?;
                Some((inner, outer))
            })
            .or_else(|| {
                let legs = light_line.get("legs").ol()?;
                let [a, b] = legs else {
                    return None;
                };
                let (y, z) = (a.at(1).of()?, b.at(1).of()?);
                Some((y.min(z), y.max(z)))
            })?;
        let (sin, cos) = heading.sin_cos();
        [-SIDE_BODY_EXTENT_M, SIDE_BODY_EXTENT_M]
            .into_iter()
            .filter_map(|side| {
                let lateral = FRONT_WHEEL_REFERENCE_M * sin + side * cos;
                (bounds.0..=bounds.1)
                    .contains(&lateral)
                    .then_some(ahead - (FRONT_WHEEL_REFERENCE_M * cos - side * sin) - LIGHT_SENSOR_TO_GANTRY_M)
            })
            .min_by(f64::total_cmp)
    }

    fn front_wheel_to_beam(&self, ahead: f64, heading: f64, lane: &V) -> Option<f64> {
        Self::wheel_gap_to_lamp(ahead, heading, lane, &self._light_line)
    }

    /// Follow the finish straight's opening throughout the compulsory race stop.
    pub fn light_stop_track(&mut self, scan: &V, now: f64, control: &V, heading: Option<f64>, lane: &V) -> Option<f64> {
        if matches!(self.light_stop_state, Some("waiting" | "released" | "passed")) {
            return None;
        }
        if self.race_inputs.is_some() {
            if self.light_stop_state.is_none() {
                self.light_stop_state = Some("divider_approach");
                self._light_gantry_since = Some(now);
            }
            let Some(heading) = heading else {
                self.race_light.opening_source = None;
                self.race_light.observe_beam(now, None);
                return None;
            };
            let observed = self.light_line_ahead(scan, heading, lane, now);
            let station = observed.filter(|_| {
                matches!(self._light_line.get("station_identity").os(), Some("two_stations" | "divider_and_pair"))
                    && matches!(self._light_line.get("source").os(), Some("legs" | "board_odometry"))
            });
            let wall_fix = self.use_field_guidance() && self.field_map.motion_supported(scan);
            let mapped = wall_fix.then(|| self.field_map.finish_divider_ahead(scan)).flatten();
            let axis_speed = wall_fix.then(||self.field_map.axis_speed(scan)).flatten()
                .or_else(||self.race_light.last_speed.filter(|(t,_)|now-t<=SCAN_AGE_S).map(|(_,v)|v));
            let body=self.field_map.body_speed(scan).or_else(||self.race_light.body_speed(scan,now,self.race_inputs.and_then(|i|i.forward_integral))).unwrap_or(0.);
            let yaw=self.race_inputs.and_then(|i|i.yaw_rate).unwrap_or(0.);
            let edge=self.race_light.observe_lane_tip(scan,heading,lane,mapped,body,yaw,axis_speed);
            let optical = self.race_light.register_housing(&self.field_map,scan,heading);
            let support = crate::race_light::OpeningSupport {mapped,station,axis_speed,edge,
                sees_both_stations:self._light_line.get("measured_both_stations").is_true(),
                live_legs:self._light_line.get("source").os()==Some("legs")};
            let station_at = scan.idx("received_at").f();
            let previous_ahead = self.race_light.projected_opening(station_at, axis_speed);
            let mut ahead = self.race_light.opening_ahead(scan, heading, lane, support);
            if wall_fix && self.field_map.camera_localized(scan) && let Some(tip) = mapped {
                // Use the optical range for the first station association. Once
                // both posts have repeated, follow their own measured displacement.
                let predicted = self.race_light.tracked_beam_range(station_at, axis_speed)
                    .or_else(|| optical.filter(|p| p.both).map(|p| p.ahead)).or(ahead);
                let spacing = crate::race_field_map::beam_spacing();
                let posts = if predicted.is_some_and(|g| (g - spacing).abs() < spacing) {
                    self.race_station_posts(scan, heading, lane, true)
                } else { Vec::new() };
                if let Some(d) = self.race_light.near_beam_station(&posts, predicted, optical, tip,
                    station_at, axis_speed, previous_ahead) {
                    ahead = Some(d);
                }
            }
            if let Some(distance) = ahead {
                if !self.race_light.speed_uses_gantry {
                    self.race_light.speed_uses_gantry = true;
                    self.race_light.ranges.clear();
                    self.race_light_brake.reset_gap_fusion();
                }
                if !self.light_stop_evidence.has("gantry") {
                    let evidence = dict! {
                        "source_seq" => scan.idx("seq").clone(), "received_at" => now,
                        "along_m" => distance, "basis" => self.race_light.opening_source,
                        "beam_spacing_m" => LIGHT_SENSOR_TO_GANTRY_M,
                    };
                    if !self.light_stop_evidence.is_dict() {
                        self.light_stop_evidence = V::dict();
                    }
                    self.light_stop_evidence.set("gantry", evidence.clone());
                    self.route_event("light_gantry", scan, control, evidence);
                }
                self.light_stop_state = Some("approach");
                let wheel_gap = if lane.get("outer_lateral_m").of().is_none()
                    && matches!(self.race_light.opening_source,Some("surveyed_finish_opening"|"registered_station_opening"|"housing_from_mapped_divider"|"housing_from_divider_tip"|"housing_from_end_board"|"measured_housing"))
                {
                    self.front_wheel_to_beam(distance, heading, &self.field_map.finish_lane(scan))
                } else {
                    self.front_wheel_to_beam(distance, heading, lane)
                };
                let previous = self.race_light.beam_at;
                self.race_light.observe_beam(scan.idx("received_at").f(), wheel_gap);
                if previous.is_none()
                    && let Some(crossed_at) = self.race_light.beam_at
                {
                    self.route_event(
                        "light_front_wheel_crossed_beam",
                        scan,
                        control,
                        dict! {
                            "crossed_at"=>crossed_at, "wheel_gap_m"=>wheel_gap,"basis"=>self.race_light.beam_basis,
                            "opening_source" => self.race_light.opening_source, "gantry_ahead_m"=>distance,
                        },
                    );
                }
            } else {
                self.race_light.observe_beam(now, None);
            }
            return ahead;
        }

        // The original non-race controller follows the visually enabled post track.
        let heading = heading?;
        if !self.light_vision {
            return None;
        }
        let ahead = self.light_line_ahead(scan, heading, lane, now);
        let approach = self.light_stop_state == Some("approach");
        let crossed = approach
            && ahead.is_some_and(|d| d - FRONT_BODY_EXTENT_M < -LIGHT_PASSED_M)
            && matches!(self._light_line.get("source").os(), Some("legs" | "board_odometry"));
        if crossed
            || (approach
                && ahead.is_none()
                && self
                    ._light_line
                    .get("along_m")
                    .of()
                    .is_some_and(|d| d - FRONT_BODY_EXTENT_M > LIGHT_STOP_ZONE_GAP_M))
        {
            let key = if crossed { "passed" } else { "lost" };
            let ended = dict! {"source_seq"=>scan.idx("seq").clone(), "received_at"=>scan.idx("received_at").clone(),
            "route_stage"=>self.route_stage, "line"=>self._light_line.clone()};
            let rows = appended(&self.light_stop_evidence, key, ended);
            self.light_stop_evidence = self.light_stop_evidence.merged(&dict! {key=>rows});
            self.light_stop_state = None;
            self._light_line = V::None;
            self._light_gantry_seen.clear();
            if crossed {
                self._light_rearm_min_m = Some(LIGHT_REARM_MIN_M);
            }
            self.lane_speed(scan, None, 2);
            self.light_entry_coast_ack_dropped();
            if self.route_stage != "light_lane" {
                self.lane_motor = self.cruise_motor();
            }
            return None;
        }
        if ahead.is_some() && !approach {
            let evidence = dict! {"source_seq"=>scan.idx("seq").clone(), "received_at"=>scan.idx("received_at").clone(),
            "route_stage"=>self.route_stage, "compass_heading_rad"=>heading, "line"=>self._light_line.clone(),
            "seen"=>V::list(self._light_gantry_seen.clone()), "basis"=>"gantry_legs_confirmed_on_consecutive_scans"};
            self.light_stop_state = Some("approach");
            (self._light_gantry_since, self._light_red_frames, self._light_seen) = (Some(now), 0, false);
            self._light_red_at = None;
            (self._light_zone_at, self._light_red_hold) = (None, false);
            if !self.light_stop_evidence.is_dict() {
                self.light_stop_evidence = V::dict();
            }
            self.light_stop_evidence.set("gantry", evidence.clone());
            self.route_event("light_gantry", scan, control, evidence);
            self.finish.ranges = self
                ._light_gantry_seen
                .iter()
                .map(|row| (row.idx("at_s").f(), row.idx("received_at").f(), row.idx("along_m").f()))
                .collect();
            self.finish.last_speed = None;
            (self.finish.pulse, self.finish.creeping, self.finish.creeps) = (0, false, 0);
            if self.route_stage != "light_lane" {
                self.lane_motor = self.cruise_motor();
            }
        }
        ahead
    }

    /// Aim the existing single brake at the visible lamp, with the rear clear of the beam.
    pub fn light_approach_control(&mut self, scan: &V, ahead: Option<f64>, now: f64, control: &V) -> (Option<String>, V) {
        let Some(input) = self.race_inputs else { return self.reference_light_goal(scan, ahead, now) };
        let (sin, axis_cos) = self.compass.current(scan).unwrap_or(0.).sin_cos();
        let lateral_extent = SIDE_BODY_EXTENT_M * sin.abs();
        let front_extent = lateral_extent
            + if axis_cos >= 0. { FRONT_BODY_EXTENT_M * axis_cos } else { -REAR_BODY_EXTENT_M * axis_cos };
        let rear_extent = lateral_extent
            + if axis_cos >= 0. { REAR_BODY_EXTENT_M * axis_cos } else { -FRONT_BODY_EXTENT_M * axis_cos };
        let gap = ahead.map(|a| a - front_extent);
        let zone_length = LIGHT_SENSOR_TO_GANTRY_M;
        let to_sensor = gap.map(|g| g - zone_length);
        // Aim for the two end lamps while keeping the projected rear inside the entry.
        let rear_clear_gap = zone_length - front_extent - rear_extent - REAR_CLEARANCE_TARGET_M;
        let target_gap = VISIBLE_LIGHT_STOP_GAP_M.min(rear_clear_gap);
        // Reset speed range history and gap fusion when opening_source changes so a reference step
        // cannot fabricate a 2.7 m/s speed spike and trigger a premature brake 3.5 m early.
        if self.race_light.opening_rebased || (self.race_light.opening_source.is_some()
            && self.race_light.prev_opening_source.is_some_and(|prev| Some(prev) != self.race_light.opening_source))
        {
            self.race_light.ranges.clear();
            self.race_light_brake.reset_gap_fusion();
        }
        if self.race_light.opening_source.is_some() {
            self.race_light.prev_opening_source = self.race_light.opening_source;
        }
        let reference = ahead;
        let (speed, current_speed) = self.race_light.measure_speed(scan, reference, input.forward_integral, axis_cos);
        // The same fresh physical cone that carries the gap also measures
        // entry motion before enough aligned gantry sightings are available.
        let current_speed = current_speed.or_else(|| self.race_light.entry_motion.speed(now, input.forward_integral)
            .map(|v| (v * axis_cos).max(0.))).or_else(|| {
                self.use_field_guidance().then(||self.field_map.axis_speed(scan)).flatten()
            });
        if let Some(v) = current_speed.or(speed) { self.race_light.last_speed = Some((now, v)); }
        let held = self.race_light.last_speed.filter(|(at, _)| now-at <= LANE_SPEED_HOLD_S).map(|(_,v)| v);
        let v = current_speed.or(speed).or(held);
        let decel = self.lane_decels().0;
        // The range slope is along the lane. Approximate the longitudinal
        // component of drag over the coast from the present heading to straight.
        let axial_decel = decel * (1. + axis_cos.max(0.)) * 0.5;
        let brake_model = BrakeModel::light(axis_cos, axial_decel);
        let applied = control.get("motor").oi().filter(|_| control.get("command_acked").is_true());
        if applied==Some(crate::race_light_brake::LIGHT_BRAKE_MOTOR) && self.race_light_brake.has_braked() {self.race_light.trim.brake_acked=true;}
        self.race_light_brake.resume_after_forward(applied, current_speed.or(speed));
        let fresh_gantry = match self.race_light.opening_source {
            Some("housing_from_divider_tip") => self.race_light.raw_tip.is_some(),
            Some("housing_from_end_board" | "measured_housing") => true,
            Some("confirmed_gantry_stations") => self._light_line.get("source").os() == Some("legs"),
            Some("end_board_to_measured_opening" | "visible_divider_opening" | "measured_right_board_opening") => true,
            Some("surveyed_finish_opening"|"registered_station_opening"|"housing_from_mapped_divider") => self.field_map.motion_supported(scan),
            _ => false,
        };
        let range_speed = self.race_light_brake.observe_range_speed(now, speed.filter(|_| fresh_gantry),
            &self.race_light.ranges, axial_decel, brake_model);
        // A sudden IMU loss must not move the physical braking point toward
        // the lamp. The measured wall axes and opening rate constrain closing
        // speed even while the projected pose is turning onto the straight.
        let map_speed = self.field_map.motion_supported(scan).then(|| self.field_map.axis_speed(scan)).flatten();
        let supported = match (map_speed, range_speed, speed) {
            (Some(map), Some(lower), Some(raw)) => {
                let supported_map = map.max(lower).min(raw.max(lower));
                Some(current_speed.map_or(supported_map, |v| (lower + (lower - v).max(0.)).min(supported_map)))
            }
            (map, range, _) => map.or(range),
        };
        // Before braking an accelerating car can outrun the lagged cone/IMU
        // filter. Two current displacement estimates agreeing on the faster
        // closing rate own that part of the budget. Don't carry it into rest.
        let approach_rate=if self.race_light_brake.is_active() {None} else {
            map_speed.zip(speed).map(|(a,b)|a.min(b)).or_else(||map_speed.filter(|_|self.race_light.raw_tip.is_some()))
        };
        let raw_brake_speed = [current_speed.or(speed), supported, approach_rate].into_iter().flatten().reduce(f64::max);
        let rear_wall_rate = if self.field_map.lidar_velocity_fix(scan) {
            self.field_map.longitudinal_position(scan).and_then(|x| self.race_light.rear_board_rate.observe(
                scan, sin.atan2(axis_cos), input.yaw_rate.unwrap_or(0.),
                self.field_map.body_speed(scan).unwrap_or(0.), x))
        } else { None };
        let raw_brake_speed = self.race_light_brake.corroborate_entry_rate(now, raw_brake_speed, rear_wall_rate, current_speed);
        let brake_speed = if self.race_light_brake.is_active()
            && range_speed.is_some_and(|r| r <= crate::race_light_brake::BRAKE_REST_MPS)
            && map_speed.is_none_or(|m| m <= 0.06)
        {
            Some(range_speed.unwrap().max(map_speed.unwrap_or(0.)))
        } else {
            raw_brake_speed
        };
        // The stopping model consumes lane-axis speed. While straightening, part of
        // the present transverse velocity is about to become closing speed. Include
        // that change and the remaining drive during the measured ESC response in
        // its *distance* budget, without polluting the range/standstill observer.
        let measured_body = self.race_light.body_speed(scan, now, input.forward_integral)
            .or_else(|| map_speed.and_then(|_|self.field_map.body_speed(scan)));
        let body_speed = measured_body
            .or_else(|| v.filter(|_| axis_cos > 0.).map(|v| v / axis_cos));
        let brake_target = brake_speed.map_or(target_gap, |axial| {
            let straightening = axis_cos>0. && sin*input.yaw_rate.unwrap_or(0.) < 0.;
            let speed = if straightening { measured_body.unwrap_or(axial).max(axial) } else { axial };
            let powered = applied.filter(|&p|p>NEUTRAL).and_then(|p| self.race_surface.predicted_drive_accel(p,body_speed,now)).unwrap_or(0.).max(0.);
            let tail = 0.066;
            (target_gap - 0.03).max(0.) + brake_model.distance(speed + powered*tail) - brake_model.distance(axial) + 0.5*powered*tail*tail
        });
        // Do not latch a premature brake during a sharp mid-turn when far from the gantry.
        let can_arm_brake = self.race_light_brake.is_active() || axis_cos >= 0.72 || gap.is_some_and(|g| g <= 2.4);
        if can_arm_brake {
            self.race_light_brake.observe(now, gap, brake_speed, input.forward_integral, axis_cos,
                axial_decel, brake_model, brake_target);
        }
        let control_gap = self.race_light_brake.control_gap(now, input.forward_integral).or(gap);
        let lag = crate::motion_sensors::ESC_COAST_DELAY_S;
        let (_, tail) = self.lane_pipeline(now, lag, lag, 0.);
        let beam_speed = (2. * decel * (LIGHT_SENSOR_TO_GANTRY_M - target_gap)).sqrt();
        let (step, acceleration) = self.race_light.approach_step(scan, input.forward_integral, axis_cos);
        // d(v_body*cos(heading))/dt includes the change of projection as the
        // car straightens, in addition to its measured forward acceleration.
        let heading_accel = current_speed.zip(input.yaw_rate)
            .filter(|_| axis_cos >= std::f64::consts::FRAC_1_SQRT_2)
            .map_or(0., |(axial_speed, yaw)| -axial_speed / axis_cos * sin * yaw);
        let acceleration = acceleration.map(|a| a + heading_accel);
        // 1570 has its own measured response in SurfaceResponse. Forecast its
        // base propulsion even when load compensation is zero; the old 0.35
        // constant described 1550. Project body acceleration into the lane.
        let drive_acceleration = |pwm| self.race_surface.predicted_drive_accel(pwm, body_speed, now)
            .map(|a| a * axis_cos.max(0.) + heading_accel);
        let cruise_pwm = if matches!(self.race_light.phase, LightRoll::Hold) {
            ROUTE_SLOW_MOTOR
        } else {
            RACE_CRUISE_MOTOR
        };
        let cruise_accel = drive_acceleration(cruise_pwm).or(acceleration).unwrap_or(0.);
        // 1530 sustains motion but has no fitted force curve. Its current IMU
        // slope, not either the 1550 model or coast drag, describes this tail.
        let pending_accel = drive_acceleration(self._power_cmd_motor.unwrap_or(cruise_pwm))
            .or(acceleration).unwrap_or(0.);
        let coast_travel = |v: f64, powered_s: f64| {
            let release = (v + pending_accel * powered_s).max(0.);
            (v + release) * powered_s / 2. + release * release / (2. * axial_decel)
        };
        let predicted = control_gap.zip(v).map(|(g,v)| g - coast_travel(v, tail));
        let approach_speed = body_speed.map_or(v, |b| Some(v.map_or(b, |axial| axial.max(b))));
        let body_cruise_accel = self.race_surface.predicted_drive_accel(cruise_pwm, approach_speed, now)
            .unwrap_or(cruise_accel);
        let coast_if_renewed = control_gap.zip(approach_speed).map(|(g, s)| {
            let next = (s + body_cruise_accel * step).max(0.);
            let release = (next + body_cruise_accel * lag).max(0.);
            g - (s + next) * step / 2. - (next + release) * lag / 2. - release * release / (2. * decel)
        });
        // The light now has its own active brake. Keep one continuous hold
        // until the neutral tail plus that brake fits the visible stopping
        // point, instead of aiming a long coast and then refilling it twice.
        let if_renewed = control_gap.zip(v).map(|(g,v)| {
            let next = (v + acceleration.unwrap_or(cruise_accel) * step).max(0.);
            let release = (next + cruise_accel * lag).max(0.);
            g-(v+next)*step/2.-(next+release)*lag/2.
                -brake_model.stop_travel(release, 0.)
        });
        let rear_gap = ahead.map(|a| a + rear_extent);
        let rear_past_sensor = rear_gap.map(|g| zone_length - g);
        let tip_supported=matches!(self.race_light.opening_source,Some("measured_right_board_opening"|"carried_right_board_opening"|"registered_station_opening"|"housing_from_mapped_divider"|"housing_from_divider_tip"|"housing_from_end_board"|"measured_housing"));
        // The last car stop was on the opening edge within scan resolution,
        // after both end lights had already clipped. Don't certify a positive
        // millimetre as being upstream; use the existing measured inch-back.
        let disputed_tip=tip_supported && self.race_light.trim.cropped() && gap.is_some_and(|g|g<=LIDAR_RANGE_ALLOWANCE_M);
        let whole_in_zone = !disputed_tip && gap.is_some_and(|g| g >= 0.) && rear_past_sensor.is_some_and(|d| d > 0.);
        let rear_clear = rear_past_sensor.is_some_and(|d| d >= REAR_CLEARANCE_TARGET_M);
        let close_reference = matches!(self.race_light.opening_source, Some("measured_housing" |
            "housing_from_divider_tip" | "housing_from_end_board" | "housing_from_mapped_divider" |
            "confirmed_gantry_stations"));
        let short_of_measured_target = self.race_light.housing.near_valid && close_reference
            && gap.is_some_and(|g| g > target_gap + LIDAR_RANGE_ALLOWANCE_M);
        let needs_advance = gap.is_some_and(|g| g > target_gap) && (!rear_clear || short_of_measured_target);
        let measured_rest = whole_in_zone && rear_clear && !short_of_measured_target && self.race_light.beam_at.is_some()
            && self.race_light_brake.has_braked() && applied.is_some_and(|pwm| pwm <= NEUTRAL)
            && self.field_map.sensor_stationary_for(scan, crate::coast::MIN_RECEIVE_STABLE_S);
        let speed_now = if measured_rest { Some(0.) } else { current_speed.or(speed) };
        let step_down = coast_if_renewed.or(predicted).is_some_and(|g| g <= target_gap);
        let cut =
            if_renewed.is_some_and(|g| g <= target_gap) || (matches!(self.race_light.phase, LightRoll::Hold) && step_down);
        let revoke = self.race_light.beam_at.is_none()
            && if_renewed.is_some_and(|g| g > target_gap + LIGHT_COAST_REVOKE_BAND_M)
            && coast_if_renewed.or(predicted).is_some_and(|g| g > target_gap + LIGHT_COAST_REVOKE_BAND_M);
        self.race_light.phase = match self.race_light.phase {
            LightRoll::Cruise | LightRoll::Hold if cut => LightRoll::Coast,
            LightRoll::Cruise if step_down => LightRoll::Hold,
            LightRoll::Coast if revoke => LightRoll::Hold,
            phase => phase,
        };
        let slow = speed_now.is_some_and(|s| s < LIGHT_RESTART_MPS);
        let coast_gap = gap.zip(speed_now).map(|(g, s)| g - s * lag - s * s / (2. * axial_decel));
        let settle =
            gap.is_some_and(|g| g <= target_gap) || (rear_clear && !short_of_measured_target && (slow || coast_gap.is_some_and(|g| g <= target_gap)));
        // The front tyres have crossed, but at low speed even releasing the
        // brake now would leave the rear upstream. Carry the existing pull-up
        // into the zone while rolling, ahead of the mandatory in-zone stop.
        let rolling_pullup = needs_advance && self.race_light.beam_at.is_some()
            && gap.is_some_and(|g| (0.0..=zone_length).contains(&g))
            && self.race_light_brake.release_for_zone_pullup(now, input.forward_integral, rear_clear_gap);
        if rolling_pullup {
            self.race_light.completing_zone_stop = true;
        }
        if needs_advance
            && slow
            && !self.race_light_brake.is_active()
            && (self.race_light_brake.is_used() || matches!(self.race_light.phase, LightRoll::Coast))
        {
            self.race_light.completing_zone_stop = true;
        }
        let rolling = speed_now.is_some_and(|v| v > crate::race_light_brake::BRAKE_REST_MPS);
        let forward_ack = control.get("motor").oi().is_some_and(|p| p > NEUTRAL);
        if ahead.is_none() || self.race_light_brake.is_active() || (settle && !rolling && !forward_ack) {
            self.race_light.completing_zone_stop = false;
        }
        if rolling && gap.is_some_and(|g| g <= brake_target) && self._power_cmd_at.is_some() {
            self.race_light_brake.begin_stop(now);
        }
        let motor = if measured_rest { NEUTRAL } else if self.race_light.completing_zone_stop {
            if slow { TRIAL_MOTOR } else { ROLLING_HOLD_MOTOR }
        } else if self.race_light_brake.is_used() || (ahead.is_none() && self.race_light.beam_at.is_some()) {
            NEUTRAL
        } else if ahead.is_none() && self.light_stop_state == Some("approach") {
            ROLLING_HOLD_MOTOR
        } else if settle {
            if rolling { ROLLING_HOLD_MOTOR } else { NEUTRAL }
        } else if slow {
            TRIAL_MOTOR
        } else if self.field_map.camera_localized(scan) && self.race_light.phase != LightRoll::Cruise {
            // When the long stations are out of lidar range, the map still supplies
            // the stopping distance. Apply the already selected rolling phase instead
            // of renewing launch PWM on the approach to the beam.
            if self.race_light.phase == LightRoll::Hold { ROUTE_SLOW_MOTOR } else { ROLLING_HOLD_MOTOR }
        } else if brake_speed.is_some_and(|s| s >= 2.35) {
            ROUTE_SLOW_MOTOR
        } else if axis_cos < 0.85 {
            if brake_speed.is_some_and(|s| s >= 1.80) { ROUTE_SLOW_MOTOR } else { RACE_CRUISE_MOTOR }
        } else if axis_cos < 0.94 || brake_speed.is_some_and(|s| s >= 2.22) {
            1600
        } else {
            START_LAUNCH_MOTOR
        };

        let brake_stop = control_gap.zip(v).map(|(g, v)| g-brake_model.stop_travel(v, acceleration.unwrap_or(0.)));
        let next_brake_stop = control_gap.zip(v).map(|(g, v)| {
            let next = (v + acceleration.unwrap_or(0.) * step).max(0.);
            g-(v+next)*step/2.-brake_model.stop_travel(next, acceleration.unwrap_or(0.))
        });
        // Release 1300 immediately once stopped inside the light zone (eliminates ~0.4 s uncredited rest lag).
        if self.race_light_brake.is_active()
            && whole_in_zone && rear_clear && self.race_light.beam_at.is_some()
            && (measured_rest || (current_speed.or(range_speed).is_some_and(|s| s <= 0.04)
                && map_speed.is_none_or(|m| m <= 0.05)))
        {
            self.race_light_brake.release_at_rest(now);
        }
        let motor = self.race_light_brake.command(now, input.forward_integral).unwrap_or(motor);
        self.lane_motor = motor;
        let settling = (whole_in_zone || disputed_tip) && rear_clear
            && self.race_light.beam_at.is_some()
            && (motor == NEUTRAL || self.race_light_brake.is_active())
            && speed_now.is_none_or(|s| s < LIGHT_RESTART_MPS)
            && map_speed.is_none_or(|v|v < LIGHT_RESTART_MPS);
        let still_range = settling
            .then(|| {
                let wall = self.compass.current(scan).and_then(|h| crate::race_light::observed_end_wall(scan, h));
                wall.map(|distance| ("end_board", distance)).or_else(|| {
                    let source = self.race_light.opening_source?;
                    let fresh = match source {
                        "visible_divider_opening" | "measured_right_board_opening" => true,
                        "confirmed_gantry_stations" => self._light_line.get("source").os() == Some("legs"),
                        "surveyed_finish_opening"|"registered_station_opening"|"housing_from_mapped_divider" => self.field_map.two_measured_axes(scan),
                        "housing_from_divider_tip" => self.race_light.raw_tip.is_some(),
                        "housing_from_end_board" | "measured_housing" => true,
                        _ => false,
                    };
                    fresh.then_some((source, ahead?))
                })
            })
            .flatten();
        // Used means the ESC application has ended, not that the vehicle is at rest.
        // Use independent range samples even after 1300 and after a position conflict.
        let triple_still = map_speed.is_some_and(|v| v <= 0.04)
            && range_speed.is_none_or(|v| v <= 0.08)
            && speed_now.is_some_and(|v| v <= 0.04);
        let stable_win = if triple_still && self.race_light_brake.is_used() { 0.09 } else { crate::coast::MIN_RECEIVE_STABLE_S };
        let range_still = self.race_light.stationary_in_zone(scan.idx("received_at").f(), still_range, stable_win);
        let rested = (measured_rest || range_still) && motor == NEUTRAL && applied == Some(NEUTRAL);
        if rested && disputed_tip && self.race_light.trim.brake_acked && self.race_light_brake.is_used()
            && !self.race_light.trim.before_stop && let (Some(f),Some(d))=(self.trim_fix(scan),ahead) {
            self.race_light.trim.arm_tip(f,d,true);
        }
        if self.race_light.trim.before_stop {
            let fix=self.trim_fix(scan);
            self.lane_motor=self.race_light.trim.update(now,fix,applied,false);
        }
        let motor=self.lane_motor;
        let stopped = rested && whole_in_zone && !short_of_measured_target && motor==NEUTRAL && !self.race_light.trim.active();
        let basis = stopped.then(|| "stopped_inside_opening_zone".to_owned());

        let feedback = dict! {"goal" => "light", "front_range_m" => ahead, "front_gap_m" => gap,
            "completing_surveyed_stop" => self.race_light.completing_zone_stop && self.race_light.opening_source==Some("surveyed_finish_opening"),
            "surveyed_front_gap_m" => self.field_map.finish_divider_ahead(scan).map(|d| d-front_extent),
            "rear_wall_closing_mps" => rear_wall_rate, "near_lamp_refined" => self.race_light.housing.near_valid,
            "rolling_zone_pullup" => rolling_pullup,
            "completing_zone_stop" => self.race_light.completing_zone_stop, "opening_source" => self.race_light.opening_source,
            "front_wheel_to_beam_m" => self.race_light.front_wheel_gap_m, "beam_crossed_at" => self.race_light.beam_at,
            "position_reference" => self.race_light.position_diagnostics(), "measured_right_tip_m"=>self.race_light.raw_tip,
            "control_front_gap_m" => control_gap, "speed_fusion" => self.race_light.speed_fusion_diagnostics(),
            "speed_reference_source" => "finish_opening",
            "speed_reference_m" => reference,
            "sensor_ahead_of_front_m" => to_sensor, "sensor_to_gantry_m" => LIGHT_SENSOR_TO_GANTRY_M,
            "speed_mps" => speed, "speed_now_mps" => current_speed, "beam_coast_speed_mps" => beam_speed,
            "brake_target_gap_m" => brake_target, "stop_target_gap_m" => target_gap, "predicted_stop_gap_m" => predicted, "coast_decel_mps2" => decel,
            "body_coast_stop_if_renewed_m" => coast_if_renewed,
            "rolling_hold_pwm" => ROLLING_HOLD_MOTOR,
            "cruise_pwm" => cruise_pwm, "cruise_accel_mps2" => cruise_accel,
            "pending_power_accel_mps2" => pending_accel,
            "stop_gap_if_renewed_m" => if_renewed, "renewal_stop_basis" => "neutral_tail_then_light_brake",
            "rear_to_gantry_m" => rear_gap, "rear_past_sensor_m" => rear_past_sensor,
            "heading_accel_mps2" => heading_accel, "brake_stop_gap_m" => brake_stop,
            "next_brake_stop_gap_m" => next_brake_stop, "visibility_brake" => self.race_light_brake.phase(),
            "brake_timing_basis" => "current_control_tick_prediction",
            "visibility_brake_used" => self.race_light_brake.is_used(),
            "divider_gantry_ahead_m" => self.race_light.prior_ahead, "approach_phase" => self.race_light.phase.label(),
            "beam_crossed_s_ago" => self.race_light.beam_at.map(|at| now - at),
            "red_seen" => self._light_red_at.is_some(), "motor" => motor, "creeps" => 0,
            "whole_car_in_light_zone" => whole_in_zone, "whole_car_in_finish_zone" => whole_in_zone};
        (basis, feedback)
    }

    fn trim_fix(&self,scan:&V)->Option<crate::race_light::trim::Fix> {
        if !self.field_map.motion_supported(scan){return None}
        let h=self.compass.current(scan)?;
        if h.abs()>open_lane_entry_heading_rad(){return None}
        let (s,c)=h.sin_cos();let w=SIDE_BODY_EXTENT_M*s.abs();
        let lane=self.field_map.finish_lane(scan);
        let lateral=SIDE_BODY_EXTENT_M*c.abs()+FRONT_BODY_EXTENT_M.max(REAR_BODY_EXTENT_M)*s.abs();
        if lane.get("outer_lateral_m").of()?<lateral || -lane.get("inner_lateral_m").of()?<lateral{return None}
        let ranges=scan.get("ranges").ol()?;
        let rear_free=(120..=240).filter_map(|i|{let r=ranges.get(i)?.of()?;
            ((r*dsin(i)).abs()<=SIDE_BODY_EXTENT_M+MANEUVER_BODY_CLEARANCE_M).then_some(-r*dcos(i)-REAR_BODY_EXTENT_M)
        }).reduce(f64::min)?;
        Some(crate::race_light::trim::Fix{at:scan.get("received_at").of()?,wall:crate::race_light::observed_end_wall(scan,h)?,
            mapped:self.field_map.finish_divider_ahead(scan)?,front:FRONT_BODY_EXTENT_M*c+w,rear:REAR_BODY_EXTENT_M*c+w,rear_free})
    }

    pub(crate) fn trim_ack_expected(&self)->bool { self.race_program && self.race_light.trim.late_ack(self.last_now) && self.light_motor_stage() }

    /// _light_stop_reached(scan, now, control, basis).
    pub fn light_stop_reached(&mut self, scan: &V, now: f64, control: &V, basis: &str) {
        let stop = self.lane_feedback.merged(&dict! {
            "basis" => basis, "received_at" => scan.idx("received_at").clone(),
            "route_stage" => self.route_stage, "light_line" => self._light_line.clone(),
            "zone_m" => LIGHT_ZONE_M, "stop_zone_certified" => false,
        });
        self.light_stop_state = Some("waiting");
        if self.race_program && !self.race_light.trim.before_stop && self.race_light.trim.brake_acked && self.race_light_brake.is_used() && control.get("command_acked").is_true()
            && control.get("motor").oi()==Some(NEUTRAL) && let (Some(f),Some(plane))=(self.trim_fix(scan),stop.get("front_range_m").of()) {
            if matches!(self.race_light.opening_source,Some("measured_right_board_opening"|"carried_right_board_opening"|"registered_station_opening"|"housing_from_mapped_divider"|"housing_from_divider_tip"|"housing_from_end_board"|"measured_housing")) {self.race_light.trim.arm_tip(f,plane,false)}
            else {self.race_light.trim.arm(f,plane)}
        }
        self._light_wait_since = Some(now);
        self._light_wait_tick = Some(now);
        self._light_stop_red_frames = 0;
        self.lane_motor = NEUTRAL;
        self.prepare_finish_wait(scan);
        let base = if self.light_stop_evidence.is_dict() { self.light_stop_evidence.clone() } else { V::dict() };
        self.light_stop_evidence = base.merged(&dict! {"stop" => stop.clone()});
        self.route_event("light_stop", scan, control, stop);
        // The front-wheel clock may have expired while braking (including a
        // zero-second limit). Consume it on this same scan, but only after stop.
        if self.race_inputs.is_some() { self.light_wait(scan, now, control); }
    }

    /// _light_wait(scan, now, control): True once released.
    pub fn light_wait(&mut self, scan: &V, now: f64, control: &V) -> bool {
        let backing=self.race_light.trim.active();
        let waited_now = if backing {0.} else {pmax(0., now - self._light_wait_tick.unwrap())};
        self._light_wait_tick = Some(now);
        let since = self.drive_since.unwrap_or_else(|| type_error("unsupported operand type(s) for +=: 'NoneType' and 'float'"));
        self.drive_since = Some(since + waited_now); // standing is not drive time
        self.light_wait_credit_s += waited_now;
        self.lane_motor = NEUTRAL;
        let wait_since = self._light_wait_since.unwrap();
        let frames: Vec<V> = self._light_frames[self._light_frames.len().saturating_sub(LIGHT_GREEN_FRAMES)..].to_vec();
        let race = self.race_inputs.is_some();
        let green_min_score = if race && self._light_red_frames > 0 { RACE_GREEN_AFTER_RED_MIN_SCORE } else { LIGHT_GREEN_MIN_SCORE };
        let green_since = if race { self.race_light.beam_at } else { Some(wait_since) };
        let green = frames.len() == LIGHT_GREEN_FRAMES && !py_eq(frames[0].at(0), frames[1].at(0))
            && frames[0].at(1).f() <= frames[1].at(1).f()
            && frames.iter().all(|f| {
                let at = f.at(1).f();
                green_since.is_some_and(|since| at >= since) && (0.0..=LIGHT_FRAME_MAX_AGE_S).contains(&(now-at))
                    && f.at(3).f() >= green_min_score && f.at(2).f() < LIGHT_RED_MIN_SCORE
            });
        let recent: Vec<&V> = self._light_frames[self._light_frames.len().saturating_sub(LIGHT_RED_GONE_FRAMES)..]
            .iter()
            .filter(|f| f.at(1).f() >= wait_since && now - f.at(1).f() <= LIGHT_FRAME_MAX_AGE_S)
            .collect();
        let red_now = recent.iter().any(|f| f.at(2).f() >= LIGHT_RED_MIN_SCORE);
        let red_ended =
            self._light_stop_red_frames >= LIGHT_RED_STOP_FRAMES && recent.len() == LIGHT_RED_GONE_FRAMES && !red_now;
        let red_s = self._light_red_at.map(|at| now - at);
        let red_timed = red_s.is_some_and(|s| s >= LIGHT_RED_MAX_S || (s >= LIGHT_RED_GO_S && !red_now));
        let waited = now - wait_since;
        let no_light = !self._light_seen && waited >= LIGHT_NO_LIGHT_WAIT_S;
        let wait_limit = self.race_light_wait_s.unwrap_or(DEFAULT_RACE_LIGHT_WAIT_S);
        let since_beam = self.race_light.beam_at.map(|at| now - at);
        let beam_timeout = self.race_light.beam_at.is_some_and(|at| now >= at + wait_limit);
        if race && !green && self.race_light.trim.needs_scan() {
            let fix=self.trim_fix(scan);let ack=control.get("motor").oi().filter(|_|control.get("command_acked").is_true());
            if fix.is_none() && self.race_light.trim.active() {
                let wall=self.compass.current(scan).filter(|h|h.abs()<=open_lane_entry_heading_rad()).and_then(|h|{
                    let (s,c)=h.sin_cos();let side=SIDE_BODY_EXTENT_M*s.abs();
                    Some((crate::race_light::observed_end_wall(scan,h)?,FRONT_BODY_EXTENT_M*c+side,REAR_BODY_EXTENT_M*c+side))
                });
                self.race_light.trim.wall_settle(scan.idx("received_at").f(),wall,ack);
            }else {self.lane_motor=self.race_light.trim.update(now,fix,ack,beam_timeout);}
        }
        let wait = if race { !green && (!beam_timeout || self.race_light.trim.active()) }
            else { !green && !red_ended && !red_timed && !no_light && waited < LIGHT_WAIT_MAX_S };
        if wait {
            // the board ahead's history for the restart
            let ahead = self.lane_front_range(scan);
            self.lane_speed(scan, ahead, 2);
            return false;
        }
        self.prepare_finish_release(scan, now);
        if backing && green {
            // The compulsory stop already happened. A fresh green preempts even an
            // acknowledged reverse output; no intervening neutral or second stop.
            if let Some(z)=&mut self.finish.imu_zero {*z-=self.race_light.trim.signed_forward;}
            if self.finish.launch_until.is_some(){self.lane_motor=LIGHT_LAUNCH_MOTOR;}
        }
        self.race_light.trim.release();
        let basis = if race {
            if green { "fresh_green_after_beam_and_stop" } else { "configured_limit_after_front_wheel_crossing" }
        } else if green && self._light_red_frames != 0 {
            "green_in_fresh_frames_after_the_stop"
        } else if green {
            "green_without_red_since_the_gantry_looking_again"
        } else if red_ended {
            "red_gone_from_fresh_frames_after_the_stop"
        } else if red_timed && !red_now {
            "green_not_seen_red_go_time"
        } else if red_timed {
            "red_still_seen_red_max_time"
        } else if no_light {
            "no_light_seen_since_the_gantry_looking_again"
        } else {
            "green_not_seen_light_wait_max"
        };
        let go = dict! {
            "source_seq" => scan.idx("seq").clone(), "received_at" => scan.idx("received_at").clone(),
            "waited_s" => waited, "basis" => basis,
            "frames" => V::list(self._light_frames[self._light_frames.len().saturating_sub(LIGHT_GREEN_FRAMES.max(LIGHT_RED_GONE_FRAMES))..].to_vec()),
            "red_frames_since_gantry" => self._light_red_frames, "red_frames_since_stop" => self._light_stop_red_frames,
            "red_since_s" => red_s, "route_stage" => self.route_stage,
            "launch" => self.finish.launch_until.is_some(),
        };
        let mut go = go;
        if let Some(limit) = self.race_light_wait_s { go.set("light_max_wait_s", limit); }
        if race {
            if self.race_light.trim.issued {go.set("trim_at_go",self.race_light.trim.diagnostics());go.set("green_preempted_trim",backing && green);}
            go.set("decided_at",now);
            go.set("green_min_score", green_min_score);
            go.set("beam_crossed_at", self.race_light.beam_at);
            go.set("since_beam_s", since_beam);
        }
        if !self.light_stop_evidence.is_dict() { self.light_stop_evidence = V::dict(); }
        self.light_stop_evidence.set("go", go.clone());
        self.route_event("light_go", scan, control, go.clone());
        if !race && ((no_light && !green) || (green && self._light_red_frames == 0)) {
            // not the light: a later gantry may start a new stop
            let rearmed = appended(&self.light_stop_evidence, "rearmed", go);
            self.light_stop_evidence = self.light_stop_evidence.merged(&dict! {"rearmed" => rearmed});
            self.light_stop_state = None;
            self._light_line = V::None;
            self._light_gantry_seen.clear();
            self._light_rearm_min_m = Some(LIGHT_REARM_MIN_M);
        } else {
            self.light_stop_state = Some("released");
        }
        self.light_entry_coast_ack_dropped();
        true
    }
}

#[cfg(test)]
mod tests {
    //! The light-entry frames of car run 108 (seq 139..153) and the Python
    //! results in web/vehicle-console/tests/fixtures/light_gantry_run108_frames.json.
    use super::*;
    use crate::race_light_brake::LIGHT_BRAKE_MOTOR;
    use crate::py::parse_json;


    fn light_scan(seq: i64, at: f64) -> V {
        dict! {"seq"=>seq, "at_ms"=>(1000.*at).round() as i64, "received_at"=>at,
        "ranges"=>vec![V::Float(3.);360]}
    }

    #[test]
    fn used_brake_and_expired_limit_do_not_release_a_moving_car() {
        for (limit,begin,green) in [(0.,2.,false),(10.,12.,false),(10.,2.,false),(10.,2.,true)] {
            let mut m=Maneuver::new(&0.0.into(),&40.0.into(),&1670.into(),&true.into());
            m.race_inputs=Some(crate::motion_sensors::RaceInputs{yaw_rate:Some(0.),forward_integral:Some(0.)});
            m.race_light_wait_s=Some(limit);m.race_light.beam_at=Some(1.);
            m.route_stage="light_lane";m.drive_since=Some(0.);m.light_stop_state=Some("approach");
            m.race_light_brake.begin_stop(1.);m.race_light_brake.output_observed(NEUTRAL);
            let ctrl=dict!{"motor"=>NEUTRAL,"command_acked"=>true};
            for i in 0..25 {
                let at=begin+0.1*i as f64;let travel=0.018*i.min(9) as f64;
                let mut scan=light_scan(i,at);scan.set("ranges",vec![V::Float(3.65-travel);360]);
                m.compass.heading=Some(0.);m.compass.at_s=Some(at);m.compass.measured_at_s=Some(at);
                // Even a false zero-speed anchor and a neutral echo cannot substitute
                // for repeated current stationary ranges at the physical stop.
                let ahead=0.74-travel;m.race_light.ranges=vec![(at-0.2,at-0.2,ahead),(at-0.1,at-0.1,ahead)];
                let (b,fb)=m.light_approach_control(&scan,Some(ahead),at,&ctrl);
                if i<10 { assert!(b.is_none());assert!(!m.light_stop_evidence.has("go")); }
                if let Some(b)=b {
                    m.lane_feedback=fb;m.light_stop_reached(&scan,at,&ctrl,&b);
                    assert!(m.light_stop_evidence.get("stop").get("rear_past_sensor_m").f()>0.);
                    if at>=1.+limit {
                        assert_eq!(m.light_stop_evidence.get("go").get("received_at").of(),Some(at));
                        assert_eq!(m.light_wait_credit_s,0.);
                    } else if green {
                        for (n,dt) in [(1,0.1),(2,0.2)] {
                            let c=dict!{"light"=>dict!{"frame"=>n,"captured_at"=>at+dt,"green"=>0.9,"red"=>0.}};
                            m.light_observe(&c,at+dt);assert_eq!(m.light_wait(&light_scan(i+n,at+dt),at+dt,&ctrl),n==2);
                        }
                        assert_eq!(m.light_stop_evidence.get("go").get("basis").os(),Some("fresh_green_after_beam_and_stop"));
                    } else {
                        assert!(!m.light_wait(&light_scan(30,10.99),10.99,&ctrl));
                        assert!(m.light_wait(&light_scan(31,11.),11.,&ctrl));
                        assert!((m.light_wait_credit_s-(11.-at)).abs()<1e-9);
                    }
                    break;
                }
            }
            assert_eq!(m.light_stop_state,Some("released"));
        }
    }

    #[test]
    fn wait_uses_the_wheel_crossing_even_when_red_is_early_late_or_missing() {
        for (limit, red, stopped_at, go_at) in [
            (7., Some(1.), 4., 10.),
            (7., Some(7.), 4., 10.),
            (7., None, 4., 10.),
            (0., None, 4., 4.1),
            (1., None, 6., 6.1),
            (7.5, None, 4., 10.5),
        ] {
            let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
            m.race_inputs = Some(Default::default());
            m.race_light_wait_s = Some(limit);
            m.light_stop_state = Some("waiting");
            m.route_stage = "light_lane";
            m.drive_since = Some(0.);
            m._light_wait_since = Some(stopped_at);
            m._light_wait_tick = Some(stopped_at);
            m._light_red_at = red;
            m.race_light.beam_at = Some(3.);
            if go_at > stopped_at + 0.2 {
                assert!(!m.light_wait(&light_scan(1, go_at - 0.01), go_at - 0.01, &V::None));
            }
            assert!(m.light_wait(&light_scan(2, go_at), go_at, &V::None));
            assert_eq!(m.light_stop_state, Some("released"));
            let go = m.light_stop_evidence.get("go");
            assert_eq!(go.get("basis").os(), Some("configured_limit_after_front_wheel_crossing"));
            assert_eq!(go.get("beam_crossed_at").of(), Some(3.));
        }
    }

    #[test]
    fn compulsory_stop_is_geometric_and_green_or_an_expired_clock_cannot_skip_it() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.race_inputs = Some(crate::motion_sensors::RaceInputs { yaw_rate: Some(0.), forward_integral: Some(0.) });
        m.route_stage = "light_lane";
        m.drive_since = Some(0.);
        m.light_since = Some(0.);
        m.lane_motor = RACE_CRUISE_MOTOR;
        let lamp = |id: i64, at: f64, r: f64, g: f64| dict! {"light"=>dict!{"frame"=>id,"captured_at"=>at,"red"=>r,"green"=>g}};
        m.light_observe(&lamp(1, 0.1, 1., 0.), 0.1);
        assert_eq!(m.light_stop_state, None);
        assert_eq!(m.lane_motor, RACE_CRUISE_MOTOR);
        assert!(m.race_light.beam_at.is_none());
        // No camera is needed to acquire this physically confirmed pair.
        m.light_vision = false;
        let legs = |distance: f64, at: f64| {
            dict! {"along_m"=>distance, "at_s"=>at, "board_m"=>3.,
            "speed_mps"=>0., "source"=>"legs","confirmed_seq"=>1,"station_identity"=>"two_stations",
            "legs"=>legs_v(&[(distance,0.45),(distance,-0.45)]),"leg_offsets_m"=>V::from(vec![0.,0.])}
        };
        let neutral = dict! {"motor"=>NEUTRAL,"command_acked"=>true};
        m._light_line = legs(1.20, 1.);
        let z = m.light_stop_track(&light_scan(10, 1.), 1., &neutral, Some(0.), &V::None).unwrap();
        assert!((z - 1.20).abs() < 1e-7);
        assert!(m.race_light.beam_at.is_none(), "the nose can reach the beam before the wheels");
        m._light_line = legs(1.18, 1.1);
        m.light_stop_track(&light_scan(11, 1.1), 1.1, &neutral, Some(0.), &V::None);
        assert!((m.race_light.beam_at.unwrap() - 1.05).abs() < 1e-8);
        m.race_light.observe_beam(1.2, None);
        m.race_light.observe_beam(1.3, Some(0.5));
        assert!((m.race_light.beam_at.unwrap() - 1.05).abs() < 1e-8);
        m.race_light_wait_s = Some(0.);
        m.light_observe(&lamp(2, 1.2, 0., 1.), 1.2);
        m.light_observe(&lamp(3, 1.3, 0., 1.), 1.3);
        let mut stop = None;
        for i in 0..16 {
            let at = 2. + 0.1 * f64::from(i);
            let scan = light_scan(20 + i64::from(i), at);
            m.compass.heading = Some(0.);
            m.compass.measured_at_s = Some(at);
            m.compass.at_s = Some(at);
            let distance = if i < 5 { 1. - REAR_BODY_EXTENT_M } else { 0.75 };
            m.race_light.ranges = vec![(at - 0.2, at - 0.2, distance), (at - 0.1, at - 0.1, distance)];
            let (basis, fb) = m.light_approach_control(&scan, Some(distance), at, &neutral);
            if i < 10 {
                assert!(basis.is_none(), "must first stop with rear clear: {i}");
            }
            if let Some(b) = basis {
                assert!(fb.get("rear_past_sensor_m").f() > 0.);
                assert_eq!(m.lane_motor, NEUTRAL);
                m.lane_feedback = fb;
                m.light_stop_reached(&scan, at, &neutral, &b);
                stop = Some(at);
                break;
            }
        }
        let at = stop.expect("neutral and stable inside the zone");
        assert_eq!(m.light_stop_state, Some("released"));
        assert_eq!(m.light_stop_evidence.get("go").get("received_at").of(),Some(at));
    }

    #[test]
    fn green_requires_two_fresh_distinct_captures_after_crossing() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.race_inputs = Some(Default::default());
        m.route_stage = "light_lane";
        m.drive_since = Some(0.);
        m.light_stop_state = Some("waiting");
        m._light_wait_since = Some(4.);
        m._light_wait_tick = Some(4.);
        m.race_light.beam_at = Some(3.);
        m.race_light_wait_s = Some(9.);
        for (f0, t0, f1, t1, r, ok) in [
            (1., 2.9, 2., 3.9, 0., false),
            (2., 3.8, 2., 3.9, 0., false),
            (2., 3.8, 3., 3.9, 0.8, false),
            (2., 3.8, 3., 3.9, 0., true),
        ] {
            m._light_frames = vec![V::from(vec![f0, t0, 0., 0.9]), V::from(vec![f1, t1, r, 0.9])];
            assert_eq!(m.light_wait(&light_scan(40, 4.1), 4.1, &V::None), ok);
        }
        assert_eq!(m.light_stop_evidence.get("go").get("basis").os(), Some("fresh_green_after_beam_and_stop"));
    }

    #[test]
    fn turning_across_the_divider_or_passing_outside_the_beam_cannot_start_the_clock() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        let mut lane = dict! {"outer_lateral_m"=>0.5, "width_m"=>0.9, "inner_start_along_m"=>0.8};
        let scan = light_scan(1, 1.);
        assert_eq!(m.race_light.opening_ahead(&scan, 1.3, &lane, Default::default()), None);
        // When the map jumps upstream, two measured stations keep the physical opening.
        assert_eq!(m.race_light.opening_ahead(&scan, 0., &lane, crate::race_light::OpeningSupport{
            mapped:Some(4.),station:Some(0.8),live_legs:true,sees_both_stations:true,axis_speed:None,edge:None}), Some(0.8));
        // A previously accepted survey can also be corrected, but not by
        // jumping to one uncorroborated return or a held leg from the same scan.
        let mut r=crate::race_light::RaceLight::default();
        let mut obs=|seq,at,map,legs,both|r.opening_ahead(&light_scan(seq,at),0.,&V::None,
            crate::race_light::OpeningSupport{mapped:Some(map),station:legs,live_legs:true,sees_both_stations:both,axis_speed:Some(1.),edge:None});
        assert_eq!(obs(1,1.,4.,None,false),Some(4.));
        assert_eq!(obs(2,1.1,3.9,Some(1.30),false),Some(3.9));
        assert_eq!(obs(3,1.2,3.8,Some(1.20),false),Some(3.8));
        assert_eq!(obs(4,1.3,3.7,Some(1.10),true),Some(3.7));
        assert_eq!(obs(5,1.4,3.6,Some(1.00),true),Some(1.00));
        assert!(r.opening_rebased);
        lane.set("outer_lateral_m", 2.);
        assert_eq!(m.front_wheel_to_beam(1.18, 0., &lane), None);
        lane.set("outer_lateral_m", 0.5);
        assert!(m.front_wheel_to_beam(1.18, 0., &lane).unwrap() < 0.);
        assert!(m.race_light.beam_at.is_none());
    }

    #[test]
    fn passing_the_line_before_the_camera_reply_does_not_cancel_an_active_brake() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.race_inputs = Some(Default::default());
        m.light_vision = true;
        m.route_stage = "light_entry";
        m.light_stop_state = Some("approach");
        m._light_line = dict! {"along_m" => 0., "at_s" => 1., "board_m" => 2.,
            "source" => "legs", "confirmed_seq" => 1, "station_identity" => "divider_and_pair",
            "legs" => legs_v(&[(0., 0.5), (0., -0.5)]), "leg_offsets_m" => V::from(vec![0., 0.])};
        m.race_light_brake.observe(1., Some(0.85), Some(1.), Some(0.), 1., 0.6, BrakeModel::light(1., 0.6), 0.55);
        assert_eq!(m.race_light_brake.command(1., Some(0.)), Some(LIGHT_BRAKE_MOTOR));
        let scan = dict! {"seq" => 2, "at_ms" => 1100, "received_at" => 1.1, "ranges" => vec![V::Float(2.); 360]};
        let lane = dict! {"inner_lateral_m" => -0.5, "outer_lateral_m" => 0.5};
        assert_eq!(m.light_stop_track(&scan, 1.1, &V::None, Some(0.), &lane), Some(0.));
        assert_eq!(m.light_stop_state, Some("approach"));
        assert_eq!(m.race_light_brake.command(1.1, Some(0.)), Some(LIGHT_BRAKE_MOTOR));
    }

    #[test]
    fn a_paused_light_brake_accepts_its_ack_without_reissuing_the_cached_brake() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.race_inputs = Some(Default::default());
        m.route_stage = "light_entry";
        m.light_stop_state = Some("approach");
        m.servo = NEUTRAL;
        m.lane_motor = LIGHT_BRAKE_MOTOR;
        m.race_light_brake.observe(1., Some(0.85), Some(1.), Some(0.), 1., 0.6, BrakeModel::light(1., 0.6), 0.55);
        assert_eq!(m.race_light_brake.command(1., Some(0.)), Some(LIGHT_BRAKE_MOTOR));
        let ack = dict! {"motor" => LIGHT_BRAKE_MOTOR, "servo" => 1500, "seq" => 10, "tick" => 100,
            "armed" => true, "command_acked" => true};
        assert!(m.route_adopted(&ack, 1.1));
        assert_eq!(m._route_center_ack.get("motor").i(), LIGHT_BRAKE_MOTOR);
        m.phase = "quality_wait";
        m.quality_wait_servo = Some(NEUTRAL);
        assert_eq!(m.result(1.2).get("motor").i(), 1500);
        assert_eq!(m.lane_motor, NEUTRAL);
        assert!(m.race_light_brake.is_used());
        assert!(!m.race_light_brake.is_active());
        m.phase = "drive";
        assert_eq!(m.route_motor(), NEUTRAL);
        assert_eq!(m.race_light_brake.command(1.3, Some(0.)), None);
    }

    #[test]
    fn two_stations_override_a_wrong_prior_and_a_lone_beam_does_not_become_the_gantry() {
        let beam = [(1.0, 0.51), (1.02, -0.46)];
        let gate = [(2.02, 0.47), (2.00, -0.48)];
        let posts = [beam[1], gate[1], beam[0], gate[0], (4.3, 0.46), (4.32, -0.48)];
        let paired = station_pair(&posts, Some(1.0)).unwrap();
        assert_eq!(paired.legs, gate);
        assert!((paired.beam_along.unwrap() - 1.01).abs() < 1e-9);
        assert!(station_pair(&beam, Some(2.01)).is_none());
        let single = station_pair(&gate, Some(2.01)).unwrap();
        assert_eq!(single.legs, gate);
        assert!(single.beam_along.is_none());
    }

    fn fixture() -> V {
        parse_json(include_str!("../../web/vehicle-console/tests/fixtures/light_gantry_run108_frames.json")).unwrap()
    }

    #[test]
    fn posts_and_gantries_match_python() {
        let fixture = fixture();
        let m = Maneuver::new(&V::Float(0.), &V::Float(40.), &V::Int(1670), &V::Bool(true));
        let mut found = 0;
        for frame in fixture.idx("frames").l() {
            let python = frame.idx("python");
            let posts = thin_posts(frame.idx("ranges").l());
            let expected = python.idx("posts").l();
            assert_eq!(posts.len(), expected.len(), "seq {}", frame.idx("seq").i());
            for (p, e) in posts.iter().zip(expected) {
                assert_eq!(p.0.to_bits(), e.at(0).f().to_bits());
                assert_eq!(p.1.to_bits(), e.at(1).f().to_bits());
            }
            let scan = dict! {"ranges" => frame.idx("ranges").clone()};
            let gantry = m.light_gantry(&scan, frame.idx("compass_heading_rad").f(), frame.idx("lane_target"));
            let expected = python.idx("gantry");
            assert_eq!(gantry.is_some(), expected.is_some(), "seq {}", frame.idx("seq").i());
            if let Some(g) = gantry {
                found += 1;
                assert_eq!(g.along_m.to_bits(), expected.idx("along_m").f().to_bits());
                assert_eq!(g.basis, expected.idx("basis").s());
                assert!(same(&legs_v(&g.legs), expected.idx("legs")));
            }
        }
        assert_eq!(found, 7);
    }

    #[test]
    fn one_post_goes_to_the_leg_nearest_its_lateral() {
        // as tests/test_route_y2_light_stop.py: both windows reach it, the inner leg takes it
        let legs = [(2.0, 0.45), (2.0, -0.45)];
        assert_eq!(light_leg_matches(&[(1.9, -0.4)], &legs, 4., 1.15), vec![(1, (1.9, -0.4))]);
        let both = light_leg_matches(&[(1.9, -0.4), (1.95, 0.5)], &legs, 4., 1.15);
        assert_eq!(both, vec![(0, (1.95, 0.5)), (1, (1.9, -0.4))]); // equal laterals: leg order, as Python
        assert!(light_leg_matches(&[(2.5, 0.45)], &legs, 4., 1.15).is_empty()); // beyond the gantry's window
    }

    #[test]
    fn light_entry_does_not_renew_the_launch_when_the_roll_budget_calls_for_a_step_down() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.race_inputs = Some(crate::motion_sensors::RaceInputs { yaw_rate: Some(0.), forward_integral: Some(0.) });
        m.light_vision = true;
        m.route_stage = "light_entry";
        m.light_stop_state = Some("divider_approach");
        let scan = |seq: i64, at: f64| dict! {
            "seq" => seq, "at_ms" => (at * 1000.) as i64, "received_at" => at,
            "ranges" => vec![V::Float(6.); 360]
        };
        m.compass.heading = Some(0.);
        m.race_light.ranges = vec![(0.8, 0.8, 4.72), (0.9, 0.9, 4.56)];
        let (_, fb0) = m.light_approach_control(&scan(10, 1.0), Some(4.40), 1.0, &dict!{"motor"=>NEUTRAL});
        assert_eq!(fb0.get("motor").i(), START_LAUNCH_MOTOR);
        assert_eq!(m.race_light.phase, LightRoll::Cruise);

        // Enter the v22 turn envelope (body speed versus lane-axis speed).
        // Supply a measured compass timestamp as a real entry scan does.
        m.compass.heading = Some(1.1);
        m.compass.at_s = Some(1.2);
        m.compass.measured_at_s = Some(1.2);
        m.race_light.entry_motion.observe(&scan(11, 1.1), 1.1, &1.into(), (2.0, -0.8),
            crate::motion_sensors::RaceInputs { yaw_rate: Some(0.), forward_integral: Some(0.) });
        m.race_light.entry_motion.observe(&scan(12, 1.2), 1.2, &1.into(), (1.8, -0.8),
            crate::motion_sensors::RaceInputs { yaw_rate: Some(0.), forward_integral: Some(0.) });
        let (_, fb1) = m.light_approach_control(&scan(12, 1.2), Some(3.98), 1.2, &dict!{"motor"=>NEUTRAL});
        assert_eq!(fb1.get("motor").i(), RACE_CRUISE_MOTOR);
        assert_eq!(m.race_light.phase, LightRoll::Hold);

        // A transverse car still has 2 m/s body speed. The small lane-axis
        // component must not renew a launch just before the continuous brake.
        let (_, fb2) = m.light_approach_control(&scan(13, 1.3), Some(3.88), 1.3, &dict!{"motor"=>NEUTRAL});
        assert_eq!(fb2.get("motor").i(), RACE_CRUISE_MOTOR);
        assert_eq!(m.race_light.phase, LightRoll::Coast);
        assert!(fb2.get("predicted_stop_gap_m").f() > VISIBLE_LIGHT_STOP_GAP_M);
        assert!(fb2.get("body_coast_stop_if_renewed_m").f() <= VISIBLE_LIGHT_STOP_GAP_M);
        // Do not use the smaller axis budget to revoke that body-speed cut.
        let (_, fb2b) = m.light_approach_control(&scan(14, 1.35), Some(3.83), 1.35, &dict!{"motor"=>NEUTRAL});
        assert_eq!(fb2b.get("motor").i(), RACE_CRUISE_MOTOR);

        assert_eq!(m.race_light.phase, LightRoll::Coast);
    }

    #[test]
    fn measured_straight_light_approach_selects_pwm_then_brakes_continuously() {
        // With aligned lidar, a moderate speed still permits launch PWM.
        // A faster car must hold the lower setpoint until the brake engages.
        for (speed, approach_pwm) in [(1.8, START_LAUNCH_MOTOR), (2.6, ROUTE_SLOW_MOTOR)] {
            let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
            m.race_inputs = Some(crate::motion_sensors::RaceInputs { yaw_rate: Some(0.), forward_integral: Some(0.) });
            m.light_vision = true;
            m.route_stage = "light_entry";
            m.light_stop_state = Some("divider_approach");
            m.compass.heading = Some(0.);
            m.race_light.speed_uses_gantry = true;
            m._light_line = dict! {"source" => "legs"};
            let step = speed * 0.1;
            m.race_light.ranges = vec![(1.2, 1.2, 3.15+2.*step), (1.3, 1.3, 3.15+step)];
            let mut motor = NEUTRAL;
            let mut braking_steps = 0;
            for i in 0..=13 {
                let t = (14+i) as f64 * 0.1;
                let gap = 3.15 - i as f64 * step;
                m.compass.at_s = Some(t);
                m.compass.measured_at_s = Some(t);
                let scan = dict! {
                    "seq" => 15+i, "at_ms" => (14+i)*100, "received_at" => t,
                    "ranges" => vec![V::Float(6.); 360]
                };
                let (_, fb) = m.light_approach_control(&scan, Some(gap), t, &dict!{"motor"=>motor});
                motor = fb.get("motor").i();
                if motor == LIGHT_BRAKE_MOTOR {
                    assert!(i > 0);
                    braking_steps += 1;
                    if braking_steps == 2 { break; }
                } else {
                    assert_eq!(braking_steps, 0, "brake was interrupted at scan {i}");
                    assert_eq!(motor, approach_pwm, "approach at {speed} m/s, scan {i}");
                }
            }
            assert_eq!(braking_steps, 2, "missing continuous brake at {speed} m/s");
        }
    }
}
