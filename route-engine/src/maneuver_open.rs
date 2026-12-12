//! Start lane and the open-course stages (first loop, transfer, second
//! loop, light-lane entry) of ManeuverSequence.

use crate::compact_target::{candidates, CandidateArgs};
use crate::dict;
use crate::helpers::*;
use crate::maneuver::*;
use crate::py::*;

/// An axis-parallel board for _open_lane_target (native wall or raw line).
#[derive(Clone, Debug)]
struct Board {
    lateral: f64,
    along: (f64, f64),
    source: &'static str,
}

fn round3_list(values: &[f64]) -> V {
    V::from(values.iter().map(|v| round_n(*v, 3)).collect::<Vec<f64>>())
}

/// First identify the inner start-lane board through its measured separation
/// from the outer wall. A lone outer-wall fragment is not a channel divider.
fn channel_has_lane_width_partner(divider: &Line, lines: &[Line], width: f64) -> bool {
    lines.iter().any(|outer| {
        outer.along_m.1 > FRONT_BODY_EXTENT_M
            && (outer.lateral_m - divider.lateral_m - width).abs() <= 2. * OPEN_BOARD_END_LATERAL_M
    })
}

impl Maneuver {
    /// _decide_entry(scan).
    pub fn decide_entry(&mut self, scan: &V) {
        if !scan.is_dict() {
            return;
        }
        if scan.get("left_turn_goal").is_some() && !self.race_program {
            self.entry_kind = Some("junction");
            return;
        }
        let (ok, evidence) = self.lane_start_geometry(scan);
        self.start_lane_feedback = evidence.clone();
        if ok {
            self.entry_kind = Some("lane");
            self.route_stage = "start_lane";
            self._start_lane_width = evidence.idx("width_m").clone();
            self.target_tracker.widen_acquisition(first_acquire_bearing_rad());
            self.target_tracker.extend_acquisition_range(FIRST_APPROACH_MAX_RANGE_M);
        }
    }

    /// _forward_lanes(values, validated).
    pub fn forward_lanes(values: &[V], validated: bool) -> Vec<V> {
        let mut forward: Vec<V> = values
            .iter()
            .filter(|c| (validated || valid_candidate_default(c)) && c.idx("heading_left_rad").f().abs() < PI / 2.)
            .cloned()
            .collect();
        if forward.len() > 1 {
            let base = forward[0].clone();
            if forward[1..].iter().all(|c| {
                wrap(c.idx("heading_left_rad").f() - base.idx("heading_left_rad").f()).abs() <= pair_merge_heading_rad()
                    && (c.idx("center_offset_left_m").f() - base.idx("center_offset_left_m").f()).abs() <= PAIR_MERGE_OFFSET_M
                    && (c.idx("width_m").f() - base.idx("width_m").f()).abs() <= 0.15
            }) {
                let i = argmax_first(&forward, |c| (c.idx("left_wall_points").i() + c.idx("right_wall_points").i()) as f64).unwrap();
                forward = vec![forward[i].clone()];
            }
        }
        forward
    }

    /// start_lane_quality_geometry(scan).
    pub fn start_lane_quality_geometry(&self, scan: &V) -> bool {
        if !self.continue_route
            || self.entry_kind != Some("lane")
            || self.route_stage != "start_lane"
            || !(self.phase == "drive" || (self.phase == "quality_wait" && self.neutral_pause_kind == Some("start_lane")))
            || self.drive_since.is_none()
            || !scan.is_dict()
        {
            return false;
        }
        let values = scan.get("corridor_candidates");
        let Some(list) = values.ol() else { return false };
        if list.len() > 24 || list.iter().any(|c| !valid_candidate_default(c)) {
            return false;
        }
        Self::forward_lanes(list, false).len() == 1 || self.compass.measurable(scan)
    }

    /// _lane_start_geometry(scan): (ok, evidence).
    fn lane_start_geometry(&self, scan: &V) -> (bool, V) {
        let measured = self.measured_start_geometry(scan);
        if measured.0
            || !self.race_program
            || !self.continue_route
            || self.start_axis.hint.is_none()
            || !py_eq(self.start_axis.hint.get("source_seq"), scan.get("seq"))
            || !py_eq(self.start_axis.hint.get("source_at_ms"), scan.get("at_ms"))
        {
            return measured;
        }
        let mut hint = self.start_axis.hint.clone();
        hint.set("lane_fit_diagnostic", measured.1.get("reason").clone());
        (true, hint)
    }

    fn measured_start_geometry(&self, scan: &V) -> (bool, V) {
        let values = if scan.is_dict() { scan.get("corridor_candidates").clone() } else { V::None };
        let ranges = if scan.is_dict() { scan.get("ranges").clone() } else { V::None };
        if !values.is_list() || values.len() > 24 || !ranges.is_list() || ranges.len() != 360 {
            return (false, dict! {"reason" => "start_lane_invalid_scan"});
        }
        if scan.get("left_turn_goal").is_some() {
            return (false, dict! {"reason" => "start_lane_native_left_opening_present"});
        }
        let mut forward = Self::forward_lanes(values.l(), false);
        if self.race_program && forward.is_empty() && let Some(lane) = crate::race_start_lane::wide_start_lane(ranges.l()) {
            forward.push(lane);
        }
        if forward.len() != 1 {
            return (false, dict! {"reason" => "start_lane_unique_lane_missing", "forward_lanes" => forward.len()});
        }
        let lane = &forward[0];
        let list = ranges.l();
        let mut front: Option<V> = None;
        for i in -10..11i64 {
            let r = &list[imod(i, 360) as usize];
            if r.is_num() && front.as_ref().is_none_or(|f| r.f() < f.f()) {
                front = Some(r.clone());
            }
        }
        let evidence = dict! {
            "source_seq" => scan.get("seq").clone(), "source_at_ms" => scan.get("at_ms").clone(),
            "heading_left_rad" => lane.idx("heading_left_rad").clone(),
            "center_offset_left_m" => lane.idx("center_offset_left_m").clone(), "width_m" => lane.idx("width_m").clone(),
            "body_gap_m" => Self::corridor_body_gap(lane), "front_m" => front.clone(),
            "compass_heading_rad" => self.compass.current(scan),
        };
        let with = |reason: Option<&str>| -> V {
            let mut e = evidence.clone();
            e.set("reason", V::from(reason));
            e
        };
        let max_heading = if self.race_program { radians(30.) } else { lane_start_max_heading_rad() };
        if lane.idx("heading_left_rad").f().abs() > max_heading {
            return (false, with(Some("start_lane_heading_too_large")));
        }
        let width = lane.idx("width_m").f();
        if !self.race_program && !(LANE_START_WIDTH_M.0 <= width && width <= LANE_START_WIDTH_M.1) {
            return (false, with(Some("start_lane_width_out_of_range")));
        }
        if evidence.idx("body_gap_m").f() < MANEUVER_BODY_CLEARANCE_M {
            return (false, with(Some("start_lane_body_gap")));
        }
        if !self.race_program && front.as_ref().is_none_or(|f| f.f() < LANE_START_MIN_FRONT_M) {
            return (false, with(Some("start_lane_front_blocked")));
        }
        if evidence.idx("compass_heading_rad").is_none() {
            return (false, with(Some("start_lane_compass_unavailable")));
        }
        (true, with(None))
    }

    /// _start_lane_presteer(...).
    fn start_lane_presteer(&mut self, scan: &V, lidar_age_s: &V, now: f64, control: &V, safe: &V, presteer_wait: &V) -> V {
        self.presteer_waiting = false;
        if !(control.is_dict() && control.get("armed").is_true()) {
            self.last_now = now;
            let (ok, evidence) = self.lane_start_geometry(scan);
            self.start_lane_feedback = evidence.clone();
            self.start_ready = ok;
            self.steering_target = NEUTRAL;
            self.reason = if ok { "start_lane_neutral_preview".into() } else { evidence.idx("reason").s().to_string() };
            return self.result(now);
        }
        if now - self.started_at + 1e-9 >= self.max_presteer_s {
            self.lock("left_turn_presteer_timeout");
            return self.result(now);
        }
        let tick = control.get("tick");
        let new_feedback = tick.is_int() && self.last_control_tick.is_none_or(|last| tick.i() > last);
        let advancing = self.orbit_inputs(scan, lidar_age_s, now, control, safe, &V::Bool(false));
        if self.phase == "locked" {
            let at = self.last_now;
            return self.result(at);
        }
        if advancing {
            let (ok, evidence) = self.lane_start_geometry(scan);
            self.start_lane_feedback = evidence;
            self._lane_start_ok = ok;
        }
        let ok = self._lane_start_ok;
        self.steering_target = NEUTRAL;
        if presteer_wait.truthy() || !ok {
            self._lane_start_settle_since = None;
            self._lane_start_ticks = 0;
            self.presteer_waiting = presteer_wait.truthy();
            self.start_ready = false;
            self.reason = if presteer_wait.truthy() {
                "start_lane_presteer_quality_hold".into()
            } else {
                let r = self.start_lane_feedback.get("reason");
                if r.truthy() { r.s().to_string() } else { "start_lane_geometry_missing".into() }
            };
            return self.result(now);
        }
        self.start_ready = true;
        let acked = if control.has("command_acked") { control.get("command_acked").is_true() } else { true };
        let adopted = self.servo == NEUTRAL && eq_i(control.idx("servo"), NEUTRAL) && eq_i(control.idx("motor"), NEUTRAL) && acked;
        if !adopted {
            self._lane_start_settle_since = None;
            self._lane_start_ticks = 0;
            self.reason = "start_lane_waiting_neutral_adoption".into();
            return self.result(now);
        }
        if new_feedback {
            if self._lane_start_settle_since.is_none() {
                self._lane_start_settle_since = Some(now);
            }
            self._lane_start_ticks += 1;
        }
        self.reason = "start_lane_neutral_allowance".into();
        if new_feedback && self._lane_start_ticks >= 3 && now - self._lane_start_settle_since.unwrap() + 1e-9 >= LANE_START_SETTLE_S {
            self.phase = "drive";
            self.drive_since = Some(now);
            self.presteer_ended_at = Some(now);
            if self.race_program { self._start_motor = START_LAUNCH_MOTOR; }
            self.reason = "start_lane_drive".into();
            let evidence = self.start_lane_feedback.clone();
            self.route_event("start_lane", scan, control, evidence);
        }
        self.result(now)
    }

    /// _start_lane_handover_ready(scan, control).
    pub fn start_lane_handover_ready(&self, scan: &V, control: &V) -> bool {
        let target = &self.compact_target;
        let geometry = if self.first_handover_measured(scan) {
            Some((target.idx("range_m").f(), target.idx("bearing_left_rad").f()))
        } else if self.use_field_guidance() {
            self.field_map
                .planning_center(scan, 0)
                .map(|(x, y)| (x.hypot(y), y.atan2(x)))
        } else {
            None
        };
        scan.is_dict()
            && !py_eq(scan.get("seq"), &V::from(self.last_seq))
            && self.first_approach.is_some()
            && geometry.is_some_and(|(range, bearing)| {
                range <= OPEN_HANDOVER_MAX_RANGE_M && bearing >= first_handover_bearing_rad()
            })
            && control.is_dict()
            && control.get("command_acked").is_true()
            && motor_in(control.get("motor"), &DRIVE_MOTORS)
            && eq_i(control.get("servo"), self.servo)
            && self.servo > NEUTRAL
    }

    pub(super) fn first_handover_measured(&self, scan: &V) -> bool {
        self.usable_target(&self.compact_target, scan)
            && (py_eq(self.compact_target.get("track_id"), self.first_approach.get("track_id"))
                || (self.use_field_guidance()
                    && self.first_approach.get("basis").os() == Some("surveyed_first_cone_approach")
                    && self.field_map.matches_observation(scan, &self.compact_target, 0)))
    }

    /// _start_side_wall(scan, heading).
    fn start_side_wall(&mut self, scan: &V, heading: Option<f64>) -> V {
        let width = self._start_lane_width.clone();
        if !width.is_num() {
            return V::None;
        }
        let width = width.f();
        let floats = Self::ranges_floats(scan);
        let mut fits: Vec<V> = ["right", "left"].iter().map(|side| side_wall_fit(&floats, side)).filter(|f| f.is_some()).collect();
        if let Some(h) = heading {
            fits.retain(|f| (f.idx("slope").f().atan() - h).abs() <= lane_side_wall_heading_rad());
        }
        if fits.is_empty() {
            return V::None;
        }
        let fit = fits[argmax_first(&fits, |f| f.idx("points").i() as f64).unwrap()].clone();
        let intercept = fit.idx("intercept_m").f();
        let centre = if fit.idx("side").s() == "right" { intercept - width / 2. } else { intercept + width / 2. };
        let mut wall = dict! {"source_seq" => scan.idx("seq").clone()};
        wall.update(&fit);
        wall.set("lane_width_m", width);
        self.start_side_wall = wall;
        let slope = fit.idx("slope").f();
        dict! {
            "offset_right_m" => centre, "heading_right_deg" => degrees(slope.atan()),
            "slope" => slope, "width_m" => width, "side_wall" => fit.idx("side").clone(),
        }
    }

    /// first_loop_output_active() (round 107).
    pub fn first_loop_output_active(&self) -> bool {
        self.continue_route && self.entry_kind == Some("lane") && self.route_stage == "first_target" && self.phase == "drive"
            && !self.wall_turn.active
    }

    /// lane_wall_output_active().
    pub fn lane_wall_output_active(&self) -> bool {
        self.continue_route
            && self.route_stage == "start_lane"
            && ((self.phase == "drive" && (self.reason == "start_lane_lane_walls" || self.reason == "start_lane_side_wall"))
                || (self.phase == "coast" && self.start_lane_coast_steering.is_some()))
    }

    /// _start_lane_update(...).
    pub fn start_lane_update(&mut self, scan: &V, lidar_age_s: &V, now: f64, control: &V, safe: &V, presteer_wait: &V) -> V {
        if self.phase == "presteer" {
            return self.start_lane_presteer(scan, lidar_age_s, now, control, safe, presteer_wait);
        }
        let advancing = self.orbit_inputs(scan, lidar_age_s, now, control, safe, presteer_wait);
        if self.phase == "locked" {
            let at = self.last_now;
            return self.result(at);
        }
        if self.phase == "drive" && now - self.drive_since.unwrap() + 1e-9 >= self.max_drive_s {
            self.begin_coast("maneuver_cumulative_drive_timeout", now);
        }
        if self.phase == "coast" {
            if self.coast_since.is_some_and(|s| now - s + 1e-9 >= COAST_MAX_S) {
                self.lock("coast_standstill_unconfirmed");
            } else {
                if advancing {
                    let walls = corridor_walls(scan);
                    let mut target = if walls.is_none() {
                        NEUTRAL
                    } else {
                        self._lane_start_steering.update(&walls, scan.idx("seq"), now, true, scan.idx("at_ms"))
                    };
                    if target < NEUTRAL && (self._route_center_ack.is_none() || self.servo > NEUTRAL) {
                        target = NEUTRAL;
                    }
                    self.steering_target = target;
                    self.start_lane_coast_steering = dict! {
                        "source_seq" => scan.idx("seq").clone(), "walls" => walls,
                        "target_pwm" => target, "reason" => self.reason.as_str(),
                    };
                }
                self.slew(now);
            }
            return self.result(now);
        }
        if self.phase != "drive" {
            return self.result(now);
        }
        if !advancing {
            self.slew(now);
            return self.result(now);
        }
        if !self.route_adopted(control, now) {
            return self.result(now);
        }
        let heading = self.compass.current(scan);
        let fixed = crate::race_field_map::national_cones().is_some() && self.use_field_guidance()
            && self.field_map.cone_heading(scan).is_some();
        let approach = if fixed { self.field_first_approach(scan) } else {
            let live = self.open_first_approach(scan);
            if live.is_none() && self.use_field_guidance() { self.field_first_approach(scan) } else { live }
        };
        let held = self.target_tracker.held.clone();
        let mut walls = V::None;
        let (natural, source): (i64, &str);
        if approach.is_some() {
            if self.race_inputs.is_some() && self.first_approach.is_none()
                && approach.idx("bearing_left_rad").f() >= crate::race_first_cone::LATE_SIGHT_BEARING_RAD {
                self.wall_turn.late_sight = true;
            }
            self.first_approach = approach.clone();
            self._lane_start_slow = true;
            natural = approach.idx("target_pwm").i();
            source = if approach.get("support_source").os() == Some("surveyed_cone_and_localized_pose") {
                "first_map_approach"
            } else {"first_support_approach"};
        } else if self.first_approach.is_some() && held.is_dict() && py_eq(held.get("track_id"), self.first_approach.idx("track_id")) {
            natural = self.servo;
            source = "first_support_missing_frame_hold";
        } else {
            walls = corridor_walls(scan);
            if walls.is_some() {
                self._lane_start_steering.servo = clampi(self.servo, NEUTRAL - LANE_START_HOLD_PWM, NEUTRAL + LANE_START_HOLD_PWM);
                natural = self._lane_start_steering.update(&walls, scan.idx("seq"), now, true, scan.idx("at_ms"));
                source = "lane_walls";
            } else {
                walls = self.start_side_wall(scan, heading);
                if walls.is_some() {
                    self._lane_start_steering.servo = clampi(self.servo, NEUTRAL - LANE_START_HOLD_PWM, NEUTRAL + LANE_START_HOLD_PWM);
                    natural = self._lane_start_steering.update(&walls, scan.idx("seq"), now, true, scan.idx("at_ms"));
                    source = "side_wall";
                } else if let Some(h) = heading {
                    natural = NEUTRAL + clampi(round(LEFT_TRIAL_GAIN * (-h)), -LANE_START_HOLD_PWM, LANE_START_HOLD_PWM);
                    source = "compass_heading_hold";
                } else {
                    natural = NEUTRAL;
                    source = "no_geometry_center";
                }
            }
        }
        let mut target = natural;
        if target < NEUTRAL && (self._route_center_ack.is_none() || self.servo > NEUTRAL) {
            target = NEUTRAL;
        }
        let cone =
            if approach.is_some() && approach.get("support_source").os() != Some("surveyed_cone_and_localized_pose") {
                self.compact_target.clone()
            } else {
                V::None
            };
        let wall_turn = self.wall_turn_command(scan, now, 1, &cone);
        if let Some(pwm) = wall_turn {
            target = if self.wall_turn.active { target.max(pwm) } else { pwm };
        }
        let source = if wall_turn.is_some() { "first_wall_turn" } else { source };
        let ahead = self.lane_front_range(scan);
        let track = self.lane_front_track(scan, ahead);
        let speed = self.track_speed(scan, track);
        let (cw_track, cw_speed) = self.crosswalk_odometry(scan, track, speed);
        self.crosswalk_observe(scan, cw_track);
        self.crosswalk_coast_observe(scan, now, cw_track, cw_speed);
        if let Some(input) = self.race_inputs {
            let rear = matches!(self.crosswalk_state, Some("search" | "approach"))
                && self._crosswalk_rear == Some(true);
            let history = if rear { &self._crosswalk_rear_history } else { &self._track_history };
            let axis = cw_speed.zip(history.first()).zip(history.last()).map(|((speed_mps, first), last)|
                crate::race_surface_speed::AxisSpeed {
                    speed_mps, window_start_at: first.1, window_end_at: last.1, axis_heading_rad: 0.,
                });
            let current = self.race_surface_speed.observe(scan.idx("seq").i(), now, axis, heading,
                input.forward_integral, input.yaw_rate);
            self.race_surface.observe(scan.idx("seq").i(), now, control.get("motor").i(),
                current, input.forward_integral, input.yaw_rate, self._coast_fit);
            if self.crosswalk_state == Some("waiting")
                && self._crosswalk_stop_at.is_some_and(|at| now - at >= crate::race_surface::REST_SETTLE_S)
            {
                self.race_surface.observe_rest(now, input.forward_integral);
            }
        }
        let speed = if self.race_program {
            speed
                .or(cw_speed)
                .or_else(|| self.race_inputs.and_then(|i| self.race_surface_speed.speed(now, i.forward_integral)))
        } else {
            speed
        };
        let mut stop_at = None;
        let mut allowed = None;
        let mut v_crosswalk = None;
        let mut crosswalk_imu_rise = None;
        let mut first_drive = V::None;
        if approach.is_none() && source != "first_support_missing_frame_hold" {
            let reaction = self.reaction_s(now);
            let power_accel = if self._power_cmd_motor == Some(TRIAL_MOTOR) || self._power_cmd_motor == Some(FIRST_APPROACH_MOTOR) {
                LANE_POWER_ACCEL_MPS2
            } else if self._power_cmd_motor == Some(STRAIGHT_MOTOR) {
                STRAIGHT_ACCEL_MAX_MPS2
            } else if self._power_cmd_motor.is_some_and(|motor| self.is_lane_launch_motor(motor)) {
                START_LAUNCH_ACCEL_MPS2
            } else {
                0.
            };
            let power_accel = if self.race_inputs.is_some() && self.crosswalk_state == Some("done") {
                power_accel.max(self.race_surface.applied_hold_accel(
                    self._power_cmd_motor.unwrap_or(NEUTRAL),
                    self.race_inputs.and_then(|i| self.race_surface_speed.speed(now, i.forward_integral)), now))
            } else { power_accel };
            let rise = power_accel * (reaction - LANE_REACTION_BASE_S);
            let rise = match self._launch_cmd_at {
                Some(at) => pmax(rise, START_LAUNCH_ACCEL_MPS2 * pmax(0., pmin(ESC_LAG_S, ESC_LAG_S - (now - at)))),
                None => rise,
            };
            let held = self._start_speed_last;
            let base = if let Some(s) = speed {
                s
            } else if let Some((at, value)) = held.filter(|(at, _)| {
                self._power_cmd_motor.is_some_and(|motor| self.is_lane_launch_motor(motor))
                    && 0. <= now - at && now - at <= LANE_SPEED_HOLD_S
            }) {
                let _ = at;
                value + LANE_SPEED_HOLD_MARGIN_MPS
            } else {
                LANE_SPEED_UNKNOWN_MPS
            };
            let v = base + rise;
            stop_at = Some(FRONT_BODY_EXTENT_M + FIRST_APPROACH_BOARD_GAP_M + v * v / (2. * LANE_START_STOP_DECEL_MPS2) + v * reaction);
            allowed = Self::start_allowed_speed(ahead);
            if let Some(s) = speed {
                self._start_speed_measured = true;
                self._start_speed_last = Some((now, s));
            }
            let settling = self._launch_cmd_at.is_some_and(|at| now - at < ESC_LAG_S + START_LAUNCH_SETTLE_S);
            self._start_motor = if self.crosswalk_state == Some("done") {
                self.straight_motor(speed, now, allowed, true) // round y23
            } else {
                Self::start_governor(speed, rise, allowed, self._start_speed_measured, settling)
            };
            if matches!(self.crosswalk_state, Some("search" | "approach")) {
                let last = self._crosswalk_speed_last;
                let vc = if let Some(s) = cw_speed {
                    self._crosswalk_speed_last = Some((now, s));
                    s + rise
                } else if let Some((_, value)) = last.filter(|(at, _)| 0. <= now - at && now - at <= CROSSWALK_SPEED_HOLD_S) {
                    value + LANE_SPEED_HOLD_MARGIN_MPS + rise // round y7: the last measured speed
                } else {
                    LANE_SPEED_UNKNOWN_MPS + rise
                };
                // y59: a one-degree pitch change left +0.157 m/s² at rest,
                // so a start-long integral cut early and also vetoed the top-up.
                // A fresh rear-radar anchor already corrects the slope's lag;
                // add only the propulsion still pending after this current speed.
                let vc = match self.race_inputs.and_then(|i| {
                    self.race_surface_speed.speed(now, i.forward_integral)
                        .or_else(|| self.race_crosswalk_stop.imu_speed(i.forward_integral))
                }) {
                    Some(current) => {
                        let response = crate::race_crosswalk_stop::IMU_POWER_RESPONSE_S;
                        let tail = |command_at: Option<f64>| command_at.map_or(0., |at| (response - (now - at)).clamp(0., response));
                        let imu_rise = pmax(power_accel * tail(self._power_cmd_at), START_LAUNCH_ACCEL_MPS2 * tail(self._launch_cmd_at));
                        crosswalk_imu_rise = Some(imu_rise);
                        current + imu_rise
                    }
                    None => vc,
                };
                v_crosswalk = Some(vc);
                if self._start_motor != NEUTRAL
                    && (self.crosswalk_state == Some("approach") || !self._crosswalk_search_passed)
                {
                    // Low-speed top-up after the initial start-zone launch.
                    self._start_motor =
                        if vc < CROSSWALK_CRUISE_MPS - CROSSWALK_CRUISE_BAND_MPS { TRIAL_MOTOR } else { ROUTE_SLOW_MOTOR };
                    if self.race_inputs.is_some() && self.race_crosswalk_stop.planned.is_some()
                        && self.crosswalk_state == Some("approach")
                    {
                        self._start_motor = START_LAUNCH_MOTOR;
                    }
                }
            }
        } else if self.crosswalk_state == Some("done") && !approach.is_none() {
            // Round y23: towards the first support under the board's cap and the speed
            // that coasts down to STRAIGHT_TURN_MPS by the handover range.
            let turn = sqrt(
                sq(STRAIGHT_TURN_MPS)
                    + 2. * LANE_START_STOP_DECEL_MPS2 * pmax(0., approach.idx("range_m").f() - OPEN_HANDOVER_MAX_RANGE_M),
            );
            allowed = Some(turn); // round y24: not the board's cap
            self._start_motor = self.straight_motor(speed, now, allowed, true);
        } else {
            self._start_motor =
                if speed.is_some_and(|s| s < LANE_SPEED_RESTART_MPS) { TRIAL_MOTOR } else { ROUTE_SLOW_MOTOR };
        }
        let waiting_at_stripes = self.crosswalk_state == Some("waiting")
            && self.crosswalk_evidence.get("stop").get("basis").os() != Some("stopped_in_the_first_turn_fallback");
        let mut crosswalk = self.crosswalk_control(scan, now, control, cw_track, cw_speed, v_crosswalk);
        if crosswalk.is_dict() && let Some(rise) = crosswalk_imu_rise {
            crosswalk.set("imu_pending_rise_mps", rise);
            crosswalk.set("speed_basis", "recent_radar_anchor_with_short_imu_change");
        }
        if self.crosswalk_state == Some("done") && let Some(input) = self.race_inputs {
            let at_tangent = approach.get("before_tangent_point_m").of().filter(|v| *v>0.)
                .and_then(|_|self.tangent_body_speed(scan));
            let recent_body = at_tangent.or_else(||self.race_surface_speed.speed(now, input.forward_integral));
            let body_speed = recent_body
                .or_else(|| self.race_crosswalk.imu_speed(input.forward_integral)).or(speed);
            let hold_accel = self.race_surface.predicted_drive_accel(crate::race_crosswalk::APPROACH_CRUISE_MOTOR, body_speed, now)
                .unwrap_or(LANE_POWER_ACCEL_MPS2)
                .max(self.race_surface.predicted_hold_accel(crate::race_crosswalk::APPROACH_CRUISE_MOTOR, body_speed, now).unwrap_or(0.));
            let exit = &mut self.race_crosswalk;
            let decel = self._lane_coast_decel.unwrap_or(LANE_STOP_DECEL_MPS2);
            if waiting_at_stripes { exit.release_crosswalk(now, input.forward_integral); }
            if exit.crosswalk_released() || self.first_approach.is_some() {
                let planned = approach.get("before_tangent_point_m").of();
                let before = planned.or_else(|| ahead.map(|d| (d - FRONT_BODY_EXTENT_M - FIRST_APPROACH_BOARD_GAP_M - LANE_START_SEARCH_M).max(0.)));
                let rolling_tangent = planned.is_some() && self._launch_cmd_at.is_none_or(|at| now - at >= CROSSWALK_AIM_LAG_S);
                (self._start_motor, first_drive) = exit.first_approach_drive(speed, recent_body, before, rolling_tangent, decel, now, input.forward_integral, hold_accel, self.wall_turn.first_entry_mps());
                if at_tangent.is_some(){first_drive.set("speed_source","current_cone_motion_and_measured_boards");}
                first_drive.set("hold_accel_mps2", hold_accel);
                first_drive.set("distance_source", if planned.is_some() { "first_tangent" } else { "board_search_room" });
                allowed = None;
                if planned.is_none() {
                    stop_at = first_drive.get("board_stop_range_m").of().or(stop_at);
                }
            }
        }
        // Round 103: the board-ahead cut is per scan (was a terminal coast).
        let cut = matches!((stop_at, ahead), (Some(stop), Some(a)) if a <= stop);
        if cut {
            self._start_motor = NEUTRAL;
            if self.race_inputs.is_some() && first_drive.is_some() {
                first_drive.set("phase", self.race_crosswalk.board_cut());
            }
            let evidence = dict! {
                "source_seq" => scan.idx("seq").clone(), "front_range_m" => ahead, "front_stop_range_m" => stop_at,
                "speed_mps" => speed, "basis" => "stopping_range_reaches_board_without_first_support",
            };
            self.route_event("start_lane_board_ahead_cut", scan, control, evidence);
        }
        if self.wall_turn.stop_pushing() { self._start_motor = NEUTRAL; }
        if crosswalk.is_dict() && first_drive.is_some() { crosswalk.set("motor", self._start_motor); }
        self.start_lane_feedback = dict! {
            "source_seq" => scan.idx("seq").clone(), "steering_source" => source,
            "nominal_target_pwm" => natural, "walls" => walls, "compass_heading_rad" => heading,
            "first_approach" => approach.clone(), "front_range_m" => ahead, "speed_mps" => speed,
            "front_stop_range_m" => stop_at, "allowed_speed_mps" => allowed, "slow" => self._lane_start_slow,
            "motor" => self._start_motor, "board_ahead_cut" => cut, "crosswalk" => crosswalk,
            "swept_path_certified" => false,
        };
        if first_drive.is_some() {
            self.start_lane_feedback.set("first_approach_drive", first_drive);
        }
        if self.crosswalk_state == Some("waiting") && (target - self.servo).abs() < LIGHT_WAIT_STEER_DEADBAND_PWM {
            target = self.servo; // standing: the steering pre-aimed, no small steps
        }
        self.steering_target = target;
        self.natural_steering_target = Some(natural);
        self.reason = match self.crosswalk_state {
            Some("waiting") => "crosswalk_stop_waiting".into(),
            Some("fallback") => "crosswalk_fallback_stop".into(),
            _ => format!("start_lane_{source}"),
        };
        self.slew(now);
        if self.servo > NEUTRAL {
            self._route_center_ack = V::None;
        }
        self.result(now)
    }

    // ------------------------------------------------------------ open-course loops

    /// _open_loop_geometry(scan, target, identity, side, axis, pose).
    pub fn open_loop_geometry(&mut self, scan: &V, target: &V, identity: &V, side: i64, axis: f64, pose: Option<(f64, f64, f64, f64)>) -> V {
        let Some(heading) = self.compass.current(scan).or_else(||self.field_map.cone_heading(scan)) else { return V::None };
        let measured = self.full_target_points(target, scan, identity).is_some();
        let cone = usize::from(side < 0);
        let mut map_aim = if self.use_field_guidance() {
            self.field_map
                .cone_heading(scan)
                .and_then(|_| self.field_map.planner.aim(scan.idx("seq").i(), cone))
        } else {
            None
        };
        if !measured || (crate::race_field_map::national_cones().is_some() && map_aim.is_some()) {
            if measured && self.field_map.matches_observation(scan, target, cone) && side > 0
                && let Some(input) = self.race_inputs {
                let (center, _) = support_center(&Self::ranges_floats(scan), &bins_of(target.idx("support_bins")), target.get("diameter_m"));
                self.race_crosswalk.cone_motion.observe(scan,self.last_now,identity,center,input);
            }
            let Some(aim) = map_aim else { return V::None };
            let Some(center) = self.field_map.planning_center(scan, cone) else {
                return V::None;
            };
            return dict! {"source_seq"=>scan.get("seq").clone(),"track_id"=>identity.clone(),
            "basis"=>"surveyed_trajectory_speed_preview","support_source"=>"surveyed_cone_and_localized_pose",
            "cone_position_source"=>self.field_map.cone_guidance_source(cone),
            "support_center_left_m"=>V::from(center),"support_radius_m"=>self.slot_mut(side).radius.unwrap_or(0.10),
            "axis_rad"=>axis,"compass_heading_rad"=>heading,"progress_rad"=>side as f64*(heading-axis),
            "carrot_left_m"=>V::from(aim.point),"pursuit_mode"=>if aim.before>0. {"approach_line"} else {"circle"},
            "before_tangent_point_m"=>aim.before,"lookahead_m"=>aim.lookahead,"pursuit_curvature_per_m"=>aim.curvature,
            "target_pwm"=>aim.pwm,"current_pose_pwm"=>aim.pwm,"map_target_pwm"=>aim.pwm};
        }
        let floats = Self::ranges_floats(scan);
        let bins = bins_of(target.idx("support_bins"));
        let (center, radius0) = support_center(&floats, &bins, target.get("diameter_m"));
        if side > 0 && let Some(input)=self.race_inputs {
            self.race_crosswalk.cone_motion.observe(scan,self.last_now,identity,center,input);
        }
        if self.use_field_guidance() {
            self.field_map.observe_cone(scan, cone, center);
            map_aim = self.field_map.planner.aim(scan.idx("seq").i(), cone);
        }
        let cluttered_guidance = self.field_map.stable_echo_bins_for(scan).is_some()
            && self.field_map.planning_center(scan, cone).is_some();
        let rate = self.compass.rate;
        let race = self.race_inputs.is_some();
        let late_sight = self.wall_turn.late_sight;
        // y46: the 1570 approach reached cone one at 2.04 m/s, turned in late and ran wide.
        // y52: at 1.7-1.8 m/s cone two's 1.1 m pursuit swung right, left, then right and the
        // turn began abeam of the cone. Race loops look ahead in proportion to the speed
        // (cone one: its entry; cone two: the rear-wall speed), held for the loop.
        let measured_speed = if !race {
            None
        } else if side > 0 {
            self.start_lane_feedback.get("first_approach_drive").get("speed_now_mps").of()
        } else {
            self.open_feedback.get("speed_mps").of()
        };
        let loop_speed = {
            let slot = self.slot_mut(side);
            if measured_speed.is_some() {
                slot.speed = measured_speed;
            }
            slot.speed
        };
        let lookahead = OPEN_LOOKAHEAD_M * loop_speed.map_or(1., |v| pmax(1., v / OPEN_PREDICT_SPEED_MPS));
        if side < 0
            && py_eq(target.get("source_seq"), scan.get("seq"))
            && let Some(input) = self.race_inputs {
            self.race_light.observe_second(scan, self.last_now, heading, target, &self.compact_target, input);
        }
        let sidef = side as f64;
        let (e1, e2) = axis_frame(axis, heading, sidef);
        let planning_ranges = if race {
            self.slot_mut(side).planning_returns.update(&floats, (identity.i(), scan.idx("seq").i(),
                scan.idx("received_at").f()), center, heading, &bins)
        } else { floats.to_vec() };
        let points = scan_points(&planning_ranges, hypot(center.0, center.1) + OPEN_PROBE_REACH_M);
        let directions = open_probe_directions_rad();
        let slot = self.slot_mut(side);
        let radius = pmax(radius0, slot.radius.unwrap_or(0.));
        slot.radius = Some(radius);
        let skip = radius + OPEN_SUPPORT_SKIP_M;
        let mut changed = false;
        for &theta in &directions {
            let known = slot.free_get(theta);
            if known.is_some() && rate.abs() > OPEN_PROBE_MAX_RATE_RAD_S {
                continue;
            }
            let (c, s) = (theta.pcos(), theta.psin());
            let mut free = probe_free(&points, center, (c * e1.0 + s * e2.0, c * e1.1 + s * e2.1), skip);
            if free != INF {
                free = floor(free / OPEN_PROBE_QUANTUM_M) as f64 * OPEN_PROBE_QUANTUM_M;
            }
            if known.is_none_or(|k| free < k) {
                slot.free_set(theta, free);
                changed = true;
            }
        }
        let key = (identity.clone(), round_n(radius, 2));
        let approach = (-(center.0 * e1.0 + center.1 * e1.1), -(center.0 * e2.0 + center.1 * e2.1));
        let mut plan_update = V::None;
        let mut sorted_free = slot.free.clone();
        sorted_free.sort_by(|a, b| OrdF(a.0).cmp(&OrdF(b.0)).then(OrdF(a.1).cmp(&OrdF(b.1))));
        let plan_inputs = V::list(vec![
            V::list(vec![key.0.clone(), V::Float(key.1)]),
            V::list(sorted_free.iter().map(|(t, v)| V::from(vec![*t, *v])).collect()),
            V::Float(round_n(approach.0, 2)),
            V::Float(round_n(approach.1, 2)),
        ]);
        let same_inputs = slot.plan.is_some() && slot.plan_inputs.as_ref().is_some_and(|p| py_eq(p, &plan_inputs));
        let key_differs = match &slot.key {
            None => true,
            Some((i, r)) => !(py_eq(i, &key.0) && *r == key.1),
        };
        if same_inputs {
            let _ = changed;
        } else if changed || slot.plan.is_none() || key_differs || slot.approaching.unwrap_or(true) {
            let free_list: Vec<(f64, f64)> = directions.iter().map(|&t| (t, slot.free_get(t).unwrap_or(INF))).collect();
            let radii = if side < 0 {
                OPEN_RIGHT_RADIUS_M
            } else if race {
                FIRST_LOOP_RACE_RADIUS_M
            } else {
                OPEN_LEFT_RADIUS_M
            };
            let preference = if race && side < 0 { SECOND_LOOP_RADIUS_PREFERENCE } else { OPEN_RADIUS_PREFERENCE };
            let candidate = plan_loop_prefer(&free_list, radius, radii, Some(approach), preference);
            let old_plan = slot.plan.clone();
            let mut reject_reversal = false;
            let mut reject_loosening = false;
            let mut update = dict! {
                "checked_source_seq" => scan.idx("seq").clone(),
                "constraint_basis" => "existing_low_yaw_probe_history_running_minimum",
                "prior_plan_margins_m" => V::None, "candidate_curvature_per_m" => V::None,
                "prior_curvature_per_m" => V::None, "rejected_task_direction_reversal" => false,
                "swept_path_certified" => false,
            };
            let same_identity = slot.key.as_ref().is_some_and(|(i, _)| py_eq(i, identity));
            if old_plan.is_some() && slot.key.is_some() && same_identity && !slot.approaching.unwrap_or(true) {
                let old_r = old_plan.idx("radius_m").f();
                let (old_a, old_b) = (old_plan.idx("offset_axis_m").f(), old_plan.idx("offset_side_m").f());
                let inner = radius + SIDE_BODY_EXTENT_M + OPEN_INNER_GAP_M;
                let extents: Vec<(f64, f64)> = directions.iter().map(|&t| (t, loop_extent(old_a, old_b, old_r, t))).collect();
                let enclosing = old_r - hypot(old_a, old_b) - inner;
                let min_inner = extents.iter().map(|(_, e)| e - inner).fold(INF, pmin);
                let min_outer = extents
                    .iter()
                    .map(|(t, e)| slot.free_get(*t).unwrap_or(INF) - SIDE_BODY_EXTENT_M - OPEN_OUTER_GAP_M - e)
                    .fold(INF, pmin);
                let fin = |v: f64| if v.is_finite() { V::Float(v) } else { V::None };
                update.set(
                    "prior_plan_margins_m",
                    dict! {
                        "enclosing_support_margin_m" => fin(enclosing),
                        "minimum_inner_probe_margin_m" => fin(min_inner),
                        "minimum_outer_probe_margin_m" => fin(min_outer),
                    },
                );
                let old_feasible = old_r - hypot(old_a, old_b) >= inner
                    && extents.iter().all(|(t, e)| {
                        inner <= *e && *e <= slot.free_get(*t).unwrap_or(INF) - SIDE_BODY_EXTENT_M - OPEN_OUTER_GAP_M
                    });
                if old_feasible {
                    let plan_carrot = |value: &V| -> (f64, f64) {
                        let (pa, pb) = (value.idx("offset_axis_m").f(), value.idx("offset_side_m").f());
                        let pc = (center.0 + pa * e1.0 + pb * e2.0, center.1 + pa * e1.1 + pb * e2.1);
                        loop_carrot(
                            pc,
                            value.idx("radius_m").f(),
                            sidef,
                            lookahead,
                            e1,
                            e2,
                            Some((center, radius + SIDE_BODY_EXTENT_M + OPEN_CARROT_SUPPORT_GAP_M)),
                        )
                        .0
                    };
                    let (candidate_carrot, prior_carrot) = (plan_carrot(&candidate), plan_carrot(&old_plan));
                    reject_reversal = sidef * candidate_carrot.1 < 0. && 0. <= sidef * prior_carrot.1;
                    let (candidate_k, prior_k) = (pursuit_pwm(candidate_carrot).0, pursuit_pwm(prior_carrot).0);
                    update.set("candidate_curvature_per_m", candidate_k);
                    update.set("prior_curvature_per_m", prior_k);
                    // y44 seq 165: on the circle, a 7 mm larger cone re-keyed the plan.
                    // The new centre lay .5 m further along the axis and steered nearly
                    // straight (-0.17 vs -1.19 /m); the car left the turn toward the
                    // board. A feasible loop is kept unless the new one turns as hard.
                    reject_loosening = race && sidef * candidate_k < sidef * prior_k;
                }
            }
            // y44/y46/y47: the optimum flipped between axis offsets of about +-.25 on near-equal
            // scores, moving the circle .5 m and swinging the steering (y47 seq 148-151 passed
            // cone two at .09 m). y49: holding every plan kept a late one (+.2) while an earlier
            // one gained .01; the turn came at seq 153 and the car ran the tangent into the board.
            // Race: an earlier turn (smaller axis offset: the tangent point comes sooner) is taken
            // at once; a later one only when it scores at least one probe quantum better.
            let mut kept_settled = false;
            if race && old_plan.is_some() && same_identity && !reject_reversal && !reject_loosening {
                let (old_r, old_a, old_b) =
                    (old_plan.idx("radius_m").f(), old_plan.idx("offset_axis_m").f(), old_plan.idx("offset_side_m").f());
                let old_score = LoopScorer::new(&free_list, radius, radii, Some(approach)).with_radius_preference(preference).score(old_r, old_a, old_b);
                let gain = candidate.idx("min_slack_m").f() - old_score;
                let earlier = candidate.idx("offset_axis_m").f() < old_a - 1e-6;
                kept_settled = old_score >= 0. && !earlier && gain < OPEN_PROBE_QUANTUM_M;
                update.set("candidate_gain_m", if gain.is_finite() { V::Float(gain) } else { V::None });
                update.set("kept_settled_plan", kept_settled);
            }
            update.set("rejected_task_direction_reversal", reject_reversal);
            if race {
                update.set("rejected_loosening", reject_loosening);
            }
            plan_update = update;
            if !reject_reversal && !reject_loosening && !kept_settled {
                slot.plan = candidate;
                slot.key = Some(key.clone());
                slot.plan_source_seq = Some(scan.idx("seq").i());
                slot.plan_inputs = Some(plan_inputs);
            }
        }
        let plan = slot.plan.clone();
        let (a, b) = (plan.idx("offset_axis_m").f(), plan.idx("offset_side_m").f());
        let loop_center = (center.0 + a * e1.0 + b * e2.0, center.1 + a * e1.1 + b * e2.1);
        let support = Some((center, radius + SIDE_BODY_EXTENT_M + OPEN_CARROT_SUPPORT_GAP_M));
        let plan_radius = plan.idx("radius_m").f();
        // An offset local circle can clear the sampled boards yet cut inside the
        // measured cone. Compare the inside edge of that circle to the cone body.
        let inside_cone_gap = plan_radius - hypot(a, b) - radius - SIDE_BODY_EXTENT_M;
        let (mut carrot, mode, before) = loop_carrot(loop_center, plan_radius, sidef, lookahead, e1, e2, support);
        slot.approaching = Some(before > 0.);
        // Race, loop one: a car inside its circle pursues a wider one (see race_first_cone).
        let mut held = None;
        if race && side > 0 && mode == "circle" && !late_sight && heading - axis >= crate::race_first_cone::RADIAL_FROM_RAD {
            let r_now = hypot(loop_center.0, loop_center.1);
            let radius = crate::race_first_cone::held_radius(plan_radius, r_now);
            if radius > plan_radius {
                carrot = loop_carrot(loop_center, radius, sidef, lookahead, e1, e2, support).0;
            }
            held = Some(dict! {"radius_m" => radius, "from_center_m" => r_now});
        }
        let free_m = {
            let mut d = V::dict();
            for (t, v) in slot.free.iter() {
                d.set(&round(degrees(*t)).to_string(), if *v == INF { V::None } else { V::Float(*v) });
            }
            d
        };
        let plan_source_seq = slot.plan_source_seq;
        let (mut curvature, mut pwm) = pursuit_pwm(carrot);
        let current_pose_pwm = pwm;
        let mut command = None;
        if let Some(pose) = pose
            && mode == "approach_line"
        {
            let cmd = loop_carrot(
                in_pose(loop_center, pose),
                plan_radius,
                sidef,
                lookahead,
                turned(e1, pose.2),
                turned(e2, pose.2),
                Some((in_pose(center, pose), radius + SIDE_BODY_EXTENT_M + OPEN_CARROT_SUPPORT_GAP_M)),
            )
            .0;
            command = Some(cmd);
            let predicted = pursuit_pwm(cmd);
            if race && side < 0 {
                // y57: waiting for the prediction to cross neutral discarded
                // useful same-direction unwind, then suddenly commanded left.
                // Average the pursuit curvature over the existing response
                // window, including reductions before its sign changes.
                curvature = (curvature + predicted.0) * 0.5;
                pwm = clampi(NEUTRAL + round(ROUTE_PWM_PER_CURVATURE * curvature), nominal_right_limit_pwm(), SERVO_MAX);
            } else {
                let guarded = overshoot_guard(pwm, predicted.1);
                if guarded != pwm {
                    (curvature, pwm) = predicted;
                }
            }
        }
        let plan_out = {
            let mut d = V::dict();
            for (k, v) in plan.items() {
                let nonfinite = matches!(v, V::Float(x) if !x.is_finite());
                d.set(k, if nonfinite { V::None } else { v.clone() });
            }
            d
        };
        let mut out = dict! {
            "source_seq" => scan.idx("seq").clone(), "track_id" => identity.clone(),
            "direction" => if side > 0 { "anticlockwise" } else { "clockwise" }, "axis_rad" => axis,
            "compass_heading_rad" => heading, "progress_rad" => sidef * (heading - axis),
            "support_center_left_m" => round3_list(&[center.0, center.1]), "support_radius_m" => round_n(radius, 3),
            "free_m" => free_m,
            "plan" => plan_out,
            "plan_metrics_basis" => "selection_time_optimizer_score_and_probe_margins",
            "plan_selection_source_seq" => plan_source_seq, "plan_update" => plan_update,
            "loop_center_left_m" => round3_list(&[loop_center.0, loop_center.1]), "pursuit_mode" => mode,
            "before_tangent_point_m" => round_n(before, 3), "carrot_left_m" => round3_list(&[carrot.0, carrot.1]),
            "response_pose" => pose.map(|p| round3_list(&[p.0, p.1, p.2, p.3])),
            "response_carrot_left_m" => command.map(|c| round3_list(&[c.0, c.1])),
            "pursuit_curvature_per_m" => curvature, "target_pwm" => pwm, "current_pose_pwm" => current_pose_pwm,
            "basis" => "support_loop_planned_from_probed_free_space", "swept_path_certified" => false,
        };
        if let Some(held) = held {
            out.set("held_circle", held);
        }
        if race {
            out.set("planning_deferred_bins", V::from(slot.planning_returns.deferred_bins.clone()));
            out.set("support_source","current_lidar");
            if let Some(aim)=map_aim {
                out.set("map_target_pwm",aim.pwm);
                out.set("lidar_target_pwm",pwm);
                let sparse=target.get("map_assisted_sparse_returns").is_true();
                let missing=self.field_map.missing_fraction();
                if cluttered_guidance || (inside_cone_gap < OPEN_INNER_GAP_M
                    && self.field_map.landmark(scan, cone).is_some()) {
                    out.set("pursuit_curvature_per_m", aim.curvature);
                    out.set("target_pwm", aim.pwm);
                    out.set("steering_basis", if cluttered_guidance { "cluttered_lidar_map_preview" }
                        else { "measured_cone_inside_local_circle" });
                    out.set("cone_position_source", self.field_map.cone_guidance_source(cone));
                } else if sparse || missing>0.15 {
                    let geometric=(1.-missing)*(bins.len() as f64/5.).min(1.);
                    let weight=if sparse {geometric} else {geometric.max(0.65)};
                    let k=weight*curvature+(1.-weight)*aim.curvature;
                    out.set("pursuit_curvature_per_m",k);
                    out.set("target_pwm",clampi(NEUTRAL+round(ROUTE_PWM_PER_CURVATURE*k),nominal_right_limit_pwm(),SERVO_MAX));
                    out.set("support_source","sparse_lidar_and_map");
                }
                if self
                    .field_map
                    .map_arc_has_more_room(scan, out.get("target_pwm").i(), aim.pwm)
                {
                    out.set("target_pwm", aim.pwm);
                    out.set("pursuit_curvature_per_m", aim.curvature);
                    out.set("steering_basis", "surveyed_board_clearance");
                }
            }
        }
        out
    }

    /// _tracking_heading(scan).
    pub fn tracking_heading(&self, scan: &V) -> Option<f64> {
        if self.entry_kind == Some("lane") { self.compass.current(scan) } else { None }
    }

    /// _open_target_usable(target, scan, identity, side).
    fn open_target_usable(target: &V, scan: &V, identity: &V, side: i64) -> bool {
        target.is_dict()
            && target.get("confirmed").is_true()
            && py_eq(target.get("track_id"), identity)
            && identity.is_some()
            && target.get("kind").os() == Some("lidar_compact_object")
            && target.get("source_seq").is_int()
            && py_eq(target.idx("source_seq"), scan.get("seq"))
            && target.get("source_at_ms").is_int()
            && py_eq(target.idx("source_at_ms"), scan.get("at_ms"))
            && target.get("bearing_left_rad").is_num()
            && {
                let v = side as f64 * target.idx("bearing_left_rad").f();
                0. <= v && v <= PI
            }
    }

    /// _open_reset_loop(side).
    pub fn open_reset_loop(&mut self, side: Option<i64>) {
        match side {
            None => self._open_slots.clear(),
            Some(s) => self._open_slots.retain(|(k, _)| *k != s),
        }
        self._open_lost_since = None;
    }

    /// _open_first_approach(scan).
    fn field_first_approach(&mut self, scan: &V) -> V {
        let Some((x, y)) = self.field_map.planning_center(scan, 0) else {
            return V::None;
        };
        let bearing = y.atan2(x);
        let distance = x.hypot(y);
        if !(first_acquire_bearing_rad().0..=first_acquire_bearing_rad().1).contains(&bearing)
            || distance > FIRST_APPROACH_MAX_RANGE_M
        {
            return V::None;
        }
        let mut plan = self.open_loop_geometry(scan, &V::None, &V::Int(-1), 1, 0., None);
        if plan.is_none() {
            return plan;
        }
        let c = plan.get("carrot_left_m").l();
        let (cx, cy) = (c[0].f(), c[1].f());
        let length = cx.hypot(cy).max(1e-6);
        if !strip_clear(
            &scan_points(self.field_map.filtered_ranges(), OPEN_APPROACH_CHECK_M + 1.),
            (OPEN_APPROACH_CHECK_M * cx / length, OPEN_APPROACH_CHECK_M * cy / length),
            Some((x, y)),
            plan.idx("support_radius_m").f() + OPEN_SUPPORT_SKIP_M,
        ) {
            return V::None;
        }
        plan.update(&dict! {"range_m"=>distance,"bearing_left_rad"=>bearing,
        "basis"=>"surveyed_first_cone_approach","approach_strip_clear"=>true,
        "cone_position_source"=>self.field_map.cone_guidance_source(0)});
        self.open_loop = plan.clone();
        plan
    }

    fn open_first_approach(&mut self, scan: &V) -> V {
        let target = self.compact_target.clone();
        if !target.is_dict()
            || !target.get("confirmed").is_true()
            || target.get("track_id").is_none()
            || !target.get("range_m").is_num()
            || !target.get("bearing_left_rad").is_num()
            || !(0. < target.idx("bearing_left_rad").f() && target.idx("bearing_left_rad").f() <= first_acquire_bearing_rad().1)
            || target.idx("range_m").f() > FIRST_APPROACH_MAX_RANGE_M
        {
            return V::None;
        }
        if let Some(heading) = self.compass.current(scan) {
            let (e1, _) = axis_frame(0., heading, 1.);
            let p = target.idx("point_left_m").l();
            let (x, y) = (p[0].f(), p[1].f());
            if e1.0 * x + e1.1 * y < OPEN_FIRST_MIN_ALONG_M {
                return V::None;
            }
            let lines = self.scan_axis_lines(scan, heading);
            let floats = Self::ranges_floats(scan);
            let bins = get_or(&target, "support_bins", &V::list(vec![])).clone();
            if on_board_run((x, y), &lines, heading) || support_depth(&floats, &ints_of(&bins)) > OPEN_SUPPORT_MAX_DEPTH_M {
                return V::None;
            }
        }
        let previous_id = if self.first_approach.get("support_source").os() == Some("surveyed_cone_and_localized_pose")
        {
            self._open_slots
                .iter()
                .find(|(side, _)| *side == 1)
                .and_then(|(_, slot)| slot.key.as_ref())
                .map(|(id, _)| id)
        } else {
            self.first_approach
                .is_some()
                .then(|| self.first_approach.get("track_id"))
        };
        if previous_id.is_some_and(|id| !py_eq(id, target.idx("track_id"))) {
            self.open_reset_loop(Some(1));
        }
        let id = target.idx("track_id").clone();
        if self.full_target_points(&target, scan, &id).is_none() {
            return V::None;
        }
        let lp = self.open_loop_geometry(scan, &target, &id, 1, 0., None);
        if lp.is_none() {
            return V::None;
        }
        let mut clear = true;
        if self.first_approach.is_none() {
            let c = lp.idx("carrot_left_m").l();
            let (cx, cy) = (c[0].f(), c[1].f());
            let h = hypot(cx, cy);
            let length = if h != 0. { h } else { 1. };
            let end = (OPEN_APPROACH_CHECK_M * cx / length, OPEN_APPROACH_CHECK_M * cy / length);
            let floats = Self::ranges_floats(scan);
            let sc = lp.idx("support_center_left_m").l();
            clear = strip_clear(
                &scan_points(&floats, OPEN_APPROACH_CHECK_M + 1.),
                end,
                Some((sc[0].f(), sc[1].f())),
                lp.idx("support_radius_m").f() + OPEN_SUPPORT_SKIP_M,
            );
        }
        self.open_loop = lp.clone();
        let mut approach = lp;
        approach.update(&dict! {
            "range_m" => target.idx("range_m").clone(), "bearing_left_rad" => target.idx("bearing_left_rad").clone(),
            "approach_strip_clear" => clear,
            "basis" => "first_support_left_of_car_anticlockwise_rule_loop_plan",
        });
        if clear { approach } else { V::None }
    }

    /// _open_second_maturing(scan, ahead, stop_at).
    pub fn open_second_maturing(&self, scan: &V, ahead: Option<f64>, stop_at: f64) -> bool {
        let target = &self.second_target;
        if !(ahead.is_some_and(|a| a > stop_at - OPEN_SECOND_CONFIRM_GRACE_M)
            && target.is_dict()
            && target.get("confirmed").is_false()
            && target.get("track_id").is_int()
            && py_eq(target.get("source_seq"), scan.get("seq"))
            && target.get("range_m").is_num()
            && self.role_distinct_evidence.is_some()
            && py_eq(self.role_distinct_evidence.get("source_seq"), scan.get("seq")))
        {
            return false;
        }
        let range = target.idx("range_m").f();
        if range < ahead.unwrap() {
            return true;
        }
        // Round 106: the return ahead may be the support itself.
        let bins = target.get("support_bins");
        if !bins.is_list() || !scan.get("ranges").is_list() {
            return false;
        }
        let exclude: Vec<i64> = bins.l().iter().map(|b| b.i()).collect();
        match self.lane_front_range_excluding(scan, &exclude) {
            None => true,
            Some(board) => range < board,
        }
    }

    /// _open_confirmed_second(scan).
    pub fn open_confirmed_second(&self, scan: &V) -> V {
        let target = &self.second_target;
        if !target.is_dict() || !target.get("confirmed").is_true() {
            return V::None;
        }
        let identity = if self.second_track_id.is_some() { self.second_track_id.clone() } else { target.get("track_id").clone() };
        if self.full_target_points(target, scan, &identity).is_some() { target.clone() } else { V::None }
    }

    /// _open_first_loop_update(scan, now, control).
    pub fn open_first_loop_update(&mut self, scan: &V, now: f64, control: &V) -> V {
        let heading = self.compass.current(scan);
        if self.race_inputs.is_some() && let Some(h) = heading {
            self.race_light.observe_first(scan, h, &self.compact_target);
        }
        let progress = heading;
        if let Some(p) = progress
            && p >= OPEN_SECOND_LOOKOUT_RAD
            && self.second_track_id.is_none()
        {
            self.open_second_observation(scan, now, heading.unwrap());
        }
        if self.field_map.passed_route_mark(0) && progress.is_some_and(|p| p >= PI - open_exit_margin_rad()) {
            return self.open_first_pass(scan, now, control, "compass_heading_reversed_in_loop");
        }
        let target = self.compact_target.clone();
        let held = self.target_tracker.held.clone();
        if self.use_field_guidance()
            && target.get("confirmed").is_true()
            && !py_eq(target.get("track_id"), &self.orbit_track_id)
            && self.field_map.matches_observation(scan, &target, 0)
        {
            self.orbit_track_id = target.get("track_id").clone();
            self.target_tracker.enable_close_maintenance(&self.orbit_track_id);
        }
        let map_available = self.use_field_guidance() && self.field_map.planning_center(scan, 0).is_some();
        if !map_available
            && target.is_none()
            && held.is_dict()
            && py_eq(held.get("track_id"), &self.orbit_track_id)
            && progress.is_some()
        {
            self.steering_target = self.servo;
            self.natural_steering_target = Some(self.servo);
            self.reason = "open_first_loop_missing_frame_hold".into();
            self.slew(now);
            return self.result(now);
        }
        if !Self::open_target_usable(&target, scan, &self.orbit_track_id, 1) && !map_available {
            if self.field_map.passed_route_mark(0) && progress.is_some_and(|p| p >= PI - open_late_exit_rad()) {
                return self.open_first_pass(scan, now, control, "support_lost_near_heading_reversal");
            }
            self.capture_compact_loss(scan, now, control, "compact_target_lost_or_ambiguous");
            if self.begin_quality_wait(&V::Float(now), control, Some(scan)) {
                self.reason = "route_orbit_target_recovery_wait".into();
            } else if !self.begin_adopted_left_coast("compact_target_lost_or_ambiguous", now, control, true) {
                self.begin_coast("compact_target_lost_or_ambiguous", now);
            }
            self.slew(now);
            return self.result(now);
        }
        let id = self.orbit_track_id.clone();
        let lp = self.open_loop_geometry(scan, &target, &id, 1, 0., None);
        if lp.is_none() {
            self.steering_target = self.servo;
            self.natural_steering_target = Some(self.servo);
            self.reason = "open_first_loop_geometry_hold".into();
            self.slew(now);
            return self.result(now);
        }
        self.open_loop = lp.clone();
        if let Some(input) = self.race_inputs {
            if lp.get("pursuit_mode").os() == Some("circle") {
                self.race_crosswalk.enter_first_bend();
            } else {
                // Keep the same one-way approach state across target handover.
                // A noisy tangent moving farther away cannot re-enable 1570.
                let at_tangent=lp.get("before_tangent_point_m").of().filter(|v| *v>0.).and_then(|_|self.tangent_body_speed(scan));
                let recent_body = at_tangent.or_else(||self.race_surface_speed.speed(now, input.forward_integral));
                let speed = recent_body
                    .or_else(|| self.race_crosswalk.imu_speed(input.forward_integral));
                let acceleration = self.race_surface.predicted_drive_accel(crate::race_crosswalk::APPROACH_CRUISE_MOTOR, speed, now)
                    .unwrap_or(LANE_POWER_ACCEL_MPS2)
                    .max(self.race_surface.predicted_hold_accel(crate::race_crosswalk::APPROACH_CRUISE_MOTOR, speed, now).unwrap_or(0.));
                let (_, mut feedback) = self.race_crosswalk.first_approach_drive(speed, recent_body,
                    lp.get("before_tangent_point_m").of(), true,
                    self._lane_coast_decel.unwrap_or(LANE_STOP_DECEL_MPS2), now,
                    input.forward_integral, acceleration, self.wall_turn.first_entry_mps());
                if at_tangent.is_some(){feedback.set("speed_source","current_cone_motion_and_measured_boards");}
                self.start_lane_feedback.set("first_approach_drive", feedback);
            }
        }
        let second = self.open_confirmed_second(scan);
        if second.is_some() {
            let p = progress.unwrap_or_else(|| type_error("'>=' not supported between instances of 'NoneType' and 'float'"));
            if self.field_map.passed_route_mark(0) && p >= OPEN_HANDOFF_MIN_PROGRESS_RAD {
                let sid = second.idx("track_id").clone();
                let following = self.open_loop_geometry(scan, &second, &sid, -1, PI, None);
                self.open_next_loop = following.clone();
                if following.is_some() && following.idx("current_pose_pwm").i() <= lp.idx("current_pose_pwm").i() {
                    return self.open_first_pass(scan, now, control, "second_loop_needs_less_left");
                }
            }
        }
        let t = lp.idx("target_pwm").i();
        let t = self.wall_turn_command(scan, now, 1, &target).map_or(t, |wall| t.max(wall));
        // tangent_to_circle also returns zero remaining distance on the actual arc.
        if self.race_inputs.is_some() && lp.get("before_tangent_point_m").of()==Some(0.) {
            let arc = self.first_arc_feedback(scan,&lp,control,t);
            self.open_loop.set("arc_drive",arc);
        }
        self.natural_steering_target = Some(t);
        self.steering_target = NEUTRAL.max(t);
        self.reason = "open_first_loop".into();
        self.slew(now);
        self.result(now)
    }

    /// _open_first_pass(scan, now, control, basis).
    fn open_first_pass(&mut self, scan: &V, now: f64, control: &V, basis: &str) -> V {
        self.first_pass_evidence = dict! {
            "source_seq" => scan.idx("seq").clone(), "source_at_ms" => scan.idx("at_ms").clone(),
            "received_at" => scan.idx("received_at").clone(), "track_id" => self.orbit_track_id.clone(), "basis" => basis,
            "compass" => self.compass.evidence.clone(), "loop" => self.open_loop.clone(),
            "next_loop" => self.open_next_loop.clone(),
            "semantic_class" => "unknown", "physical_cone_pass_certified" => false, "swept_path_certified" => false,
        };
        self.right_exit_since = Some(now);
        self.open_reset_loop(Some(1));
        let e = self.first_pass_evidence.clone();
        self.route_event("first_pass", scan, control, e);
        if self.field_map.passed_route_mark(1) && self.open_confirmed_second(scan).is_some() {
            self.open_begin_second_loop(scan, now, control);
            return self.open_second_loop_update(scan, now, control, true);
        }
        self.route_stage = "open_transfer";
        if self.race_inputs.is_some() && let Some(heading) = self.compass.current(scan) {
            // Begin the existing transfer steering in the handover scan. Keep
            // this scan's motor and observations; only unwind the old left turn.
            let (_, natural) = self.open_transfer_steering(scan, heading, self.response_pose());
            self.natural_steering_target = Some(natural);
            self.steering_target = self.open_right_gate(natural);
            self.reason = "open_first_pass_release_to_transfer".into();
            self.slew(now);
            return self.result(now);
        }
        self.steering_target = self.servo;
        self.natural_steering_target = Some(self.servo);
        self.reason = "open_first_pass_keep_command".into();
        self.result(now)
    }

    /// _open_begin_second_loop(scan, now, control).
    fn open_begin_second_loop(&mut self, scan: &V, now: f64, control: &V) {
        if self.race_inputs.is_some() { self.race_transfer.support_handed_over(); }
        self.race_light.entry_motion = Default::default();
        let target = self.second_target.clone();
        if self.open_confirmed_second(scan).is_some() {
            self.second_track_id = target.idx("track_id").clone();
            let id = self.second_track_id.clone();
            self.second_tracker_mut().enable_close_maintenance(&id);
            self._second_role_anchor = self.second_prior(&target, scan);
        } else {
            self.second_track_id = V::Int(-2);
            self.role_distinct_evidence =
                dict! {"basis"=>"localized_second_cone_approach","source_seq"=>scan.get("seq").clone(),
                    "cone_position_source"=>self.field_map.cone_guidance_source(1)};
        }
        self._second_recovering = false;
        self.second_target_handover_observed = true;
        self.second_orbit_since = Some(now);
        self.route_stage = "second_loop";
        self._open_lost_since = None;
        self.open_next_loop = V::None;
        let e = self.role_distinct_evidence.clone();
        self.route_event("second_handover", scan, control, e);
    }

    /// _open_heading_hold(heading, axis).
    pub fn open_heading_hold(heading: f64, axis: f64) -> i64 {
        let error = wrap(axis - heading);
        NEUTRAL + clampi(round(LEFT_TRIAL_GAIN * error), -OPEN_HEADING_HOLD_PWM, OPEN_HEADING_HOLD_PWM)
    }

    /// _open_right_gate(target).
    fn open_right_gate(&self, target: i64) -> i64 {
        if target < NEUTRAL && (self._route_center_ack.is_none() || self.servo > NEUTRAL) { NEUTRAL } else { target }
    }

    /// _open_front_stop(scan): (ahead, speed, stop_at).
    pub fn open_front_stop(&mut self, scan: &V) -> (Option<f64>, Option<f64>, f64) {
        let ahead = self.lane_front_range(scan);
        // history only: the light lane continues it (round y2: not while the
        // light stop's own history runs)
        let speed = if self.light_stop_active() || self.released_light_entry() || (self.route_stage == "open_transfer" && self.race_inputs.is_some()) {
            None
        } else {
            self.lane_speed(scan, ahead, 2)
        };
        let v = LANE_SPEED_UNKNOWN_MPS;
        let stop_at = FRONT_BODY_EXTENT_M + OPEN_BOARD_GAP_M + v * v / (2. * LANE_START_STOP_DECEL_MPS2) + v * LANE_REACTION_S;
        (ahead, speed, stop_at)
    }

    /// _open_first_center(scan).
    fn open_first_center(&self, scan: &V) -> V {
        let target = &self.compact_target;
        if target.is_dict()
            && py_eq(target.get("track_id"), &self.orbit_track_id)
            && py_eq(target.get("source_seq"), scan.get("seq"))
            && target.get("point_left_m").is_list()
        {
            return target.idx("point_left_m").clone();
        }
        let held = &self.target_tracker.held;
        if held.is_dict() && py_eq(held.get("track_id"), &self.orbit_track_id) {
            return held.get("point_left_m").clone();
        }
        V::None
    }

    /// _open_second_observation(scan, now, heading).
    pub fn open_second_observation(&mut self, scan: &V, now: f64, heading: f64) {
        let (e1, _) = axis_frame(PI, heading, 1.);
        let first = self.full_target_points(&self.compact_target.clone(), scan, &self.orbit_track_id.clone());
        let first_center = self.open_first_center(scan);
        let first_along = match first_center.ol() {
            Some(c) if c.len() == 2 => Some(e1.0 * c[0].f() + e1.1 * c[1].f()),
            _ => None,
        };
        let mut ahead: Vec<(V, f64, f64)> = Vec::new();
        let mut boards: Option<std::rc::Rc<Vec<Line>>> = None;
        let floats = Self::ranges_floats(scan);
        let prior = if self.use_field_guidance() {
            self.field_map.prior(scan, self.second_tracker.as_ref().map_or(&V::None, |t| &t.target), 1)
        } else {
            Default::default()
        };
        for target in candidates(
            scan.idx("ranges"),
            CandidateArgs {
                bearing_range_rad: (-PI / 2., PI / 2.),
                tolerant: true,
                min_points: Some(SECOND_ACQUISITION_MIN_POINTS),
                max_range_m: crate::compact_target::EXTENDED_MAX_RANGE_M,
                ..CandidateArgs::default()
            },
        ) {
            if !prior.accepts_echo(&target) {
                continue;
            }
            let p = target.idx("point_left_m").l();
            let (x, y) = (p[0].f(), p[1].f());
            let (along, lateral) = (e1.0 * x + e1.1 * y, e1.0 * y - e1.1 * x);
            if !(x > FRONT_BODY_EXTENT_M
                && FRONT_BODY_EXTENT_M < along
                && along <= OPEN_SECOND_BAND_REACH_M
                && lateral.abs() <= OPEN_SECOND_BAND_HALF_M
                && first_along.is_none_or(|fa| along >= fa + OPEN_SECOND_BEYOND_FIRST_M))
            {
                continue;
            }
            if boards.is_none() {
                boards = Some(self.scan_axis_lines(scan, heading));
            }
            if on_board_run((x, y), boards.as_ref().unwrap(), heading)
                || support_depth(&floats, &ints_of(target.idx("support_bins"))) > OPEN_SUPPORT_MAX_DEPTH_M
            {
                continue;
            }
            ahead.push((target, along, lateral));
        }
        let mut proof = V::None;
        if ahead.len() == 1 {
            let (target, along, lateral) = ahead[0].clone();
            let bins = ints_of(target.idx("support_bins"));
            let points: Vec<(f64, f64)> = bins
                .iter()
                .map(|&i| {
                    let r = floats[i as usize].unwrap();
                    let a = radians(i as f64);
                    (r * a.pcos(), -r * a.psin())
                })
                .collect();
            let separation = first.as_ref().map(|f| {
                let mut m = INF;
                for a in f {
                    for b in &points {
                        m = pmin(m, dist(*a, *b));
                    }
                }
                m
            });
            let distinct = match &first {
                None => true,
                Some(_) => {
                    let first_bins = ints_of(self.compact_target.idx("support_bins"));
                    !bins.iter().any(|b| first_bins.contains(b)) && separation.unwrap() > MAX_DIAMETER_M
                }
            };
            if distinct {
                proof = dict! {
                    "source_seq" => scan.idx("seq").clone(), "source_at_ms" => scan.idx("at_ms").clone(),
                    "source_received_at" => scan.idx("received_at").clone(), "first_track_id" => self.orbit_track_id.clone(),
                    "first_support_visible" => first.is_some(), "second_support_bins" => V::from(bins.clone()),
                    "actual_support_separation_m" => separation, "compass_heading_rad" => heading,
                    "second_along_axis_m" => along, "second_lateral_m" => lateral,
                    "first_along_axis_m" => first_along, "route_stage" => self.route_stage,
                    "basis" => "single_support_ahead_in_band_along_reversed_axis_beyond_first",
                    "physical_identity_verified" => false,
                };
            }
        }
        if proof.is_none() && self._second_proof_at.is_some_and(|at| (0. ..SCAN_AGE_S).contains(&(now - at))) {
            self.second_target = V::None;
            self.second_acquisition_reason = Some("second_role_proof_gap_held".into());
            return;
        }
        if proof.is_none() {
            self._second_proof_at = None;
            self.second_tracker = Some(new_second_tracker());
            self.second_target = V::None;
            self.role_distinct_evidence = V::None;
            self.second_acquisition_reason = Some("second_role_band_support_missing".into());
            return;
        }
        self._second_proof_at = Some(now);
        let mut tracked = scan.clone();
        if self.first_pass_evidence.is_none() {
            if first.is_none() {
                self.second_acquisition_reason = Some("second_lookout_first_support_not_current".into());
                return;
            }
            let mut hidden: Vec<i64> = ints_of(self.compact_target.idx("support_bins"));
            let unknown = self.compact_target.get("boundary_unknown_bins");
            if unknown.truthy() {
                hidden.extend(ints_of(unknown));
            }
            let list = scan.idx("ranges").l();
            let masked: Vec<V> =
                list.iter().enumerate().map(|(i, r)| if hidden.contains(&(i as i64)) { V::None } else { r.clone() }).collect();
            tracked.set("ranges", V::list(masked));
            self._open_lookout_seq = Some(scan.idx("seq").i());
        }
        let target = self
            .second_tracker_mut()
            .update_on_course(&tracked, now, true, Some(heading), None, prior);
        if self.use_field_guidance()
            && target.get("confirmed").is_true()
            && py_eq(target.get("source_seq"), scan.get("seq"))
            && target.get("support_bins").is_list()
        {
            let bins = bins_of(target.idx("support_bins"));
            if !bins.is_empty() {
                let (center, _) = support_center(&floats, &bins, target.get("diameter_m"));
                self.field_map.observe_cone(scan, 1, center);
            }
        }
        self.second_target = target;
        self.role_distinct_evidence = proof;
        self.second_acquisition_reason = Some(self.second_tracker.as_ref().unwrap().reason.clone());
    }

    /// _open_channel_target(scan, heading, pose).
    fn open_channel_target(&mut self, scan: &V, heading: f64, pose: Option<(f64, f64, f64, f64)>) -> V {
        let reverse = heading - PI;
        let axis_lines = self.scan_axis_lines(scan, reverse);
        let width = if self._start_lane_width.is_num() { self._start_lane_width.f() } else { 2. * OPEN_CHANNEL_OFFSET_M.0 };
        let beside = |l: &&Line| SIDE_BODY_EXTENT_M < l.lateral_m && l.lateral_m <= OPEN_CHANNEL_MAX_LATERAL_M;
        let mut lines: Vec<Line> = axis_lines.iter().filter(beside).filter(|l| l.along_m.0 > FRONT_BODY_EXTENT_M).cloned().collect();
        if self.race_inputs.is_some() {
            // y75 seq 126 -> 128: the divider at 1.19 m disappeared and a fragment of
            // the outer wall at 2.17 m passed the ordinary ahead-end selection. Its
            // channel led back into the start lane. Keep the existing board identity
            // rule here too; a missing divider uses the existing reversed-axis hold.
            let seen = self.race_transfer.channel_board;
            lines.retain(|l| seen.is_none_or(|lateral| l.lateral_m <= lateral + CHANNEL_BOARD_DRIFT_M));
            // y91 seq123/124: only the outer wall was fitted (2.35/2.22m
            // lateral), so the very first association led into the start lane.
            // Until the divider has its own geometric identity, keep the
            // existing reversed-axis steering; do not invent a nearer board.
            if seen.is_none() {
                lines.retain(|l| channel_has_lane_width_partner(l, &axis_lines, width));
            }
            // Race: where the start divider ends beside cone one (rules Fig. 5) the car passes its near
            // end at once, and it still has to cross toward that divider before cone two. Stay with
            // the board already identified, once it runs alongside; not the outer wall beyond it.
            if lines.is_empty() {
                lines = axis_lines.iter().filter(beside)
                    .filter(|l| l.along_m.1 > FRONT_BODY_EXTENT_M + CHANNEL_BOARD_AHEAD_M && seen.is_some_and(|lateral| l.lateral_m <= lateral + CHANNEL_BOARD_DRIFT_M))
                    .cloned().collect();
            }
            if let Some(l) = argmin_first(&lines, |l| l.lateral_m) {
                self.race_transfer.channel_board = Some(lines[l].lateral_m);
            }
        }
        if lines.is_empty() {
            return V::None;
        }
        let divider = lines[argmin_first(&lines, |l| l.lateral_m).unwrap()].clone();
        let offset = pmax(OPEN_CHANNEL_OFFSET_M.0, pmin(OPEN_CHANNEL_OFFSET_M.1, width / 2.));
        let lateral = divider.lateral_m - offset;
        let u = ((-reverse).pcos(), (-reverse).psin());
        let channel_point = |moved_along: f64, moved_lateral: f64| -> (f64, f64) {
            let a = pmax(
                pmax(OPEN_LANE_LOOKAHEAD_M.0, pmin(OPEN_LANE_LOOKAHEAD_M.1, divider.along_m.0 - moved_along)),
                OPEN_CHANNEL_SLOPE * (lateral - moved_lateral).abs(),
            ) + moved_along;
            (a * u.0 - lateral * u.1, a * u.1 + lateral * u.0)
        };
        let point = channel_point(0., 0.);
        let (curvature, pwm) = guarded_pursuit(point, &channel_point, pose, u, self.race_inputs.is_some());
        dict! {
            "divider_lateral_m" => divider.lateral_m, "divider_open_end_along_m" => divider.along_m.0,
            "channel_offset_m" => offset, "pursuit_point_left_m" => round3_list(&[point.0, point.1]),
            "response_pose" => pose.map(|p| round3_list(&[p.0, p.1, p.2, p.3])),
            "pursuit_curvature_per_m" => curvature, "target_pwm" => pwm,
        }
    }

    /// _response_pose().
    pub fn response_pose(&self) -> (f64, f64, f64, f64) {
        let rate = if self.compass.rate.is_finite() { self.compass.rate } else { 0. };
        self.response_pose_with_rate(rate)
    }

    fn response_pose_with_rate(&self, rate: f64) -> (f64, f64, f64, f64) {
        self.response_pose_with_speed(rate, OPEN_PREDICT_SPEED_MPS)
    }

    fn response_pose_with_speed(&self, rate: f64, speed: f64) -> (f64, f64, f64, f64) {
        let horizon = OPEN_STEER_LAG_S + (self.servo - NEUTRAL).abs() as f64 / OPEN_RELEASE_PWM_PER_S / 2.;
        let turn = rate * horizon;
        let distance = speed * horizon;
        if turn.abs() < 1e-6 {
            return (distance, 0., 0., horizon);
        }
        let radius = distance / turn;
        (radius * turn.psin(), radius * (1. - turn.pcos()), turn, horizon)
    }

    pub(super) fn open_transfer_steering(&mut self, scan: &V, heading: f64, pose: (f64, f64, f64, f64)) -> (V, i64) {
        // y89-2/-3: the old prediction jumped from current right correction
        // straight to a full predicted left command. Use current IMU motion
        // and the same mean-curvature handover as the cone-two approach.
        let motion = self.race_inputs.map(|input| {
            let rate = input.yaw_rate.filter(|v| v.is_finite()).unwrap_or(self.compass.rate);
            let speed = self.race_surface_speed.speed(self.last_now, input.forward_integral)
                .or_else(|| self.race_transfer.control_speed(self.last_now, input.forward_integral))
                .unwrap_or(OPEN_PREDICT_SPEED_MPS);
            (rate, speed)
        });
        let pose = motion.map_or(pose, |(rate, speed)| self.response_pose_with_speed(rate, speed));
        let mut channel = self.open_channel_target(scan, heading, Some(pose));
        if channel.is_some() && let Some((rate, speed)) = motion {
            channel.set("response_speed_mps", speed);
            channel.set("response_yaw_radps", rate);
            channel.set("response_control", "mean_curvature_over_response");
        }
        let inconsistent = channel
            .get("divider_lateral_m")
            .of()
            .zip(self.field_map.lower_divider_distance(scan))
            .is_some_and(|(seen, mapped)| (seen - mapped).abs() > CHANNEL_BOARD_DRIFT_M);
        if self.use_field_guidance()
            && self.field_map.heading(scan).is_some()
            && let Some(aim) = self.field_map.planner.aim(scan.idx("seq").i(), 1)
            && (crate::race_field_map::national_cones().is_some() || channel.is_none()
                || inconsistent
                || self
                    .field_map
                    .map_arc_has_more_room(scan, channel.get("target_pwm").i(), aim.pwm))
        {
            channel = dict! {"basis"=>"surveyed_transfer_trajectory","target_pwm"=>aim.pwm,"pursuit_curvature_per_m"=>aim.curvature,
            "pursuit_point_left_m"=>V::from(aim.point)};
        }
        let natural = if channel.is_some() {
            channel.idx("target_pwm").i()
        } else {
            overshoot_guard(Self::open_heading_hold(heading, PI), Self::open_heading_hold(heading + pose.2, PI))
        };
        (channel, natural)
    }

    pub fn transfer_stage(&self) -> bool {
        self.race_inputs.is_some() && matches!(self.route_stage, "open_transfer" | "second_loop")
    }

    fn transfer_drive(&mut self, scan: &V, now: f64, remaining: Option<f64>, target_pwm: i64) {
        let decel = self.lane_decels().0;
        let Some(input) = self.race_inputs else { return };
        let speed = self.field_map.body_speed(scan)
            .or_else(|| self.race_surface_speed.speed(now, input.forward_integral));
        // Once cone two is observed, its local motion replaces the old boost
        // anchor for the approach. y86's boost anchor said 1.81 m/s while
        // reconstruction from the same cone and IMU gave about 2.16 m/s.
        let cone_speed = (self.route_stage == "second_loop" && remaining.is_some_and(|d| d > 0.))
            .then(|| self.race_light.entry_motion.speed(now, input.forward_integral)).flatten();
        let surveyed = crate::race_field_map::national_cones().is_some() && self.use_field_guidance() && self.field_map.lidar_velocity_fix(scan);
        let remaining = if surveyed {
            self.field_map.planner.aim(scan.idx("seq").i(), 1)
                .map(|aim| remaining.map_or(aim.straight_room, |m| m.min(aim.straight_room))).or(remaining)
        } else { remaining };
        let cone_speed = if surveyed { speed.or(cone_speed) } else { cone_speed };
        // Crossing neutral in a steering reversal is not a straight on the blue S.
        // The existing straight boost resumes when preview and steering agree.
        let preview_in_bend = self.use_field_guidance() && crate::race_field_map::national_cones().is_some()
            && (target_pwm - NEUTRAL).abs() > crate::race_transfer::STRAIGHT_STEER_BAND_PWM;
        let transfer = &mut self.race_transfer;
        let yaw = input.yaw_rate.unwrap_or(self.compass.rate);
        let (entering, continuing) = crate::race_transfer::steering_window(yaw, target_pwm, self.servo);
        (self._transfer_motor, self.open_feedback) = transfer.drive(now, remaining, entering && !preview_in_bend, continuing && !preview_in_bend, decel, input.forward_integral, speed, cone_speed, &self.race_surface);
        self.open_feedback.set("yaw_rate_radps", yaw);
        self.open_feedback.set("yaw_source", if input.yaw_rate.is_some() { "calibrated_imu" } else { "lidar_compass" });
        self.open_feedback.set("stage", self.route_stage);
        self.open_feedback.set("source_seq", scan.idx("seq").clone());
    }

    /// _open_transfer_update(scan, now, control).
    pub fn open_transfer_update(&mut self, scan: &V, now: f64, control: &V) -> V {
        self.wall_turn.active = false;
        if !self.route_adopted(control, now) {
            return self.result(now);
        }
        let Some(heading) = self.compass.current(scan) else {
            self.begin_recovery_hold("open_compass_unavailable", now, control);
            return self.result(now);
        };
        self.open_second_observation(scan, now, heading);
        let mapped_second = self.use_field_guidance()
            .then(|| self.field_map.planning_center(scan, 1))
            .flatten()
            .filter(|&(x, y)| {
                let (axis, _) = axis_frame(PI, heading, 1.);
                x > FRONT_BODY_EXTENT_M
                    && (x * axis.0 + y * axis.1) > FRONT_BODY_EXTENT_M
                    && (x * axis.1 - y * axis.0).abs() <= OPEN_SECOND_BAND_HALF_M
            });
        let mapped = mapped_second.is_some_and(|(x, y)| x.hypot(y) <= OPEN_HANDOVER_MAX_RANGE_M);
        if self.field_map.passed_route_mark(1) && (self.open_confirmed_second(scan).is_some() || mapped) {
            self.open_begin_second_loop(scan, now, control);
            self._second_plan_pending = Some((scan.idx("seq").clone(), scan.idx("at_ms").clone()));
            self.reason = "open_second_loop_plan_next_tick".into();
            return self.result(now);
        }
        let pose = self.response_pose();
        let (channel, natural) = self.open_transfer_steering(scan, heading, pose);
        let (ahead, speed, stop_at) = self.open_front_stop(scan);
        let maturing = self.open_second_maturing(scan, ahead, stop_at);
        let yaw_ok = self.race_inputs.and_then(|i| i.yaw_rate).unwrap_or(self.compass.rate).abs() <= 1.2;
        let channel_open = self.use_field_guidance()
            && heading >= 3.05 && yaw_ok
            && channel.get("divider_open_end_along_m").of().is_some_and(|d| d >= 1.5);
        if self.race_inputs.is_some() && (maturing || mapped_second.is_some() || channel_open) {
            self.race_transfer.support_handed_over();
        }
        if self.race_inputs.is_some() {
            let proof = &self.role_distinct_evidence;
            let mapped_remaining = mapped_second.map(|(x, y)| {
                let (axis, _) = axis_frame(PI, heading, 1.);
                ((x * axis.0 + y * axis.1) - 0.75).max(0.2)
            });
            let remaining = if py_eq(proof.get("source_seq"), scan.get("seq")) {
                proof.get("second_along_axis_m").of()
            } else {
                mapped_remaining.or_else(|| channel.get("divider_open_end_along_m").of())
            };
            self.transfer_drive(scan, now, remaining, natural);
        } else {
            self._transfer_motor = self.straight_motor(speed, now, Some(STRAIGHT_TRANSFER_MPS), false);
            self.open_feedback = dict! {"source_seq" => scan.idx("seq").clone(), "stage" => "open_transfer", "speed_mps" => speed};
        }
        self.open_feedback.set("compass_heading_rad", heading);
        self.open_feedback.set("channel", channel.clone());
        self.open_feedback.set("nominal_target_pwm", natural);
        self.open_feedback.set("front_range_m", ahead);
        self.open_feedback.set("front_stop_range_m", stop_at);
        self.open_feedback.set("second_acquisition_reason", self.second_acquisition_reason.clone());
        self.open_feedback.set("second_confirm_grace", maturing);
        let board_without_support = ahead.is_some_and(|a| a <= stop_at) && !maturing && mapped_second.is_none() && !channel_open;
        if self.race_inputs.is_some() && (board_without_support || self.race_transfer.waiting_for_support()) {
            return self.open_transfer_coast_for_support(now, natural);
        }
        if board_without_support {
            self.begin_recovery_hold("open_board_ahead_without_second_support", now, control);
            return self.result(now);
        }
        self.natural_steering_target = Some(natural);
        self.steering_target = self.open_right_gate(natural);
        self.reason = if channel.is_some() { "open_transfer_channel_entry".into() } else { "open_transfer_reversed_axis_hold".into() };
        self.slew(now);
        self.result(now)
    }

    fn open_transfer_coast_for_support(&mut self, now: f64, natural: i64) -> V {
        // y62 slid about1.35m while the generic recovery held the wheel at
        // neutral. This is a geometry wait with fresh scans: coast along the
        // current channel and hand over as soon as the tracker confirms.
        self.race_transfer.coast_for_support();
        self._transfer_motor = NEUTRAL;
        self.open_feedback.set("transfer_motor", NEUTRAL);
        self.open_feedback.set("waiting_for_second_support", true);
        self.natural_steering_target = Some(natural);
        self.steering_target = self.open_right_gate(natural);
        self.reason = "open_transfer_coast_awaiting_second_support".into();
        self.slew(now);
        self.result(now)
    }

    fn second_loop_response_motion(&self, now: f64) -> Option<(f64, f64)> {
        self.race_inputs.map(|input| {
            let rate = input.yaw_rate.filter(|rate| rate.is_finite())
                .unwrap_or(if self.compass.rate.is_finite() { self.compass.rate } else { 0. });
            let speed = self.race_transfer.control_speed(now, input.forward_integral)
                .or_else(|| self.race_light.entry_motion.speed(now, input.forward_integral))
                .or_else(|| self.race_surface_speed.speed(now, input.forward_integral))
                .unwrap_or(OPEN_PREDICT_SPEED_MPS);
            (rate, speed)
        })
    }

    /// _open_second_loop_update(scan, now, control, adopted).
    pub fn open_second_loop_update(&mut self, scan: &V, now: f64, control: &V, adopted: bool) -> V {
        self._second_plan_pending = None;
        if !adopted && !self.route_adopted(control, now) {
            return self.result(now);
        }
        let heading = self.compass.current(scan);
        let progress = heading.map(|h| PI - h);
        if self.field_map.passed_route_mark(2) && progress.is_some_and(|p| p >= PI - open_exit_margin_rad()) {
            return self.open_second_pass(scan, now, control, "compass_heading_reversed_in_loop");
        }
        let target = self.second_target.clone();
        let pose = self.response_pose();
        // The lidar heading slope can still show a right turn after the wheels
        // have unwound. Only cone-two approach prediction uses the current IMU
        // yaw; the light-entry consumer below retains its own original pose.
        let loop_motion = self.second_loop_response_motion(now);
        let loop_pose = loop_motion.map_or(pose, |(rate, speed)| self.response_pose_with_speed(rate, speed));
        let id = self.second_track_id.clone();
        let mut lp = self.open_loop_geometry(scan, &target, &id, -1, PI, Some(loop_pose));
        if lp.is_none() {
            self.transfer_drive(scan, now, None, self.servo);
            if self.field_map.passed_route_mark(2) && progress.is_some_and(|p| p >= PI - open_late_exit_rad()) {
                return self.open_second_pass(scan, now, control, "support_lost_near_heading_reversal");
            }
            if self._open_lost_since.is_none() {
                self._open_lost_since = Some(now);
            }
            if now - self._open_lost_since.unwrap() < OPEN_LOST_HOLD_S {
                self.steering_target = self.servo;
                self.natural_steering_target = Some(self.servo);
                self.reason = "open_second_loop_missing_frame_hold".into();
                self.slew(now);
                return self.result(now);
            }
            self.begin_recovery_hold("open_second_support_lost", now, control);
            return self.result(now);
        }
        self._open_lost_since = None;
        if self.race_inputs.is_some() {
            lp.set("response_yaw_source", if self.race_inputs.and_then(|i| i.yaw_rate).filter(|rate| rate.is_finite()).is_some() { "calibrated_imu" } else { "lidar_compass" });
            lp.set("response_speed_mps", loop_motion.map(|(_, speed)| speed));
            lp.set("response_control", if lp.get("pursuit_mode").os() == Some("approach_line") {
                "mean_curvature_over_response" } else { "current_path" });
        }
        self.open_loop = lp.clone();
        if self.race_inputs.is_some() {
            let passage = if self.use_field_guidance() && self.field_map.lidar_velocity_fix(scan) {
                crate::race_field_map::national_cones().zip(crate::race_field_map::path_anchors())
                    .map(|([_,_,left],[_,lane,_])| left.y_m-crate::race_field_map::cone_base_half()-lane.1)
            } else { None };
            self.race_transfer.tight_entry = passage.or_else(||lp.get("free_m").get("-90").of())
                .and_then(crate::race_transfer::passage_entry_mps);
        }
        // All approach forms carry the geometric distance, including
        // tangent_to_circle (y89 seq142/143 still had .875/.674 m left).
        // The circle itself reports zero; a mode label must not erase distance.
        let remaining = lp.idx("before_tangent_point_m").of();
        self.transfer_drive(scan, now, remaining, lp.idx("target_pwm").i());
        if self.race_inputs.is_some()
            && progress.is_some_and(|p| p >= 1.50)
            && remaining.is_some_and(|d| d <= 0.05)
        {
            self._transfer_motor = 1590;
        }
        let earliest = if self.race_inputs.is_some() { LIGHT_GATE_HANDOFF_PROGRESS_RAD } else { OPEN_LIGHT_HANDOFF_PROGRESS_RAD };
        if let Some(p) = progress
            && p >= earliest
        {
            let heading = heading.unwrap();
            // With the divider's end close, the right turn must end before heading 90 degrees: wheels
            // answer about .3 s late, 40 degrees of yaw at 2.5 rad/s, and the car needs to leave the
            // loop already pointing at the entry gate.
            if let Some((lane, _, _, pursuit_pwm_v)) = self.open_light_pursuit(scan, heading, Some(pose), None)
                .filter(|(lane, ..)| p >= OPEN_LIGHT_HANDOFF_PROGRESS_RAD || lane.get("entry_gate").is_true()) {
                if self.race_inputs.is_some() {
                    self.light_line_ahead(scan, heading, &lane, now);
                }
                let kappa = (NEUTRAL - self.servo) as f64 / ROUTE_PWM_PER_CURVATURE;
                let remaining_lateral =
                    if kappa > 0. && 0. <= heading && heading <= PI / 2. { Some((1. - heading.pcos()) / kappa) } else { None };
                let reaches_lane = remaining_lateral.is_some_and(|r| r >= lane.idx("center_lateral_m").f());
                if pursuit_pwm_v >= lp.idx("target_pwm").i() || reaches_lane {
                    let basis = if reaches_lane { "adopted_arc_reaches_light_lane" } else { "light_lane_pursuit_needs_less_right" };
                    if self.field_map.passed_route_mark(2) { return self.open_second_pass(scan, now, control, basis); }
                }
            }
        }
        let t = lp.idx("target_pwm").i();
        let mut t = self.wall_turn_command(scan, now, -1, &target).map_or(t, |wall| t.min(wall));
        // Real-car 2026-11-25 Runs #2/#3: prevent small right-steering relaxation (+3..+65 PWM)
        // in second_loop from flipping the chassis ±40 PWM backlash compensator back toward straight.
        if self.race_inputs.is_some()
            && self.servo < NEUTRAL
            && t > self.servo
            && t < self.servo + 65
            && remaining.is_none_or(|d| d <= 0.60)
        {
            t = self.servo;
        }
        if self.wall_turn.stop_pushing() {
            self._transfer_motor = NEUTRAL;
        }
        self.natural_steering_target = Some(t);
        self.steering_target = self.open_right_gate(t);
        self.reason = "open_second_loop".into();
        self.slew(now);
        self.result(now)
    }

    /// _open_second_pass(scan, now, control, basis).
    fn open_second_pass(&mut self, scan: &V, now: f64, control: &V, basis: &str) -> V {
        if self.race_inputs.is_some() {
            self.race_light.entry_tracker = self.second_tracker.clone();
            if matches!(self.race_light.phase, crate::race_light::LightRoll::Cruise) {
                self.race_light.phase = crate::race_light::LightRoll::Hold;
            }
        }
        self.second_pass_evidence = dict! {
            "source_seq" => scan.idx("seq").clone(), "source_at_ms" => scan.idx("at_ms").clone(),
            "received_at" => scan.idx("received_at").clone(), "track_id" => self.second_track_id.clone(), "basis" => basis,
            "compass" => self.compass.evidence.clone(), "loop" => self.open_loop.clone(),
            "semantic_class" => "unknown", "physical_cone_pass_certified" => false, "swept_path_certified" => false,
        };
        self.route_stage = "light_entry";
        if self.race_inputs.is_some() {
            self.lane_motor = START_LAUNCH_MOTOR;
        }
        self.light_since = Some(now);
        self.light_turn_started = Some(now);
        self.open_reset_loop(None);
        let e = self.second_pass_evidence.clone();
        self.route_event("second_pass", scan, control, e);
        self.steering_target = self.servo;
        self.natural_steering_target = Some(self.servo);
        self.reason = "open_second_pass_keep_command".into();
        self.result(now)
    }

    /// _open_lane_target(scan, heading).
    fn open_lane_target(&mut self, scan: &V, heading: f64) -> V {
        let u = ((-heading).pcos(), (-heading).psin());
        let n = (-u.1, u.0);
        let mut walls: Vec<Board> = Vec::new();
        let wc = scan.get("wall_candidates");
        let empty: [V; 0] = [];
        let items: &[V] = if wc.truthy() { wc.l() } else { &empty };
        for wall in items {
            if !valid_wall(wall)
                || wall.idx("support_span_m").f() < OPEN_LANE_MIN_SPAN_M
                || (fmod(wall.idx("heading_left_rad").f() + heading + PI / 2., PI) - PI / 2.).abs() > open_lane_parallel_rad()
            {
                continue;
            }
            let ends: Vec<(f64, f64)> = [wall.idx("support_start_left_m"), wall.idx("support_end_left_m")]
                .iter()
                .map(|p| (p.idx("x_m").f(), p.idx("y_m").f()))
                .collect();
            let mut along: Vec<f64> = ends.iter().map(|p| u.0 * p.0 + u.1 * p.1).collect();
            sort_floats(&mut along);
            walls.push(Board {
                lateral: fsum_py(ends.iter().map(|p| n.0 * p.0 + n.1 * p.1)) / 2.,
                along: (along[0], along[1]),
                source: "native_wall",
            });
        }
        for line in self.scan_axis_lines(scan, heading).iter() {
            walls.push(Board { lateral: line.lateral_m, along: line.along_m, source: line.source });
        }
        let outer_candidates: Vec<&Board> =
            walls.iter().filter(|w| w.lateral > SIDE_BODY_EXTENT_M && w.along.1 > FRONT_BODY_EXTENT_M).collect();
        let Some(oi) = argmax_first(&outer_candidates, |w| w.lateral) else { return V::None };
        let outer = outer_candidates[oi].clone();
        let inner_candidates: Vec<&Board> = walls
            .iter()
            .filter(|w| {
                outer.lateral - OPEN_LANE_WIDTH_M.1 <= w.lateral
                    && w.lateral <= outer.lateral - OPEN_LANE_WIDTH_M.0
                    && w.along.1 > FRONT_BODY_EXTENT_M
            })
            .collect();
        let inner = argmax_first(&inner_candidates, |w| w.lateral).map(|i| inner_candidates[i].clone());
        let prior = if self._start_lane_width.is_num() { self._start_lane_width.f() } else { OPEN_LANE_WIDTH_M.0 };
        let width = match &inner {
            Some(i) => outer.lateral - i.lateral,
            None => prior,
        };
        dict! {
            "outer_lateral_m" => outer.lateral, "outer_source" => outer.source,
            "inner_lateral_m" => inner.as_ref().map(|i| i.lateral),
            "inner_source" => inner.as_ref().map(|i| i.source),
            "inner_start_along_m" => inner.as_ref().map(|i| i.along.0),
            "width_m" => width, "width_source" => if inner.is_some() { "measured" } else { "start_lane_prior" },
            "center_lateral_m" => outer.lateral - width / 2., "walls" => walls.len(),
        }
    }

    /// The light divider's near end, (along, lateral) on the lane axis: the closest return ahead on
    /// the car's left in the band a lane's width below the outer wall, with a run of returns behind it.
    fn light_divider_corner(&self, scan: &V, heading: f64, outer: f64) -> Option<(f64, f64)> {
        let (c, s) = ((-heading).pcos(), (-heading).psin());
        let floats = Self::ranges_floats(scan);
        let band = outer - OPEN_LANE_WIDTH_M.1..=outer - OPEN_LANE_WIDTH_M.0;
        let mut points: Vec<(f64, f64)> = scan_points(&floats, LIGHT_ENTRY_CORNER_REACH_M).iter()
            .map(|&(x, y)| (c * x + s * y, -s * x + c * y))
            .filter(|&(along, lateral)| along > FRONT_BODY_EXTENT_M && lateral > SIDE_BODY_EXTENT_M && band.contains(&lateral))
            .collect();
        points.sort_by(|a, b| a.0.total_cmp(&b.0));
        points.iter().copied().find(|&(along, lateral)| {
            points.iter().filter(|&&(a, l)| a > along && a <= along + LIGHT_ENTRY_CORNER_RUN_M && (l - lateral).abs() <= LIGHT_ENTRY_CORNER_BAND_M).count()
                >= LIGHT_ENTRY_CORNER_MIN_POINTS
        })
    }

    /// _open_light_pursuit(scan, heading, pose, lateral): (lane, point, curvature, pwm).
    pub fn open_light_pursuit(
        &mut self,
        scan: &V,
        heading: f64,
        pose: Option<(f64, f64, f64, f64)>,
        lateral: Option<f64>,
    ) -> Option<(V, (f64, f64), f64, i64)> {
        let following_center = lateral.is_none();
        let mut lane = self.open_lane_target(scan, heading);
        let mut beam_along = None;
        let national_board_speed = (self.use_field_guidance()
            && crate::race_field_map::national_cones().is_some()
            && self.field_map.lidar_velocity_fix(scan))
            .then(|| self.field_map.body_speed(scan)).flatten();
        if self.use_field_guidance() && matches!(self.route_stage, "light_entry" | "light_lane") {
            let mapped = self.field_map.finish_lane(scan);
            let entering_with_fix = self.route_stage == "light_entry" && self.field_map.two_measured_axes(scan);
            if entering_with_fix || (self.route_stage == "light_lane" && national_board_speed.is_some()) {
                beam_along = mapped.get("inner_start_along_m").of()
                    .map(|tip| tip - crate::race_field_map::beam_spacing());
            }
            // A sightline across the open field can be mislabeled as the outer
            // channel wall. A single side also carries the start-lane width
            // assumption while a turning scan is being projected onto this lane.
            if mapped.is_some()
                && (lane.is_none()
                    || (entering_with_fix && lane.get("width_source").os() == Some("start_lane_prior"))
                    || lane
                        .get("center_lateral_m")
                        .of()
                        .zip(mapped.get("center_lateral_m").of())
                        .is_some_and(|(a, b)| (a - b).abs() > 0.35))
            {
                lane = mapped;
            }
        }
        if lane.is_none() {
            return None;
        }
        let u = ((-heading).pcos(), (-heading).psin());
        // Race: steer along the board-defined lane. y85's turning scan put
        // both inferred legs to the right and latched a false -0.15m shift.
        // The lamp observation still locates the longitudinal stopping plane.
        let lateral = lateral.unwrap_or_else(|| {
            let centre = lane.idx("center_lateral_m").f();
            if self.race_inputs.is_none() && self.light_stop_active() && heading.abs() <= light_center_max_heading_rad() {
                centre + self._light_center_shift_m
            } else {
                centre
            }
        });
        let start0 = lane.idx("inner_start_along_m").of();
        // Rule-range simulation: with the divider starting close past the cone, a straight line to
        // the lane centre beyond its start ran below the divider's end (1 % finished within .25 m).
        // The fitted divider line is often missing here: while the car still yaws fast the scan's
        // twist spreads it beyond the line band, so the near end comes from the raw returns.
        let gate = if self.race_inputs.is_some() { self.light_divider_corner(scan, heading, lane.idx("outer_lateral_m").f()) } else { None };
        // Where along the lane axis the car aims from this offset, and whether that is the gate.
        let aim = |moved_along: f64, moved_lateral: f64| -> (f64, f64, bool) {
            let start = start0.map(|s| s - moved_along);
            let mut along = match start {
                None => OPEN_LANE_LOOKAHEAD_M.1,
                Some(s) if s <= FRONT_BODY_EXTENT_M => OPEN_LANE_LOOKAHEAD_M.1,
                Some(s) => pmax(OPEN_LANE_PURSUIT_MIN_M, pmin(OPEN_LANE_LOOKAHEAD_M.1, s)),
            };
            along = pmin(along, pmax(OPEN_LANE_LOOKAHEAD_M.0, OPEN_LOOKAHEAD_M + (lateral - moved_lateral).abs()));
            // Align at the first pair of posts. As the nose crosses, lengthen
            // the preview continuously for the remaining straight approach.
            if let Some(beam) = beam_along {
                let nose_gap = beam - moved_along - FRONT_BODY_EXTENT_M;
                let station_lookahead = if nose_gap > 0.0 {
                    nose_gap.max(OPEN_LANE_LOOKAHEAD_M.0)
                } else {
                    OPEN_LANE_LOOKAHEAD_M.0 - nose_gap
                };
                along = along.min(station_lookahead);
                // When still outside the divider, aim to bring the car through its
                // opening if its present heading is carrying it away from the centre.
                if following_center && national_board_speed.is_some() && nose_gap <= 0.0 && lateral * heading.sin() < 0.0
                    && let Some(tip) = start.filter(|tip| *tip > FRONT_BODY_EXTENT_M)
                {
                    along = along.min((tip - FRONT_BODY_EXTENT_M).max(OPEN_LANE_LOOKAHEAD_M.0));
                }
            }
            if let Some((corner, inner)) = gate {
                let s = corner - moved_along;
                // A body strip passing the corner at an angle needs more offset along the normal.
                let rise = inner + LIGHT_ENTRY_GATE_CLEAR_M - moved_lateral;
                let clear = pmin(LIGHT_ENTRY_GATE_CLEAR_M / rise.atan2(s).pcos().max(0.3), lateral - inner);
                if s > LIGHT_ENTRY_GATE_RELEASE_M && s < along && moved_lateral + (lateral - moved_lateral) * s / along < inner + clear {
                    return (s + moved_along, inner + clear, true);
                }
            }
            (along + moved_along, lateral, false)
        };
        let lane_point = |moved_along: f64, moved_lateral: f64| -> (f64, f64) {
            let (aim_along, aim_lateral, _) = aim(moved_along, moved_lateral);
            (aim_along * u.0 - aim_lateral * u.1, aim_along * u.1 + aim_lateral * u.0)
        };
        if let Some((along, _)) = gate {
            lane.set("entry_gate", aim(0., 0.).2);
            lane.set("divider_corner_along_m", along);
        }
        let point = lane_point(0., 0.);
        let (curvature, pwm) = if let Some(input) = self.race_inputs
            && (self.route_stage == "light_entry" || (self.route_stage == "light_lane"
                && (national_board_speed.is_some() || self.field_map.camera_localized(scan)))) {
            // y61: old radar-yaw/cross-neutral selection turned a current
            // right correction into large left commands near the outer board.
            // Use current IMU yaw through the entry and camera-aided straight.
            let yaw = self.race_inputs.and_then(|i| i.yaw_rate).filter(|r| r.is_finite());
            let entry_speed = self.race_light.entry_motion.speed(self.last_now, input.forward_integral);
            let response_rate = yaw.or_else(|| self.compass.rate.is_finite().then_some(self.compass.rate));
            // The second cone can already be outside the lidar's reach. The fresh
            // camera/board pose still measures the moving car in the finish lane.
            let camera_speed = self.field_map.camera_localized(scan)
                .then(|| self.field_map.body_speed(scan)).flatten();
            let response_speed = if response_rate.is_some() {
                entry_speed.or(national_board_speed).or(camera_speed).unwrap_or(OPEN_PREDICT_SPEED_MPS)
            } else { OPEN_PREDICT_SPEED_MPS };
            let response = response_rate.map(|r| self.response_pose_with_speed(r, response_speed)).or(pose);
            let current = pursuit_pwm(point);
            if let Some(response) = response {
                let moved = (response.0*u.0+response.1*u.1, response.1*u.0-response.0*u.1);
                let predicted = pursuit_pwm(in_pose(lane_point(moved.0,moved.1), response));
                // y82: current right 1318 and predicted 1457 averaged to 1388
                // while the car still needed to turn into the lane. Let the
                // prediction strengthen a turn, not release current correction
                // before the observed heading has reached the lane axis.
                let response_heading = wrap(heading + response.2);
                let (curvature, kept_current) = entry_response_curvature(current.0, predicted.0, heading, response_heading,
                    national_board_speed.is_some() && yaw.is_some());
                lane.set("entry_steering_response", dict! {
                    "current_pwm" => current.1, "predicted_pwm" => predicted.1,
                    "current_curvature_per_m" => current.0,
                    "predicted_curvature_per_m" => predicted.0,
                    "selected_curvature_per_m" => curvature,
                    "axis_heading_error_rad" => wrap(-heading),
                    "response_heading_rad" => response_heading,
                    "kept_current_correction" => kept_current,
                    "response_speed_mps" => response_speed,
                    "speed_source" => if response_rate.is_some() && entry_speed.is_some() { "second_cone_motion_plus_short_imu" }
                        else if response_rate.is_some() && national_board_speed.is_some() { "two_axis_lidar_body_speed" }
                        else if response_rate.is_some() && camera_speed.is_some() { "camera_and_board_body_speed" }
                        else { "original_speed_fallback" },
                    "speed_observation" => self.race_light.entry_motion.diagnostics(self.last_now, input.forward_integral),
                    "yaw_source" => if yaw.is_some() { "calibrated_imu" } else if response_rate.is_some() { "lidar_compass" } else { "original_pose_fallback" },
                    "basis" => if kept_current { "current_correction_toward_lane_axis" } else { "mean_curvature_over_response" }
                });
                (curvature, clampi(NEUTRAL+round(ROUTE_PWM_PER_CURVATURE*curvature), nominal_right_limit_pwm(), SERVO_MAX))
            } else { current }
        } else { guarded_pursuit(point, &lane_point, pose, u, false) };
        Some((lane, point, curvature, pwm))
    }

    /// _open_entry_path_hit(scan, point, heading, reach, fallback).
    pub fn open_entry_path_hit(&self, scan: &V, point: (f64, f64), heading: f64, reach: f64, fallback: Option<f64>) -> Option<f64> {
        if !scan.get("ranges").is_list() {
            return fallback;
        }
        let half = SIDE_BODY_EXTENT_M + OPEN_APPROACH_MARGIN_M;
        let limit = reach + FRONT_BODY_EXTENT_M;
        let (px, py) = point;
        let curvature = 2. * py / pmax(1e-6, px * px + py * py);
        let arc_to_point = if curvature.abs() < 1e-3 {
            hypot(px, py)
        } else {
            let radius = 1. / curvature;
            radius.abs() * fmod(if curvature > 0. { px.atan2(radius - py) } else { px.atan2(py - radius) }, 2. * PI)
        };
        let u = ((-heading).pcos(), (-heading).psin());
        let mut best: Option<f64> = None;
        let floats = Self::ranges_floats(scan);
        for (x, y) in scan_points(&floats, limit + 1.) {
            let mut hit = None;
            let (along, offset) = if curvature.abs() < 1e-3 {
                (x, y)
            } else {
                let radius = 1. / curvature;
                let offset = radius.abs() - hypot(x, y - radius);
                let along = radius.abs() * fmod(if curvature > 0. { x.atan2(radius - y) } else { x.atan2(y - radius) }, 2. * PI);
                (along, offset)
            };
            if 0. < along && along <= pmin(limit, arc_to_point) && offset.abs() <= half {
                hit = Some(along);
            } else {
                let (dx, dy) = (x - px, y - py);
                let along = dx * u.0 + dy * u.1;
                if 0. <= along && along <= limit - arc_to_point && (dy * u.0 - dx * u.1).abs() <= half {
                    hit = Some(arc_to_point + along);
                }
            }
            if let Some(h) = hit {
                best = Some(match best {
                    None => h,
                    Some(b) => pmin(b, h),
                });
            }
        }
        best
    }

    /// _open_entry_free_lateral(scan, heading, lane, reach) (round 102).
    pub fn open_entry_free_lateral(&self, scan: &V, heading: f64, lane: &V, reach: f64) -> Option<f64> {
        if !scan.get("ranges").is_list() {
            return None;
        }
        let half = SIDE_BODY_EXTENT_M + OPEN_APPROACH_MARGIN_M;
        let limit = reach + FRONT_BODY_EXTENT_M;
        let u = ((-heading).pcos(), (-heading).psin());
        let floats = Self::ranges_floats(scan);
        let mut blocks: Vec<(f64, f64)> = Vec::new();
        for (x, y) in scan_points(&floats, limit + 1.) {
            let along = x * u.0 + y * u.1;
            if OPEN_LANE_LOOKAHEAD_M.0 <= along && along <= limit {
                let lateral = y * u.0 - x * u.1;
                blocks.push((lateral - half, lateral + half));
            }
        }
        blocks.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.partial_cmp(&b.1).unwrap()));
        let mut gaps: Vec<(f64, f64)> = Vec::new();
        let mut edge = f64::NEG_INFINITY;
        for &(lo, hi) in &blocks {
            if lo > edge {
                gaps.push((edge, lo));
            }
            edge = pmax(edge, hi);
        }
        gaps.push((edge, f64::INFINITY));
        let centre = lane.idx("center_lateral_m").f();
        let width = lane.idx("width_m").f();
        let top = lane.idx("outer_lateral_m").f() - half;
        let (low, high) = (centre - width / 2., pmin(centre + width / 2., top));
        // Python tuple order of (narrow, distance, -hi).
        let less = |a: (bool, f64, f64), b: (bool, f64, f64)| {
            if a.0 != b.0 {
                !a.0 && b.0
            } else if a.1 != b.1 {
                a.1 < b.1
            } else {
                a.2 < b.2
            }
        };
        let mut best: Option<((bool, f64, f64), f64, f64)> = None;
        for &(lo, hi) in &gaps {
            let hi = pmin(hi, top);
            if pmax(lo, low) >= pmin(hi, high) {
                continue;
            }
            let distance = if lo <= centre && centre <= hi { 0. } else { pmin((lo - centre).abs(), (hi - centre).abs()) };
            let key = (hi - lo < OPEN_LANE_SHIFT_MIN_GAP_M, distance, -hi);
            if best.is_none_or(|b| less(key, b.0)) {
                best = Some((key, lo, hi));
            }
        }
        let (_, lo, hi) = best?;
        let span = pmax(0., width - 2. * half);
        let (a, b) = if centre > hi {
            (pmax(lo, hi - span), hi)
        } else if centre < lo {
            (lo, pmin(hi, lo + span))
        } else {
            (pmax(lo, centre - span / 2.), pmin(hi, centre + span / 2.))
        };
        Some((a + b) / 2.)
    }

    /// _open_entry_shift(scan, heading, lane, pose, stop_at, fallback, blocked) (round 102).
    #[allow(clippy::too_many_arguments, clippy::type_complexity)]
    pub fn open_entry_shift(
        &mut self,
        scan: &V,
        heading: f64,
        lane: &V,
        pose: Option<(f64, f64, f64, f64)>,
        stop_at: f64,
        fallback: Option<f64>,
        blocked: f64,
    ) -> Option<((V, (f64, f64), f64, i64), Option<f64>, V)> {
        let lateral = self.open_entry_free_lateral(scan, heading, lane, stop_at)?;
        let moved = self.open_light_pursuit(scan, heading, pose, Some(lateral))?;
        let ahead = self.open_entry_path_hit(scan, moved.1, heading, stop_at, fallback);
        if ahead.is_some_and(|a| a <= stop_at) {
            return None;
        }
        let evidence = dict! {
            "line_lateral_m" => lane.idx("center_lateral_m").clone(), "lateral_m" => lateral,
            "blocked_front_range_m" => blocked, "basis" => "nearest_free_body_strip_along_axis",
        };
        Some((moved, ahead, evidence))
    }

    /// _open_light_lane_entry(scan, heading, lane).
    pub fn open_light_lane_entry(&self, scan: &V, heading: f64, lane: &V) -> V {
        let walls = corridor_walls(scan);
        let inside = lane.idx("inner_lateral_m").is_some()
            && lane.idx("inner_lateral_m").f() <= -(SIDE_BODY_EXTENT_M + OPEN_LANE_INSIDE_MARGIN_M)
            && lane.idx("outer_lateral_m").f() >= SIDE_BODY_EXTENT_M + OPEN_LANE_INSIDE_MARGIN_M
            && lane.idx("inner_start_along_m").f() <= OPEN_LANE_LOOKAHEAD_M.0;
        let fitted = walls.is_some()
            && OPEN_LANE_WIDTH_M.0 <= walls.idx("width_m").f()
            && walls.idx("width_m").f() <= OPEN_LANE_WIDTH_M.1
            && lane.idx("center_lateral_m").f().abs() <= walls.idx("width_m").f() / 2. - SIDE_BODY_EXTENT_M;
        if heading.abs() <= open_lane_entry_heading_rad() && (inside || fitted) {
            return dict! {
                "source_seq" => scan.idx("seq").clone(), "walls" => walls,
                "lane_target" => lane.clone(), "compass_heading_rad" => heading,
                "basis" => if inside { "car_between_outer_board_and_near_divider_lines" } else { "two_parallel_boards_round_car_on_light_lane_line" },
            };
        }
        V::None
    }

    /// _open_light_entry_update(scan, now, control).
    pub fn open_light_entry_update(&mut self, scan: &V, now: f64, control: &V) -> V {
        if !self.route_adopted(control, now) {
            return self.result(now);
        }
        let heading = self.compass.current(scan);
        let pose = self.response_pose();
        let pursuit = match heading {
            None => None,
            Some(h) => self.open_light_pursuit(scan, h, Some(pose), None),
        };
        let Some((mut lane, mut point, mut curvature, mut natural)) = pursuit else {
            self.begin_recovery_hold("open_light_lane_unmeasured", now, control);
            return self.result(now);
        };
        let heading = heading.unwrap();
        let entry = self.open_light_lane_entry(scan, heading, &lane);
        if entry.is_some() && self.race_inputs.is_some() {
            // Process the alignment revolution once in its destination state: don't
            // consume the opening here and omit the braking/settling update there.
            return self.begin_light_lane(scan, now, control, entry);
        }
        let light_ahead = self.light_stop_track(scan, now, control, Some(heading), &lane);
        if entry.is_some() { return self.begin_light_lane(scan, now, control, entry); }
        if self.light_stop_state == Some("waiting") && !self.light_wait(scan, now, control) {
            // Round y2: stopped before the light still in the entry.
            self.natural_steering_target = Some(natural);
            let target = self.open_right_gate(natural);
            self.steering_target = if (target - self.servo).abs() >= LIGHT_WAIT_STEER_DEADBAND_PWM { target } else { self.servo };
            self.reason = "light_stop_waiting_for_green".into();
            self.slew(now);
            return self.result(now);
        }
        let gate_phase = lane.get("entry_gate").is_true();
        let walls = corridor_walls(scan);
        let (axis_ahead, speed, stop_at) = self.open_front_stop(scan);
        let mut ahead = self.open_entry_path_hit(scan, point, heading, stop_at, axis_ahead);
        let mut shift = V::None;
        if let Some(blocked) = ahead.filter(|a| *a <= stop_at)
            && let Some(((l, p, c, n), a, e)) =
                self.open_entry_shift(scan, heading, &lane, Some(pose), stop_at, axis_ahead, blocked)
        {
            (lane, point, curvature, natural, ahead, shift) = (l, p, c, n, a, e);
        }
        self.light_feedback = dict! {
            "source_seq" => scan.idx("seq").clone(), "stage" => "light_entry", "compass_heading_rad" => heading,
            "lane_target" => lane, "pursuit_point_left_m" => round3_list(&[point.0, point.1]),
            "pursuit_curvature_per_m" => curvature, "nominal_target_pwm" => natural, "walls" => walls,
            "front_range_m" => ahead, "axis_front_range_m" => axis_ahead, "speed_mps" => speed,
            "front_stop_range_m" => stop_at, "line_shift" => shift, "swept_path_certified" => false,
        };
        // Race: the fixed range assumes 1.3 m/s; at a standstill it blocked the entry for good.
        let gate_speed = self.race_inputs.and_then(|i| self.race_surface_speed.speed(now, i.forward_integral));
        let stop_at = match gate_speed {
            Some(v) if self.race_inputs.is_some() => pmin(stop_at, FRONT_BODY_EXTENT_M + OPEN_BOARD_GAP_M + v * v / (2. * LANE_START_STOP_DECEL_MPS2) + v * LANE_REACTION_S),
            _ => stop_at,
        };
        let blocked = ahead.is_some_and(|a| a <= stop_at);
        if blocked && self.race_inputs.is_none() {
            self.begin_recovery_hold("open_board_ahead_before_light_lane", now, control);
            return self.result(now);
        }
        if self.light_approaching() {
            // Round y2: the light lane's stop control on the light line drives
            // the motor from the entry on (the coast must start ~2-3 m before).
            let (basis, feedback) = self.light_approach_control(scan, light_ahead, now, control);
            self.lane_feedback = feedback;
            if let Some(basis) = basis {
                self.light_stop_reached(scan, now, control, &basis);
            }
        }
        if self.released_light_entry()
            && let Some(result) = self.update_finish_output(scan, axis_ahead, now, control, None) {
            return result;
        }
        // Race: the neutral hold ran straight on into the outer board or under the divider
        // (rule-range simulation). Coast and keep steering at the lane instead, and take the
        // gate slowly enough that the turn along the lane fits between it and the outer board.
        self.light_entry_coast = self.race_inputs.is_some() && (blocked || (gate_phase && gate_speed.is_none_or(|v| v > LIGHT_ENTRY_GATE_MPS)));
        if self.light_entry_coast && DRIVE_MOTORS.contains(&self.lane_motor) {
            self.lane_motor = NEUTRAL;
        }
        self.natural_steering_target = Some(natural);
        self.steering_target = self.open_right_gate(natural);
        self.reason = "open_light_entry".into();
        self.slew(now);
        self.result(now)
    }
}

/// The entry prediction may anticipate a stronger turn. A weaker or reversed
/// prediction must not dilute correction while the response still leaves the
/// car heading to the same side. Begin unwinding before the predicted crossing,
/// rather than waiting for the measured heading to cross after the actuator lag.
fn entry_response_curvature(current: f64, predicted: f64, heading: f64, response_heading: f64, measured: bool) -> (f64, bool) {
    let (now, future) = (wrap(heading), wrap(response_heading));
    let toward_axis = current * wrap(-heading) > 0.;
    let weakens = current * predicted <= 0. || predicted.abs() < current.abs();
    if toward_axis && weakens && now * future > 0. { return (current, true); }
    if measured && now * future <= 0. && current * predicted < 0. && (now - future).abs() < PI
        && future.abs() > now.abs()
    {
        // Most of the measured steering response lies beyond the straight-ahead
        // crossing. Account for that time when blending the two pursuit commands.
        let weight = future.abs() / (now.abs() + future.abs());
        return (current + weight * (predicted - current), false);
    }
    ((current + predicted) * 0.5, false)
}

/// _guarded_pursuit(point, build, pose, u).
fn guarded_pursuit(
    point: (f64, f64),
    build: &dyn Fn(f64, f64) -> (f64, f64),
    pose: Option<(f64, f64, f64, f64)>,
    u: (f64, f64),
    average: bool,
) -> (f64, i64) {
    let (curvature, pwm) = pursuit_pwm(point);
    let Some(pose) = pose else { return (curvature, pwm) };
    let moved = (pose.0 * u.0 + pose.1 * u.1, pose.1 * u.0 - pose.0 * u.1);
    let predicted = pursuit_pwm(in_pose(build(moved.0, moved.1), pose));
    if average {
        let curvature = (curvature + predicted.0) * 0.5;
        return (curvature, clampi(NEUTRAL + round(ROUTE_PWM_PER_CURVATURE * curvature), nominal_right_limit_pwm(), SERVO_MAX));
    }
    if overshoot_guard(pwm, predicted.1) != pwm { predicted } else { (curvature, pwm) }
}

#[cfg(test)]
mod round106_tests {
    //! Round 106: the second support standing on the transfer axis is the
    //! return ahead; the same frames and Python results as
    //! web/vehicle-console/tests/fixtures/transfer_axis_support_frames.json.
    use super::*;
    use crate::py::parse_json;

    #[test]
    fn measured_lamp_approach_begins_countersteering_before_the_delayed_heading_crossing() {
        let heading = 8.14_f64.to_radians();
        let future = -32.87_f64.to_radians();
        // Field run 30: the two pursuit commands requested opposite wheel angles.
        let (current, predicted) = (-0.68, 0.47);
        assert!(entry_response_curvature(current, predicted, heading, future, true).0 > 0.);
        assert!(entry_response_curvature(current, predicted, heading, future, false).0 < 0.);
        assert_eq!(entry_response_curvature(current, predicted, heading, heading * 0.5, true), (current, true));
    }

    #[test]
    fn the_first_channel_identity_does_not_come_from_outer_wall_fragments() {
        let line = |lateral_m, along_m, points| Line { lateral_m, along_m, points, source: "raw_axis_points" };
        let width = 0.9383104230991111; // y91 start-lane measurement
        // Actual y91 seq123 fits: different fragments of the same outer wall.
        let outer_only = vec![line(2.3482396860948014, (1.139986014801658, 2.07), 15),
            line(2.421, (0.501, 1.195), 14), line(2.483, (-1.87, -0.499), 26)];
        assert!(outer_only.iter().all(|l| !channel_has_lane_width_partner(l, &outer_only, width)));
        // Seq128: the inner board becomes visible at a different lateral.
        let pair = vec![line(1.3076356307592796, (2.4299455093942237, 3.411), 8),
            line(2.097, (-2.572, 2.132), 95)];
        assert!(channel_has_lane_width_partner(&pair[0], &pair, width));
        assert!(!channel_has_lane_width_partner(&pair[1], &pair, width));
        // Translation changes both wall distances, not their identity.
        let moved: Vec<_> = pair.iter().map(|l| line(l.lateral_m + 0.4, l.along_m, l.points)).collect();
        assert!(channel_has_lane_width_partner(&moved[0], &moved, width));
    }

    #[test]
    fn first_loop_release_does_not_skip_a_scan_just_under_one_pwm_interval() {
        let setup = || {
            let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
            m.phase = "drive";
            m.route_stage = "open_transfer";
            m.first_pass_evidence = dict! {};
            m.servo = 1699;
            m.steering_target = NEUTRAL;
            m.last_change = 12.427529751;
            m
        };
        let mut race = setup();
        race.race_inputs = Some(Default::default());
        // y91's first-pass and following scan times. These are actuator
        // scheduling checks, not simulated vehicle positions or outcomes.
        race.slew(12.526298839);
        assert_eq!(race.servo, 1620);
        race.slew(12.631112889);
        assert_eq!(race.servo, 1540);
        race.slew(12.730909575);
        assert_eq!(race.servo, NEUTRAL);
        let mut ordinary = setup();
        ordinary.slew(12.526298839);
        assert_eq!(ordinary.servo, 1699);
    }

    #[test]
    fn transfer_prediction_does_not_jump_to_the_full_opposite_command() {
        let point = (0.8, -0.15);
        let build = |along: f64, _: f64| (0.8 + along, -0.15);
        let pose = Some((0.65, -0.12, -0.4, 0.3));
        let current = pursuit_pwm(point).1;
        let old = guarded_pursuit(point, &build, pose, (1., 0.), false).1;
        let mean = guarded_pursuit(point, &build, pose, (1., 0.), true).1;
        assert!(current < NEUTRAL && old > NEUTRAL);
        assert!(current < mean && mean < old);
    }

    #[test]
    fn entry_prediction_preserves_axis_correction_and_releases_after_crossing() {
        for (heading, response_heading, current, predicted, expected, held) in [
            (0.7, 0.2, -0.8, -0.2, -0.8, true),
            (-0.7, -0.2, 0.8, 0.2, 0.8, true),
            (0.7, 0.2, -0.8, 0.2, -0.8, true),
            (-0.7, -0.2, 0.8, -0.2, 0.8, true),
            // y85 crossed during the response while still holding full turn.
            (0.5, -0.3, -0.8, 0.4, -0.2, false),
            (-0.5, 0.3, 0.8, -0.4, 0.2, false),
            (0.7, 0.2, -0.8, -1.2, -1.0, false),
            (-0.7, -0.2, 0.8, 1.2, 1.0, false),
            (-0.1, -0.2, -0.8, 0.2, -0.3, false),
            (0.1, 0.2, 0.8, -0.2, 0.3, false),
            (0.0, -0.2, -0.8, 0.2, -0.3, false),
        ] {
            let (selected, kept_current) = entry_response_curvature(current, predicted, heading, response_heading, false);
            assert!((selected - expected).abs() < 1e-12);
            assert_eq!(kept_current, held);
        }
    }

    #[test]
    fn a_missing_transfer_support_coasts_with_steering_without_a_restart_pause() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.race_inputs = Some(Default::default());
        m.entry_kind = Some("lane");
        m.phase = "drive";
        m.route_stage = "open_transfer";
        m.first_pass_evidence = dict! {};
        m.open_feedback = dict! {};
        m.servo = NEUTRAL;
        m._route_center_ack = dict! {"motor" => 1500, "servo" => 1500, "seq" => 10, "tick" => 100};
        let decision = crate::py::py_try(|| m.open_transfer_coast_for_support(1., 1400))
            .expect("rolling transfer coast decision");
        assert_eq!(decision.get("phase").s(), "drive");
        assert_eq!(decision.get("motor").i(), NEUTRAL);
        assert!(decision.get("servo").i() < NEUTRAL);
        assert!(!m.quality_resume_pending);
        assert!(m.neutral_pause_kind.is_none());
        assert_eq!(m.race_transfer.drive(1.1, Some(2.), true, true, 0.6, None, None, None, &m.race_surface).0, NEUTRAL);
        assert!(m.race_transfer.waiting_for_support());
        m.race_transfer.support_handed_over();
        assert!(!m.race_transfer.waiting_for_support());
    }

    fn frames() -> V {
        parse_json(include_str!("../../web/vehicle-console/tests/fixtures/transfer_axis_support_frames.json")).unwrap().idx("frames").clone()
    }

    fn transfer(frame: &V) -> (Maneuver, V) {
        let mut m = Maneuver::new(&V::Float(0.), &V::Float(40.), &V::Int(1670), &V::Bool(true));
        m.entry_kind = Some("lane");
        m.route_stage = "open_transfer";
        let at = frame.idx("at_ms").i() as f64 / 1000.;
        m.compass.heading = Some(frame.idx("compass_heading_rad").f());
        m.compass.rate = 0.;
        m.compass.at_s = Some(at);
        m.compass.measured_at_s = Some(at);
        m.second_target = frame.idx("second_target").clone();
        m.role_distinct_evidence = crate::dict! {"source_seq" => frame.idx("role_distinct_source_seq").clone()};
        let scan = crate::dict! {
            "seq" => frame.idx("seq").clone(), "at_ms" => frame.idx("at_ms").clone(),
            "ranges" => frame.idx("ranges").clone(),
        };
        (m, scan)
    }

    #[test]
    fn the_support_on_the_axis_matures_exactly_as_in_python() {
        let frames = frames();
        assert_eq!(frames.l().len(), 4);
        for frame in frames.l() {
            let (m, scan) = transfer(frame);
            let python = frame.idx("python");
            let stop = python.idx("stop_at").f();
            let ahead = m.lane_front_range(&scan).unwrap();
            assert_eq!(ahead.to_bits(), python.idx("ahead").f().to_bits());
            let bins: Vec<i64> = frame.idx("second_target").idx("support_bins").l().iter().map(|b| b.i()).collect();
            let board = m.lane_front_range_excluding(&scan, &bins).unwrap();
            assert_eq!(board.to_bits(), python.idx("board_excluding_support").f().to_bits());
            assert!(m.open_second_maturing(&scan, Some(ahead), stop));
            assert!(python.idx("maturing").is_true());
            assert!(!m.open_second_maturing(&scan, Some(stop - OPEN_SECOND_CONFIRM_GRACE_M), stop));
            assert!(python.idx("maturing_at_grace_end").is_false());
        }
    }
}

#[cfg(test)]
mod second_response_tests {
    use super::*;

    #[test]
    fn second_approach_projects_measured_cone_speed_over_the_response() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.servo = NEUTRAL;
        let input = crate::motion_sensors::RaceInputs { yaw_rate: Some(0.), forward_integral: Some(0.) };
        m.race_inputs = Some(input);
        let scan = |seq: i64, at: f64| dict! {"seq" => seq, "at_ms" => (at*1000.) as i64, "received_at" => at};
        m.race_light.entry_motion.observe(&scan(1, 1.0), 1.0, &1.into(), (3.0, -0.8), input);
        m.race_light.entry_motion.observe(&scan(2, 1.1), 1.1, &1.into(), (2.78, -0.8), input);
        let (yaw, speed) = m.second_loop_response_motion(1.1).unwrap();
        assert!((speed-2.2).abs() < 1e-9);
        let predicted = m.response_pose_with_speed(yaw, speed);
        let old = m.response_pose_with_rate(yaw);
        assert!((predicted.0-2.2*predicted.3).abs() < 1e-9);
        assert!(predicted.0-old.0 > 0.25);
    }
}
