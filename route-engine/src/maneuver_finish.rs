//! Terminal board control: release launch, predicted coast and the single ESC brake.
//! The live approach to a traffic light has its own controller and speed history.
use crate::dict;
use crate::helpers::*;
use crate::maneuver::*;
use crate::maneuver_post::fit_value;
use crate::motion_sensors::ESC_COAST_DELAY_S;
use crate::py::*;

#[derive(Clone, Debug, Default)]
pub(crate) struct FinishControl {
    pub board: Option<crate::race_end_board::EndBoard>,
    pub board_chord: Option<bool>,
    pub board_from_survey: bool,
    pub race_brake: crate::race_light_brake::LightBrake,
    pub ranges: crate::motion_sensors::RangeHistory,
    pub last_speed: Option<(f64, f64)>,
    pub launch_until: Option<f64>,
    pub launch_from: Option<f64>,
    pub brake_since: Option<f64>,
    pub brake_end: Option<f64>,
    pub pulse: i64,
    pub creeping: bool,
    pub creeps: i64,
    // Long recoveries with room for a full kick do not spend a short zone correction.
    near_finish_pullups: i64,
    /// Round y35: the IMU's forward integral at the light release (the car stood).
    pub imu_zero: Option<f64>,
    pullup_imu_zero: Option<f64>,
    pullup_map_start: Option<(f64, f64)>,
    /// Round y37: the IMU speed of the last moments, its offset from the lidar slope,
    /// and the one 1550 hold of the coast plan.
    pub imu_history: Vec<(f64, f64)>,
    pub imu_bias: Option<f64>,
    pub holding: bool,
    /// Round y38: the single brake's deceleration on the IMU, once it has acted.
    pub brake_decel: Option<f64>,
}

#[cfg(test)]
mod continuous_race_tests {
    use super::*;

    #[test]
    fn recorded_y99_end_board_does_not_trigger_the_side_return_false_brake() {
        let fixture = parse_json(include_str!("../../web/vehicle-console/tests/fixtures/y99_finish_false_brake.json")).unwrap();
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.phase = "drive";
        m.route_stage = "light_lane";
        m.entry_kind = Some("lane");
        m.light_stop_state = Some("released");
        m.light_stop_evidence = dict! {"go" => true};
        m.race_inputs = Some(Default::default());
        for (i, frame) in fixture.idx("frames").l().iter().enumerate() {
            let scan = frame.idx("scan");
            let now = scan.idx("received_at").f() + 0.01;
            let at = scan.idx("at_ms").f() / 1000.;
            m.compass.heading = frame.idx("heading_rad").of();
            m.compass.at_s = Some(at);
            m.compass.measured_at_s = Some(at);
            m.race_inputs.as_mut().unwrap().forward_integral = frame.idx("imu_speed_mps").of();
            if i == 0 {
                m.finish.ranges = vec![(at-0.2, now-0.2, 3.2)];
                m.finish.last_speed = Some((now-0.2, 2.3));
                m.prepare_finish_release(scan, now);
                assert!(m.finish.ranges.is_empty());
                assert!(m.finish.last_speed.is_none());
                assert!(m.finish_board_range(scan).unwrap() - frame.idx("old_front_m").f() > 0.7);
            }
            let (_, feedback) = m.finish_control(scan, frame.idx("old_front_m").of(), now, None);
            if scan.idx("seq").i() == 294 {
                assert_ne!(m.lane_motor, LANE_BRAKE_MOTOR);
                assert_eq!(feedback.get("distance_reference").os(), Some("multi_return_end_board_plane"));
                assert!(feedback.get("fused_speed_mps").f() < frame.idx("old_fused_speed_mps").f());
                return;
            }
        }
        panic!("recorded brake-trigger frame was not exercised");
    }

    #[test]
    fn race_finish_launches_then_uses_a_moving_hold_and_one_brake() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.phase = "drive";
        m.route_stage = "light_lane";
        m.light_stop_state = Some("released");
        m.light_stop_evidence = dict! {"go" => true};
        m.race_inputs = Some(crate::motion_sensors::RaceInputs { forward_integral: Some(0.), ..Default::default() });
        m.finish.imu_zero = Some(0.);
        m.finish.launch_from = Some(1.);
        m.finish.launch_until = Some(2.);
        m.finish.ranges = vec![(0.7, 0.7, 4.), (0.8, 0.8, 4.), (0.9, 0.9, 4.)];
        let step = |m: &mut Maneuver, seq: i64, at: f64, ahead: f64| {
            m.compass.heading = Some(0.);
            m.compass.at_s = Some(at);
            m.compass.measured_at_s = Some(at);
            let mut ranges = vec![V::Float(4.); 360];
            for i in -12_i64..=12 {
                ranges[i.rem_euclid(360) as usize] = V::Float(ahead / (i as f64).to_radians().cos());
            }
            let scan = dict! {"seq" => seq, "at_ms" => (at * 1000.) as i64,
                "received_at" => at, "ranges" => V::list(ranges)};
            m.finish_control(&scan, Some(ahead), at, None)
        };
        step(&mut m, 10, 1., 4.);
        assert_eq!(m.lane_motor, LIGHT_LAUNCH_MOTOR, "1530 is not a standstill launch");
        m.finish.launch_until = None;
        m.finish.launch_from = None;
        m.finish.ranges.clear();
        m.race_inputs.as_mut().unwrap().forward_integral = Some(1.6);
        // Front clearance is the measured range minus the 0.20 m nose.
        step(&mut m, 20, 2., 1.38);
        assert_eq!(m.lane_motor, RACE_CRUISE_MOTOR);
        step(&mut m, 22, 2.2, 1.06);
        assert_eq!(m.lane_motor, LANE_BRAKE_MOTOR);
        m.race_inputs.as_mut().unwrap().forward_integral = Some(1.45);
        step(&mut m, 24, 2.4, 0.80);
        assert_eq!(m.lane_motor, LANE_BRAKE_MOTOR, "rolling brake stays continuous");
    }

    #[test]
    fn switching_between_plane_and_chord_resets_finish_range_history_and_gap_fusion() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.phase = "drive";
        m.route_stage = "light_lane";
        m.light_stop_state = Some("released");
        m.light_stop_evidence = dict! {"go" => true};
        m.race_inputs = Some(crate::motion_sensors::RaceInputs { forward_integral: Some(0.), ..Default::default() });
        m.finish.imu_zero = Some(0.);
        let make_scan = |seq: i64, at: f64, ahead: f64, bowed: bool| {
            let mut ranges = vec![V::Float(4.); 360];
            if bowed {
                // 1 m corridor with corners at `ahead` and bowed middle 0.25 m farther.
                for i in 0..360_i64 {
                    let ang = (i as f64).to_radians();
                    let side = 0.5 / ang.sin().abs().max(1e-9);
                    let end = if ang.cos() > 0. {
                        (ahead + 0.25) / (ang.cos() + 0.45 * ang.sin().abs())
                    } else {
                        12.
                    };
                    ranges[i as usize] = V::Float(side.min(end));
                }
            } else {
                // Only flat front plane (no side walls -> corner chord returns None, falls back to plane).
                for i in -12_i64..=12 {
                    ranges[i.rem_euclid(360) as usize] = V::Float((ahead + 0.25) / (i as f64).to_radians().cos());
                }
            }
            dict! {"seq" => seq, "at_ms" => (at * 1000.) as i64, "received_at" => at, "ranges" => V::list(ranges)}
        };
        m.compass.heading = Some(0.);
        for (idx, (seq, at, ahead, v)) in [(10, 1.0, 3.20, 1.4), (11, 1.1, 3.06, 1.5), (12, 1.2, 2.91, 1.6)].into_iter().enumerate() {
            m.compass.at_s = Some(at);
            m.compass.measured_at_s = Some(at);
            m.race_inputs.as_mut().unwrap().forward_integral = Some(v);
            let scan = make_scan(seq, at, ahead, false);
            let (_, fb) = m.finish_control(&scan, None, at, None);
            assert_eq!(fb.get("distance_reference").os(), Some("multi_return_end_board_plane"));
            if idx == 2 {
                assert!(m.finish.ranges.len() >= 3);
            }
        }
        // Now switch to bowed corner-chord scan (~25 cm closer than plane): must reset range history
        // instead of creating a fake speed spike and poisoning imu_bias.
        m.compass.at_s = Some(1.3);
        m.compass.measured_at_s = Some(1.3);
        m.race_inputs.as_mut().unwrap().forward_integral = Some(1.7);
        let chord_scan = make_scan(13, 1.3, 2.74, true);
        let (_, fb) = m.finish_control(&chord_scan, None, 1.3, None);
        assert_eq!(fb.get("distance_reference").os(), Some("side_end_corner_chord"));
        assert_eq!(m.finish.ranges.len(), 1);
        assert!(fb.get("speed_mps").is_none());
        assert!(m.finish.imu_bias.unwrap_or(0.).abs() < 0.15);
    }

    #[test]
    fn far_finish_pullups_leave_the_short_zone_attempts_available() {
        for (prior_short, expected_motor) in [(0, TRIAL_MOTOR), (3, NEUTRAL)] {
            let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
            m.phase = "drive";
            m.route_stage = "light_lane";
            m.light_stop_state = Some("released");
            m.light_stop_evidence = dict! {"go" => true};
            m.race_inputs = Some(crate::motion_sensors::RaceInputs {
                forward_integral: Some(0.), ..Default::default()
            });
            m.finish.imu_zero = Some(0.);
            m.finish.race_brake.begin_stop(1.0);
            assert!(m.finish.race_brake.release_at_rest(2.0));
            m.finish.brake_end = Some(2.0);
            m.finish.creeps = 3;
            m.finish.near_finish_pullups = prior_short;
            m.compass.heading = Some(0.);
            for seq in 1..=7 {
                let at = 2.0 + f64::from(seq) * 0.1;
                m.compass.at_s = Some(at);
                m.compass.measured_at_s = Some(at);
                let mut ranges = vec![V::Float(4.); 360];
                for i in -12_i64..=12 {
                    ranges[i.rem_euclid(360) as usize] = V::Float(0.663/(i as f64).to_radians().cos());
                }
                let scan = dict! {"seq" => i64::from(seq), "at_ms" => (at*1000.) as i64,
                                  "received_at" => at, "ranges" => V::list(ranges)};
                m.finish_control(&scan, Some(0.663), at, Some(NEUTRAL));
            }
            assert_eq!(m.lane_motor, expected_motor);
            assert_eq!(m.finish.near_finish_pullups, if prior_short == 0 {1} else {3});
        }
    }

    #[test]
    fn race_finish_creeps_into_zone_when_stopped_short_after_brake() {
        let mut m = Maneuver::new(&0.0.into(), &40.0.into(), &1670.into(), &true.into());
        m.phase = "drive";
        m.route_stage = "light_lane";
        m.light_stop_state = Some("released");
        m.light_stop_evidence = dict! {"go" => true};
        m.race_inputs = Some(crate::motion_sensors::RaceInputs { forward_integral: Some(0.1), ..Default::default() });
        m.finish.imu_zero = Some(0.);
        // Retire the single brake as already used at t=2.0s.
        let model = crate::race_light_brake::BrakeModel::finish(0.60);
        m.finish.race_brake.observe(1.0, Some(0.80), Some(1.5), Some(0.), 1., 0.60, model, 0.25);
        assert_eq!(m.finish.race_brake.command(1.0, Some(0.)), Some(LANE_BRAKE_MOTOR));
        m.finish.race_brake.observe(2.0, Some(0.53), Some(0.), Some(-1.45), 1., 0.60, model, 0.25);
        assert_eq!(m.finish.race_brake.command(2.0, Some(-1.45)), Some(LANE_BRAKE_MOTOR));
        assert_eq!(m.finish.race_brake.command(2.12, Some(-1.45)), Some(NEUTRAL));
        assert!(m.finish.race_brake.is_used());
        m.finish.brake_end = Some(2.05);
        // Car is standing at gap = 0.53 m (ahead = 0.73 m, rear outside 80 cm finish zone).
        let make_flat = |seq: i64, at: f64, ahead: f64| {
            let mut ranges = vec![V::Float(4.); 360];
            for i in -12_i64..=12 {
                ranges[i.rem_euclid(360) as usize] = V::Float(ahead / (i as f64).to_radians().cos());
            }
            dict! {"seq" => seq, "at_ms" => (at * 1000.) as i64, "received_at" => at, "ranges" => V::list(ranges)}
        };
        m.compass.heading = Some(0.);
        // Build 10 Hz standstill speed history before brake_end + 0.3s settle, then trigger 2-frame creep at 2.4s.
        for (seq, at) in [(20, 2.1), (21, 2.2), (22, 2.3)] {
            m.compass.at_s = Some(at);
            m.compass.measured_at_s = Some(at);
            let scan = make_flat(seq, at, 0.73);
            let (basis, _) = m.finish_control(&scan, Some(0.73), at, None);
            assert!(basis.is_none());
            assert_eq!(m.lane_motor, NEUTRAL);
        }
        // Frame 1 of 2-frame creep after brake_end + 0.3s.
        m.compass.at_s = Some(2.4);
        m.compass.measured_at_s = Some(2.4);
        let (basis, fb1) = m.finish_control(&make_flat(23, 2.4, 0.73), Some(0.73), 2.4, None);
        assert!(basis.is_none());
        assert_eq!(m.lane_motor, TRIAL_MOTOR);
        assert_eq!(fb1.get("creeps").i(), 1);
        m._power_cmd_at = Some(2.4);
        // Frame 2 of 2-frame creep.
        m.compass.at_s = Some(2.5);
        m.compass.measured_at_s = Some(2.5);
        let (basis, _) = m.finish_control(&make_flat(24, 2.5, 0.71), Some(0.71), 2.5, None);
        assert!(basis.is_none());
        assert_eq!(m.lane_motor, TRIAL_MOTOR);
        m._power_cmd_at = Some(2.5);
        // An unacknowledged forward pull-up cannot issue a second brake.
        m.compass.at_s = Some(2.6);
        m.compass.measured_at_s = Some(2.6);
        let (basis, _) = m.finish_control(&make_flat(25, 2.6, 0.65), Some(0.65), 2.6, None);
        assert!(basis.is_none());
        assert_eq!(m.lane_motor, TRIAL_MOTOR);
        assert_eq!(m.finish.pulse, 0);
    }
}

// The single 1300 brake's deceleration: y25-y27 on the IMU .71-.82 m/s2 over the whole
// brake; y34/y38 about .85 once it acts (round y39: the plan's brake point and default).
// 11-04 at 12 V it acts within a scan: y50 1.45 -> .95 m/s over .58 m from the command
// (1.0), y39 1.17 m/s to rest over .75 m (.91), IMU .84 (y45) and .97 (y50).
const LANE_BRAKE_DECEL_MPS2: f64 = 0.95;
const LANE_BRAKE_ONSET_S: f64 = 0.1;
// Round y37: the IMU slope over this much coasting is the coast's own deceleration
// (y36's finish coast: .63 m/s2 where the run's earlier coasts gave .58).
const COAST_SLOPE_S: f64 = 0.4;
const BRAKE_SLOPE_S: f64 = 0.2;
const IMU_HISTORY_S: f64 = 1.;

impl FinishControl {
    pub fn has_launch(&self) -> bool { self.launch_until.is_some() }

    pub fn race_brake_motor(&mut self, now: f64, integral: Option<f64>) -> Option<i64> {
        let motor = self.race_brake.command(now, integral)?;
        if motor == LANE_BRAKE_MOTOR {
            self.brake_end = None;
            self.brake_since.get_or_insert(now);
        } else if self.brake_since.take().is_some() {
            self.brake_end = Some(now);
        }
        self.holding = false;
        Some(motor)
    }
}

impl Maneuver {
    /// The entry continues steering into the lane; a valid light release hands
    /// longitudinal control to the finish planner immediately.
    pub(crate) fn released_light_entry(&self) -> bool {
        self.race_inputs.is_some() && self.route_stage == "light_entry" && self.light_stop_state == Some("released")
    }

    pub(crate) fn light_motor_stage(&self) -> bool {
        self.route_stage == "light_lane"
            || (self.route_stage == "light_entry" && (self.light_stop_active() || self.released_light_entry()))
    }

    pub(super) fn finish_control(&mut self, scan: &V, ahead: Option<f64>, now: f64, applied_motor: Option<i64>) -> (Option<String>, V) {
        self.lane_goal_control(scan, ahead, now, &FINISH_GOAL, applied_motor)
    }

    // Only the legacy console reference uses the original generic light goal.
    pub(super) fn reference_light_goal(&mut self, scan: &V, ahead: Option<f64>, now: f64) -> (Option<String>, V) {
        self.lane_goal_control(scan, ahead, now, &LIGHT_GOAL, None)
    }

    pub(super) fn prepare_finish_wait(&mut self, scan: &V) {
        self.finish.pulse = 0;
        self.finish.creeping = false;
        self.lane_speed(scan, None, 2);
    }

    pub(super) fn prepare_finish_release(&mut self, scan: &V, now: f64) {
        let board = self.finish_board_range(scan);
        let release_stage = self.route_stage == "light_lane" || (self.race_inputs.is_some() && self.route_stage == "light_entry");
        if release_stage && board.is_some_and(|b| b - FRONT_BODY_EXTENT_M >= LIGHT_LAUNCH_MIN_GAP_M) {
            self.finish.launch_until = Some(now + ESC_LAG_S + LIGHT_LAUNCH_S);
            self.finish.launch_from = Some(now);
        }
        self.finish.creeps = 0;
        self.finish.near_finish_pullups = 0;
        self.finish.pullup_map_start = None;
        self.finish.imu_zero = self.race_inputs.and_then(|i| i.forward_integral); // standing at the light
        self.finish.imu_history.clear();
        self.finish.imu_bias = None;
        self.finish.holding = false;
        self.finish.brake_decel = None;
        self.finish.race_brake = Default::default();
        self.finish.board_chord = None;
        self.finish.board_from_survey = false;
        if self.race_inputs.is_some() {
            self.finish.ranges.clear();
            self.finish.last_speed = None;
        }
    }

    fn finish_board_range(&mut self, scan: &V) -> Option<f64> {
        self.finish.board = None;
        if let Some(input) = self.race_inputs {
            let heading = self.compass.current(scan)?;
            let speed = self.finish.race_brake.control_speed(scan.get("received_at").f(), input.forward_integral)
                .or_else(|| self.finish_imu_speed());
            self.finish.board = crate::race_end_board::observe(scan, heading, speed, input.yaw_rate)
                .filter(|b| self.field_map.missing_fraction() <= 0.5 || b.connected_face(scan));
            self.finish.board.map(|b| b.range).or_else(|| crate::race_light::observed_end_wall(scan, heading))
        } else { self.lane_front_range(scan) }
    }

    /// Round y37 (user: 终点 IMU 和雷达复用): the IMU speed since the light release, less
    /// its drift against the lidar slope (the slope stands for the speed half its scan
    /// history ago), and the coast's deceleration on the IMU once it has coasted long enough.
    fn finish_fused(&mut self, now: f64, lidar: Option<f64>, launch: bool) -> Option<(f64, Option<f64>)> {
        let v = self.finish_imu_speed()?;
        let lag = match self.finish.ranges.as_slice() {
            [first, .., last] => (last.0 - first.0) / 2.,
            _ => 0.,
        };
        let h = &mut self.finish.imu_history;
        h.push((now, v));
        while h.first().is_some_and(|f| f.0 < now - IMU_HISTORY_S) {
            h.remove(0);
        }
        let at = |t: f64| h.windows(2).find(|w| w[0].0 <= t && t <= w[1].0)
            .map(|w| if w[1].0 > w[0].0 { w[0].1 + (w[1].1 - w[0].1) * (t - w[0].0) / (w[1].0 - w[0].0) } else { w[0].1 });
        if let (Some(l), Some(then)) = (lidar.filter(|_| !launch && self.finish.ranges.len() >= 4), at(now - lag)) {
            let sample = (l - then).clamp(-1.50, 0.15);
            self.finish.imu_bias = Some(self.finish.imu_bias.map_or(sample, |b| 0.7 * b + 0.3 * sample));
        }
        let coasting = self._power_cmd_at.is_none_or(|p| now - p >= COAST_SLOPE_S + ESC_COAST_DELAY_S)
            && self.finish.brake_since.is_none()
            && self.finish.brake_end.is_none_or(|e| now - e >= COAST_SLOPE_S + ESC_COAST_DELAY_S);
        let decel = at(now - COAST_SLOPE_S).filter(|_| coasting).map(|then| (then - v) / COAST_SLOPE_S).filter(|d| *d > 0.);
        // round y38: the brake's own deceleration, over BRAKE_SLOPE_S once the ESC has braked
        if let Some(since) = self.finish.brake_since.filter(|s| now - s >= ESC_COAST_DELAY_S + BRAKE_SLOPE_S)
            && let Some(then) = at(now - BRAKE_SLOPE_S).filter(|_| now - BRAKE_SLOPE_S >= since + ESC_COAST_DELAY_S)
            && then > v
        {
            self.finish.brake_decel = Some((then - v) / BRAKE_SLOPE_S);
        }
        Some(((v + self.finish.imu_bias.unwrap_or(0.)).max(0.), decel))
    }

    /// Round y37/y38: after the launch, on the fused speed (user: y37's coast-to-target plan
    /// crawled the last .6 m at .4-.7 m/s, 3.99 s from the release; y27 braked from 1.4 m/s to
    /// the stop, 3.50 s): hold 1565 until the brake point (with ESC_COAST_DELAY_S of neutral
    /// before it), then the single 1300; it brakes on while braking to rest ends within the
    /// target band or while a release would coast into the board, else it coasts.
    fn finish_plan_motor(&mut self, gap: f64, v: f64, decel: f64, now: f64, goal: &Goal) -> (i64, f64) {
        let lag = ESC_COAST_DELAY_S;
        let coast_stop = gap - v * lag - v * v / (2. * decel);
        let brake_room = goal.target_gap + v * LANE_BRAKE_ONSET_S + v * v / (2. * LANE_BRAKE_DECEL_MPS2);
        let rested = self._power_cmd_at.is_none_or(|p| now - p >= lag);
        let (motor, holding) = match self.finish.brake_since {
            Some(since) => {
                // round y39: the ESC's onset still to come counts at the present speed
                let onset = v * pmax(0., LANE_BRAKE_ONSET_S - (now - since));
                let brake_stop = gap - onset - v * v / (2. * self.finish.brake_decel.unwrap_or(LANE_BRAKE_DECEL_MPS2));
                // y43 (Codex): a .109 s pulse ended before the ESC onset; hold it through the
                // onset and the IMU slope window. y45/y47: y44's early coast-to-brake latch
                // stopped short (4.10/5.59 s), so the y39 plan is back otherwise. y50: released
                // at 1.20 m (.95 m/s), then a 1.4 s coast and a 1550 creep; braking on while the
                // rest stays inside the zone (whole car in) ends sooner.
                let on = now - since < LANE_BRAKE_MAX_S
                    && (now - since < lag + BRAKE_SLOPE_S
                        || brake_stop <= goal.body_gap || coast_stop < goal.min_gap);
                (if on { LANE_BRAKE_MOTOR } else { NEUTRAL }, false)
            }
            None if self.finish.brake_end.is_none() && gap <= pmax(LANE_BRAKE_START_GAP_M, brake_room) => {
                (if coast_stop < goal.target_gap && rested { LANE_BRAKE_MOTOR } else { NEUTRAL }, false)
            }
            // user 11-04: hold 1565, a value of its own, so the 1560 kick limiter cannot chop it
            None if self.finish.brake_end.is_none() && gap > brake_room + v * lag => (FINISH_HOLD_MOTOR, true),
            None if self.finish.brake_end.is_none() => (NEUTRAL, false), // the neutral before the brake
            // after the brake: only a coast that would stop short of the zone gets a 1550 hold
            None => {
                let hold = coast_stop > goal.target_gap + LANE_TOPUP_BAND_M || self.finish.holding && coast_stop > goal.target_gap;
                (if hold { ROUTE_SLOW_MOTOR } else { NEUTRAL }, hold)
            }
        };
        self.finish.holding = holding;
        (motor, coast_stop)
    }

    /// Round y35: the IMU's forward speed since the light release.
    fn finish_imu_speed(&self) -> Option<f64> {
        let integral = self.race_inputs.and_then(|i| i.forward_integral)?;
        Some((integral - self.finish.imu_zero?).max(0.))
    }

    /// _lane_speed_now(speed, now, onset, offset, decel, accel).
    fn lane_speed_now(&self, speed: f64, now: f64, onset: f64, offset: f64, decel: f64, accel: f64) -> f64 {
        let history = &self.finish.ranges;
        let lag = if history.is_empty() { 0. } else { (history[history.len() - 1].0 - history[0].0) / 2. };
        let mut powered_s = 0.;
        if let Some(cmd_at) = self._power_cmd_at {
            let since = self._power_since.unwrap_or(cmd_at);
            powered_s = pmax(0., pmin(now, cmd_at + offset) - pmax(now - lag, since + onset));
            if let Some(prev_end) = self._power_prev_end {
                powered_s += pmax(0., pmin(pmin(now, prev_end + offset), since + onset) - (now - lag));
            }
        }
        powered_s = pmin(lag, powered_s);
        pmax(0., speed + accel * powered_s - decel * (lag - powered_s))
    }

    /// _lane_worst_gap(gap, speed, now, decel, accel, reaction, push_s, long_lag).
    #[allow(clippy::too_many_arguments)]
    fn lane_worst_gap(&self, gap: f64, speed: f64, now: f64, decel: f64, accel: f64, reaction: f64, push_s: f64, long_lag: f64) -> f64 {
        let mut worst: Option<f64> = None;
        for lag in [LANE_ESC_LAG_MIN_S, long_lag] {
            let (onset, offset) = (lag - LANE_ESC_SKEW_S, lag + LANE_ESC_SKEW_S);
            let mut v = self.lane_speed_now(speed, now, onset, offset, decel, accel);
            if let Some(from) = self.finish.launch_from {
                // round y3: from rest, no faster than the kick's bound while its power has acted
                v = pmin(v, LIGHT_LAUNCH_ACCEL_MAX_MPS2 * pmax(0., now - (from + onset)));
            }
            v += LANE_SPEED_GUARD_MARGIN_MPS;
            let (coast_s, power_s) = self.lane_pipeline(now, onset, offset, push_s);
            // round y20: the launch's peak not capped at LANE_PUSH_MAX_MPS
            let peak_max = if self.finish.launch_from.is_some() { f64::INFINITY } else { LANE_PUSH_MAX_MPS };
            let value = Self::lane_stop_to(gap, v, decel, reaction, coast_s, power_s, accel, peak_max);
            worst = Some(match worst {
                None => value,
                Some(w) => pmin(w, value),
            });
        }
        worst.unwrap()
    }

    /// _lane_stop(gap, speed, decel, reaction, coast_s, power_s, accel).
    fn lane_stop(gap: f64, speed: f64, decel: f64, reaction: f64, coast_s: f64, power_s: f64, accel: f64) -> f64 {
        Self::lane_stop_to(gap, speed, decel, reaction, coast_s, power_s, accel, LANE_PUSH_MAX_MPS)
    }

    /// _lane_stop with its peak_max.
    #[allow(clippy::too_many_arguments)]
    fn lane_stop_to(gap: f64, speed: f64, decel: f64, reaction: f64, coast_s: f64, power_s: f64, accel: f64, peak_max: f64) -> f64 {
        let travel = speed * reaction;
        if speed <= decel * coast_s {
            return gap - travel - speed * speed / (2. * decel);
        }
        let coasted = speed - decel * coast_s;
        let peak = pmin(coasted + accel * power_s, pmax(coasted, peak_max));
        gap - travel - (speed + coasted) / 2. * coast_s - peak * power_s - peak * peak / (2. * decel)
    }

    /// _lane_coast_observe(scan, now, speed) (round y15: the board ahead and behind).
    fn lane_coast_observe(&mut self, scan: &V, now: f64, speed: Option<f64>) {
        let coasting = self.lane_motor == NEUTRAL
            && speed.is_none_or(|s| s >= LANE_SPEED_RESTART_MPS)
            && self.coast_fit_window(now);
        if !coasting {
            self.coast_measure(scan, false, None, None);
            return;
        }
        let front = self.lane_front_range(scan);
        let rear = self.lane_rear_range(scan);
        self.coast_measure(scan, true, front, rear);
    }

    /// _lane_push_observe(now, speed) (round y15).
    fn lane_push_observe(&mut self, now: f64, speed: Option<f64>) {
        let Some((motor, since, mut low, mut end, mut high)) = self._lane_push_probe else {
            return;
        };
        if end.is_none() && self.lane_motor != motor {
            if DRIVE_MOTORS.contains(&self.lane_motor) {
                self._lane_push_probe = None; // turned into another push
                return;
            }
            end = self._power_cmd_at;
        } else if let Some(e) = end
            && (DRIVE_MOTORS.contains(&self.lane_motor) || now - e > LANE_PUSH_PROBE_S)
        {
            self._lane_push_probe = None;
            if let (Some(l), Some(h)) = (low, high)
                && now - e >= LANE_PUSH_PROBE_MIN_S
            {
                let rate = pmax(LANE_PUSH_RATE_MIN_MPS2, (h - l) / (e - since + LANE_PUSH_MIN_S));
                if motor == TRIAL_MOTOR {
                    self._lane_push_rate_strong = Some(rate);
                } else {
                    self._lane_push_rate_slow = Some(rate);
                }
            }
            return;
        }
        if let Some(sp) = speed {
            if now - since <= LANE_PUSH_PROBE_S {
                low = Some(match low {
                    None => sp,
                    Some(l) => pmin(l, sp),
                });
            }
            if end.is_some() {
                high = Some(match high {
                    None => sp,
                    Some(h) => pmax(h, sp),
                });
            }
        }
        self._lane_push_probe = Some((motor, since, low, end, high));
    }

    /// _lane_goal_control(scan, ahead, now, goal): the light lane's
    /// coast/push/kick/creep control toward a line ``ahead`` (the end board,
    /// round y2 also the light line): (basis, feedback).
    fn lane_goal_control(&mut self, scan: &V, ahead: Option<f64>, now: f64, goal: &Goal, applied_motor: Option<i64>) -> (Option<String>, V) {
        let kind = goal.kind;
        let restarted = self.light_stop_evidence.has("go") || self.light_stop_state == Some("passed");
        let after_light = kind == "finish" && restarted;
        let measured_board = after_light && self.race_inputs.is_some();
        let observed = if measured_board {
            self.finish_board_range(scan)
        } else {
            ahead
        };
        let survey = if measured_board && self.use_field_guidance() {
            self.field_map.finish_ahead(scan)
        } else {
            None
        };
        // In a shadowed channel a corner chord can put the end board beyond
        // the surveyed perimeter. Keep closer real returns; a supported map
        // range can advance the existing brake without certifying a stop.
        let map_range = survey.filter(|mapped| {
            observed.is_none_or(|r| {
                let band = if self.finish.board_from_survey { 0.055 } else { 0.13 };
                self.field_map.missing_fraction() > 0.15 && self.field_map.two_measured_axes(scan) && r - mapped > band
            })
        });
        let ahead = map_range.or(observed);
        if measured_board && ahead.is_some() {
            // Bowed end boards differ by ~15-25 cm between corner-chord and center-plane
            // measurements; never difference speeds or blend gap across a reference switch.
            let is_chord = self.finish.board.is_some();
            if self.finish.board_chord.is_some_and(|prev| prev != is_chord)
                || self.finish.board_from_survey != map_range.is_some()
            {
                self.finish.ranges.clear();
                self.finish.last_speed = None;
                self.finish.race_brake.reset_gap_fusion();
            }
            self.finish.board_chord = Some(is_chord);
            self.finish.board_from_survey = map_range.is_some();
        }
        let speed = self.lane_speed(scan, ahead, 2);
        self.lane_coast_observe(scan, now, speed);
        self.lane_push_observe(now, speed);
        let held = self.finish.last_speed;
        let mut speed_known = true;
        let v = if let Some(s) = speed {
            self.finish.last_speed = Some((now, s));
            s
        } else if let Some(h) = held.filter(|h| 0. <= now - h.0 && now - h.0 <= LANE_SPEED_HOLD_S) {
            h.1 + LANE_SPEED_HOLD_MARGIN_MPS
        } else {
            speed_known = false;
            LANE_SPEED_UNKNOWN_MPS
        };
        // Round y35: after a light stop the IMU's speed from that rest (the lidar slope
        // runs behind it, low while the launch pushes and high while the car slows)
        let imu = if kind == "finish" { self.finish_imu_speed() } else { None };
        let launch = self.finish.launch_from.is_some(); // round y18: the launch's powered run (y20: 1600)
        let fused = if kind == "finish" { self.finish_fused(now, speed, launch) } else { None };
        let v = imu.map_or(v, |i| pmax(v, i));
        let gap = ahead.map(|a| a - FRONT_BODY_EXTENT_M);
        let (decel, guard_decel, strong_decel) = self.lane_decels();
        let powered = DRIVE_MOTORS.contains(&self.lane_motor);
        let (aim_coast, aim_power) = self.lane_pipeline(now, LANE_ESC_LAG_NOMINAL_S, LANE_ESC_LAG_NOMINAL_S, 0.);
        let coasting = !powered && self._power_cmd_at.is_none_or(|at| now >= at + ESC_LAG_S + LANE_ESC_SKEW_S);
        // Round y15: after the light the finish's tail lag, its 1560 top-ups and
        // the pushes' measured responses.
        // once no launch power can be left in the ESC pipeline
        // Round y20: the light's approach too (no launch before it).
        let relaxed = kind == "light"
            || after_light
                && (self._lane_topup_motor.is_some() || self._power_cmd_at.is_none_or(|at| now - at >= ESC_LAG_S + LANE_ESC_SKEW_S));
        let long_lag = if relaxed { LANE_FINISH_ESC_LAG_S } else { ESC_LAG_S };
        let strong = self._lane_topup_motor == Some(TRIAL_MOTOR) && self._power_cmd_motor == Some(TRIAL_MOTOR);
        // round y15: the launch's 1560 still acts through its 1550 tail
        let kick = self._power_cmd_motor == Some(TRIAL_MOTOR) && !strong || self.finish.launch_from.is_some();
        let (rate_slow, rate_strong) = (self._lane_push_rate_slow, self._lane_push_rate_strong);
        let mut aim_accel = if strong {
            rate_strong.unwrap_or(LANE_POWER_ACCEL_MPS2)
        } else if launch {
            LIGHT_LAUNCH_ACCEL_MPS2
        } else if kick {
            LANE_POWER_ACCEL_MPS2
        } else {
            rate_slow.unwrap_or(LANE_PUSH_ACCEL_MPS2)
        };
        // The range-only fallback must also account for the actual1570 drive,
        // rather than transporting an accelerating scan with the old1550 rate.
        if after_light && self.race_inputs.is_some() && !launch && !strong
            && let Some(acceleration) = self.race_surface.predicted_drive_accel(
                self._power_cmd_motor.unwrap_or(RACE_CRUISE_MOTOR), Some(v), now) {
            aim_accel = acceleration;
        }
        let strong_accel = match rate_strong {
            None => LANE_KICK_ACCEL_MAX_MPS2,
            Some(r) => pmax(LANE_STRONG_PUSH_ACCEL_MIN_MPS2, LANE_PUSH_RATE_MARGIN * r),
        };
        let late = kind == "finish" && gap.is_some_and(|g| g <= goal.zone_gap); // round y20: the finish's only
        let guard_accel = if strong {
            strong_accel
        } else if launch {
            LIGHT_LAUNCH_ACCEL_MAX_MPS2
        } else if kick {
            LANE_KICK_ACCEL_MAX_MPS2
        } else if late {
            LANE_PUSH_LATE_ACCEL_MAX_MPS2
        } else {
            LANE_PUSH_ACCEL_MAX_MPS2
        };
        let mut v_aim = v;
        if let Some((f, _)) = fused.filter(|_| !launch) {
            // round y36: the speed now, measured, once the launch's power is out; the
            // launch keeps y34's aim (y35's IMU launch cut ended 1600 after .3 s at 12 V,
            // then 1550 top-ups and two creeps: 6.4 s from the release); y37: fused
            v_aim = f;
        } else if speed.is_some() {
            v_aim = self.lane_speed_now(v, now, LANE_ESC_LAG_NOMINAL_S, LANE_ESC_LAG_NOMINAL_S, decel, aim_accel);
        }
        let guard_reaction = if powered { LANE_REACTION_BASE_S } else { LANE_AIM_REACTION_S };
        let (mut stop_gap, mut worst_gap) = (None, None);
        if let Some(g) = gap {
            stop_gap = Some(Self::lane_stop(g, v_aim, decel, if powered { LANE_AIM_REACTION_S } else { 0. }, aim_coast, aim_power, aim_accel));
            worst_gap = Some(self.lane_worst_gap(g, v, now, guard_decel, guard_accel, guard_reaction, 0., long_lag));
        }
        let rest_observed = after_light && self.finish.race_brake.has_braked() && applied_motor == Some(NEUTRAL)
            && self.field_map.sensor_stationary_for(scan, crate::coast::MIN_RECEIVE_STABLE_S);
        let stopped = rest_observed || speed.is_some_and(|s| s < LANE_SPEED_RESTART_MPS);
        let speed_known = speed_known || rest_observed;
        let in_zone = gap.is_some_and(|g| g <= goal.zone_gap);
        let optical_bound = if after_light && observed.is_none() && self.finish.race_brake.has_braked()
            && applied_motor.is_some_and(|p| p <= NEUTRAL) {
            self.field_map.finish_range_bound(scan)
        } else { None };
        let body_in_zone = observed.is_some_and(|r| r - FRONT_BODY_EXTENT_M <= goal.body_gap)
            || optical_bound.zip(survey).is_some_and(|((upper, zone_length), estimate)| {
                let h = self.compass.current(scan).unwrap_or(0.);
                let rear = REAR_BODY_EXTENT_M*h.cos().abs() + SIDE_BODY_EXTENT_M*h.sin().abs();
                upper + rear <= zone_length && estimate + rear <= zone_length
            });
        let kick_room = gap.is_some_and(|g| g >= goal.min_gap + LANE_KICK_TRAVEL_M);
        let rested = self._power_cmd_at.is_none_or(|at| now - at >= LANE_KICK_REST_S);
        let counted_pullups = if after_light && self.race_inputs.is_some() {
            self.finish.near_finish_pullups
        } else { self.finish.creeps };
        // Round 105: the finish creep.
        let creep_room = in_zone
            && !body_in_zone
            && !kick_room
            && gap.unwrap() >= goal.min_gap + goal.creep_travel
            && (counted_pullups < goal.creep_max || !rested);
        // Round y2: the light stop ends stopped only; so does the finish after a
        // restart from a light wait (the launch's own coast fit reads low).
        // Round y20 (rules 2.4.2: 红灯亮起立即停车): after a red frame taken with the front in
        // the light's zone, no power once the whole car is in; with the rear out it only comes in.
        if kind == "light" && in_zone {
            let zone_at = *self._light_zone_at.get_or_insert(now);
            if self._light_frames.last().is_some_and(|f| f.at(2).f() >= LIGHT_RED_MIN_SCORE && f.at(1).f() >= zone_at) {
                self._light_red_hold = true;
            }
        }
        if after_light && self.finish.creeping && body_in_zone && applied_motor == Some(NEUTRAL)
            && (self.field_map.stationary_for(scan, crate::coast::MIN_RECEIVE_STABLE_S)
                || self.field_map.sensor_stationary_for(scan, crate::coast::MIN_RECEIVE_STABLE_S)) {
            self.finish.creeping = false;
            self.finish.pullup_imu_zero = None;
            self.finish.pullup_map_start = None;
        }
        let red_hold = kind == "light" && self._light_red_hold && body_in_zone;
        let mut basis: Option<String> = None;
        if speed_known && stopped && body_in_zone {
            basis = Some(format!("stopped_with_the_whole_car_in_the_{kind}_zone"));
        } else if speed_known && stopped && in_zone && !kick_room && !creep_room {
            basis = Some(if self.finish.creeps != 0 {
                format!("stopped_front_in_{kind}_zone_creeps_used")
            } else {
                format!("stopped_front_in_{kind}_zone_restart_could_reach_the_{}", if kind == "finish" { "board" } else { "line" })
            });
        } else if kind == "light" && gap.is_none() && speed_known && stopped {
            basis = Some("stopped_with_the_light_line_lost_in_the_zone".into());
        } else if kind == "finish"
            && !restarted
            && speed_known
            && coasting
            && !stopped
            && strong_decel.is_some()
            && gap.is_some()
            && stop_gap.unwrap() >= goal.min_gap
            && Self::lane_stop(gap.unwrap(), v_aim, strong_decel.unwrap(), 0., 0., 0., 0.) <= goal.body_gap
        {
            basis = Some("coast_stops_the_whole_car_in_the_finish_zone".into());
        }
        let mut feedback = dict! {
            "front_range_m" => ahead, "front_gap_m" => gap, "speed_mps" => speed, "speed_for_cut_mps" => v,
            "speed_aim_mps" => v_aim, "speed_known" => speed_known,
            "speed_basis" => if kind == "finish" { "closing_rate_on_board_ahead_axis" } else { "closing_rate_on_light_line_axis" },
            "predicted_stop_gap_m" => stop_gap, "worst_stop_gap_m" => worst_gap, "in_finish_zone" => in_zone,
            "whole_car_in_finish_zone" => body_in_zone, "pipeline_power_s" => aim_power,
            "coast_decel_mps2" => decel, "guard_decel_mps2" => guard_decel, "strong_decel_mps2" => strong_decel,
            "coast_decel_se_mps2" => self._lane_coast_decel_se,
            "coast_decel_measured" => self._lane_coast_decel.is_some(), "coast_fit" => fit_value(self._coast_fit),
            "push_rates_mps2" => V::list(vec![V::from(rate_slow), V::from(rate_strong)]),
            "guard_accel_mps2" => guard_accel, "tail_lag_s" => long_lag,
            "motor_before" => self.lane_motor, "swept_path_certified" => false, "traffic_light_vision" => self.light_vision,
            "creep_room" => creep_room, "creeps" => self.finish.creeps, "goal" => kind, "red_hold" => red_hold,
        };
        if let Some((bound, _)) = optical_bound { feedback.set("optical_end_range_upper_m", bound); }
        if measured_board {
            feedback.set("distance_reference", "multi_return_end_board_plane");
            if let Some(board) = self.finish.board {
                feedback.set("distance_reference", "side_end_corner_chord");
                feedback.set("end_board", board.diagnostics());
            }
            if map_range.is_some() {
                feedback.set("distance_reference", "surveyed_end_board_and_localized_pose");
                feedback.set("observed_end_board_range_m", observed);
            }
        }
        if after_light && self.race_inputs.is_some()
            && (self.finish.race_brake.is_active() || self.finish.creeping
                || (!body_in_zone && gap.is_some_and(|g| g > goal.min_gap + goal.creep_travel))) {
            basis = None;
        }
        if basis.is_some() { return (basis, feedback); }
        let launching = self.finish.launch_until.is_some_and(|until| now < until);
        if after_light && let Some(input) = self.race_inputs {
            // User, 11-11: while moving, reduce forward PWM rather than
            // inserting neutral coasts. The measured 1530 cannot launch a car.
            // Keep the existing launch cutoff, then use race cruise/1530 until the
            // finish's own continuous brake. Its boundary also runs at 20 ms.
            let current = fused.map_or(v_aim, |f| f.0);
            let map_speed = if self.field_course_active() && self.field_map.two_measured_axes(scan) {
                self.field_map.axis_speed(scan)
            } else { None };
            // A dip in the IMU integral can understate the
            // closing speed. Project the measured end-board slope through its
            // sampling window using the current command and its measured drag.
            let brake_model = crate::race_light_brake::BrakeModel::finish(decel);
            let raw_board = !self.finish.race_brake.is_used();
            let end_board_speed = self.finish.race_brake.observe_range_speed(now, speed.filter(|_| raw_board),
                &self.finish.ranges, decel, brake_model);
            // Only guard 2-scan corner-chord startup noise; once >= 3 scans establish the board slope,
            // trust the IMU-free lidar speed directly so negative IMU spikes cannot delay finish braking.
            let guarded_board = end_board_speed.map(|eb| {
                if let Some(m) = map_speed {
                    eb.min(m + 0.08)
                } else if self.finish.ranges.len() >= 4 {
                    eb
                } else {
                    eb.min(current + 0.15)
                }
            });
            let mut current = if self.finish.race_brake.is_active()
                && end_board_speed.is_some_and(|eb| eb <= crate::race_light_brake::BRAKE_REST_MPS)
                && map_speed.is_none_or(|m| m <= 0.06)
            {
                end_board_speed.unwrap().max(map_speed.unwrap_or(0.))
            } else {
                [Some(current), map_speed, guarded_board]
                    .into_iter().flatten().fold(0., f64::max)
            };
            let pullup_speed = self.finish.pullup_imu_zero.zip(input.forward_integral)
                .map(|(start, now)| (now-start).max(0.));
            if self.finish.creeping && let Some(v) = pullup_speed {
                current = current.max(v);
            }
            if self.finish.launch_from.is_some() && !launching {
                self.finish.launch_until = None;
                self.finish.launch_from = None;
            }
            let map_pullup = if self.finish.creeping && self.field_map.motion_supported(scan) {
                self.finish.pullup_map_start.zip(self.field_map.longitudinal_position(scan))
                    .zip(map_speed).and_then(|(((at, start), x), v)| {
                        let dt = now - at;
                        (dt > 0. && x-start > LIDAR_RANGE_ALLOWANCE_M).then(|| v.min(2. * (x-start) / dt))
                    })
            } else { None };
            let pullup_measured = [speed, pullup_speed, map_pullup].into_iter().flatten().reduce(f64::max);
            self.finish.race_brake.resume_after_forward(applied_motor, pullup_measured);
            let power_accel = applied_motor.filter(|&pwm| pwm > NEUTRAL).and_then(|pwm| {
                self.race_surface.predicted_drive_accel(pwm, Some(current), now)
                    .or_else(|| if pwm >= START_LAUNCH_MOTOR { Some(5.05) } else if pwm >= 1600 { Some(4.14) } else { Some(1.5) })
            }).unwrap_or(0.).max(0.);
            let power_tail = if self.finish.race_brake.is_active() || self.finish.creeping {
                0.
            } else {
                let delay = 0.056;
                let v_peak = current + power_accel * delay;
                let true_stop = 0.5 * (current + v_peak) * delay + brake_model.distance(v_peak);
                (true_stop - brake_model.stop_travel(current, 0.)).max(0.)
            };
            let target = if self.finish.creeping {
                if observed.is_none() && map_range.is_some() {
                    // The outer edge of the legal zone may still be beyond lidar
                    // range. Use the usual finish stand-off for this moving pull-up.
                    goal.target_gap
                } else { goal.body_gap - LIDAR_RANGE_ALLOWANCE_M }
            } else if observed.is_none() && self.field_map.camera_localized(scan) {
                goal.target_gap + power_tail
            } else { 0.27 + power_tail };
            if self.finish.creeping && current > crate::race_light_brake::BRAKE_REST_MPS
                && gap.is_some_and(|g| g <= target) {
                self.finish.race_brake.begin_stop(now);
            }
            self.finish.race_brake.observe(now, gap, Some(current), input.forward_integral,
                1., decel, brake_model, target);
            if self.finish.race_brake.is_active() && body_in_zone && current <= 0.03 {
                self.finish.race_brake.release_at_rest(now);
            }
            // After an early brake, use measured motion and independently agreeing end ranges
            // to choose the moving pull-up. The normal launch, brake and short trim stay authoritative.
            let moving_pullup = if self.finish.creeping && !body_in_zone && self.field_map.lidar_velocity_fix(scan)
                && observed.zip(survey).is_some_and(|(raw, mapped)| (raw - mapped).abs() < 0.40)
                && gap.zip(pullup_measured).is_some_and(|(g, v)| (0.15..0.85).contains(&v)
                    && g > 1.10 + brake_model.stop_travel(current.max(v), 0.)) {
                if pullup_measured.is_some_and(|v| v < 0.65)
                    && gap.is_some_and(|g| g > 1.55 + brake_model.stop_travel(current, 0.)) {
                    TRIAL_MOTOR
                } else { ROUTE_SLOW_MOTOR }
            } else { ROLLING_HOLD_MOTOR };
            let motor = self.finish.race_brake_motor(now, input.forward_integral).unwrap_or_else(|| {
                if self.finish.race_brake.is_used() {
                    let settled = self.finish.brake_end.is_none_or(|e| now - e >= 0.3);
                    if !self.finish.creeping && settled && speed_known && stopped && rested
                        && !body_in_zone && (creep_room || kick_room) {
                        self.finish.creeping = true;
                        self.finish.pullup_imu_zero = input.forward_integral;
                        self.finish.pullup_map_start = self.field_map.longitudinal_position(scan).map(|x| (now, x));
                        self.finish.creeps += 1;
                        if !kick_room { self.finish.near_finish_pullups += 1; }
                    }
                    if !self.finish.creeping || body_in_zone { NEUTRAL }
                    else if pullup_measured.is_some_and(|v| v >= LANE_SPEED_RESTART_MPS) { moving_pullup }
                    else { TRIAL_MOTOR }
                } else if self.finish.creeping {
                    moving_pullup
                } else if (self.field_map.camera_localized(scan) && !launching)
                    || self.compass.current(scan).is_some_and(|h| wrap(h).abs() > 0.13)
                    || current >= 2.75
                    || gap.is_some_and(|g| g <= 1.80)
                {
                    RACE_CRUISE_MOTOR
                } else if self.finish.launch_from.is_some_and(|t0| now - t0 >= 0.58)
                    || current >= 2.58
                    || gap.is_some_and(|g| g <= 2.00)
                {
                    1600
                } else {
                    LIGHT_LAUNCH_MOTOR
                }
            });
            self.lane_motor = motor;
            self.finish.holding = matches!(motor, 1600 | RACE_CRUISE_MOTOR | ROLLING_HOLD_MOTOR);
            if motor == LANE_BRAKE_MOTOR {
                self.finish.pullup_imu_zero = None;
                self.finish.creeping = false;
                self.finish.pulse = 0;
            }
            self._lane_topup_motor = None;
            feedback.set("motor", motor);
            feedback.set("creeps", self.finish.creeps);
            feedback.set("imu_speed_mps", imu);
            feedback.set("fused_speed_mps", current);
            feedback.set("imu_bias_mps", self.finish.imu_bias);
            feedback.set("plan_holding", self.finish.holding);
            feedback.set("rolling_hold_pwm", ROLLING_HOLD_MOTOR);
            feedback.set("finish_brake_control", self.finish.race_brake.diagnostics());
            feedback.set("brake", V::list(vec![V::from(self.finish.brake_since), V::from(self.finish.brake_end)]));
            return (None, feedback);
        }
        let mut topup_motor: Option<i64> = None; // round y15: this scan's output continues or starts a top-up
        let braking = self.finish.brake_since.is_some();
        let brake = after_light
            && self.finish.brake_end.is_none()
            && gap.is_some()
            && speed.is_some_and(|s| s >= LANE_BRAKE_MIN_MPS)
            && stop_gap.is_some_and(|s| s < goal.target_gap)
            && match self.finish.brake_since {
                Some(since) => now - since < LANE_BRAKE_MAX_S,
                // round y39: y34's 1.2 m again; y38's y35 speed-based start here spent the single
                // brake at 2.54 m in the launch's ESC tail, before the plan below could use it
                None => gap.unwrap() <= LANE_BRAKE_START_GAP_M,
            };
        // Round y37: after the launch the coast plan on the fused speed decides (y36's
        // 1550 pulses, one-frame brake and creep came from the lane's top-up rule)
        let plan = (kind == "finish" && after_light && !launch && !stopped).then_some(()).and(fused).zip(gap);
        let mut plan_stop = None;
        if red_hold {
            self.lane_motor = NEUTRAL; // round y20: in the red with the whole car in: no power
        } else if let Some(((f, coast), g)) = plan {
            let (motor, pred) = self.finish_plan_motor(g, f, coast.unwrap_or(decel), now, goal);
            self.lane_motor = motor;
            plan_stop = Some(pred);
        } else if brake {
            self.lane_motor = LANE_BRAKE_MOTOR; // round y22: the coast would end past the target
        } else if gap.is_none() && kind == "light" {
            self.lane_motor = NEUTRAL; // round y2: no light line this scan: coast
        } else if gap.is_some() && (stop_gap.unwrap() <= goal.target_gap || worst_gap.unwrap() <= goal.min_gap) {
            self.lane_motor = NEUTRAL;
        } else if launching {
            self.lane_motor = LIGHT_LAUNCH_MOTOR; // round y2: the launch after green (y18: 1580, y20: 1600)
        } else if self.finish.launch_until.is_some() && (self.lane_motor == TRIAL_MOTOR || self.lane_motor == LIGHT_LAUNCH_MOTOR) {
            self.lane_motor = ROUTE_SLOW_MOTOR; // the launch goes on at 1550
        } else if speed.is_none() {
            self.lane_motor = ROUTE_SLOW_MOTOR;
        } else if stopped {
            self.lane_motor = if (kick_room || creep_room) && (rested || self.finish.pulse > 0) { TRIAL_MOTOR } else { NEUTRAL };
        } else if self.lane_motor == ROUTE_SLOW_MOTOR || self.lane_motor == TRIAL_MOTOR && strong {
            // the straight, or a push (round y15: also a 1560 top-up), until the coast is aimed
            if self._lane_topup_motor == Some(self.lane_motor) {
                topup_motor = Some(self.lane_motor);
            }
        } else if self.lane_motor == NEUTRAL
            && stop_gap.unwrap() > goal.target_gap + LANE_TOPUP_BAND_M
            && v_aim - decel * LANE_ESC_LAG_NOMINAL_S >= LANE_PUSH_ROLLING_MPS
            // round y19: after the light not while the launch's power may still act
            && (relaxed || !after_light)
        {
            // it would stop short: push again while it rolls (round y15: after the
            // light at 1560 where that push's guard passes, outside the zone)
            let g = gap.unwrap();
            if after_light
                && !late
                && self.lane_worst_gap(g, v, now, guard_decel, pmax(guard_accel, strong_accel), guard_reaction, LANE_STRONG_PUSH_MIN_S, long_lag)
                    > goal.min_gap
            {
                self.lane_motor = TRIAL_MOTOR;
            } else if self.lane_worst_gap(g, v, now, guard_decel, guard_accel, guard_reaction, LANE_PUSH_MIN_S, long_lag) > goal.min_gap {
                self.lane_motor = ROUTE_SLOW_MOTOR;
            } else {
                self.lane_motor = NEUTRAL;
            }
            if self.lane_motor != NEUTRAL {
                topup_motor = Some(self.lane_motor);
                self._lane_push_probe = Some((self.lane_motor, now, speed, None, None));
            }
        } else {
            self.lane_motor = NEUTRAL;
        }
        if self.lane_motor != TRIAL_MOTOR && self.lane_motor != LIGHT_LAUNCH_MOTOR && self.finish.launch_until.is_some() {
            self.finish.launch_until = None; // after the launch: the lane's own pushes and kicks
        }
        // the launch's powered run has ended (round y20: its power out of the ESC pipeline too)
        if self.lane_motor == NEUTRAL && self._power_cmd_at.is_none_or(|at| now - at >= ESC_LAG_S + LANE_ESC_SKEW_S) {
            self.finish.launch_from = None;
        }
        if DRIVE_MOTORS.contains(&self.lane_motor) {
            self._lane_topup_motor = topup_motor;
        }
        if self.lane_motor == LANE_BRAKE_MOTOR {
            if self.finish.brake_since.is_none() {
                self.finish.brake_since = Some(now);
            }
        } else if braking {
            (self.finish.brake_since, self.finish.brake_end) = (None, Some(now)); // round y22: once per run
        }
        let frames = if self.finish.creeping { LANE_CREEP_FRAMES } else { LANE_KICK_FRAMES };
        if self.lane_motor == TRIAL_MOTOR && (launching || topup_motor == Some(TRIAL_MOTOR)) {
            self.finish.pulse = 0;
            self.finish.creeping = false;
        } else if self.lane_motor == TRIAL_MOTOR && self.finish.pulse >= frames {
            self.lane_motor = NEUTRAL;
            self.finish.pulse = 0;
            self.finish.creeping = false;
        } else if self.lane_motor == TRIAL_MOTOR {
            if self.finish.pulse == 0 && !kick_room && creep_room {
                self.finish.creeping = true;
                self.finish.creeps += 1;
            }
            self.finish.pulse += 1;
        } else {
            self.finish.pulse = 0;
            self.finish.creeping = false;
        }
        if imu.is_some() {
            feedback.set("imu_speed_mps", imu);
            feedback.set("fused_speed_mps", fused.map(|f| f.0));
            feedback.set("imu_bias_mps", self.finish.imu_bias);
            feedback.set("coast_decel_imu_mps2", fused.and_then(|f| f.1));
            feedback.set("plan_stop_gap_m", plan_stop);
            feedback.set("plan_holding", self.finish.holding);
            feedback.set("brake_decel_imu_mps2", self.finish.brake_decel);
        }
        feedback.set("motor", self.lane_motor);
        feedback.set("creeps", self.finish.creeps);
        feedback.set("brake", V::list(vec![V::from(self.finish.brake_since), V::from(self.finish.brake_end)]));
        (None, feedback)
    }
}
