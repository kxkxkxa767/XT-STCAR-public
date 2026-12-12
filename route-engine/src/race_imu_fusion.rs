//! Check a calibrated IMU increment against recent independent board motion.
//! Keep a continuous forward integral when a sensor impulse is replaced. This
//! only changes estimated motion; it never accepts, rejects or stops a run.
use crate::motion_sensors::RaceInputs;

#[derive(Clone, Copy, Debug)]
pub struct RadarMotion {
    pub at: f64,
    pub yaw: f64,
    pub speed: f64,
    pub accel: f64,
    pub forward_observed: bool,
    integral: Option<f64>,
}
#[derive(Clone, Debug, Default)]
pub struct Filter {
    pub radar: Option<RadarMotion>,
    forward_radar: Option<RadarMotion>,
    tick: Option<f64>,
    raw_integral: Option<f64>,
    offset: f64,
    last: RaceInputs,
    pub yaw_integral: f64,
    pub integrated_time: f64,
    pub last_gyro_correction: Option<f64>,
    pub yaw_available: bool,
    pub gyro_replaced: bool,
    pub accel_replaced: bool,
    suspect_dv: bool,
    last_raw_yaw: Option<f64>,
    gyro_step: Option<(f64, f64)>,
}
impl Filter {
    pub fn sample(&mut self, raw: RaceInputs, now: f64) -> RaceInputs {
        self.sample_with_straight_feedback(raw, now, false)
    }

    pub fn sample_with_straight_feedback(
        &mut self,
        raw: RaceInputs,
        now: f64,
        steering_near_center: bool,
    ) -> RaceInputs {
        if self.tick == Some(now) {
            return self.last;
        }
        let dt = self.tick.map_or(0., |t| now - t);
        let recent = self
            .radar
            .filter(|r| (0.0..=crate::helpers::SCAN_AGE_S).contains(&(now - r.at)));
        let mut yaw = raw.yaw_rate.filter(|v| v.is_finite());
        self.gyro_replaced = false;
        self.accel_replaced = false;
        if let (Some(w), Some(old)) = (yaw, self.last_raw_yaw) {
            // A 20 ms impulse has two edges. A board/vision rate derived from
            // the intervening pose still contains that impulse. Feeding it back
            // as a new independent measurement can hide a real turn reversal.
            let high_rate = dt > 0. && dt <= 0.055;
            if let Some((since, offset)) = self.gyro_step {
                // A rectangular electrical spike adds an offset. The chassis
                // can really change angular velocity while that offset lasts.
                let edge = w - old;
                let returning = edge * offset < 0. && (edge + offset).abs() < 0.55 * offset.abs();
                if !high_rate || now - since > 0.14 || returning {
                    self.gyro_step = None;
                } else {
                    yaw = Some(w - offset);
                }
            } else if high_rate
                && (w - old).abs() > (if steering_near_center { 0.85 } else { 1.0 })
                && recent.is_none_or(|r| (w - r.yaw).abs() > 0.8 && (old - r.yaw).abs() < (w - r.yaw).abs())
            {
                self.gyro_step = Some((now, w - old));
                yaw = Some(old);
            }
            if yaw != Some(w) {
                self.gyro_replaced = true;
                self.last_gyro_correction = Some(now);
            }
        } else {
            self.gyro_step = None;
        }
        self.last_raw_yaw = raw.yaw_rate.filter(|w| w.is_finite());
        self.yaw_available = yaw.is_some();
        if (0.0..=0.15).contains(&dt) {
            if let Some((a, b)) = self.last.yaw_rate.zip(yaw) {
                self.yaw_integral += (a + b) * 0.5 * dt;
                self.integrated_time += dt;
            }
            let forward = self.forward_radar.filter(|r| (0.0..=1.25).contains(&(now - r.at)));
            if dt > 0.
                && let (Some(prev), Some(next), Some(r)) = (self.raw_integral, raw.forward_integral, forward)
            {
                let delta = next - prev;
                let accel = delta / dt;
                if accel.abs() > 6.6 && (accel - r.accel).abs() > 5.8 {
                    self.offset += r.accel * dt - delta;
                    self.accel_replaced = true;
                    self.suspect_dv = true;
                }
            }
        }
        self.tick = Some(now);
        self.raw_integral = raw.forward_integral;
        self.last = RaceInputs {
            yaw_rate: yaw,
            forward_integral: raw.forward_integral.map(|v| v + self.offset),
        };
        self.last
    }

    pub fn anchor(&mut self, at: f64, yaw: f64, speed: f64, forward: bool) {
        let mut accel = 0.;
        if let Some(old) = self.forward_radar {
            let dt = at - old.at;
            if (0.045..=0.3).contains(&dt) && forward && old.forward_observed {
                accel = 0.50 * old.accel + 0.5 * (speed - old.speed) / dt;
                if let Some((previous, now)) = old.integral.zip(self.last.forward_integral) {
                    let error = (speed - old.speed) - (now - previous);
                    if self.suspect_dv && error.abs() > 0.12 {
                        self.offset += error;
                        self.last.forward_integral = Some(now + error);
                    }
                }
            }
        }
        self.radar = Some(RadarMotion {
            at,
            yaw,
            speed,
            accel,
            forward_observed: forward,
            integral: self.last.forward_integral,
        });
        if forward {
            self.forward_radar = self.radar;
        }
        self.suspect_dv = false;
    }
    pub fn current(&self) -> RaceInputs {
        self.last
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn half_range_centered_servo_rejects_an_isolated_gyro_step_only_with_agreeing_history() {
        let data = |w| RaceInputs { yaw_rate:Some(w), forward_integral:Some(0.) };
        let mut filter = Filter::default();
        filter.sample(data(-0.2),0.);
        filter.anchor(0.,-0.2,1.6,true);
        let spike=filter.sample_with_straight_feedback(data(-1.40),0.02,true);
        assert_eq!(spike.yaw_rate,Some(-0.2));
        assert_eq!(filter.sample_with_straight_feedback(data(-0.19),0.04,true).yaw_rate,Some(-0.19));
        filter.anchor(0.1,1.2,1.6,true);
        assert_eq!(filter.sample_with_straight_feedback(data(1.3),0.12,true).yaw_rate,Some(1.3));
    }

    #[test]
    fn removing_a_short_gyro_offset_preserves_a_real_turn_reversal() {
        let mut filter = Filter::default();
        let sample = |w| RaceInputs {
            yaw_rate: Some(w),
            forward_integral: None,
        };
        filter.sample(sample(1.8), 1.);
        filter.anchor(1., 1.8, 1.5, true);
        for (i, (raw, expected)) in [(3.2, 1.8), (2.8, 1.4), (2.3, 0.9), (1.9, 0.5), (0.3, 0.3), (-0.1, -0.1)]
            .into_iter()
            .enumerate()
        {
            let value = filter.sample(sample(raw), 1. + (i + 1) as f64 * 0.02);
            assert!((value.yaw_rate.unwrap() - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn a_radar_contradicted_spike_does_not_leave_a_velocity_step_or_hide_a_measured_turn() {
        let mut filter = Filter::default();
        let sample = |w, v| RaceInputs {
            yaw_rate: Some(w),
            forward_integral: Some(v),
        };
        filter.sample(sample(0., 0.), 0.);
        filter.anchor(0., 0., 0., true);
        let shock = filter.sample(sample(8., 0.20), 0.02);
        assert_eq!(shock.yaw_rate, Some(0.));
        assert!(shock.forward_integral.unwrap().abs() < 1e-9);
        let after = filter.sample(sample(0., 0.20), 0.04);
        assert!(after.forward_integral.unwrap().abs() < 1e-9);
        filter.anchor(0.10, 2.1, 0., true);
        assert_eq!(filter.sample(sample(2.05, 0.20), 0.12).yaw_rate, Some(2.05));
    }
}
