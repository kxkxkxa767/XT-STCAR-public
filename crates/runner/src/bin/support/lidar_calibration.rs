//! N10 mounting correction shared by the console bridge and the ROS 2 lidar worker.
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Calibration {
    pub schema_version: u8,
    pub status: String,
    pub range_offset_m: f64,
    pub clockwise_yaw_bins: i32,
}

impl Calibration {
    /// The installed file can override the shipped N10 mount. A standalone
    /// hardware process without a config directory uses the same embedded values.
    pub fn load(path: Option<&std::path::Path>) -> Result<Self, Box<dyn std::error::Error>> {
        use rustix::fs::{FileType, Mode, OFlags, fstat, open};
        use std::io::Read;

        let default_path = std::env::current_exe()?.with_file_name("lidar-calibration.json");
        let path = path.or_else(|| default_path.is_file().then_some(default_path.as_path()));
        let calibration: Self = if let Some(path) = path {
            let flags = OFlags::RDONLY | OFlags::NONBLOCK | OFlags::CLOEXEC | OFlags::NOCTTY;
            let fd = open(path, flags, Mode::empty())?;
            if FileType::from_raw_mode(fstat(&fd)?.st_mode) != FileType::RegularFile {
                return Err("lidar calibration must be a regular file".into());
            }
            let mut bytes = Vec::new();
            std::fs::File::from(fd).take(4097).read_to_end(&mut bytes)?;
            if bytes.len() > 4096 {
                return Err("lidar calibration exceeds 4096 bytes".into());
            }
            serde_json::from_slice(&bytes)?
        } else {
            serde_json::from_str(include_str!("../../../../../config/lidar-calibration.json"))?
        };
        calibration.validate()?;
        Ok(calibration)
    }

    pub fn validate(&self) -> Result<(), &'static str> {
        if self.schema_version != 1
            || self.status != "coarse"
            || !self.range_offset_m.is_finite()
            || self.range_offset_m.abs() > 0.1
            || !(-30..=30).contains(&self.clockwise_yaw_bins)
        {
            return Err("invalid coarse lidar calibration");
        }
        Ok(())
    }

    pub fn apply(&self, row: &mut serde_json::Value) -> Result<(), &'static str> {
        self.validate()?;
        if row.get("calibration").is_some() {
            return Err("lidar correction already applied");
        }
        let raw = row["ranges"].as_array().ok_or("missing lidar ranges")?;
        if raw.len() != 360 {
            return Err("coarse calibration requires 360 bins");
        }
        let mut corrected = vec![None; 360];
        for (i, value) in raw.iter().enumerate() {
            let r = if value.is_null() {
                None
            } else {
                let r = value.as_f64().ok_or("invalid lidar range")?;
                if !(0.02..=12.0).contains(&r) {
                    return Err("raw lidar range outside decoder limits");
                }
                let r = r + self.range_offset_m;
                (0.02..=12.0).contains(&r).then_some(r)
            };
            let target = (i as i32 + self.clockwise_yaw_bins).rem_euclid(360) as usize;
            corrected[target] = r;
        }
        // Preserve raw bins and their indexing; consumers must not apply this twice.
        row["raw_ranges"] = row["ranges"].clone();
        row["raw_valid_fraction"] = row["valid_fraction"].clone();
        row["valid_fraction"] =
            serde_json::json!(corrected.iter().filter(|r| r.is_some()).count() as f64 / 360.0);
        row["ranges"] = serde_json::json!(corrected);
        if let Some(ages) = row.get("point_age_ms").and_then(|v| v.as_array()).filter(|v| v.len() == 360) {
            let mut rotated = vec![serde_json::Value::Null; 360];
            for (i, age) in ages.iter().enumerate() {
                rotated[(i as i32 + self.clockwise_yaw_bins).rem_euclid(360) as usize] = age.clone();
            }
            row["point_age_ms"] = serde_json::json!(rotated);
        }
        row["calibration"] = serde_json::to_value(self).map_err(|_| "calibration serialization")?;
        row["frame_id"] = serde_json::json!("lidar_origin_coarse_body_heading");
        row["navigation_validated"] = serde_json::json!(false);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn packaged_scanner_uses_the_original_n10_mount() {
        let loaded = Calibration::load(None).unwrap();
        assert_eq!(loaded.range_offset_m, -0.020);
        assert_eq!(loaded.clockwise_yaw_bins, 5);
    }

    fn calibration() -> Calibration {
        Calibration {
            schema_version: 1,
            status: "coarse".into(),
            range_offset_m: -0.02,
            clockwise_yaw_bins: 5,
        }
    }
    #[test]
    fn clockwise_rotation_wraps_preserves_raw_and_unknown() {
        let mut ranges = vec![None; 360];
        ranges[0] = Some(1.17);
        ranges[359] = Some(1.69);
        ranges[90] = Some(0.025);
        let mut row = serde_json::json!({"ranges":ranges,"seq":7,"at_ms":123,"coverage":0.99,"valid_fraction":3.0/360.0});
        let mut ages = vec![None; 360];
        ages[0] = Some(10u64);
        ages[359] = Some(2u64);
        row["point_age_ms"] = serde_json::json!(ages);
        calibration().apply(&mut row).unwrap();
        assert_eq!(row["point_age_ms"][5], 10);
        assert_eq!(row["point_age_ms"][4], 2);
        assert!((row["ranges"][5].as_f64().unwrap() - 1.15).abs() < 1e-12);
        assert!((row["ranges"][4].as_f64().unwrap() - 1.67).abs() < 1e-12);
        assert!(row["ranges"][95].is_null());
        assert!(row["ranges"][0].is_null());
        assert_eq!(row["raw_ranges"][0], 1.17);
        assert_eq!(row["seq"], 7);
        assert_eq!(row["at_ms"], 123);
        assert_eq!(row["coverage"], 0.99);
        assert_eq!(row["navigation_validated"], false);
        assert!(calibration().apply(&mut row).is_err());
    }
    #[test]
    fn invalid_calibration_and_scan_are_rejected() {
        let mut c = calibration();
        for offset in [f64::NAN, f64::INFINITY, 0.11] {
            c.range_offset_m = offset;
            assert!(c.validate().is_err());
        }
        c = calibration();
        c.clockwise_yaw_bins = 31;
        assert!(c.validate().is_err());
        assert!(
            calibration()
                .apply(&mut serde_json::json!({"ranges":[1.0]}))
                .is_err()
        );
        let mut row = serde_json::json!({"ranges":vec![Some(-1.0);360]});
        assert!(calibration().apply(&mut row).is_err());
        assert!(row.get("raw_ranges").is_none());
    }
}
