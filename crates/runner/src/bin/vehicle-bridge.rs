//! Console bridge. Default dry run; explicit --execute opens a selected device.
#[path = "support/lidar_calibration.rs"]
mod lidar_calibration;
#[path = "support/lidar_revolution.rs"]
mod lidar_revolution;
use std::{
    io::{self, BufRead, Read, Write},
    path::PathBuf,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant},
};
use xt_stcar_device_io::SerialPort;
use xt_stcar_robot_core::{
    FrameId, LidarSample, Timestamp,
    junction::{
        detect_corridor_candidates, detect_front_boundary, detect_left_junction,
        detect_turn_geometry,
    },
    protocol::{
        chassis::PwmCommand,
        n10::{N10Config, N10Decoder},
    },
    teleop::{Guard, Request},
};
fn output() -> mpsc::SyncSender<serde_json::Value> {
    let (tx, rx) = mpsc::sync_channel::<serde_json::Value>(1);
    thread::spawn(move || {
        let mut out = io::stdout().lock();
        for row in rx {
            if serde_json::to_writer(&mut out, &row).is_err()
                || writeln!(out).is_err()
                || out.flush().is_err()
            {
                break;
            }
        }
    });
    tx
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let mode = args.next().ok_or("control or lidar required")?;
    let mut device = None;
    let mut execute = false;
    let mut reverse = false;
    let mut calibration_path = None;
    while let Some(a) = args.next() {
        match a.as_str() {
            "--device" => {
                device = Some(PathBuf::from(args.next().ok_or("missing device")?));
            }
            "--execute" => execute = true,
            "--allow-reverse" => reverse = true,
            "--lidar-calibration" => {
                calibration_path = Some(PathBuf::from(
                    args.next().ok_or("missing calibration path")?,
                ));
            }
            _ => return Err("unknown argument".into()),
        }
    }
    if !matches!(mode.as_str(), "control" | "lidar") {
        return Err("unknown mode".into());
    }
    if execute && device.is_none() {
        return Err("--execute requires --device".into());
    }
    if mode != "lidar" && calibration_path.is_some() {
        return Err("lidar calibration is only accepted in lidar mode".into());
    }
    let calibration = if mode == "lidar" && (execute || calibration_path.is_some()) {
        Some(lidar_calibration::Calibration::load(calibration_path.as_deref())?)
    } else {
        None
    };
    let mut port = if execute {
        Some(SerialPort::open(
            &device.unwrap(),
            if mode == "control" { 38400 } else { xt_stcar_robot_core::protocol::n10::BAUD_RATE },
        )?)
    } else {
        None
    };
    let out = output();
    let start = Instant::now();
    if mode == "lidar" {
        let mut decoder = N10Decoder::new(N10Config {
            frame_id: FrameId("laser_link".into()),
            range_min_m: 0.02,
            range_max_m: 12.0,
            max_packet_age_ms: 50,
        })?;
        let mut revolution = lidar_revolution::Revolution::new();
        let mut seq = 0u64;
        loop {
            if let Some(p) = port.as_mut() {
                let mut buf = [0u8; 4096];
                if let Some(n) =
                    p.read_until(&mut buf, Instant::now() + Duration::from_millis(20))?
                {
                    for packet in decoder
                        .feed(&buf[..n], Timestamp(start.elapsed().as_millis() as u64))?
                        .packets
                    {
                        let ranges = packet.points.map(|p| p.range_m);
                        if let Some(done) =
                            revolution.push(packet.start_angle_cdeg, packet.end_angle_cdeg, &ranges, packet.received_at.0)
                        {
                            seq += 1;
                            let at = start.elapsed().as_millis() as u64;
                            let mut row = serde_json::json!({"seq":seq,"at_ms":at,"ranges":done.ranges,"point_age_ms":done.received_ms.iter().map(|t| t.map(|t| at.saturating_sub(t))).collect::<Vec<_>>(),"valid_fraction":done.valid as f64/360.0,"coverage":done.coverage as f64/360.0,"seam_filled_bins":done.seam_filled,"navigation_validated":false});
                            if let Some(calibration) = &calibration {
                                calibration.apply(&mut row)?;
                                let frame = FrameId("lidar_origin_coarse_body_heading".into());
                                let sample = LidarSample {
                                    captured_at: Timestamp(start.elapsed().as_millis() as u64),
                                    frame_id: frame.clone(),
                                    angle_min_rad: 0.0,
                                    angle_increment_rad: -std::f64::consts::TAU / 360.0,
                                    range_min_m: 0.02,
                                    range_max_m: 12.0,
                                    ranges_m: serde_json::from_value(row["ranges"].clone())?,
                                };
                                row["front_boundary_m"] = serde_json::to_value(
                                    detect_front_boundary(&sample, &frame).ok().flatten(),
                                )?;
                                // Optional diagnostic; an invalid scan never grants an opening.
                                row["left_junction"] = serde_json::to_value(
                                    detect_left_junction(&sample, &frame).ok().flatten(),
                                )?;
                                row["corridor_candidates"] = serde_json::to_value(
                                    detect_corridor_candidates(&sample, &frame).unwrap_or_default(),
                                )?;
                                let turn_geometry =
                                    detect_turn_geometry(&sample, &frame).unwrap_or_default();
                                row["wall_candidates"] = serde_json::to_value(turn_geometry.walls)?;
                                row["left_turn_goal"] =
                                    serde_json::to_value(turn_geometry.left_goal)?;
                            }
                            if matches!(out.try_send(row), Err(mpsc::TrySendError::Disconnected(_)))
                            {
                                return Ok(());
                            }
                        }
                    }
                }
            } else {
                seq += 1;
                let ranges: Vec<Option<f64>> = (0..360)
                    .map(|i| Some(3.0 + (i as f64 / 30.0).sin() * 0.3))
                    .collect();
                let mut row = serde_json::json!({"seq":seq,"ranges":ranges,"valid_fraction":1.0,"coverage":1.0,"navigation_validated":false});
                if let Some(calibration) = &calibration {
                    calibration.apply(&mut row)?;
                }
                if out.try_send(row).is_err() {
                    thread::sleep(Duration::from_millis(100));
                }
                thread::sleep(Duration::from_millis(100));
            }
        }
    }
    let (tx, rx) = mpsc::sync_channel::<Request>(4);
    let failed = Arc::new(AtomicBool::new(false));
    let reader_failed = failed.clone();
    thread::spawn(move || {
        let mut input = io::stdin().lock();
        loop {
            let mut line = Vec::new();
            match input.by_ref().take(1025).read_until(b'\n', &mut line) {
                Ok(0) | Err(_) => break,
                Ok(_) if line.len() > 1024 => break,
                _ => {}
            }
            match serde_json::from_slice(&line) {
                Ok(req) => {
                    if tx.try_send(req).is_err() {
                        break;
                    }
                }
                Err(_) => break,
            }
        }
        reader_failed.store(true, Ordering::SeqCst);
    });
    let mut guard = Guard::new(reverse);
    let mut problem = None;
    loop {
        let now = start.elapsed().as_millis() as u64;
        guard.advance(now);
        if failed.load(Ordering::SeqCst) {
            guard.stop("input_closed");
            break;
        }
        // Bounded drain, each request independently checked against the bridge clock.
        for _ in 0..4 {
            if let Ok(req) = rx.try_recv() {
                guard.apply(req, now);
            } else {
                break;
            }
        }
        if let Some(p) = port.as_mut()
            && let Err(e) = p.write_packet_until(
                &PwmCommand::new(guard.status.motor, guard.status.servo)?.encode(),
                Instant::now() + Duration::from_millis(15),
            )
        {
            problem = Some(e);
            break;
        }
        let row = serde_json::json!({"control":guard.status,"physical_output":execute,"reverse_enabled":reverse});
        if out.try_send(row).is_err() {
            guard.stop("status_backpressure");
        }
        thread::sleep(Duration::from_millis(20));
    }
    if let Some(p) = port.as_mut() {
        for _ in 0..20 {
            let _ = p.write_packet_until(
                &PwmCommand::new(1500, 1500)?.encode(),
                Instant::now() + Duration::from_millis(15),
            );
            thread::sleep(Duration::from_millis(20));
        }
    }
    if let Some(e) = problem {
        return Err(e.into());
    }
    Ok(())
}
