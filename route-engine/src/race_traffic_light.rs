use std::fs::File;
use std::io::Read;
use std::os::unix::net::UnixDatagram;
use std::path::PathBuf;
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crate::race::Event;
use crate::race_crosswalk_vision::{SHM_HEADER_LEN, parse_shm_frame, pin_current_thread};
use crate::traffic_lamp::{Detector, Lights};

pub(crate) struct Observation {
    pub frame: i64,
    pub captured_mono_s: f64,
    pub lights: Lights,
    pub housing_lip: Option<f64>,
    pub housing_edges: Option<crate::race_lamp_range::Edges>,
    pub compute_ms: f64,
    pub pinned_cpu: Option<usize>,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum WorkerMode {
    Idle,
    LocOnly,
    LampAndLoc,
}

pub(crate) fn lamp_phase(phase: Option<&str>) -> bool {
    matches!(phase, Some("light_approach" | "light_wait"))
}

/// Block while idle. While active, inspect the shared-memory header until the
/// camera atomically publishes a new capture, extract low-CPU visual features
/// for field localization, and also run traffic-lamp detection at the gantry.
pub(crate) fn spawn(
    path: PathBuf,
    events: Sender<Event>,
) -> Option<(Sender<WorkerMode>, JoinHandle<()>)> {
    let (phases, rx) = mpsc::channel();
    let thread = std::thread::Builder::new()
        .name("rust-light".into())
        .spawn(move || {
            let pinned_cpu = pin_current_thread(3);
            let mut timings = crate::race_frame_timing::FrameLog::open("localization-light-timing.jsonl");
            let socket_path = path.with_added_extension("lamp.sock");
            let mut wake = UnixDatagram::bind(&socket_path).ok();
            if wake
                .as_ref()
                .is_some_and(|s| s.set_read_timeout(Some(Duration::from_millis(25))).is_err())
            {
                wake = None;
                let _ = std::fs::remove_file(&socket_path);
            }
            let mut detector = Detector::default();
            let mut mode = WorkerMode::Idle;
            let mut last = None;
            let mut bytes = Vec::new();
            let mut header = [0; SHM_HEADER_LEN];
            loop {
                if mode == WorkerMode::Idle {
                    let Ok(next) = rx.recv() else { break };
                    mode = next;
                    continue;
                }
                let phase_update = if let Some(socket) = &wake {
                    // The camera notifies immediately after the atomic rename.
                    // A timed wake also handles an older producer or a dropped notification.
                    let _ = socket.recv(&mut [0u8; 1]);
                    rx.try_recv().map_err(|error| match error {
                        mpsc::TryRecvError::Disconnected => RecvTimeoutError::Disconnected,
                        mpsc::TryRecvError::Empty => RecvTimeoutError::Timeout,
                    })
                } else {
                    rx.recv_timeout(Duration::from_millis(8))
                };
                match phase_update {
                    Ok(next) => {
                        mode = next;
                        continue;
                    }
                    Err(RecvTimeoutError::Disconnected) => break,
                    Err(RecvTimeoutError::Timeout) => {}
                }
                let Ok(mut file) = File::open(&path) else {
                    continue;
                };
                if file.read_exact(&mut header).is_err() {
                    continue;
                }
                let id = header[4..12].try_into().map(i64::from_le_bytes).ok();
                if id == last {
                    continue;
                }
                bytes.clear();
                bytes.extend_from_slice(&header);
                if file.read_to_end(&mut bytes).is_err() {
                    continue;
                }
                let Some((frame, captured_mono_s, w, h, pixels)) = parse_shm_frame(&bytes) else {
                    continue;
                };
                last = Some(frame);
                let started = timings.as_ref().map(|_| crate::race_frame_timing::monotonic_s());
                let vis = crate::race_cam_features::extract_visual_frame(
                    pixels,
                    w,
                    h,
                    frame,
                    captured_mono_s,
                );
                let location_ready = timings.as_ref().map(|_| crate::race_frame_timing::monotonic_s());
                if events.send(Event::RustCamLoc(Box::new(vis), Instant::now())).is_err() {
                    break;
                }
                let mut lens_ready = None;
                let mut lamp_ready = None;
                if mode == WorkerMode::LampAndLoc {
                    let start = Instant::now();
                    let lights = detector.detect(pixels, w, h);
                    lens_ready = timings.as_ref().map(|_| crate::race_frame_timing::monotonic_s());
                    let obs = Observation {
                        frame,
                        captured_mono_s,
                        lights,
                        housing_lip: crate::traffic_lamp::housing_lip(pixels, w, h),
                        housing_edges: detector.backplate(pixels, w, h),
                        pinned_cpu,
                        compute_ms: start.elapsed().as_secs_f64() * 1000.,
                    };
                    lamp_ready = timings.as_ref().map(|_| crate::race_frame_timing::monotonic_s());
                    if events.send(Event::RustLamp(obs, Instant::now())).is_err() {
                        break;
                    }
                }
                if let Some(log) = &mut timings {
                    log.record(serde_json::json!({"frame":frame,"capture_s":captured_mono_s,"start_s":started,
                        "location_done_s":location_ready,"lens_done_s":lens_ready,"lamp_done_s":lamp_ready}));
                }
            }
            if wake.is_some() {
                let _ = std::fs::remove_file(socket_path);
            }
        })
        .inspect_err(|error| eprintln!("Rust traffic light worker: {error}"))
        .ok()?;
    Some((phases, thread))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tagged_camera_frame_reaches_only_the_active_lamp_worker() {
        let path =
            std::env::temp_dir().join(format!("xt-stcar-lamp-test-{}.bgr", std::process::id()));
        let mut bytes = b"XTF1".to_vec();
        bytes.extend(7u64.to_le_bytes());
        bytes.extend(12.5f64.to_le_bytes());
        bytes.extend(32u32.to_le_bytes());
        bytes.extend(32u32.to_le_bytes());
        bytes.extend(0u32.to_le_bytes());
        bytes.resize(SHM_HEADER_LEN + 32 * 32 * 3, 0);
        std::fs::write(&path, bytes).unwrap();
        let (events, incoming) = mpsc::channel();
        let (phases, worker) = spawn(path.clone(), events).unwrap();
        assert!(incoming.recv_timeout(Duration::from_millis(24)).is_err());
        phases.send(WorkerMode::LampAndLoc).unwrap();
        let Ok(Event::RustCamLoc(vis, _)) = incoming.recv_timeout(Duration::from_secs(2)) else {
            panic!("no cam loc frame");
        };
        assert_eq!((vis.frame, vis.captured_mono_s), (7, 12.5));
        let Ok(Event::RustLamp(obs, _)) = incoming.recv_timeout(Duration::from_secs(2)) else {
            panic!("no lamp frame");
        };
        assert_eq!((obs.frame, obs.captured_mono_s), (7, 12.5));
        assert!(!obs.lights.red && !obs.lights.green);
        assert!(
            incoming.recv_timeout(Duration::from_millis(24)).is_err(),
            "duplicate capture"
        );
        drop(phases);
        worker.join().unwrap();
        std::fs::remove_file(path).unwrap();
    }
}
