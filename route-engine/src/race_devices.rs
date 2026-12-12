//! USB role binding for the current competition car. Neither USB port numbers nor
//! tty/video allocation order identify a device. Enumeration is only on open/reopen.
use std::fs;
use std::io;
use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};
use xt_stcar_device_io::SerialPort;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Role {
    Control,
    Lidar,
    Imu,
    Camera,
}

const ROLES: [Role; 4] = [Role::Control, Role::Lidar, Role::Imu, Role::Camera];
pub(crate) const RETRY: Duration = Duration::from_millis(200);
pub(crate) const SENSOR_SILENCE: Duration = Duration::from_secs(1);

struct Signature {
    vid: &'static str,
    pid: &'static str,
    revision: Option<&'static str>,
}

impl Role {
    pub(crate) fn name(self) -> &'static str {
        match self {
            Self::Control => "control",
            Self::Lidar => "lidar",
            Self::Imu => "imu",
            Self::Camera => "camera",
        }
    }

    fn signature(self) -> Signature {
        match self {
            Self::Control => Signature {
                vid: "1a86",
                pid: "7523",
                revision: Some("8134"),
            },
            Self::Imu => Signature {
                vid: "1a86",
                pid: "7523",
                revision: Some("0264"),
            },
            Self::Lidar => Signature {
                vid: "1a86",
                pid: "55d4",
                revision: None,
            },
            Self::Camera => Signature {
                vid: "2993",
                pid: "0858",
                revision: None,
            },
        }
    }

    pub(crate) fn legacy(self) -> &'static str {
        match self {
            Self::Control => "/dev/car",
            Self::Lidar => "/dev/laser",
            Self::Imu => "/dev/imu",
            Self::Camera => "/dev/video20",
        }
    }

    fn class(self) -> &'static str {
        if self == Self::Camera {
            "video4linux"
        } else {
            "tty"
        }
    }

    fn alias(self) -> String {
        format!("/dev/xt-stcar/{}", self.name())
    }

    fn candidates(self, sys_class: &Path, dev: &Path) -> io::Result<Vec<PathBuf>> {
        let sig = self.signature();
        let mut found = Vec::new();
        for entry in fs::read_dir(sys_class.join(self.class()))? {
            let entry = entry?;
            let file = entry.file_name();
            let name = file.to_string_lossy();
            let serial_node = name.starts_with("ttyUSB") || name.starts_with("ttyACM");
            if !(serial_node || (self == Self::Camera && name.starts_with("video"))) {
                continue;
            }
            let Ok(real) = entry.path().canonicalize() else {
                continue;
            };
            if self == Self::Camera && !attr_eq(&real, "index", "0") {
                continue;
            }
            let usb = real.ancestors().find(|p| {
                attr_eq(p, "idVendor", sig.vid)
                    && attr_eq(p, "idProduct", sig.pid)
                    && sig.revision.is_none_or(|rev| attr_eq(p, "bcdDevice", rev))
            });
            if usb.is_some() {
                let node = dev.join(&*name);
                if node.exists() {
                    found.push(node);
                }
            }
        }
        found.sort();
        Ok(found)
    }

    fn choose(self, sys_class: &Path, dev: &Path, requested: &Path) -> io::Result<PathBuf> {
        let default =
            requested == Path::new(self.legacy()) || requested == Path::new(&self.alias());
        // Stock N10 installations supply /dev/laser. Re-resolve role links on
        // each open, as a replacement adapter can have a different USB serial.
        if matches!(self, Self::Lidar | Self::Camera) {
            if !default {
                return requested.canonicalize();
            }
            let tagged = dev.join("xt-stcar").join(self.name());
            if tagged.is_symlink() && tagged.exists() {
                return tagged.canonicalize();
            }
            if self == Self::Lidar {
                let laser = dev.join("laser");
                if laser.exists() {
                    return laser.canonicalize();
                }
            }
        }
        let found = self.candidates(sys_class, dev)?;
        let node = match &found[..] {
            [one] => one,
            [] => {
                return Err(io::Error::new(
                    io::ErrorKind::NotFound,
                    format!("{} USB device absent", self.name()),
                ));
            }
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!("multiple USB devices match {}", self.name()),
                ));
            }
        };
        let physical = node.canonicalize()?;
        if !default && requested.canonicalize()? != physical {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "{} is not the selected {}",
                    requested.display(),
                    self.name()
                ),
            ));
        }
        // Prefer the udev role link for the actual open. A reused kernel node
        // must not silently acquire the old role between enumeration and open.
        let link = dev.join("xt-stcar").join(self.name());
        if link.canonicalize().ok().as_ref() == Some(&physical) {
            Ok(link)
        } else {
            Ok(physical)
        }
    }

    pub(crate) fn resolve(self, requested: &Path) -> io::Result<PathBuf> {
        self.choose(Path::new("/sys/class"), Path::new("/dev"), requested)
    }

    /// Validate the USB identity on both sides of open. A detach or renumbering
    /// between lookup and open must be discarded before any control frame is written.
    pub(crate) fn open_serial(self, requested: &Path, baud: u32) -> io::Result<SerialPort> {
        let node = self.resolve(requested)?;
        let original = fs::metadata(&node)?;
        if matches!(self, Self::Control | Self::Lidar) {
            crate::race::check_device(&node).map_err(io::Error::other)?;
        }
        let port = SerialPort::open(&node, baud)?;
        let current = fs::metadata(self.resolve(requested)?)?;
        if (original.dev(), original.ino(), original.rdev())
            != (current.dev(), current.ino(), current.rdev())
        {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                "USB node changed during open",
            ));
        }
        Ok(port)
    }

    pub(crate) fn wait_serial(
        self,
        requested: &Path,
        baud: u32,
        stop: &AtomicBool,
    ) -> Option<SerialPort> {
        let mut reported = false;
        while !stop.load(Ordering::Acquire) {
            match self.open_serial(requested, baud) {
                Ok(port) => return Some(port),
                Err(e) if !reported => {
                    eprintln!("waiting for {} USB device: {e}", self.name());
                    reported = true;
                }
                Err(_) => {}
            }
            std::thread::sleep(RETRY);
        }
        None
    }

    fn rule(self) -> String {
        let sig = self.signature();
        let (extra, links) = match self {
            Self::Control => ("", "car xt-stcar/control"),
            Self::Lidar => ("", "laser xt-stcar/lidar"),
            Self::Imu => ("", "imu xt-stcar/imu"),
            Self::Camera => (", ATTR{index}==\"0\"", "xt-stcar/camera"),
        };
        let revision = sig
            .revision
            .map_or_else(String::new, |v| format!(", ATTRS{{bcdDevice}}==\"{v}\""));
        format!(
            "SUBSYSTEM==\"{}\", ATTRS{{idVendor}}==\"{}\", ATTRS{{idProduct}}==\"{}\"{revision}{extra}, SYMLINK+=\"{links}\"\n",
            self.class(),
            sig.vid,
            sig.pid
        )
    }
}

/// Only missing serial traffic indicates a silent transport. Packets with no
/// usable ranges still count as traffic in bright sunlight.
pub(crate) struct SensorInput {
    port: SerialPort,
    last_bytes: Instant,
}

impl SensorInput {
    pub(crate) fn new(port: SerialPort) -> Self {
        Self {
            port,
            last_bytes: Instant::now(),
        }
    }

    pub(crate) fn read(&mut self, bytes: &mut [u8], wait: Duration) -> io::Result<Option<usize>> {
        let count = self.port.read_until(bytes, Instant::now() + wait)?;
        if count.is_some() {
            self.last_bytes = Instant::now();
        } else if self.last_bytes.elapsed() >= SENSOR_SILENCE {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "USB serial input silent",
            ));
        }
        Ok(count)
    }
}

fn attr_eq(dir: &Path, key: &str, expected: &str) -> bool {
    fs::read_to_string(dir.join(key)).is_ok_and(|v| v.trim().eq_ignore_ascii_case(expected))
}

pub(crate) fn inventory() -> serde_json::Value {
    let mut roles = serde_json::Map::new();
    for role in ROLES {
        let sig = role.signature();
        let resolved = role.resolve(Path::new(role.legacy()));
        let state = match &resolved {
            Ok(_) => "present",
            Err(e) if e.kind() == io::ErrorKind::NotFound => "absent",
            Err(e) if e.kind() == io::ErrorKind::InvalidInput => "ambiguous",
            Err(_) => "enumeration_error",
        };
        let error = resolved.as_ref().err().map(ToString::to_string);
        roles.insert(
            role.name().into(),
            serde_json::json!({
                "state": state, "node": resolved.ok(), "error": error,
                "usb_vid": sig.vid, "usb_pid": sig.pid, "bcd_device": sig.revision,
                "role_link": role.alias(), "udev_rule": role.rule()
            }),
        );
    }
    serde_json::json!({"roles":roles,"lidar_model":"N10","lidar_baud":xt_stcar_robot_core::protocol::n10::BAUD_RATE})
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::symlink;
    use std::sync::atomic::{AtomicUsize, Ordering};

    static NEXT: AtomicUsize = AtomicUsize::new(0);

    struct UsbTree(PathBuf);
    impl UsbTree {
        fn new() -> Self {
            let base = std::env::temp_dir().join(format!(
                "xt-stcar-usb-{}-{}",
                std::process::id(),
                NEXT.fetch_add(1, Ordering::Relaxed)
            ));
            fs::create_dir(&base).unwrap();
            for dir in ["class/tty", "class/video4linux", "dev/xt-stcar"] {
                fs::create_dir_all(base.join(dir)).unwrap();
            }
            Self(base.canonicalize().unwrap())
        }
        fn add(&self, role: Role, port: usize, name: &str, index: u8) {
            let s = role.signature();
            let usb = self.0.join("usb").join(format!("2-1.{port}"));
            let endpoint = usb.join("interface").join(name);
            fs::create_dir_all(&endpoint).unwrap();
            fs::write(usb.join("idVendor"), s.vid).unwrap();
            fs::write(usb.join("idProduct"), s.pid).unwrap();
            if let Some(revision) = s.revision {
                fs::write(usb.join("bcdDevice"), revision).unwrap();
            }
            if role == Role::Camera {
                fs::write(endpoint.join("index"), index.to_string()).unwrap();
            }
            symlink(endpoint, self.0.join("class").join(role.class()).join(name)).unwrap();
            fs::write(self.0.join("dev").join(name), []).unwrap();
        }
        fn resolve(&self, role: Role) -> io::Result<PathBuf> {
            role.choose(
                &self.0.join("class"),
                &self.0.join("dev"),
                Path::new(role.legacy()),
            )
        }
    }
    impl Drop for UsbTree {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn all_24_port_assignments_and_changed_kernel_numbers() {
        let mut verified = 0;
        for a in 1..=4 {
            for b in 1..=4 {
                for c in 1..=4 {
                    for d in 1..=4 {
                        let ports = [a, b, c, d];
                        let mut sorted = ports;
                        sorted.sort();
                        if sorted != [1, 2, 3, 4] {
                            continue;
                        }
                        let t = UsbTree::new();
                        let names = [
                            format!("ttyUSB{}", 5 + a),
                            format!("ttyACM{}", b + 3),
                            format!("ttyUSB{}", 5 + c),
                            format!("video{}", 21 + d),
                        ];
                        for ((role, port), name) in ROLES.into_iter().zip(ports).zip(&names) {
                            t.add(role, port, name, 0);
                            assert_eq!(t.resolve(role).unwrap(), t.0.join("dev").join(name));
                        }
                        // A metadata endpoint from the same camera must never be opened as capture.
                        t.add(Role::Camera, d, "video37", 1);
                        assert_eq!(
                            t.resolve(Role::Camera).unwrap(),
                            t.0.join("dev").join(&names[3])
                        );
                        verified += 1;
                    }
                }
            }
        }
        assert_eq!(verified, 24);
    }

    #[test]
    fn unique_identity_after_hotplug_and_stale_alias() {
        let t = UsbTree::new();
        t.add(Role::Control, 4, "ttyUSB1", 0);
        t.add(Role::Imu, 2, "ttyUSB0", 0);
        let dev = t.0.join("dev");
        let link = dev.join("xt-stcar/control");
        symlink("../ttyUSB1", &link).unwrap();
        assert_eq!(t.resolve(Role::Control).unwrap(), link);
        fs::remove_file(dev.join("ttyUSB1")).unwrap();
        assert_eq!(
            t.resolve(Role::Control).unwrap_err().kind(),
            io::ErrorKind::NotFound
        );
        t.add(Role::Control, 1, "ttyUSB8", 0);
        assert_eq!(t.resolve(Role::Control).unwrap(), dev.join("ttyUSB8"));
        let error = Role::Control
            .choose(&t.0.join("class"), &dev, &dev.join("ttyUSB0"))
            .unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::InvalidInput);
        t.add(Role::Control, 3, "ttyUSB9", 0);
        assert_eq!(
            t.resolve(Role::Control).unwrap_err().kind(),
            io::ErrorKind::InvalidInput
        );
    }

    #[test]
    fn n10_role_survives_adapter_replacement_and_renumbering() {
        let t = UsbTree::new();
        let dev = t.0.join("dev");
        t.add(Role::Lidar, 3, "ttyACM7", 0);
        fs::write(t.0.join("usb/2-1.3/serial"), "REPLACEMENT").unwrap();
        assert_eq!(t.resolve(Role::Lidar).unwrap(), dev.join("ttyACM7"));
        t.add(Role::Lidar, 4, "ttyACM1", 0);
        assert_eq!(
            t.resolve(Role::Lidar).unwrap_err().kind(),
            io::ErrorKind::InvalidInput
        );
        symlink("ttyACM1", dev.join("laser")).unwrap();
        assert_eq!(t.resolve(Role::Lidar).unwrap(), dev.join("ttyACM1"));
        fs::remove_file(dev.join("laser")).unwrap();
        symlink("../ttyACM7", dev.join("xt-stcar/lidar")).unwrap();
        assert_eq!(t.resolve(Role::Lidar).unwrap(), dev.join("ttyACM7"));
    }
}
