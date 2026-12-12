#!/usr/bin/env python3
"""Cross-build the K1 console bridge, ROS 2 controller and installable N10 bundle."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile

from inspect_elf import inspect

ROOT = Path(__file__).resolve().parents[1]
TARGET = "riscv64gc-unknown-linux-gnu"
ROS_LIBS = "/opt/ros/humble/lib:/opt/ros/humble/lib/riscv64-linux-gnu"
BASE = "19c012f4eeb6ac00b22bf30269d26de3459ddc25"


def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def version():
    git = shutil.which("git")
    if not git or not (ROOT / ".git").exists():
        return "source-archive", None
    head = subprocess.run([git, "rev-parse", "--verify", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True)
    if head.returncode:
        return "uncommitted", True
    status = subprocess.check_output([git, "status", "--porcelain"], cwd=ROOT)
    return head.stdout.strip(), bool(status.strip())


def build(args, out):
    builder = shutil.which("cargo-zigbuild")
    zig = os.environ.get("CARGO_ZIGBUILD_ZIG_PATH") or shutil.which("zig")
    if not builder or not zig:
        raise SystemExit("Add cargo-zigbuild and zig to PATH.")
    target_dir = out / "target"
    env = dict(os.environ, RUSTUP_TOOLCHAIN="1.97.1", CARGO_TARGET_DIR=str(target_dir),
               CARGO_ZIGBUILD_ZIG_PATH=zig, CARGO_ZIGBUILD_CACHE_DIR=str(out / "cargo-zig-cache"),
               ZIG_GLOBAL_CACHE_DIR=str(out / "zig-cache"))
    # Rust panic locations can embed the build user's home and ROS work paths.
    # Keep debug locations useful without distributing local machine identities.
    prefixes = [(Path.home(), "/build/home"), (ROOT, "/build/xt-stcar"),
                (out, "/build/out"), (args.interfaces.resolve(), "/build/ros-interfaces"),
                (args.ros_prefix.resolve(), "/build/ros")]
    flags = [f"--remap-path-prefix={src}={dest}" for src, dest in prefixes]
    env["CARGO_ENCODED_RUSTFLAGS"] = "\x1f".join(flags)
    command = [builder, "zigbuild", "--release", "--locked", "--target", TARGET + ".2.38"]
    if args.offline:
        command.append("--offline")
    subprocess.run([*command, "--bin", "vehicle-bridge"], cwd=ROOT, env=env, check=True)

    env.update(ROS_DISTRO="humble", AMENT_PREFIX_PATH=os.pathsep.join(
        [str(args.interfaces.resolve()), str(args.ros_prefix.resolve())]))
    flags.extend([f"-Clink-arg=-Wl,-rpath,{ROS_LIBS}", "-Clink-arg=-Wl,--disable-new-dtags",
                  "-Clink-arg=-Wl,--allow-shlib-undefined"])
    if args.jpeg_cpu == "spacemit-x60":
        wrapper = str(ROOT / "scripts/rustc-k1-jpeg.py")
        if env.get("RUSTC_WRAPPER") and env["RUSTC_WRAPPER"] != wrapper:
            env["XT_STCAR_INNER_RUSTC_WRAPPER"] = env["RUSTC_WRAPPER"]
        env["RUSTC_WRAPPER"] = wrapper
        # Advertise the vector ISA of the JPEG and pixel kernels in the final ELF.
        attributes = out / "k1-jpeg-isa.o"
        subprocess.run(["rustc", "--target", TARGET, "--crate-name", "k1_jpeg_isa",
                        "--crate-type", "lib", "--emit=obj", "-C", "target-cpu=spacemit-x60",
                        "-o", attributes, "-"], cwd=ROOT, env=env, input=b"#![no_std]\n", check=True)
        env["XT_STCAR_K1_JPEG_ARCH_OBJECT"] = str(attributes)
        flags.append("--cfg=xt_stcar_k1_jpeg_isa")
    env["CARGO_ENCODED_RUSTFLAGS"] = "\x1f".join(flags)
    subprocess.run([*command, "--manifest-path", ROOT / "route-engine/Cargo.toml",
                    "--features", "ros2"], cwd=ROOT, env=env, check=True)
    return target_dir / TARGET / "release"


def portable_member(info):
    info.uid = info.gid = 0
    info.uname = info.gname = "root"
    return info


def package(binaries, out, source, dirty, cpu):
    for binary, profile in [("route-engine", "ros2-humble"), ("vehicle-bridge", "native")]:
        report = inspect(binaries / binary, profile)
        (out / (binary + "-elf.json")).write_text(json.dumps(report, indent=2) + "\n")
        if not report["passed"]:
            raise SystemExit(f"{binary}: {report['errors']}")
    console = ROOT / "web/vehicle-console"
    with tempfile.TemporaryDirectory(dir=out) as temp:
        bundle = Path(temp) / "xt-stcar-n10-k1"
        runtime = bundle / "runtime"
        runtime.mkdir(parents=True)
        for name in ["route-engine", "vehicle-bridge"]:
            shutil.copy2(binaries / name, runtime / name)
        for src in console.iterdir():
            if src.suffix in {".py", ".js", ".css", ".html"}:
                shutil.copy2(src, runtime / src.name)
        shutil.copy2(ROOT / "config/lidar-calibration.json", runtime)
        shutil.copy2(ROOT / "scripts/run-service.py", runtime)
        shutil.copytree(console / "systemd", bundle / "systemd")
        shutil.copy2(ROOT / "start", bundle)
        shutil.copy2(ROOT / "scripts/install-n10.py", bundle)
        files = {p.relative_to(bundle).as_posix(): checksum(p)
                 for p in sorted(bundle.rglob("*")) if p.is_file()}
        manifest = {"name": "XT-STCAR-N10", "program": 1, "source_commit": source,
                    "source_dirty": dirty, "base_source": BASE, "target": TARGET + ".2.38",
                    "ros_distro": "humble", "camera_cpu": cpu, "files": files}
        (bundle / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        archive = out / "xt-stcar-n10-k1.tar.gz"
        staged = Path(temp) / archive.name
        with tarfile.open(staged, "w:gz") as tar:
            tar.add(bundle, arcname=bundle.name, filter=portable_member)
        os.replace(staged, archive)
        shutil.copy2(bundle / "manifest.json", out / "manifest.json")
        print(f"{checksum(archive)}  {archive.name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros-prefix", required=True, type=Path)
    parser.add_argument("--interfaces", required=True, type=Path)
    parser.add_argument("--out", type=Path, default=ROOT / "dist")
    parser.add_argument("--jpeg-cpu", choices=["spacemit-x60", "generic"], default="spacemit-x60")
    parser.add_argument("--offline", action="store_true")
    parser.add_argument("--require-clean", action="store_true")
    args = parser.parse_args()
    out = args.out.resolve()
    source, dirty = version()
    if args.require_clean and dirty is not False:
        parser.error("Create a clean Git commit before using --require-clean.")
    out.mkdir(parents=True, exist_ok=True)
    binaries = build(args, out)
    package(binaries, out, source, dirty, args.jpeg_cpu)


if __name__ == "__main__":
    main()
