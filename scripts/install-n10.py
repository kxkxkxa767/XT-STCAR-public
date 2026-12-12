#!/usr/bin/env python3
"""Install a verified N10 bundle for the current K1 user. No motion commands."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

SERVICE = "xt-stcar-n10-console.service"
ROS_LIBS = "/opt/ros/humble/lib/riscv64-linux-gnu:/opt/ros/humble/lib"


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(bundle):
    manifest = json.loads((bundle / "manifest.json").read_bytes())
    if manifest.get("name") != "XT-STCAR-N10" or manifest.get("program") != 1:
        raise ValueError("Expected the XT-STCAR-N10 package")
    paths = {p.relative_to(bundle).as_posix() for p in bundle.rglob("*")
             if p.is_file() and p != bundle / "manifest.json"}
    if set(manifest["files"]) != paths:
        raise ValueError("Package file list differs from manifest")
    for name, digest in manifest["files"].items():
        path = bundle / name
        if path.is_symlink() or sha256(path) != digest:
            raise ValueError(f"File verification failed: {name}")
    return manifest


def replace_link(link, target):
    with tempfile.TemporaryDirectory(dir=link.parent) as folder:
        staged = Path(folder) / "next"
        staged.symlink_to(target)
        os.replace(staged, link)


def activate(bundle, home):
    manifest = verify(bundle)
    base = home / "xt-stcar-n10"
    releases = base / "releases"
    releases.mkdir(exist_ok=True, parents=True)
    current = base / "current"
    unit_dir = home / ".config/systemd/user"
    entry = home / ".local/bin/start"
    links = {
        entry: current / "start",
        unit_dir / SERVICE: current / "systemd" / SERVICE,
        unit_dir / (SERVICE + ".d") / "ros2-runtime.conf":
            current / "systemd" / (SERVICE + ".d") / "ros2-runtime.conf",
    }
    for link, target in links.items():
        if link.is_symlink() or link.exists():
            if not link.is_symlink() or os.readlink(link) != str(target):
                raise FileExistsError(f"Existing user file at {link}")
    if current.exists() and not current.is_symlink():
        raise FileExistsError(current)
    previous = os.readlink(current) if current.is_symlink() else None
    release = releases / sha256(bundle / "manifest.json")[:20]
    config = {
        "base": str(base), "bridge": str(release / "vehicle-bridge"),
        "camera": "/dev/xt-stcar/camera", "program_number": 1, "label": "national-n10",
        "evidence_prefix": "n10-trial", "vision_backend": "rust_v4l2",
        "base_source": manifest["base_source"], "source_commit": manifest["source_commit"],
        "binary_sha256": manifest["files"]["runtime/route-engine"],
    }
    with tempfile.TemporaryDirectory(dir=releases, prefix=".install-") as temp:
        stage = Path(temp) / "release"
        shutil.copytree(bundle / "runtime", stage)
        shutil.copytree(bundle / "systemd", stage / "systemd")
        shutil.copy2(bundle / "start", stage / "start")
        (stage / "race-launch.json").write_text(json.dumps(config, indent=2) + "\n")
        for name in ["route-engine", "vehicle-bridge", "start"]:
            (stage / name).chmod(0o755)
        env = dict(os.environ, HOME=str(home), LD_LIBRARY_PATH=ROS_LIBS)
        shown = json.loads(subprocess.check_output([stage / "route-engine", "start", "--show"], env=env))
        if (shown["source_commit"] != config["source_commit"] or shown["program"] != 1
                or shown["lidar_model"] != "N10" or shown["lidar_baud"] != 230400):
            raise RuntimeError("Program identity differs from the selected release")
        if release.exists():
            for f in stage.rglob("*"):
                if f.is_file() and sha256(f) != sha256(release / f.relative_to(stage)):
                    raise RuntimeError(f"Existing installation was modified: {f.name}")
        else:
            stage.rename(release)
    created = []
    try:
        replace_link(current, release.relative_to(base))
        for link, target in links.items():
            if not link.is_symlink():
                link.parent.mkdir(exist_ok=True, parents=True)
                link.symlink_to(target)
                created.append(link)
        check = json.loads(subprocess.check_output([entry, "--show"], env=env))
        if Path(check["executable"]).resolve() != (release / "route-engine").resolve():
            raise RuntimeError("start resolved to an unexpected executable")
    except BaseException:
        for link in created:
            link.unlink(missing_ok=True)
        if previous is None:
            current.unlink(missing_ok=True)
        else:
            replace_link(current, previous)
        raise
    return {"installed": str(release), "entry": str(entry), "sha256": sha256(release / "route-engine"),
            "previous": previous, "started": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-only", action="store_true", help="verify files without installing")
    args = parser.parse_args()
    bundle = Path(__file__).resolve().parent
    if args.verify_only:
        print(json.dumps(verify(bundle), indent=2))
        return
    home = Path.home()
    base = home / "xt-stcar-n10"
    base.mkdir(exist_ok=True, mode=0o700)
    with (base / "race-trial.lock").open("a+b") as trial:
        fcntl.flock(trial, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = activate(bundle, home)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
