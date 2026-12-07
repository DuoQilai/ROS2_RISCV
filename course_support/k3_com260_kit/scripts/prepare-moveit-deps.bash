#!/usr/bin/env bash
set -euo pipefail

# Extract the board's native packages without changing its package database.
python3 - "${1:-$HOME/ros2_course_com260_ch26_ch27_deps}" <<'PY'
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shlex
import shutil
import subprocess
import sys
import tarfile
import urllib.request

import apt

if platform.machine() != "riscv64":
    raise SystemExit("Run this script on the COM260 RISC-V board.")

root = Path(sys.argv[1]).expanduser().resolve()
marker = root / ".com260-moveit-deps"
if root.exists() and any(root.iterdir()) and not marker.exists():
    raise SystemExit(f"Refusing to reuse an unmarked directory: {root}")
root.mkdir(parents=True, exist_ok=True)
marker.touch()
manifest = root / "packages.json"

packages = json.loads(manifest.read_text()) if manifest.exists() else []
locked = {package["name"]: package for package in packages}
cache = apt.Cache()
required = ["ros-humble-moveit-ros-planning-interface", "ros-humble-xacro"]
missing = [name for name in required if name not in locked and not cache[name].is_installed]
if missing:
    result = subprocess.run(
        ["apt-get", "--simulate", "--no-upgrade", "--no-remove",
         "--no-install-recommends", "install", *missing],
        env={**os.environ, "LC_ALL": "C"},
        text=True, capture_output=True, check=True,
    )
    for name, version in re.findall(r"^Inst (\S+) \((\S+)", result.stdout, re.M):
        if name in locked:
            if locked[name]["version"] != version:
                raise SystemExit(f"New dependency conflicts with locked version: {name}")
            continue
        package = cache[name]
        if package.is_installed:
            raise SystemExit(f"Unexpected system upgrade requested: {name}")
        candidate = next(v for v in package.versions if v.version == version)
        packages.append({"name": name, "version": version,
                         "uri": candidate.uri, "sha256": candidate.sha256,
                         "size": candidate.size})
    manifest.write_text(json.dumps(packages, indent=2) + "\n")

archives = root / "debs"
sysroot = root / "rootfs"
archives.mkdir(exist_ok=True)
sysroot.mkdir(exist_ok=True)
print(f"Extracting {len(packages)} packages, "
      f"{sum(p['size'] for p in packages) / 1e6:.1f} MB downloaded if not cached.", flush=True)
def valid(path, expected):
    return path.exists() and hashlib.sha256(path.read_bytes()).hexdigest() == expected

for index, package in enumerate(packages, 1):
    archive = archives / (package["name"] + ".deb")
    if not valid(archive, package["sha256"]):
        partial = archive.with_suffix(".part")
        print(f"[{index}/{len(packages)}] {package['name']} {package['version']}", flush=True)
        with urllib.request.urlopen(package["uri"], timeout=60) as source, partial.open("wb") as output:
            shutil.copyfileobj(source, output)
        if not valid(partial, package["sha256"]):
            raise SystemExit(f"SHA-256 mismatch: {package['name']}")
        partial.replace(archive)
    subprocess.run(["dpkg-deb", "--extract", str(archive), str(sysroot)], check=True)

# Development packages may link to runtime libraries already on the board.
for link in sysroot.rglob("*.so*"):
    if link.is_symlink() and not link.exists() and not link.readlink().is_absolute():
        target = (link.parent / link.readlink()).resolve()
        if target.is_relative_to(sysroot):
            installed = Path("/") / target.relative_to(sysroot)
            if installed.is_file():
                target.parent.mkdir(parents=True, exist_ok=True)
                target.symlink_to(installed)

# Imported CMake targets can contain absolute OctoMap/Bullet paths.
# Only relocate paths supplied by this private package extraction.
absolute = re.compile(r"(?<![\w/.-])(?:/opt/ros/humble|/usr)(?:/[\w.+@%-]+)*")
def relocate(match):
    target = sysroot / match[0].lstrip("/")
    return str(target) if target.exists() else match[0]

for path in sysroot.rglob("*"):
    if not path.is_symlink() and path.is_file() and path.suffix in {".cmake", ".pc"}:
        original = path.read_text()
        updated = absolute.sub(relocate, original)
        if updated != original:
            path.write_text(updated)

ros = sysroot / "opt/ros/humble"
usr = sysroot / "usr"

# Use one OctoMap ABI throughout MoveIt and FCL in this private environment.
revision = "df2702ca5e703dec98ebd725782ce13862e87fc8"  # FCL 0.7.0
digest = "3ebcf2470a3ee372440cdec4cb78d1723411c3cf84f419679c2c85317c4c2dae"
archive = root / f"fcl-{revision}.tar.gz"
if not valid(archive, digest):
    url = f"https://codeload.github.com/flexible-collision-library/fcl/tar.gz/{revision}"
    with urllib.request.urlopen(url, timeout=60) as source, archive.open("wb") as output:
        shutil.copyfileobj(source, output)
    if not valid(archive, digest):
        raise SystemExit("FCL source SHA-256 mismatch")
source = root / "src" / f"fcl-{revision}"
if not source.exists():
    with tarfile.open(archive) as tar:
        tar.extractall(root / "src", filter="data")
# FCL 0.7 appends C++11 after CMAKE_CXX_STANDARD; Bianbu's Eigen needs C++14 or newer.
compiler_settings = source / "CMakeModules/CompilerSettings.cmake"
compiler_settings.write_text(compiler_settings.read_text().replace("-std=c++11", "-std=c++17"))
for header in (source / "include").rglob("*.h"):
    text = header.read_text()
    if re.search(r"\bassert\s*\(", text) and "#include <cassert>" not in text:
        header.write_text("#include <cassert>\n" + text)
fcl = root / "fcl"
build = root / "build-fcl"
subprocess.run([
    "cmake", "-S", str(source), "-B", str(build),
    "-DCMAKE_BUILD_TYPE=Release", "-DCMAKE_CXX_STANDARD=17", f"-DCMAKE_INSTALL_PREFIX={fcl}",
    "-DCMAKE_INSTALL_LIBDIR=lib", f"-DCMAKE_PREFIX_PATH={ros};{usr}",
    f"-Doctomap_DIR={ros / 'share/octomap'}", "-DFCL_WITH_OCTOMAP=ON",
    "-DFCL_STATIC_LIBRARY=OFF", "-DFCL_USE_X64_SSE=OFF", "-DBUILD_TESTING=OFF",
    f"-DCMAKE_INSTALL_RPATH={ros / 'lib/riscv64-linux-gnu'};{usr / 'lib/riscv64-linux-gnu'}",
], check=True)
subprocess.run(["cmake", "--build", str(build), "--parallel", "2"], check=True)
subprocess.run(["cmake", "--install", str(build)], check=True)
dynamic = subprocess.check_output(["readelf", "-d", str(fcl / "lib/libfcl.so.0.7")], text=True)
if "[liboctomap.so.1.9]" not in dynamic or "liboctomap.so.1.10" in dynamic:
    raise SystemExit("Private FCL must link to ROS OctoMap 1.9")

paths = {
    "PATH": [ros / "bin"],
    "AMENT_PREFIX_PATH": [ros],
    "CMAKE_PREFIX_PATH": [fcl, ros, usr],
    "LD_LIBRARY_PATH": [fcl / "lib", ros / "lib", ros / "lib/riscv64-linux-gnu",
                        usr / "lib/riscv64-linux-gnu", usr / "lib"],
    "PKG_CONFIG_PATH": [fcl / "lib/pkgconfig", ros / "lib/pkgconfig",
                        usr / "lib/riscv64-linux-gnu/pkgconfig"],
    "PYTHONPATH": sorted(ros.glob("lib/python*/*-packages")) + [usr / "lib/python3/dist-packages"],
}
lines = ["#!/usr/bin/env bash", "source /opt/ros/humble/setup.bash",
         f"export COM260_MOVEIT_ROOT={shlex.quote(str(sysroot))}"]
for variable, entries in paths.items():
    value = ":".join(str(p) for p in entries if p.exists())
    if value:
        lines.append(f"export {variable}={shlex.quote(value)}${{{variable}:+:${variable}}}")
(root / "env.bash").write_text("\n".join(lines) + "\n")
print(f"Ready: source {root / 'env.bash'}")
PY
