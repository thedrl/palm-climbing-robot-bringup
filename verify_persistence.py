from pathlib import Path
import json
import os
import subprocess
import sys

root = Path(__file__).resolve().parent
directory = root / "persistence"
src_dir = root / "firmware" / "climber_mcu" / "src"
sys.path.insert(0, str(directory))
import test_unified_bringup  # noqa: E402
import generate_safety_contract  # noqa: E402

assert generate_safety_contract.sync_header(check_only=True), (
    "firmware/climber_mcu/src/safety_contract.h is out of date with safety_contract.json; "
    "run: python3 generate_safety_contract.py"
)

canonical_headers = (
    "wheel/odrive_sdo.h",
    "wheel/wheel_persistence_policy.h",
    "wheel/wheel_persistence_runtime.h",
    "wheel/wheel_tuning_policy.h",
    "wheel/wheel_tuning_runtime.h",
    "actuator/actuator_persistence.h",
    "actuator/actuator_persistence_runtime.h",
)

# Verify single-source layout: canonical headers live only under firmware/climber_mcu/src/{actuator,wheel}/
for name in canonical_headers:
    assert (src_dir / name).is_file(), f"Missing canonical header: {src_dir / name}"
    assert not (directory / Path(name).name).exists(), f"Duplicate header still present: {directory / Path(name).name}"

stray_bringup = sorted(root.rglob("bringup.cpp"))
assert stray_bringup == [src_dir / "bringup.cpp"], f"Unexpected bringup.cpp copies: {stray_bringup}"

results = []
env = dict(os.environ, ASAN_OPTIONS="detect_leaks=0")

test_specs = (
    ("test_wheel_persistence", ()),
    ("test_wheel_tuning", ()),
    ("test_actuator_persistence", ()),
    ("test_actuator_persistence_runtime", ("actuator/roboclaw_packet.cpp", "actuator/actuator_safety.cpp")),
    ("test_actuator_live", ("actuator/roboclaw_packet.cpp", "actuator/actuator_safety.cpp")),
    ("test_actuator_hold", ("actuator/roboclaw_packet.cpp", "actuator/actuator_safety.cpp")),
    ("test_roboclaw_packet", ("actuator/roboclaw_packet.cpp", "actuator/actuator_safety.cpp")),
)

for name, extra_sources in test_specs:
    binary = directory / name
    command = [
        "g++",
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-fsanitize=address,undefined",
        f"-I{src_dir}",
        f"-I{src_dir / 'actuator'}",
        f"-I{src_dir / 'wheel'}",
        f"-I{src_dir / 'bench'}",
        str(directory / f"{name}.cpp"),
        *[str(src_dir / src) for src in extra_sources],
        "-o",
        str(binary),
    ]
    subprocess.run(command, check=True)
    process = subprocess.run([str(binary)], env=env, capture_output=True, text=True)
    results.append(
        {
            "test": name,
            "returncode": process.returncode,
            "output": process.stdout,
            "stderr": process.stderr,
        }
    )
    print(process.stdout, end="", flush=True)
    if process.returncode:
        print(process.stderr, flush=True)
        raise SystemExit(process.returncode)

results.extend(test_unified_bringup.run_all())

ver_dir = root / "verification"
ver_dir.mkdir(parents=True, exist_ok=True)
(ver_dir / "tests.json").write_text(json.dumps(results, indent=2) + "\n")
print("All unified firmware checks and host persistence/stop/config/RoboClaw tests passed.")
