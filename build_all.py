import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import time


def resolve_platformio() -> tuple[str, Path | None]:
    """Locate the PlatformIO CLI executable and matching core directory."""
    candidates: list[Path] = []
    if env_bin := os.environ.get("PLATFORMIO_BIN"):
        candidates.append(Path(env_bin))
    if which_bin := shutil.which("platformio"):
        candidates.append(Path(which_bin))
    candidates.append(Path.home() / ".platformio" / "penv" / "bin" / "platformio")
    candidates.append(Path("/home/frc-orin/.platformio/penv/bin/platformio"))

    for candidate in candidates:
        if candidate.is_file():
            resolved = candidate
            core_dir: Path | None = None
            if (
                len(resolved.parts) >= 4
                and resolved.parent.name == "bin"
                and resolved.parent.parent.name == "penv"
            ):
                core_dir = resolved.parent.parent.parent
            return str(resolved), core_dir
    raise FileNotFoundError("Could not locate platformio executable")


def build_env(
    pio_bin: str,
    project_dir: Path,
    log_path: Path,
    env_vars: dict[str, str],
    env_name: str,
    unit: int,
    image_dest: Path,
) -> dict:
    """Build one PlatformIO environment sequentially and export its firmware.bin."""
    command = [pio_bin, "run", "-c", "platformio.ini", "-e", env_name]
    started = time.monotonic()
    with log_path.open("w") as log:
        result = subprocess.run(
            command,
            cwd=project_dir,
            env=env_vars,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    elapsed = round(time.monotonic() - started, 2)
    record: dict = {
        "unit": unit,
        "env": env_name,
        "returncode": result.returncode,
        "seconds": elapsed,
        "command": command,
    }
    if result.returncode == 0:
        built_bin = project_dir / ".pio" / "build" / env_name / "firmware.bin"
        if built_bin.is_file():
            image_dest.parent.mkdir(parents=True, exist_ok=True)
            data = built_bin.read_bytes()
            image_dest.write_bytes(data)
            record["image"] = str(image_dest.relative_to(project_dir.parents[1]))
            record["image_bytes"] = len(data)
            record["sha256"] = hashlib.sha256(data).hexdigest()
        else:
            record["returncode"] = 1
            record["error"] = f"Missing built binary: {built_bin}"
    print(json.dumps(record), flush=True)
    return record



def upload_images(root: Path, project_dir: Path, results: list[dict]) -> int:
    """Offer exact-serial DFU upload for successfully built normal unit images."""
    successful = [item for item in results if item["returncode"] == 0 and item["env"].startswith("bringup_unit") and "_bench" not in item["env"]]
    if not successful:
        print("No successful normal-unit images to upload.")
        return 1
    answer = input("Upload firmware now? [y/N] ").strip().lower()
    if answer not in ("y", "yes"):
        print("Upload skipped.")
        return 0
    mapping = json.loads((root / "FIRMWARE_MAP.json").read_text())
    serials = {int(row["arm"]): row["usb_serial"] for row in mapping}
    dfu = Path.home() / ".platformio" / "packages" / "tool-dfuutil-arduino" / "dfu-util"
    if not dfu.is_file():
        found = shutil.which("dfu-util")
        if found:
            dfu = Path(found)
    if not dfu.is_file():
        print("dfu-util not found; install PlatformIO's Arduino DFU package or add dfu-util to PATH.")
        return 1
    print("Robot must be supported and stationary; motor power must be off, with USB connected.")
    if input("Confirm these conditions? [y/N] ").strip().lower() not in ("y", "yes"):
        print("Upload cancelled.")
        return 1
    print("Select upload target:")
    for item in successful:
        print(f"  {item['unit']}: unit {item['unit']} (USB {serials[item['unit']]})")
    choice = input("Unit number, 'all', or Enter to cancel: ").strip().lower()
    selected = successful if choice == "all" else [item for item in successful if str(item["unit"]) == choice]
    if not selected:
        print("Upload cancelled: choose a listed unit or 'all'.")
        return 1
    failures = []
    uploaded = []
    for item in selected:
        unit = item["unit"]
        serial_number = serials.get(unit)
        if not serial_number:
            print(f"Unit {unit}: no USB serial is recorded; skipping.")
            failures.append(unit)
            continue
        try:
            probe = subprocess.run([str(dfu), "-d", "2341:0070", "-S", serial_number, "-l"], capture_output=True, text=True)
        except OSError as error:
            print(f"Unit {unit}: DFU probe failed ({error}); skipping.")
            failures.append(unit)
            continue
        listing = probe.stdout + probe.stderr
        if probe.returncode or listing.count(f'serial="{serial_number}"') != 1:
            print(f"Unit {unit}: exact DFU device not found uniquely; skipping.")
            failures.append(unit)
            continue
        image = project_dir / ".pio" / "build" / item["env"] / "firmware.bin"
        print(f"Uploading unit {unit} ({serial_number})...")
        try:
            result = subprocess.run([str(dfu), "-d", "2341:0070", "-S", serial_number, "-Q", "-D", str(image)])
        except OSError as error:
            print(f"Unit {unit}: upload could not start ({error}); continuing to next board.")
            failures.append(unit)
            continue
        if result.returncode:
            print(f"Unit {unit}: upload failed (exit {result.returncode}); continuing to next board without retry.")
            failures.append(unit)
            continue
        print(f"Unit {unit}: upload complete.")
        uploaded.append(unit)
    print("Upload summary — succeeded: " + (", ".join(map(str, uploaded)) if uploaded else "none"))
    if failures:
        print("Upload incomplete for unit(s): " + ", ".join(map(str, failures)))
        return 1
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Build unified Climber MCU firmware environments.")
    parser.add_argument("--upload", action="store_true", help="Prompt to upload successful normal-unit images via serial-targeted DFU.")
    parser.add_argument(
        "--bench",
        action="store_true",
        help="Also build opt-in bench environments (bringup_unit0_bench, bringup_unit2_bench).",
    )
    args = parser.parse_args()

    root = Path(__file__).resolve().parent
    project_dir = root / "firmware" / "climber_mcu"
    out = root / "verification" / "build"
    out.mkdir(parents=True, exist_ok=True)

    pio_bin, inferred_core = resolve_platformio()
    env_vars = dict(os.environ)
    env_vars.setdefault("PLATFORMIO_SETTING_ENABLE_TELEMETRY", "No")
    env_vars.setdefault("PLATFORMIO_SETTING_CHECK_PLATFORMIO_INTERVAL", "30")

    targets: list[tuple[int, str, Path, Path]] = [
        (
            unit,
            f"bringup_unit{unit}",
            out / f"arm{unit}.log",
            root / "units" / f"arm{unit}" / "firmware_images" / f"bringup_unit{unit}_v19_unified.bin",
        )
        for unit in range(4)
    ]
    if args.bench:
        for unit in (0, 2):
            env_name = f"bringup_unit{unit}_bench"
            targets.append(
                (
                    unit,
                    env_name,
                    out / f"arm{unit}_bench.log",
                    root / "units" / f"arm{unit}" / "firmware_images" / f"{env_name}_v19_unified.bin",
                )
            )

    results = [
        build_env(pio_bin, project_dir, log_path, env_vars, env_name, unit, image_dest)
        for unit, env_name, log_path, image_dest in targets
    ]
    (out / "results.json").write_text(json.dumps(results, indent=2) + "\n")
    built = [item["unit"] for item in results if item["returncode"] == 0]
    build_failed = [item["unit"] for item in results if item["returncode"] != 0]
    print("Build summary — succeeded: " + (", ".join(map(str, built)) if built else "none"))
    if build_failed:
        print("Build summary — failed: " + ", ".join(map(str, build_failed)))
    if args.upload and not build_failed:
        return upload_images(root, project_dir, results)
    return int(bool(build_failed))


if __name__ == "__main__":
    raise SystemExit(main())
