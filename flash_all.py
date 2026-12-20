"""Build bringup_unit0..3 sequentially and DFU-upload all four Nano ESP32s concurrently.

Arduino Nano ESP32 (``arduino_nano_esp32``) uploads via ``dfu-util`` rather than
``esptool``, so PlatformIO's ``--upload-port`` / ``upload_port`` is ignored. Each
board is pinned instead via ``upload_flags = -S <usb_serial>`` in
``firmware/climber_mcu/platformio.ini``, which serves as the single source of truth.
"""

import argparse
import configparser
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import time

from build_all import resolve_platformio


def parse_unit_serials(ini_path: Path, units: list[int]) -> dict[int, str]:
    """Read each requested unit's DFU USB serial from platformio.ini ``upload_flags``."""
    parser = configparser.ConfigParser(
        inline_comment_prefixes=(";",),
        interpolation=None,
        strict=False,
    )
    if not parser.read(ini_path, encoding="utf-8"):
        raise FileNotFoundError(f"Could not read PlatformIO config: {ini_path}")

    serials: dict[int, str] = {}
    for unit in units:
        section = f"env:bringup_unit{unit}"
        if not parser.has_section(section) or not parser.has_option(section, "upload_flags"):
            raise ValueError(f"Missing upload_flags in [{section}] of {ini_path}")
        raw_flags = parser.get(section, "upload_flags")
        tokens = shlex.split(raw_flags)
        serial: str | None = None
        for idx, tok in enumerate(tokens):
            if tok == "-S" and idx + 1 < len(tokens):
                serial = tokens[idx + 1]
                break
            if tok.startswith("-S") and len(tok) > 2:
                serial = tok[2:]
                break
        if not serial:
            raise ValueError(
                f"Could not find -S <serial> in [{section}] upload_flags={raw_flags!r}"
            )
        serials[unit] = serial
    return serials


def resolve_dfu_util(core_dir: Path | None, env_vars: dict[str, str]) -> str | None:
    """Locate dfu-util from PlatformIO packages or PATH."""
    candidates: list[Path] = []
    if core_dir is not None:
        candidates.append(core_dir / "packages" / "tool-dfuutil-arduino" / "dfu-util")
    if env_core := env_vars.get("PLATFORMIO_CORE_DIR"):
        candidates.append(Path(env_core) / "packages" / "tool-dfuutil-arduino" / "dfu-util")
    candidates.append(Path.home() / ".platformio" / "packages" / "tool-dfuutil-arduino" / "dfu-util")

    for candidate in candidates:
        if candidate.is_file():
            return str(candidate)
    return shutil.which("dfu-util")


def preflight_units(
    dfu_bin: str | None,
    serials: dict[int, str],
) -> dict[int, str]:
    """Probe attached DFU devices by serial and return PRESENT / MISSING / UNKNOWN."""
    statuses: dict[int, str] = {}
    for unit, serial in serials.items():
        if dfu_bin is None:
            statuses[unit] = "UNKNOWN"
            continue
        try:
            probe = subprocess.run(
                [dfu_bin, "-d", "2341:0070", "-S", serial, "-l"],
                capture_output=True,
                text=True,
                timeout=10,
            )
            combined = (probe.stdout or "") + (probe.stderr or "")
            present = probe.returncode == 0 and f'serial="{serial}"' in combined
            statuses[unit] = "PRESENT" if present else "MISSING"
        except (OSError, subprocess.TimeoutExpired):
            statuses[unit] = "MISSING"
    return statuses


def print_preflight_table(serials: dict[int, str], statuses: dict[int, str]) -> None:
    """Print a formatted preflight status table."""
    print(f"{'Unit':<6} {'Env':<16} {'USB Serial':<16} {'Status'}")
    print("-" * 52)
    for unit, serial in serials.items():
        env_name = f"bringup_unit{unit}"
        print(f"{unit:<6} {env_name:<16} {serial:<16} {statuses[unit]}")


def wait_for_runtime_usb(
    successful_units: list[tuple[int, str]],
    timeout_s: float = 20.0,
) -> dict[int, bool | None]:
    """On Linux with /dev/serial/by-id, wait up to timeout_s for CDC runtime ports to return."""
    by_id_dir = Path("/dev/serial/by-id")
    if not by_id_dir.is_dir():
        return {unit: None for unit, _ in successful_units}

    pending = {
        unit: by_id_dir / f"usb-Arduino_NanoESP32_{serial}-if01"
        for unit, serial in successful_units
    }
    returned: dict[int, bool] = {unit: False for unit, _ in successful_units}
    deadline = time.monotonic() + timeout_s

    while pending and time.monotonic() < deadline:
        for unit in list(pending):
            if pending[unit].exists():
                returned[unit] = True
                del pending[unit]
        if pending:
            time.sleep(0.25)

    return dict(returned)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Build bringup_unit0..3 sequentially and DFU-upload concurrently by USB serial."
    )
    parser.add_argument(
        "--units",
        nargs="+",
        type=int,
        choices=[0, 1, 2, 3],
        default=[0, 1, 2, 3],
        help="Unit IDs to flash (default: 0 1 2 3).",
    )
    parser.add_argument(
        "--no-build",
        action="store_true",
        help="Skip the sequential build step and upload existing binaries.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Parse config, run DFU preflight, print plan and commands, and exit without building or uploading.",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="Skip the interactive confirmation prompt.",
    )
    parser.add_argument(
        "--allow-missing",
        action="store_true",
        help="Flash PRESENT units and skip MISSING ones instead of aborting.",
    )
    args = parser.parse_args()

    # Preserve order while deduplicating --units.
    units = list(dict.fromkeys(args.units))

    root = Path(__file__).resolve().parent
    project_dir = root / "firmware" / "climber_mcu"
    ini_path = project_dir / "platformio.ini"

    pio_bin, inferred_core = resolve_platformio()
    env_vars = dict(os.environ)
    env_vars.setdefault("PLATFORMIO_SETTING_ENABLE_TELEMETRY", "No")
    env_vars.setdefault("PLATFORMIO_SETTING_CHECK_PLATFORMIO_INTERVAL", "30")
    if "PLATFORMIO_CORE_DIR" not in env_vars and inferred_core is not None:
        env_vars["PLATFORMIO_CORE_DIR"] = str(inferred_core)

    serials = parse_unit_serials(ini_path, units)
    dfu_bin = resolve_dfu_util(inferred_core, env_vars)
    statuses = preflight_units(dfu_bin, serials)

    print(f"PlatformIO : {pio_bin}")
    print(f"dfu-util   : {dfu_bin or 'unknown'}")
    print()
    print_preflight_table(serials, statuses)
    print()

    missing_units = [u for u in units if statuses[u] == "MISSING"]
    if args.allow_missing:
        target_units = [u for u in units if statuses[u] != "MISSING"]
        if missing_units:
            print(f"Skipping missing units (--allow-missing): {missing_units}")
    else:
        target_units = list(units)

    build_cmd = [pio_bin, "run"]
    for u in target_units:
        build_cmd.extend(["-e", f"bringup_unit{u}"])
    upload_cmds = {
        u: [pio_bin, "run", "-e", f"bringup_unit{u}", "-t", "nobuild", "-t", "upload"]
        for u in target_units
    }

    if args.dry_run:
        print("Dry-run plan (no build or upload will run):")
        if not args.no_build and target_units:
            print(f"  Build  : {' '.join(build_cmd)}")
        elif args.no_build:
            print("  Build  : skipped (--no-build)")
        for u in target_units:
            print(f"  Upload unit {u} ({serials[u]}): {' '.join(upload_cmds[u])}")
        if not target_units:
            print("  No units selected to flash.")
        return 0

    if dfu_bin is None:
        print("Error: dfu-util not found; cannot verify attached DFU boards.", file=sys.stderr)
        return 1

    if missing_units and not args.allow_missing:
        print(
            f"Error: missing unit(s) {missing_units}. Reconnect boards or pass --allow-missing.",
            file=sys.stderr,
        )
        return 1

    if not target_units:
        print("Error: no PRESENT units to flash.", file=sys.stderr)
        return 1

    if not args.yes:
        if not sys.stdin.isatty():
            print(
                "Error: non-interactive stdin without --yes; pass --yes to confirm flashing.",
                file=sys.stderr,
            )
            return 1
        print("SAFETY CHECK before flashing:")
        print("  - Wheel (ODrive) and actuator (RoboClaw) power MUST be OFF.")
        print("  - Supervisor GUI and all serial monitors MUST be closed.")
        reply = input("Type FLASH to proceed: ").strip()
        if reply != "FLASH":
            print("Aborted.")
            return 1

    if not args.no_build:
        print(f"Building {len(target_units)} environment(s) sequentially...")
        build_proc = subprocess.run(build_cmd, cwd=project_dir, env=env_vars)
        if build_proc.returncode != 0:
            print(f"Build failed with exit code {build_proc.returncode}.", file=sys.stderr)
            return build_proc.returncode

    for u in target_units:
        env_name = f"bringup_unit{u}"
        bin_path = project_dir / ".pio" / "build" / env_name / "firmware.bin"
        if not bin_path.is_file():
            print(f"Error: missing built binary {bin_path}", file=sys.stderr)
            return 1

    timestamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out_dir = root / "verification" / "flash" / timestamp
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"Flashing {len(target_units)} unit(s) concurrently (logs: {out_dir})...")

    procs: dict[int, tuple[subprocess.Popen, object, float, Path]] = {}
    for u in target_units:
        log_path = out_dir / f"arm{u}.log"
        log_fh = log_path.open("w", encoding="utf-8")
        started = time.monotonic()
        proc = subprocess.Popen(
            upload_cmds[u],
            cwd=project_dir,
            env=env_vars,
            stdout=log_fh,
            stderr=subprocess.STDOUT,
        )
        procs[u] = (proc, log_fh, started, log_path)

    upload_records: dict[int, dict] = {}
    remaining = dict(procs)
    while remaining:
        for u in list(remaining):
            proc, log_fh, started, log_path = remaining[u]
            rc = proc.poll()
            if rc is not None:
                elapsed = round(time.monotonic() - started, 2)
                log_fh.close()
                upload_records[u] = {
                    "unit": u,
                    "env": f"bringup_unit{u}",
                    "serial": serials[u],
                    "command": upload_cmds[u],
                    "returncode": rc,
                    "seconds": elapsed,
                    "log": str(log_path.relative_to(root)),
                }
                del remaining[u]
        if remaining:
            time.sleep(0.1)

    successful = [(u, serials[u]) for u in target_units if upload_records[u]["returncode"] == 0]
    usb_returned = wait_for_runtime_usb(successful, timeout_s=20.0) if successful else {}

    results: list[dict] = []
    for u in units:
        if u in upload_records:
            rec = upload_records[u]
            rec["runtime_usb_returned"] = usb_returned.get(u)
            rec["skipped"] = False
            results.append(rec)
        else:
            results.append(
                {
                    "unit": u,
                    "env": f"bringup_unit{u}",
                    "serial": serials[u],
                    "skipped": True,
                    "reason": statuses[u],
                    "returncode": None,
                    "seconds": 0.0,
                    "runtime_usb_returned": None,
                }
            )

    (out_dir / "results.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")

    print()
    print(f"{'Unit':<6} {'Env':<16} {'Serial':<16} {'Result':<10} {'Time(s)':<8} {'USB Returned'}")
    print("-" * 74)
    for rec in results:
        if rec.get("skipped"):
            res_str = "SKIPPED"
        elif rec["returncode"] == 0:
            res_str = "OK"
        else:
            res_str = f"FAIL({rec['returncode']})"
        usb_val = rec["runtime_usb_returned"]
        usb_str = "n/a" if usb_val is None else ("yes" if usb_val else "NO")
        print(
            f"{rec['unit']:<6} {rec['env']:<16} {rec['serial']:<16} "
            f"{res_str:<10} {rec['seconds']:<8} {usb_str}"
        )

    any_failed = any(
        not rec.get("skipped") and rec["returncode"] != 0 for rec in results
    )
    return 1 if any_failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
