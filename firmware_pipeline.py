#!/usr/bin/env python3
"""Build once, freeze a release, and explicitly flash its USB-identified units.

Build and dry-run never open hardware. Actual flashing requires --run and both
physical-condition flags. No nonzero motion or calibration commands are sent.
"""
import argparse
import configparser
from contextlib import contextmanager
import fcntl
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

from build_all import resolve_platformio
from Gui import actuator_live

ROOT = Path(__file__).resolve().parent
ALLOW = frozenset({'firmware', 'unit', 'act power', 'telemetry off', 'telemetry on', 'can status'})


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def stamp():
    return datetime.now(timezone.utc).isoformat()


def save_json(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, indent=2) + '\n')
    temporary.replace(path)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def selected_units(units):
    result = list(range(4)) if units is None else list(units)
    require(bool(result) and all(type(u) is int and 0 <= u < 4 for u in result), 'Units must be 0..3')
    require(len(result) == len(set(result)), 'Duplicate unit selection')
    return result


def device_map(root):
    records = json.loads((root / 'FIRMWARE_MAP.json').read_text())
    require(isinstance(records, list) and len(records) == 4, 'Expected four unit identities in FIRMWARE_MAP.json')
    result = {}
    for item in records:
        unit = item['arm']
        require(type(unit) is int and unit in range(4) and unit not in result, 'Invalid/duplicate mapped unit')
        require(re.fullmatch(r'[0-9A-Fa-f]{12}', item['usb_serial']), 'Invalid USB serial')
        result[unit] = item['usb_serial']
    require(len(set(result.values())) == 4, 'Duplicate mapped USB serial')
    return result


def source_hashes(project):
    paths = [project / 'platformio.ini']
    for folder in ('src', 'include', 'lib', 'vendor'):
        paths.extend(p for p in (project / folder).rglob('*') if p.is_file() and '.git' not in p.parts)
    return {str(p.relative_to(project)): digest(p) for p in sorted(paths)}


def source_expectations(project, units):
    code = (project / 'src/bringup.cpp').read_text()
    telemetry = (project / 'src/actuator_live_telemetry.h').read_text()
    current = (project / 'src/actuator_current_limit.h').read_text()
    def unique(pattern, text):
        matches = set(re.findall(pattern, text))
        require(len(matches) == 1, 'Cannot determine runtime contract: ' + pattern)
        return matches.pop()
    expected = {
        'revision': unique(r'revision=([^;\s"]+);', code),
        'manual_power': int(unique(r'DEFAULT_MANUAL_POWER\s*=\s*(\d+)\s*;', telemetry)),
        'telemetry_version': int(unique(r'"ACT_LIVE,(\d+),', telemetry)),
        'actuator_current_target_raw': int(unique(r'TARGET_RAW\s*=\s*(\d+)\s*;', current)),
        'actuator_current_min_raw': int(unique(r'MIN_ACCEPTED_RAW\s*=\s*(\d+)\s*;', current)),
        'local_odrive_node_id': 0,
        'bench_diagnostics': False,
    }
    config = configparser.ConfigParser(interpolation=None)
    config.read(project / 'platformio.ini')
    for unit in units:
        flags = config[f'env:bringup_unit{unit}']['build_flags']
        for name, value in [('UNIT_ID', unit), ('LOCAL_ODRIVE_NODE_ID', 0), ('ENABLE_BENCH_DIAGNOSTICS', 0)]:
            actual = re.findall(r'-D' + name + r'=(\d+)\b', flags)
            require(actual == [str(value)], f'Unexpected {name} for unit {unit}')
    return expected


def check_image(entry, expected):
    path = Path(entry['image_path'])
    data = path.read_bytes()
    require(len(data) == entry['bytes'] and hashlib.sha256(data).hexdigest() == entry['sha256'],
            f'Image size/hash mismatch for unit {entry["unit"]}')
    require(('revision=' + expected['revision'] + ';').encode() in data,
            f'Exact revision missing from unit {entry["unit"]} image')


def build_release(out, units=None, jobs=2, root=ROOT):
    units = selected_units(units)
    require(type(jobs) is int and jobs > 0, 'Jobs must be positive')
    out = Path(out).resolve()
    require(not out.exists(), 'Release directory exists; choose a new directory')
    project = root / 'firmware/climber_mcu'
    identities = device_map(root)
    before = source_hashes(project)
    expected = source_expectations(project, units)
    pio, _ = resolve_platformio()
    command = [pio, 'run', '-d', str(project), '-j', str(jobs)]
    for unit in units:
        command += ['-e', f'bringup_unit{unit}']
    environment = dict(os.environ)
    environment.setdefault('PLATFORMIO_SETTING_ENABLE_TELEMETRY', 'No')
    # Preserve the caller's core setting. Adding even the default CORE_DIR changes
    # PlatformIO's project checksum and discards otherwise usable build objects.
    out.mkdir(parents=True, exist_ok=False)
    result = {'started_utc': stamp(), 'command': command, 'completed': False}
    save_json(out / 'build-result.json', result)
    try:
        print('Building normal units ' + ', '.join(map(str, units)) + '; using the existing PlatformIO cache.', flush=True)
        with (out / 'build.log').open('w') as log:
            process = subprocess.run(command, cwd=root, env=environment, stdout=log, stderr=subprocess.STDOUT)
        result['returncode'] = process.returncode
        require(process.returncode == 0, 'Build failed; see build.log. No deployable manifest was created.')
        require(source_hashes(project) == before, 'Sources changed during build; build a new release')
        images = []
        for unit in units:
            env = f'bringup_unit{unit}'
            source = project / '.pio/build' / env / 'firmware.bin'
            destination = out / f'{env}.bin'
            shutil.copyfile(source, destination)
            entry = {'unit': unit, 'env': env, 'usb_serial': identities[unit], 'image': destination.name,
                     'bytes': destination.stat().st_size, 'sha256': digest(destination)}
            check_image(dict(entry, image_path=destination), expected)
            images.append(entry)
        manifest = {'schema_version': 1, 'created_utc': stamp(), 'expected': expected,
                    'sources_sha256': before, 'images': images}
        save_json(out / 'manifest.json', manifest)
        result['completed'] = True
    except BaseException as error:
        result['error'] = str(error)
        raise
    finally:
        result['ended_utc'] = stamp()
        save_json(out / 'build-result.json', result)
    print('Saved release: ' + str(out / 'manifest.json'), flush=True)
    return out / 'manifest.json'


def validate_manifest(path, units=None, root=ROOT):
    path = Path(path).resolve()
    manifest = json.loads(path.read_text())
    require(type(manifest.get('schema_version')) is int and manifest['schema_version'] == 1, 'Unsupported release manifest; use firmware_pipeline.py build')
    expected = manifest['expected']
    require(isinstance(expected['revision'], str) and re.fullmatch(r'[A-Za-z0-9_.+-]+', expected['revision']), 'Invalid revision')
    require(type(expected['manual_power']) is int and 1 <= expected['manual_power'] <= 127, 'Invalid manual power')
    require(type(expected['telemetry_version']) is int and expected['telemetry_version'] in (1, 2), 'Unsupported telemetry version')
    require(type(expected['local_odrive_node_id']) is int and expected['local_odrive_node_id'] == 0 and expected['bench_diagnostics'] is False, 'Only normal node-0 firmware may be flashed')
    require(type(expected['actuator_current_target_raw']) is int and type(expected['actuator_current_min_raw']) is int and
            0 < expected['actuator_current_min_raw'] <= expected['actuator_current_target_raw'] <= 0xffffffff, 'Invalid current-limit contract')
    identities = device_map(root)
    seen = set()
    entries = []
    for original in manifest['images']:
        entry = dict(original)
        unit = entry['unit']
        require(type(unit) is int and unit in range(4) and unit not in seen, 'Invalid/duplicate manifest unit')
        seen.add(unit)
        require(entry['env'] == f'bringup_unit{unit}', 'Environment/unit mismatch or bench image')
        require(entry['usb_serial'] == identities[unit], 'USB identity mismatch')
        require(isinstance(entry['image'], str) and Path(entry['image']).name == entry['image'], 'Image must be a release-local filename')
        image_path = (path.parent / entry['image']).resolve()
        require(image_path.parent == path.parent, 'Image escaped the release directory')
        entry['image_path'] = image_path
        check_image(entry, expected)
        entries.append(entry)
    require(bool(entries), 'Empty release')
    chosen = [e['unit'] for e in entries] if units is None else selected_units(units)
    require(set(chosen) <= seen, 'Requested unit is absent from the release')
    return manifest, [next(e for e in entries if e['unit'] == u) for u in chosen]


def resolve_dfu():
    candidates = []
    if os.environ.get('DFU_UTIL_BIN'):
        candidates.append(Path(os.environ['DFU_UTIL_BIN']))
    if os.environ.get('PLATFORMIO_CORE_DIR'):
        candidates.append(Path(os.environ['PLATFORMIO_CORE_DIR']) / 'packages/tool-dfuutil-arduino/dfu-util')
    try:
        _, core = resolve_platformio()
        if core:
            candidates.append(core / 'packages/tool-dfuutil-arduino/dfu-util')
    except FileNotFoundError:
        pass
    candidates.append(Path.home() / '.platformio/packages/tool-dfuutil-arduino/dfu-util')
    if shutil.which('dfu-util'):
        candidates.append(Path(shutil.which('dfu-util')))
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    raise RuntimeError('dfu-util not found; set DFU_UTIL_BIN')


def port_for(entry):
    return Path('/dev/serial/by-id') / ('usb-Arduino_NanoESP32_' + entry['usb_serial'] + '-if01')


def ensure_unowned(port):
    require(port.exists(), 'Target USB missing: ' + str(port))
    target = str(port.resolve())
    for process in Path('/proc').glob('[0-9]*'):
        if int(process.name) == os.getpid():
            continue
        try:
            for fd in (process / 'fd').iterdir():
                try:
                    link = os.readlink(fd)
                except OSError:
                    continue
                require(link != target, f'Target serial owned by process {process.name}; close its connection first')
        except (FileNotFoundError, PermissionError):
            continue


class SerialLink:
    def __init__(self, port, unit, out, record):
        import serial  # Build/dry-run do not need pyserial or access hardware.
        self.unit, self.out, self.record = unit, out, record
        self.monitor = actuator_live.TelemetryStore()
        self.pending = b''
        self.serial = serial.Serial(port=None, baudrate=115200, timeout=.04, write_timeout=1, exclusive=True)
        self.serial.dtr = True
        self.serial.rts = True
        self.serial.port = str(port)
        try:
            self.serial.open()
            self.collect(.5)
        except BaseException:
            self.serial.close()
            raise

    def collect(self, seconds):
        lines = []
        end = time.monotonic() + seconds
        with (self.out / 'serial.log').open('a') as log:
            while time.monotonic() < end:
                self.pending += self.serial.read(max(1, min(8192, self.serial.in_waiting)))
                require(len(self.pending) < 65536, 'Unterminated serial response')
                while b'\n' in self.pending:
                    line, self.pending = self.pending.split(b'\n', 1)
                    text = line.decode(errors='replace')
                    log.write(text + '\n')
                    lines.append(text)
                    self.monitor.feed(self.unit, text)
        return lines

    def cmd(self, command, seconds=1.2):
        require(command in ALLOW, 'Command not allowed during firmware deployment')
        self.collect(.12)
        step = {'command': command, 'started_utc': stamp()}
        self.record['steps'].append(step)
        save_json(self.out / 'result.json', self.record)
        if self.pending.strip() == b'bringup>':
            self.pending = b''
        self.serial.write((command + '\n').encode())
        self.serial.flush()
        lines = self.collect(seconds)
        if b'bringup>' in self.pending:
            lines.append(self.pending.decode(errors='replace'))
            self.pending = b''
        response = '\n'.join(line for line in lines if line.strip() and not any(
            marker in line for marker in ('ODRIVE_PART,', 'ODRIVE_LIVE,', 'ACT_PART,', 'ACT_LIVE,')))
        step.update(response=response, ended_utc=stamp())
        save_json(self.out / 'result.json', self.record)
        require('bringup>' in response, 'No completion prompt for ' + command)
        print(f'unit{self.unit} {command}: ' + response.replace('\n', ' | '), flush=True)
        return response

    def close(self):
        self.serial.close()


def verify_identity(link, unit, expected=None):
    response = link.cmd('firmware')
    if 'Unknown command.' in response:
        response = link.cmd('firmware')  # Read-only synchronization retry, never upload retry.
    require(re.search(r'\bunit=' + str(unit) + r';', response), 'Incorrect firmware unit')
    if expected:
        require('revision=' + expected['revision'] + ';' in response, 'Incorrect runtime revision')
        require(re.search(r'\bbench=off(?:\s|$)', response), 'Bench diagnostics must be off')
        power = link.cmd('act power')
        match = re.search(r'Manual actuator power=(\d+)/127 \([^\n]*\); reboot default=(\d+)\.', power)
        require(match and all(int(v) == expected['manual_power'] for v in match.groups()), 'Manual default mismatch')
    identity = link.cmd('unit')
    require(re.search(r'unit id: ' + str(unit) + r', local ODrive CAN node id: 0(?:\D|$)', identity), 'Incorrect unit/node identity')
    return response


def wait_for_port(port):
    time.sleep(3)
    deadline = time.monotonic() + 15
    while not port.exists() and time.monotonic() < deadline:
        time.sleep(.2)
    require(port.exists(), 'Runtime USB did not return')


def flash_one(entry, expected, out, dfu, root=ROOT):
    unit = entry['unit']
    out.mkdir(parents=True, exist_ok=False)
    record = {k: v for k, v in entry.items() if k != 'image_path'}
    record.update(started_utc=stamp(), expected=expected, upload_attempted=False,
                  runtime_verified=False, completed=False, powered_sensor_validation=False, steps=[])
    save_json(out / 'result.json', record)
    link = None
    try:
        check_image(entry, expected)
        port = port_for(entry)
        ensure_unowned(port)
        link = SerialLink(port, unit, out, record)
        record['old_firmware'] = verify_identity(link, unit)
        link.cmd('telemetry off')
        link.close()
        link = None
        ensure_unowned(port)
        probe = subprocess.run([dfu, '-d', '2341:0070', '-S', entry['usb_serial'], '-l'],
                               capture_output=True, text=True, timeout=10)
        listing = probe.stdout + probe.stderr
        (out / 'dfu-list.txt').write_text(listing)
        require(probe.returncode == 0 and listing.count('serial="' + entry['usb_serial'] + '"') == 1,
                'DFU target not uniquely selectable')
        # Upload a private snapshot so later edits to the release cannot change its bytes mid-transfer.
        upload = out / 'upload.bin'
        shutil.copyfile(entry['image_path'], upload)
        check_image(dict(entry, image_path=upload), expected)
        record.update(upload_attempted=True, upload_started_utc=stamp())
        save_json(out / 'result.json', record)
        with (out / 'upload.log').open('w') as log:
            process = subprocess.run([dfu, '-d', '2341:0070', '-S', entry['usb_serial'], '-Q', '-D', str(upload)],
                                     stdout=log, stderr=subprocess.STDOUT, timeout=60)
        record['upload_exit_code'] = process.returncode
        save_json(out / 'result.json', record)
        require(process.returncode == 0 and 'Download done.' in (out / 'upload.log').read_text(),
                'Upload failed/uncertain; inspect this attempt before retrying')
        wait_for_port(port)
        link = SerialLink(port, unit, out, record)
        record['new_firmware'] = verify_identity(link, unit, expected)
        link.collect(1.2)
        sample = link.monitor.sample(unit)
        require(sample is not None and sample.version == expected['telemetry_version'] and
                0 <= time.monotonic() - sample.received < actuator_live.STALE_SECONDS,
                'Fresh expected ACT_LIVE stream not confirmed')
        record['telemetry_sample'] = vars(sample)
        record['post_can_status'] = link.cmd('can status')
        link.cmd('telemetry on')
        record.update(runtime_verified=True, completed=True)
    except BaseException as error:
        record['error'] = str(error)
        raise
    finally:
        if link:
            link.close()
        record['ended_utc'] = stamp()
        save_json(out / 'result.json', record)
    return record


def record_installation(root, entry, expected, result_path):
    path = root / 'FIRMWARE_MAP.json'
    records = json.loads(path.read_text())
    item = next(item for item in records if item['arm'] == entry['unit'])
    require(item['usb_serial'] == entry['usb_serial'], 'Device map changed during deployment')
    def name(p):
        try:
            return str(p.relative_to(root))
        except ValueError:
            return str(p)
    item.update(image=name(entry['image_path']), sha256=entry['sha256'], image_bytes=entry['bytes'],
                revision=expected['revision'], boot_revision=expected['revision'],
                current_installed_revision=expected['revision'],
                status='UPLOADED; RUNTIME REVISION, UNIT, DEFAULT AND TELEMETRY VERIFIED',
                platformio_env=entry['env'], local_odrive_node_id=0, bench_diagnostics=False,
                installation_evidence=name(result_path), installed_verified_utc=stamp(),
                manual_actuator_default_power=expected['manual_power'],
                actuator_monitor_telemetry_version=expected['telemetry_version'],
                verification_method='Serial-targeted DFU and post-reboot runtime checks; no full-flash readback.',
                actuator_stationary_verified=False,
                actuator_stationary_basis='Operator confirmed supported, stationary, motor power off; USB connected.',
                motion_command_tested=False, speed_tracking_verified=False,
                actuator_current_readback_verified=False, actuator_monitor_powered_test=False,
                actuator_current_target_amps=expected['actuator_current_target_raw'] / 100,
                actuator_current_setting_behavior=(
                    f"Compiled accepted range {expected['actuator_current_min_raw'] / 100:.2f}–"
                    f"{expected['actuator_current_target_raw'] / 100:.2f} A; powered readback and NVM save not performed during this update"),
                odrive_nvm_saved_during_deployment=False,
                wheel_can_status='Captured in installation evidence during motor-power-off update.')
    save_json(path, records)


@contextmanager
def deployment_lock(root):
    # Held across serial-close/DFU/reconnect gaps and installation-map writes.
    with (root / '.firmware-pipeline.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError('Another firmware deployment is running') from error
        try:
            yield
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)


def run_flash(manifest_path, out=None, units=None, run=False, physical_stationary=False, motor_power_off=False, root=ROOT):
    manifest_path = Path(manifest_path).resolve()
    manifest, entries = validate_manifest(manifest_path, units, root)
    plan = {'manifest': str(manifest_path), 'manifest_sha256': digest(manifest_path), 'expected': manifest['expected'],
            'units': [{k: v for k, v in entry.items() if k != 'image_path'} for entry in entries]}
    if not run:
        print(json.dumps(dict(plan, dry_run=True), indent=2))
        return plan
    require(physical_stationary and motor_power_off,
            'Flashing requires --physical-stationary and --motor-power-off (supported robot, USB connected)')
    require(out is not None, 'Flashing requires a new --out attempt directory')
    out = Path(out).resolve()
    require(not out.exists(), 'Attempt directory exists; inspect it before starting a new attempt')
    with deployment_lock(root):
        dfu = resolve_dfu()
        # Validate every selected port before opening any port or uploading any image.
        for entry in entries:
            ensure_unowned(port_for(entry))
        out.mkdir(parents=True, exist_ok=False)
        attempt = dict(plan, started_utc=stamp(), completed=False, verified_units=[],
                       operator_confirmed_supported_stationary=True, operator_confirmed_motor_power_off=True)
        save_json(out / 'attempt.json', attempt)
        try:
            for entry in entries:
                unit_out = out / f'unit{entry["unit"]}'
                flash_one(entry, manifest['expected'], unit_out, dfu, root)
                record_installation(root, entry, manifest['expected'], unit_out / 'result.json')
                attempt['verified_units'].append(entry['unit'])
                save_json(out / 'attempt.json', attempt)
            attempt['completed'] = True
        except BaseException as error:
            attempt['error'] = str(error)
            raise
        finally:
            attempt['ended_utc'] = stamp()
            save_json(out / 'attempt.json', attempt)
        return attempt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    build = commands.add_parser('build', help='Incremental PlatformIO build and frozen release; no hardware access')
    build.add_argument('--out', type=Path, required=True, help='New release directory')
    build.add_argument('--units', type=int, nargs='+', choices=range(4))
    build.add_argument('--jobs', type=int, default=2)
    flash = commands.add_parser('flash', help='Validate and print a plan; only --run accesses hardware')
    flash.add_argument('manifest', type=Path)
    flash.add_argument('--units', type=int, nargs='+', choices=range(4))
    flash.add_argument('--out', type=Path, help='New attempt directory (required with --run)')
    flash.add_argument('--run', action='store_true')
    flash.add_argument('--physical-stationary', action='store_true', help='Confirm robot independently supported and stationary')
    flash.add_argument('--motor-power-off', action='store_true', help='Confirm motor power off with USB connected')
    args = parser.parse_args(argv)
    try:
        if args.command == 'build':
            build_release(args.out, args.units, args.jobs)
        else:
            run_flash(args.manifest, args.out, args.units, args.run, args.physical_stationary, args.motor_power_off)
    except (RuntimeError, OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as error:
        print('ERROR: ' + str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
