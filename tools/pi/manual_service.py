#!/usr/bin/env python3
"""Boot and reconnect lifecycle for the prebuilt manual stack; never enable drives."""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import shutil
import signal
import stat
import subprocess
import sys
import threading
import time

import yaml
from can_link import adapter_description, validate_link

SERVICE = 'moboterra-manual.service'
BASE_COMMIT = '4f57a8ec0f44e03e29bb1ba25805b27d4f635b98'
CRITICAL = {'mobotic_driver', 'paced_socket_can_sender', 'manual_drive_control',
            'remdevice_control', 'romb_kinematics_adapter', 'agv_kinematics'}
RECEIVER = 'socket_can_receiver_node_exe'


def log(message):
    print(message, flush=True)


def profile_path(runtime):
    return Path(runtime) / 'overlay/share/mobotic_config/config/platform.yaml'


def settings(runtime):
    data = yaml.safe_load(profile_path(runtime).read_text())['can']['drives']
    interface, bitrate = data['interface'], data['bitrate']
    if not isinstance(interface, str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_-]{0,14}', interface):
        raise ValueError('Invalid drive interface name')
    if type(bitrate) is not int or not 10000 <= bitrate <= 1000000:
        raise ValueError('Invalid classical CAN bitrate')
    if data.get('listen_only', False) is not False:
        raise ValueError('Manual drive CAN must transmit')
    return interface, bitrate


def ip(*arguments):
    binary = shutil.which('ip', path='/usr/sbin:/usr/bin:/sbin:/bin')
    if binary is None:
        raise RuntimeError('iproute2 is required')
    return subprocess.run([binary, *arguments], check=True, capture_output=True,
                          text=True, timeout=5).stdout


def links():
    return [entry for entry in json.loads(ip('-json', '-details', 'link', 'show', 'type', 'can'))
            if entry.get('linkinfo', {}).get('info_kind') == 'can']


def usb_serial(interface):
    device = Path('/sys/class/net') / interface / 'device'
    try:
        device = device.resolve(strict=True)
        for parent in (device, *device.parents):
            if (parent / 'idVendor').is_file():
                serial = parent / 'serial'
                return serial.read_text().strip() if serial.is_file() else ''
    except OSError:
        pass
    return ''


def choose_link(entries, interface, serial=''):
    named = next((entry for entry in entries if entry['ifname'] == interface), None)
    if serial:
        matched = [entry for entry in entries if usb_serial(entry['ifname']) == serial]
        if len(matched) != 1:
            raise RuntimeError(f'Waiting for exactly one CAN adapter with serial {serial}')
        if named is not None and matched[0]['ifname'] != interface:
            raise RuntimeError(f'{interface} belongs to another adapter; refusing to reconfigure it')
        return matched[0]
    if named is not None:
        return named
    if len(entries) == 1:
        return entries[0]
    raise RuntimeError(f'Waiting for {interface}; no unambiguous replacement adapter')


def stack_processes(proc=Path('/proc')):
    """Detect existing CAN writers before touching the physical interface."""
    found = []
    names = CRITICAL | {RECEIVER, 'socket_can_sender_node_exe'}
    for path in proc.iterdir():
        if not path.name.isdigit() or int(path.name) == os.getpid():
            continue
        try:
            args = [a.decode(errors='replace') for a in path.joinpath('cmdline').read_bytes().split(b'\0') if a]
        except (OSError, PermissionError):
            continue
        virtual = 'stack_type:=virtual' in args
        launching = ('mobotic_bringup' in args and 'moboterra.launch.py' in args and not virtual)
        guarded = 'mobotic_bringup.shutdown_guard' in args
        writer = any(Path(a).name in names for a in args[:2]) and (
            '__ns:=/moboterra' in args or any(a.startswith('__ns:=/moboterra/') for a in args))
        clearing = any(Path(a).name == 'clear_joystick_error.py' for a in args[:2])
        if launching or guarded or writer or clearing:
            found.append((int(path.name), ' '.join(args)))
    return found


@contextmanager
def stopped_lock(runtime):
    import fcntl
    directory = Path(runtime) / 'runtime'
    directory.mkdir(exist_ok=True)
    descriptor = os.open(directory / 'native-stack.lock',
        os.O_CREAT | os.O_RDWR | getattr(os, 'O_NOFOLLOW', 0), 0o600)
    with os.fdopen(descriptor, 'a') as lock:
        details = os.fstat(lock.fileno())
        if not stat.S_ISREG(details.st_mode) or details.st_nlink != 1:
            raise RuntimeError('Invalid native stack lock file')
        if os.geteuid() == 0:
            owner = directory.stat()
            os.fchown(lock.fileno(), owner.st_uid, owner.st_gid)
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError('Another native launch holds the stack lock') from error
        active = stack_processes()
        if active:
            raise RuntimeError('Existing MoboTerra processes must be stopped first: ' + str(active))
        yield


def prepare(runtime, serial='', wait=60):
    interface, bitrate = settings(runtime)
    deadline, previous = time.monotonic() + wait, None
    with stopped_lock(runtime):
        while True:
            try:
                selected = choose_link(links(), interface, serial)
                break
            except (RuntimeError, subprocess.SubprocessError) as error:
                if str(error) != previous:
                    log(str(error))
                    previous = str(error)
                if time.monotonic() >= deadline:
                    raise TimeoutError(f'CAN adapter unavailable after {wait} s') from error
                time.sleep(1)
        original = selected['ifname']
        ip('link', 'set', 'dev', original, 'down')
        if original != interface:
            log(f'Only available CAN adapter: renaming {original} to configured {interface}')
            ip('link', 'set', 'dev', original, 'name', interface)
        arguments = ['link', 'set', 'dev', interface, 'type', 'can', 'bitrate', str(bitrate),
                     'listen-only', 'off', 'restart-ms', '0']
        if 'LOOPBACK' in selected['linkinfo'].get('info_data', {}).get('ctrlmode', []):
            arguments += ['loopback', 'off']
        ip(*arguments)
        ip('link', 'set', 'dev', interface, 'up')
        current = next(entry for entry in links() if entry['ifname'] == interface)
        validate_link(current, interface, bitrate, False)
        log(adapter_description(interface))
        log(f'{interface}: {bitrate} bit/s configured; automatic motion re-enable is prohibited')


def disable_inner(runtime):
    # This branch runs only after sourcing the existing native ROS environment.
    from mobotic_config.configuration import Configuration
    from mobotic_bringup.shutdown_guard import DisableBus, disable_and_verify, drive_bindings
    interface, _ = settings(runtime)
    cfg = Configuration(profile_path(runtime))
    bus = DisableBus(interface)
    try:
        results = disable_and_verify(bus, drive_bindings(cfg))
    finally:
        bus.close()
    log('Preflight drive disable verification: ' + json.dumps(results, sort_keys=True))
    if not results or not all(item['verified'] for item in results.values()):
        raise RuntimeError('Drive disable is not verified for every drive; waiting for power/CAN')


def disable(runtime, if_present=False):
    interface, bitrate = settings(runtime)
    with stopped_lock(runtime):
        current = next((entry for entry in links() if entry['ifname'] == interface), None)
        try:
            if current is None:
                raise ValueError(f'{interface} is absent')
            validate_link(current, interface, bitrate, False)
        except ValueError:
            if not if_present:
                raise
            log('CAN unavailable during stop; disable cannot be verified over a disconnected link')
            return
        # Arguments are separate from the fixed shell program; never interpolate paths.
        subprocess.run(['/bin/bash', '-c',
            'set -e; source "$1/runtime/native-ros-env.sh"; exec python3 "$2" --runtime "$1" disable-inner',
            'moboterra-disable', str(runtime), str(Path(__file__).resolve())],
            check=True, timeout=25)


def current_link(interface):
    return next((entry for entry in links() if entry['ifname'] == interface), None)


def link_problem(current, baseline, bitrate):
    if current is None:
        return 'USB/CAN interface removed', True
    if current.get('ifindex') != baseline.get('ifindex'):
        return 'CAN interface replaced/re-enumerated', True
    try:
        validate_link(current, current['ifname'], bitrate, False)
    except ValueError as error:
        state = current.get('linkinfo', {}).get('info_data', {}).get('state')
        return str(error), state not in ('ERROR-WARNING', 'ERROR-PASSIVE')
    return '', False


def critical_processes(proc=Path('/proc')):
    group = proc.joinpath(str(os.getpid()), 'cgroup').read_bytes()
    # Restrict monitoring to this service, including children in separate sessions.
    if b'.service' not in group:
        raise RuntimeError('Run the lifecycle helper through its systemd service')
    counts = {}
    for path in proc.iterdir():
        if not path.name.isdigit():
            continue
        try:
            if path.joinpath('cgroup').read_bytes() != group:
                continue
            args = path.joinpath('cmdline').read_bytes().split(b'\0')
            names = {Path(a.decode(errors='replace')).name for a in args[:2] if a}
        except OSError:
            continue
        for name in names & (CRITICAL | {RECEIVER}):
            counts[name] = counts.get(name, 0) + 1
    return CRITICAL <= counts.keys() and counts.get(RECEIVER, 0) >= 3


def stop_child(child, timeout=35):
    if child.poll() is None:
        log('Requesting guarded shutdown; systemd owns cleanup of the complete process group')
        try:
            child.send_signal(signal.SIGINT)
            child.wait(timeout=timeout)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            log('Shutdown guard did not finish in time; systemd will clear remaining service processes')


def run(runtime, poll=1, startup_timeout=90):
    interface, bitrate = settings(runtime)
    stopping = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, lambda *_: stopping.set())
    baseline = current_link(interface)
    if baseline is None:
        raise RuntimeError('CAN disappeared before launch')
    validate_link(baseline, interface, bitrate, False)
    # Never carry a controller's old enabled state/velocity through a reboot or
    # adapter replacement. All native states must be freshly verified disabled.
    disable(runtime)
    if stopping.is_set():
        return 0
    reason, _ = link_problem(current_link(interface), baseline, bitrate)
    if reason:
        raise RuntimeError(reason + ' during disabled-state verification')
    child = subprocess.Popen(['/bin/bash', str(Path(runtime) / 'scripts/start_manual_transport')],
                             cwd=runtime, start_new_session=True)
    started, bad_since, missing_since, graph_seen = time.monotonic(), None, None, False
    try:
        while not stopping.wait(poll):
            if child.poll() is not None:
                log(f'Manual launch exited ({child.returncode}); service will retry')
                return 1
            now = time.monotonic()
            try:
                reason, immediate = link_problem(current_link(interface), baseline, bitrate)
            except (OSError, subprocess.SubprocessError, ValueError) as error:
                reason, immediate = str(error), True
            if reason:
                bad_since = bad_since if bad_since is not None else now
                if immediate or now - bad_since >= 2:
                    log(reason + '; withdrawing stack, then preparing a fresh disabled restart')
                    return 1
            else:
                bad_since = None
            if critical_processes():
                graph_seen, missing_since = True, None
            else:
                missing_since = missing_since if missing_since is not None else now
                if (graph_seen and now - missing_since >= 3) or now - started >= startup_timeout:
                    log('Required manual stack processes are missing; restarting with B2 rearm required')
                    return 1
        return 0
    finally:
        stop_child(child)


def quote(value):
    return '"' + str(value).replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%') + '"'


def unit(runtime, user, home, helper='/usr/local/lib/moboterra-manual-service/manual_service.py', serial=''):
    if any(ord(c) < 32 for value in (runtime, user, home, helper, serial) for c in str(value)):
        raise ValueError('Service paths and identity must not contain control characters')
    common = f'{quote(helper)} --runtime {quote(runtime)}'
    pinned = f' --serial {quote(serial)}' if serial else ''
    return f'''[Unit]
Description=MoboTerra manual transport with boot and CAN reconnect recovery
After=systemd-udevd.service moboterra-current-stack.service moboterra-supervisor.service
Conflicts=moboterra-current-stack.service moboterra-supervisor.service moboterra-joystick-listener.service
RequiresMountsFor={quote(runtime)}
StartLimitIntervalSec=0

[Service]
Type=exec
User={user}
WorkingDirectory={str(runtime).replace('%', '%%')}
Environment={quote('HOME=' + str(home))} PYTHONUNBUFFERED=1
ExecStartPre=+/usr/bin/python3 {common} prepare{pinned}
ExecStart=/usr/bin/python3 {common} run
ExecStopPost=-/usr/bin/python3 {common} disable --if-present
Restart=always
RestartSec=3
TimeoutStartSec=75
TimeoutStopSec=55
KillMode=mixed
SendSIGKILL=yes
UMask=0077
StandardOutput=journal
StandardError=journal
SyslogIdentifier=moboterra-manual

[Install]
WantedBy=multi-user.target
'''


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', required=True, type=Path)
    commands = parser.add_subparsers(dest='command', required=True)
    prepare_parser = commands.add_parser('prepare')
    prepare_parser.add_argument('--serial', default='')
    commands.add_parser('run')
    stop_parser = commands.add_parser('disable')
    stop_parser.add_argument('--if-present', action='store_true')
    commands.add_parser('disable-inner')
    unit_parser = commands.add_parser('unit')
    unit_parser.add_argument('--user', required=True)
    unit_parser.add_argument('--home', required=True)
    unit_parser.add_argument('--serial', default='')
    args = parser.parse_args(argv)
    runtime = args.runtime.resolve()
    if args.command == 'unit':
        print(unit(runtime, args.user, args.home, serial=args.serial), end='')
    elif args.command == 'prepare':
        if os.geteuid() != 0:
            raise RuntimeError('CAN preparation requires root')
        prepare(runtime, args.serial)
    elif args.command == 'run':
        return run(runtime)
    elif args.command == 'disable':
        disable(runtime, args.if_present)
    elif args.command == 'disable-inner':
        disable_inner(runtime)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        log('Manual lifecycle: ' + str(error))
        sys.exit(1)
