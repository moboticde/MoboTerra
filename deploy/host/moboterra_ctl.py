#!/usr/bin/env python3
"""Customer controls for the complete current MoboTerra Docker stack."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import textwrap

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import current_stack as deployment

SERVICE = deployment.SERVICE
CONTAINER = 'moboterra-current-stack'


def run(command, *, check=False):
    return subprocess.run(command, text=True, check=check)


def require_root():
    if os.geteuid() != 0:
        raise RuntimeError('Run this command with sudo')


def environment():
    if not deployment.ENV_FILE.is_file():
        raise RuntimeError('MoboTerra is not installed. Run bash install.sh from the delivery directory.')
    values = deployment.read_environment()
    required = {'MOBOTERRA_CURRENT_IMAGE', 'MOBOTERRA_UID', 'MOBOTERRA_GID', 'MOBOTERRA_ROBOT_NAME'}
    if not required <= values.keys() or not values['MOBOTERRA_UID'].isdigit() or not values['MOBOTERRA_GID'].isdigit():
        raise ValueError('Incomplete deployment environment; rerun bash install.sh from the delivery directory')
    return values


def show_full_status(values):
    print('Image: ' + values['MOBOTERRA_CURRENT_IMAGE'], flush=True)
    result = run(['systemctl', '--no-pager', '--full', 'status', SERVICE])
    run(['docker', 'inspect', '--format',
         'container={{.State.Status}} health={{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}} image={{.Config.Image}}',
         CONTAINER])
    print('Service/container status does not establish drive readiness; inspect vehicle/mode.', flush=True)
    return result.returncode


def capture_status(command, *, timeout=4, input_text=None):
    try:
        return subprocess.run(command, input=input_text, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        return None


def read_telemetry(namespace):
    probe = Path(__file__).resolve().with_name('status_telemetry.py').read_text(encoding='utf-8')
    result = capture_status(['docker', 'exec', '-i', CONTAINER, 'bash', '-c',
                             'source scripts/setup_ros.bash && exec python3 - "$@"', '--', namespace],
                            timeout=7, input_text=probe)
    if result is None or result.returncode:
        return {}
    try:
        return json.loads(result.stdout)
    except ValueError:
        return {}


def status_line(label, value):
    prefix = f'{label:<12} '
    print(textwrap.fill(value, width=100, initial_indent=prefix, subsequent_indent=' ' * len(prefix),
                        break_long_words=False, break_on_hyphens=False))


def format_soc(fraction):
    return f'{fraction:.0%}' if fraction is not None and math.isfinite(fraction) else 'charge unavailable'


def format_alerts(reasons):
    labels = {'B2_ENABLE_REQUIRED': 'B2 enable required', 'BMS_FAULT': 'BMS fault',
              'BMS_MONITOR_LOST': 'BMS monitor lost', 'SAFETY_DISABLED_RP2': 'RP2 safety disabled',
              'LOW_BATTERY_SOC': 'low battery charge'}
    groups = {}
    for reason in reasons:
        code, _, source = reason.partition(':')
        label = labels.get(code, code.lower().replace('_', ' '))
        sources = groups.setdefault(label, [])
        if source:
            sources.append(source.replace('_', ' '))
    return ' | '.join(f'{label} ({", ".join(sources)})' if sources else label
                      for label, sources in groups.items()) or 'none reported'


def show_telemetry(telemetry):
    vehicle = telemetry.get('vehicle')
    if vehicle:
        enabled = vehicle['drives_enabled']
        drives = 'unknown' if enabled is None else 'enabled' if enabled else 'disabled'
        motion = 'permitted' if vehicle['motion_permitted'] else 'blocked'
        summary = f'{vehicle["mode"]} | drives {drives} | motion {motion}'
        if vehicle['safety_stop_active'] and vehicle['mode'] != 'SAFETY':
            summary += ' | safety stop active'
        status_line('Vehicle', summary)
        if not vehicle['motion_permitted'] and vehicle['detail']:
            status_line('Reason', vehicle['detail'])
        status_line('Alerts', format_alerts(vehicle['reasons']))
    else:
        status_line('Vehicle', 'supervisor status unavailable')

    for identifier, pack in telemetry.get('packs', {}).items():
        if pack is None:
            status_line('Battery', f'{identifier}: no telemetry')
            continue
        fields = [format_soc(pack['soc'])]
        if pack['voltage'] is not None:
            fields.append(f'{pack["voltage"]:.1f} V')
        fields.append(pack['supply'] if pack['present'] else 'HV disconnected or status unavailable')
        if pack['health']:
            fields.append(pack['health'])
        status_line('Battery', f'{identifier}: ' + ' | '.join(fields))

    system = telemetry.get('battery_system')
    if system:
        details = ['ready' if system['ready'] else system['detail'] or 'not ready']
        if system['stale']:
            details.append('stale: ' + ', '.join(system['stale']))
        if system['faulted']:
            details.append('faulted: ' + ', '.join(system['faulted']))
        status_line('Pack system', ' | '.join(details))
    else:
        status_line('Pack system', 'battery readiness unavailable')


def show_status(args):
    values = environment()
    if args.verbose:
        return show_full_status(values)

    service = capture_status(['systemctl', 'show', '--no-pager',
                              '-p', 'LoadState,UnitFileState,ActiveState,SubState,Result', SERVICE])
    properties = dict(line.split('=', 1) for line in service.stdout.splitlines() if '=' in line) if service else {}
    state = properties.get('ActiveState', 'unknown')
    substate = properties.get('SubState', '')
    service_text = f'{state} ({substate})' if substate and substate != state else state
    result = properties.get('Result')
    if result and result != 'success':
        service_text += f' | {result}'
    boot = properties.get('UnitFileState') or 'unknown'

    docker = capture_status(['docker', 'inspect', '--type', 'container', '--format',
                             '{{.State.Status}} {{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}} {{.Image}}',
                             CONTAINER])
    container_fields = docker.stdout.split() if docker and docker.returncode == 0 else []
    container, health, image = (container_fields if len(container_fields) == 3
                                else ('unavailable', 'none', values['MOBOTERRA_CURRENT_IMAGE']))
    docker_status = f'{container}, {health}' if health != 'none' else container
    if docker and 'permission denied' in docker.stderr.lower():
        docker_status = 'run with sudo'

    print(f'MoboTerra status ({values["MOBOTERRA_ROBOT_NAME"]})')
    status_line('Stack', f'{service_text} | autostart {boot} | container {docker_status}')
    status_line('Image', image[:19] if image.startswith('sha256:') else image)
    if container == 'running':
        show_telemetry(read_telemetry(values['MOBOTERRA_ROBOT_NAME']))
    else:
        status_line('Telemetry', 'unavailable')
    if properties.get('LoadState') == 'not-found':
        return 4
    return 0 if state == 'active' else 3


def show_can(_args):
    for interface in deployment.can_plan(deployment.configuration().platform):
        result = run(['ip', '-details', '-statistics', 'link', 'show', 'dev', interface])
        if result.returncode:
            return result.returncode
    return 0


def service_action(args):
    require_root()
    environment()
    action = 'try-restart' if getattr(args, 'if_running', False) else args.action
    command = ['systemctl', action]
    if getattr(args, 'now', False): command.append('--now')
    command.append(SERVICE)
    run(command, check=True)
    return 0


def show_logs(args):
    if args.host:
        command = ['journalctl', '-u', SERVICE, '--no-pager', '-n', str(args.lines)]
        if args.follow: command.append('--follow')
    else:
        command = ['docker', 'logs', '--tail', str(args.lines)]
        if args.follow: command.append('--follow')
        command.append(CONTAINER)
    return run(command).returncode


def ros_command(args):
    if not args.arguments:
        raise ValueError('Supply a ros2 command, for example: moboterra-ctl ros topic list')
    return run(['docker', 'exec', CONTAINER, 'bash', '-c',
                'source scripts/setup_ros.bash && exec ros2 "$@"', '--', *args.arguments]).returncode


def shell(_args):
    return run(['docker', 'exec', '-it', CONTAINER, 'bash', '-c',
                'source scripts/setup_ros.bash && exec bash']).returncode


def isolated_command(values, command):
    root = deployment.ROOT
    return ['docker', 'run', '--rm', '--network', 'none', '--read-only',
            '--user', values['MOBOTERRA_UID'] + ':' + values['MOBOTERRA_GID'],
            '--cap-drop', 'ALL', '--security-opt', 'no-new-privileges:true',
            '--tmpfs', '/tmp:rw,mode=1777',
            '--tmpfs', '/opt/moboterra-project/runtime:rw,uid=' + values['MOBOTERRA_UID'] + ',gid=' + values['MOBOTERRA_GID'],
            '--mount', f'type=bind,src={root / "src/mobotic_config/config"},dst=/opt/moboterra/share/mobotic_config/config,readonly',
            '--mount', f'type=bind,src={root / "config/raspberry-pi/ros.env"},dst=/opt/moboterra-project/config/raspberry-pi/ros.env,readonly',
            values['MOBOTERRA_CURRENT_IMAGE'], *command]


def check(_args):
    values = environment()
    return run(isolated_command(values, ['bash', 'scripts/start_MoboTerra',
                                        '--check', 'start_rviz:=false'])).returncode


def rviz(_args):
    """Run the image's RViz as the desktop user; no native ROS or xhost changes."""
    import pwd
    values = environment()
    display = os.environ.get('DISPLAY')
    if not display or not Path('/tmp/.X11-unix').is_dir():
        raise RuntimeError('Run moboterra-ctl rviz from the robot graphical desktop with X11/XWayland available')
    uid = int(os.environ.get('SUDO_UID', os.getuid()))
    account = pwd.getpwuid(uid)
    authority = Path(os.environ.get('XAUTHORITY') or Path(account.pw_dir) / '.Xauthority')
    if not authority.is_file():
        raise RuntimeError('The desktop Xauthority file is unavailable; run from the logged-in desktop session')
    root = deployment.ROOT
    namespace = values['MOBOTERRA_ROBOT_NAME']
    prefix = '/' + namespace.strip('/') if namespace else ''
    docker = ['docker']
    if os.geteuid() != 0 and subprocess.run(['docker', 'info'], stdout=subprocess.DEVNULL,
                                          stderr=subprocess.DEVNULL).returncode:
        if not shutil.which('sudo'):
            raise RuntimeError('Docker access requires sudo on this computer')
        docker = ['sudo', 'docker']
    command = [*docker, 'run', '--rm', '--network', 'host', '--ipc', 'private', '--pid', 'host', '--read-only',
        '--user', f'{uid}:{account.pw_gid}', '--cap-drop', 'ALL',
        '--security-opt', 'no-new-privileges:true', '--env', 'FASTDDS_BUILTIN_TRANSPORTS=UDPv4',
        '--env', 'DISPLAY=' + display,
        '--env', 'XAUTHORITY=/tmp/moboterra.xauthority', '--env', 'HOME=/tmp',
        '--env', 'LIBGL_ALWAYS_SOFTWARE=1', '--env', 'QT_X11_NO_MITSHM=1', '--tmpfs', '/tmp:rw,mode=1777',
        '--tmpfs', f'/opt/moboterra-project/runtime:rw,uid={uid},gid={account.pw_gid}',
        '--mount', 'type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly',
        '--mount', f'type=bind,src={authority},dst=/tmp/moboterra.xauthority,readonly',
        '--mount', f'type=bind,src={root / "config/raspberry-pi/ros.env"},dst=/opt/moboterra-project/config/raspberry-pi/ros.env,readonly',
        '--mount', f'type=bind,src={root / "config/raspberry-pi/live.rviz"},dst=/opt/moboterra-project/config/raspberry-pi/live.rviz,readonly',
        values['MOBOTERRA_CURRENT_IMAGE'], 'bash', '-c',
        'source scripts/setup_ros.bash && exec rviz2 -d config/raspberry-pi/live.rviz --ros-args "$@"',
        '--', '-r', '__ns:=' + prefix, '-r', '/tf:=' + prefix + '/tf',
        '-r', '/tf_static:=' + prefix + '/tf_static']
    return run(command).returncode


def rollback(args):
    require_root()
    current = environment()
    previous_path = deployment.ROOT / 'runtime/docker-stack.previous.env'
    previous = deployment.read_environment(previous_path)
    image = deployment.inspect_image(previous['MOBOTERRA_CURRENT_IMAGE'])
    run(['systemctl', 'stop', SERVICE], check=True)
    selected = dict(current, MOBOTERRA_CURRENT_IMAGE=image)
    # Test the previous image with the current configuration, with no hardware network.
    # Previous images may predate the launcher rename. Select the entry point
    # inside that image rather than assuming it matches this host checkout.
    preflight = (
        'for launcher in scripts/start_MoboTerra scripts/start_ros2_four_micontrol.sh; do '
        'if [[ -f "$launcher" ]]; then exec bash "$launcher" --check start_rviz:=false; fi; '
        'done; echo "MoboTerra launcher missing from rollback image" >&2; exit 1'
    )
    run(isolated_command(selected, ['bash', '-c', preflight]), check=True)
    deployment.atomic_text(deployment.ENV_FILE, deployment.env_text(selected))
    deployment.atomic_text(previous_path, deployment.env_text(current))
    print('Previous image selected. Current configuration was retained. Stack remains stopped.', flush=True)
    if args.start:
        run(['systemctl', 'start', SERVICE], check=True)
    return 0


def positive(value):
    selected = int(value)
    if selected < 1:
        raise argparse.ArgumentTypeError('Must be a positive integer')
    return selected


def main(argv=None):
    parser = argparse.ArgumentParser(prog='moboterra-ctl', description=__doc__)
    commands = parser.add_subparsers(dest='command')
    status = commands.add_parser('status', help='Show stack, vehicle, and battery health')
    status.add_argument('--verbose', action='store_true', help='Show full systemd and Docker status')
    status.set_defaults(func=show_status)
    for name, function in [('can', show_can), ('check', check),
                           ('shell', shell), ('rviz', rviz)]:
        commands.add_parser(name).set_defaults(func=function)
    for action in ('start', 'stop', 'restart', 'enable', 'disable'):
        command = commands.add_parser(action)
        if action == 'restart':
            command.add_argument('--if-running', action='store_true', help='Leave a stopped stack stopped')
        if action in ('enable', 'disable'):
            command.add_argument('--now', action='store_true', help='Also start/stop this session')
        command.set_defaults(func=service_action, action=action)
    logs = commands.add_parser('logs')
    logs.add_argument('--follow', action='store_true')
    logs.add_argument('--host', action='store_true', help='Host service journal instead of ROS container output')
    logs.add_argument('--lines', type=positive, default=100)
    logs.set_defaults(func=show_logs)
    ros = commands.add_parser('ros')
    ros.add_argument('arguments', nargs=argparse.REMAINDER)
    ros.set_defaults(func=ros_command)
    old = commands.add_parser('rollback')
    old.add_argument('--start', action='store_true', help='Start after the image rollback; otherwise leave stopped')
    old.set_defaults(func=rollback)
    args = parser.parse_args(argv)
    if not hasattr(args, 'func'):
        args = parser.parse_args(['status'])
    try:
        return args.func(args)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        parser.exit(1, str(error) + '\n')


if __name__ == '__main__':
    sys.exit(main())
