"""Exercise CAN replacement decisions and service recovery without robot hardware."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/pi'))
import manual_service as service


def link(name='can0', index=3, state='ERROR-ACTIVE', up=True, bitrate=500000):
    return dict(ifname=name, ifindex=index, flags=['UP'] if up else [],
        linkinfo=dict(info_kind='can', info_data=dict(state=state, ctrlmode=[],
            bittiming=dict(bitrate=bitrate))))


def runtime(tmp_path):
    root = tmp_path / 'runtime'
    config = root / 'overlay/share/mobotic_config/config/platform.yaml'
    config.parent.mkdir(parents=True)
    config.write_text('can:\n  drives:\n    interface: can0\n    bitrate: 500000\n')
    return root


def test_adapter_selection_accepts_replacement_but_refuses_ambiguous_bus():
    assert service.choose_link([link('can1')], 'can0')['ifname'] == 'can1'
    assert service.choose_link([link('can0'), link('can1')], 'can0')['ifname'] == 'can0'
    for entries in ([], [link('can1'), link('can2')]):
        with pytest.raises(RuntimeError, match='unambiguous'):
            service.choose_link(entries, 'can0')


def test_serial_binding_refuses_a_different_device_in_the_requested_name(monkeypatch):
    monkeypatch.setattr(service, 'usb_serial', lambda name: {'can0': 'wrong', 'can1': 'wanted'}[name])
    with pytest.raises(RuntimeError, match='another adapter'):
        service.choose_link([link('can0'), link('can1')], 'can0', 'wanted')
    assert service.choose_link([link('can1')], 'can0', 'wanted')['ifname'] == 'can1'


@pytest.mark.parametrize('current,immediate', [(None, True), (link(index=4), True),
    (link(state='BUS-OFF'), True), (link(up=False), True), (link(bitrate=250000), True),
    (link(state='ERROR-PASSIVE'), False), (link(state='ERROR-WARNING'), False)])
def test_link_loss_and_same_name_reenumeration_revoke_the_old_session(current, immediate):
    reason, result = service.link_problem(current, link(), 500000)
    assert reason and result is immediate
    assert service.link_problem(link(), link(), 500000) == ('', False)


@pytest.mark.skipif(sys.platform != 'linux', reason='Uses Linux file locks')
def test_preparation_does_not_touch_a_bus_owned_by_another_native_launch(tmp_path, monkeypatch):
    import fcntl
    root = runtime(tmp_path)
    (root / 'runtime').mkdir()
    monkeypatch.setattr(service, 'stack_processes', lambda: [])
    calls = []
    monkeypatch.setattr(service, 'ip', lambda *args: calls.append(args))
    with (root / 'runtime/native-stack.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(RuntimeError, match='stack lock'):
            service.prepare(root, wait=0)
    assert not calls


@pytest.mark.skipif(sys.platform != 'linux', reason='Uses Linux file locks')
def test_prepare_renames_only_after_stop_and_resends_timing(tmp_path, monkeypatch):
    root = runtime(tmp_path)
    monkeypatch.setattr(service, 'stack_processes', lambda: [])
    replies = iter([[link('can1')], [link()]])
    monkeypatch.setattr(service, 'links', lambda: next(replies))
    monkeypatch.setattr(service, 'adapter_description', lambda name: 'driver-independent ' + name)
    calls = []
    monkeypatch.setattr(service, 'ip', lambda *args: calls.append(args))
    service.prepare(root)
    assert calls == [('link', 'set', 'dev', 'can1', 'down'),
        ('link', 'set', 'dev', 'can1', 'name', 'can0'),
        ('link', 'set', 'dev', 'can0', 'type', 'can', 'bitrate', '500000',
         'listen-only', 'off', 'restart-ms', '0'),
        ('link', 'set', 'dev', 'can0', 'up')]


@pytest.mark.skipif(sys.platform != 'linux', reason='Uses Linux file locks')
def test_missing_adapter_waits_without_starting_or_sending_can(tmp_path, monkeypatch):
    root = runtime(tmp_path)
    monkeypatch.setattr(service, 'stack_processes', lambda: [])
    monkeypatch.setattr(service, 'links', lambda: [])
    with pytest.raises(TimeoutError):
        service.prepare(root, wait=0)


def test_process_guard_detects_orphaned_senders_and_launches(tmp_path):
    entries = {
        123: ['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'launch', 'mobotic_bringup', 'moboterra.launch.py'],
        124: ['/opt/moboterra/lib/mobotic_driver/paced_socket_can_sender', '--ros-args', '__ns:=/moboterra'],
        125: ['/usr/bin/python3', 'manual_service.py', '--runtime', '/home/robot/manual', 'prepare'],
    }
    for pid, args in entries.items():
        folder = tmp_path / str(pid)
        folder.mkdir()
        folder.joinpath('cmdline').write_bytes(b'\0'.join(a.encode() for a in args) + b'\0')
    assert {pid for pid, _ in service.stack_processes(tmp_path)} == {123, 124}


def test_process_health_is_local_to_the_service_and_includes_all_three_receivers(tmp_path, monkeypatch):
    own = b'0::/system.slice/moboterra-manual.service\n'
    monkeypatch.setattr(service.os, 'getpid', lambda: 999)
    def process(pid, name, group=own):
        folder = tmp_path / str(pid)
        folder.mkdir(exist_ok=True)
        folder.joinpath('cgroup').write_bytes(group)
        folder.joinpath('cmdline').write_bytes(b'/usr/bin/python3\0/overlay/lib/' + name.encode() + b'\0')
    process(999, 'manual_service.py')
    for pid, name in enumerate(sorted(service.CRITICAL), start=1000):
        process(pid, name)
    process(2000, service.RECEIVER)
    process(2001, service.RECEIVER)
    process(2002, service.RECEIVER, b'0::/system.slice/another-robot.service\n')
    assert not service.critical_processes(tmp_path)
    process(2002, service.RECEIVER)
    assert service.critical_processes(tmp_path)


@pytest.mark.parametrize('failure', ['unplug', 'reenumeration', 'busoff', 'graph', 'exit'])
def test_running_stack_is_stopped_on_fault_and_never_automatically_enabled(tmp_path, monkeypatch, failure):
    root = runtime(tmp_path)
    calls, snapshots = [], [link(), link()]
    if failure == 'unplug': snapshots += [None]
    elif failure == 'reenumeration': snapshots += [link(index=99)]
    elif failure == 'busoff': snapshots += [link(state='BUS-OFF')]
    else: snapshots += [link()] * 10
    samples = iter(snapshots)
    monkeypatch.setattr(service, 'current_link', lambda name: next(samples))
    monkeypatch.setattr(service, 'disable', lambda runtime: calls.append('verified disabled'))
    monkeypatch.setattr(service.signal, 'signal', lambda *args: None)
    monkeypatch.setattr(service.signal, 'SIGHUP', 1, raising=False)
    ticks = iter(range(0, 100, 2))
    monkeypatch.setattr(service.time, 'monotonic', lambda: next(ticks))
    monkeypatch.setattr(service.threading, 'Event', lambda: SimpleNamespace(wait=lambda _: False, set=lambda: None, is_set=lambda: False))
    graph = iter([True] + [False] * 10) if failure == 'graph' else iter([True] * 20)
    monkeypatch.setattr(service, 'critical_processes', lambda: next(graph))
    child = SimpleNamespace(returncode=1, poll=lambda: 1 if failure == 'exit' else None)
    def popen(args, **kw):
        calls.append(args)
        return child
    monkeypatch.setattr(service.subprocess, 'Popen', popen)
    monkeypatch.setattr(service, 'stop_child', lambda target: calls.append('guarded shutdown'))
    assert service.run(root, startup_timeout=90) == 1
    assert calls[0] == 'verified disabled'
    assert calls[1] == ['/bin/bash', str(root / 'scripts/start_manual_transport')]
    assert calls[-1] == 'guarded shutdown'


def test_unit_retries_boot_and_cleans_all_sessions_before_reconfiguration():
    text = service.unit('/home/robot/manual', 'robot', '/home/robot')
    assert 'Restart=always' in text and 'StartLimitIntervalSec=0' in text
    assert 'WantedBy=multi-user.target' in text
    assert 'ExecStartPre=+/usr/bin/python3' in text and ' prepare' in text
    assert 'KillMode=mixed' in text and 'SendSIGKILL=yes' in text
    assert ' disable --if-present' in text
    assert 'User=robot' in text
    assert 'docker' not in text and 'modprobe' not in text


def test_unit_paths_are_quoted_without_expanding_systemd_specifiers():
    text = service.unit('/home/robot/Mobo Terra%test', 'robot', '/home/robot')
    assert '"/home/robot/Mobo Terra%%test"' in text
    assert 'WorkingDirectory=/home/robot/Mobo Terra%%test\n' in text
