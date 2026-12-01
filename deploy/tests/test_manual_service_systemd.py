"""Real systemd lifecycle with simulated USB state and zero physical CAN access."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import uuid

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/pi'))
import manual_service as service

pytestmark = pytest.mark.skipif(sys.platform != 'linux' or os.environ.get('MOBOTERRA_TEST_SYSTEMD') != '1',
    reason='Requires the Linux CI VM systemd manager and sudo')


def test_systemd_boot_enable_usb_replug_crash_and_orphan_cleanup(tmp_path):
    runtime = tmp_path / 'runtime with spaces'
    (runtime / 'scripts').mkdir(parents=True)
    (runtime / 'runtime').mkdir()
    config = runtime / 'overlay/share/mobotic_config/config/platform.yaml'
    config.parent.mkdir(parents=True)
    config.write_text('can:\n  drives:\n    interface: can0\n    bitrate: 500000\n')
    state, events = tmp_path / 'usb.json', tmp_path / 'events.jsonl'
    events.write_text('')
    def update(index):
        value = None if index is None else dict(ifname='can0', ifindex=index, flags=['UP'],
            linkinfo=dict(info_kind='can', info_data=dict(state='ERROR-ACTIVE', ctrlmode=[],
                bittiming=dict(bitrate=500000))))
        temporary = state.with_suffix('.tmp')
        temporary.write_text(json.dumps(value))
        temporary.replace(state)
    update(3)
    helper = tmp_path / 'fixture_helper.py'
    helper.write_text('''import json, os, sys
from pathlib import Path
sys.path.insert(0, sys.argv.pop(1))
import manual_service as m
root = Path(__file__).parent
def event(kind):
    with (root/'events.jsonl').open('a') as f:
        f.write(json.dumps(dict(kind=kind, pid=os.getpid(), uid=os.geteuid()))+'\\n')
def current(interface):
    return json.loads((root/'usb.json').read_text())
def prepare(runtime, serial=''):
    assert os.geteuid()==0
    if current('can0') is None: raise RuntimeError('simulated unplugged USB')
    with m.stopped_lock(runtime): event('prepare')
def disable(runtime, if_present=False):
    assert os.geteuid()!=0
    with m.stopped_lock(runtime): event('post-disable' if if_present else 'pre-disable')
m.prepare, m.disable, m.current_link = prepare, disable, current
m.critical_processes = lambda: True
if sys.argv[-1]=='run':
    args=m.argparse.ArgumentParser()
    args.add_argument('--runtime',type=Path); args.add_argument('command')
    ns=args.parse_args()
    sys.exit(m.run(ns.runtime,poll=.05,startup_timeout=3))
sys.exit(m.main())
''')
    fixture = tmp_path / 'fixture_stack.py'
    fixture.write_text('''import json, os, signal, subprocess, sys, time
from pathlib import Path
events=Path(sys.argv[1])
def event(kind):
    with events.open('a') as f: f.write(json.dumps(dict(kind=kind,pid=os.getpid()))+'\\n')
if len(sys.argv)>2:
    event('orphan')
    signal.signal(signal.SIGINT,signal.SIG_IGN)
    signal.signal(signal.SIGTERM,signal.SIG_IGN)
else:
    event('start')
    subprocess.Popen([sys.executable,__file__,str(events),'child'],start_new_session=True)
    signal.signal(signal.SIGINT,lambda *_:sys.exit(0))
    signal.signal(signal.SIGTERM,lambda *_:sys.exit(0))
while True: time.sleep(.05)
''')
    launcher = runtime / 'scripts/start_manual_transport'
    launcher.write_text('#!/bin/bash\nexec /usr/bin/python3 "' + str(fixture) + '" "' + str(events) + '"\n')
    username = subprocess.check_output(['id', '-un'], text=True).strip()
    unit_name = 'moboterra-manual-test-' + uuid.uuid4().hex + '.service'
    unit = tmp_path / unit_name
    text = service.unit(runtime, username, Path.home(), helper=str(helper))
    # The wrapper injects only simulated CAN responses. Production lifecycle,
    # signals, cgroup cleanup, privileges and systemd restart policy are real.
    text = text.replace(service.quote(helper), service.quote(helper) + ' ' + service.quote(ROOT / 'tools/pi'))
    text = text.replace('RestartSec=3', 'RestartSec=0.25')
    unit.write_text(text)
    destination = '/etc/systemd/system/' + unit_name
    def manager(*args):
        result = subprocess.run(['sudo', '-n', 'systemctl', *args],
                                capture_output=True, text=True, timeout=70)
        if result.returncode:
            journal = subprocess.run(['sudo','-n','journalctl','-u',unit_name,'--no-pager'], capture_output=True,text=True)
            raise AssertionError(result.stdout + result.stderr + '\n' + journal.stdout + '\n' + text)
        return result
    def records(kind):
        return [r for line in events.read_text().splitlines() if (r := json.loads(line))['kind'] == kind]
    def wait(predicate, seconds=15):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if predicate(): return
            time.sleep(.05)
        journal = subprocess.run(['sudo','-n','journalctl','-u',unit_name,'--no-pager'], capture_output=True,text=True)
        raise AssertionError('Lifecycle condition timed out:\n'+journal.stdout)
    def alive(pid):
        try:
            return Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[0] != 'Z'
        except FileNotFoundError:
            return False
    subprocess.run(['sudo','-n','install','-m','644',str(unit),destination],check=True)
    try:
        manager('daemon-reload')
        manager('enable', unit_name)
        assert manager('is-enabled', unit_name).stdout.strip() == 'enabled'
        manager('start', unit_name)
        wait(lambda: len(records('orphan')) >= 1)
        old = records('orphan')[0]['pid']
        assert alive(old)
        update(None)
        wait(lambda: not alive(old))
        update(8)
        wait(lambda: len(records('orphan')) >= 2)
        old = records('orphan')[-1]['pid']
        update(9)  # Same can0 name, new ifindex: must reopen every CAN socket.
        wait(lambda: not alive(old) and len(records('orphan')) >= 3)
        parent = records('start')[-1]['pid']
        os.kill(parent, 9)
        wait(lambda: len(records('orphan')) >= 4)
        assert len(records('pre-disable')) >= len(records('start'))
        assert all(r['uid'] == 0 for r in records('prepare'))
        assert all(r['uid'] != 0 for r in records('pre-disable'))
        manager('stop', unit_name)
        wait(lambda: all(not alive(r['pid']) for r in records('orphan')))
        count = len(records('start'))
        time.sleep(.8)
        assert len(records('start')) == count  # Explicit stop never auto-restarts.
        assert records('post-disable')
    finally:
        subprocess.run(['sudo','-n','systemctl','disable','--now',unit_name],capture_output=True,timeout=70)
        subprocess.run(['sudo','-n','rm','-f','--',destination],check=True)
        manager('daemon-reload')
