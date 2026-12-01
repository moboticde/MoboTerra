"""Adapter portability and CAN-state checks; no physical CAN traffic is sent."""
import copy
from pathlib import Path
import sys
import json
import subprocess
from types import SimpleNamespace
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/pi'))
from can_link import CanLinkError, adapter_description, validate_link


def link(driver='gs_usb', state='ERROR-ACTIVE', modes=(), counters=None):
    data = dict(state=state, ctrlmode=list(modes), bittiming=dict(bitrate=500000),
                bittiming_const=dict(name=driver))
    if counters is not None:
        data['berr_counter'] = counters
    return dict(flags=['UP'], linkinfo=dict(info_kind='can', info_data=data))


@pytest.mark.parametrize('driver,counters', [
    ('gs_usb', None),  # Original candleLight does not expose live counters.
    ('gs_usb', {'tx': 0, 'rx': 0}),  # DSD TECH exposes them.
    ('pcan_usb', {'tx': 0, 'rx': 0}),
    ('pcan_usb_fd', {'tx': 0, 'rx': 0}),
    ('kvaser_usb', None), ('slcan', None), ('other_socketcan_driver', None),
])
def test_physical_socketcan_is_not_restricted_to_one_vendor(driver, counters):
    info = link(driver, counters=counters)
    original = copy.deepcopy(info)
    validate_link(info, 'can0', 500000, False)
    assert info == original


@pytest.mark.parametrize('state', ['ERROR-PASSIVE', 'ERROR-WARNING', 'BUS-OFF', 'STOPPED', 'SLEEPING', None])
def test_up_flag_does_not_hide_unhealthy_controller_state(state):
    with pytest.raises(CanLinkError, match=state or 'unknown CAN state'):
        validate_link(link(state=state, counters={'tx': 128, 'rx': 0}), 'can0', 500000, False)


def test_rejects_wrong_mode_even_when_interface_is_up_and_active():
    with pytest.raises(CanLinkError, match='listen-only'):
        validate_link(link(modes=['LISTEN-ONLY']), 'can0', 500000, False)
    with pytest.raises(CanLinkError, match='loopback'):
        validate_link(link(modes=['LOOPBACK']), 'can0', 500000, False)
    validate_link(link(modes=['LISTEN-ONLY']), 'can1', 500000, True)


@pytest.mark.parametrize('driver,vendor,product', [
    ('gs_usb', '1d50', '606f'), ('peak_usb', '0c72', '000c'),
])
def test_identity_logging_accepts_either_usb_driver(tmp_path, driver, vendor, product):
    # Real directories avoid symlink privileges on Windows; traversal matches sysfs.
    usb = tmp_path / 'sys/class/net/can0/device'
    (usb / 'driver').mkdir(parents=True)
    # A real sysfs driver symlink resolves to the driver's name. The logging test
    # uses a separate filesystem tree below with a portable mock of resolve.
    (usb / 'idVendor').write_text(vendor)
    (usb / 'idProduct').write_text(product)
    (usb / 'product').write_text('USB CAN\nadapter')
    (usb / 'serial').write_text('example-serial')
    original = Path.resolve

    def resolve(path, *args, **kwargs):
        if path == usb / 'driver':
            return Path('/sys/bus/usb/drivers') / driver
        return original(path, *args, **kwargs)

    with patch.object(Path, 'resolve', resolve):
        description = adapter_description('can0', tmp_path / 'sys/class/net')
    assert f'driver={driver}' in description
    assert f'usb={vendor}:{product}' in description
    assert 'product=USB CAN adapter' in description
    assert 'serial=example-serial' in description


def test_missing_optional_usb_identity_does_not_exclude_an_adapter(tmp_path):
    assert 'identity unavailable' in adapter_description('can0', tmp_path)


@pytest.mark.parametrize('state,listen_only,expected_success', [
    ('ERROR-ACTIVE', False, True), ('ERROR-ACTIVE', True, True),
    ('ERROR-PASSIVE', False, False), ('BUS-OFF', False, False),
])
def test_native_launcher_applies_the_shared_checks(state, listen_only, expected_success):
    launcher = (ROOT / 'scripts/start_MoboTerra').read_text()
    start = launcher.index("roles = ('drives',)")
    guard = launcher[start:].split('\nPY\n', 1)[0]
    profile = {'can': {
        'drives': {'interface': 'can0', 'bitrate': 500000},
        'battery': {'interface': 'can1', 'bitrate': 500000, 'listen_only': listen_only},
    }}
    replies = [link(), link(state=state, modes=['LISTEN-ONLY'] if listen_only else [])]
    namespace = dict(Configuration=lambda: SimpleNamespace(platform=profile), json=json,
                     os=SimpleNamespace(environ={}),
                     subprocess=subprocess, can_plan=__import__('can_link').can_plan,
                     validate_link=validate_link, adapter_description=lambda interface: interface)
    with patch.object(subprocess, 'check_output', side_effect=[json.dumps([r]) for r in replies]):
        if expected_success:
            exec(compile(guard, 'native_can_guard', 'exec'), namespace)
        else:
            with pytest.raises(SystemExit, match=state):
                exec(compile(guard, 'native_can_guard', 'exec'), namespace)
