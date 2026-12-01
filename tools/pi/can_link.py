"""Driver-independent physical SocketCAN configuration checks (no ROS required)."""
from pathlib import Path


class CanLinkError(ValueError):
    """The physical CAN link failed its startup checks."""


def can_plan(platform, roles=('drives', 'battery')):
    """Use configured interface names, including a shared drive/battery bus."""
    result = {}
    for role in roles:
        settings = platform['can'][role]
        interface = settings['interface']
        selected = (settings['bitrate'], bool(settings.get('listen_only', False)))
        if role == 'drives' and selected[1]:
            raise ValueError('The drive CAN bus must allow transmission')
        if interface in result and result[interface] != selected:
            raise ValueError(f'Conflicting CAN settings for shared interface {interface}')
        result[interface] = selected
    return result


def validate_link(info, interface, bitrate, listen_only):
    if info.get('linkinfo', {}).get('info_kind') != 'can':
        raise ValueError(f'{interface} is not a physical SocketCAN interface')
    data = info['linkinfo']['info_data']
    if 'UP' not in info.get('flags', []):
        raise CanLinkError(f'{interface} is not UP')
    if data.get('bittiming', {}).get('bitrate') != bitrate:
        raise CanLinkError(f'{interface} must use {bitrate} bit/s')
    modes = data.get('ctrlmode', [])
    if ('LISTEN-ONLY' in modes) != listen_only:
        raise CanLinkError(f'{interface} has the wrong listen-only mode')
    if 'LOOPBACK' in modes:
        raise CanLinkError(f'{interface} is in controller loopback mode')
    state = data.get('state')
    if state != 'ERROR-ACTIVE':
        counters = data.get('berr_counter', {})
        detail = f" (tx={counters.get('tx', '?')}, rx={counters.get('rx', '?')})" if counters else ''
        raise CanLinkError(f'{interface} is {state or "in an unknown CAN state"}{detail}; '
                           'healthy physical CAN communication is required')


def adapter_description(interface, sysfs=Path('/sys/class/net')):
    """Identify the bound driver and USB device for logs, never for admission."""
    device = sysfs / interface / 'device'
    try:
        driver = (device / 'driver').resolve(strict=True).name
        resolved = device.resolve(strict=True)
    except OSError:
        return f'{interface}: SocketCAN (adapter identity unavailable)'
    fields = [f'{interface}: driver={driver}']
    for parent in (resolved, *resolved.parents):
        try:
            vendor = (parent / 'idVendor').read_text().strip()
            product = (parent / 'idProduct').read_text().strip()
        except OSError:
            continue
        fields.extend((f'usb={vendor}:{product}', f'port={parent.name}'))
        for filename in ('manufacturer', 'product', 'serial', 'bcdDevice'):
            try:
                # Keep USB descriptor text on one log line.
                value = ' '.join((parent / filename).read_text().split())
            except OSError:
                continue
            fields.append(f'{filename}={value}')
        break
    return ', '.join(fields)
