"""Read a bounded ROS status snapshot. moboterra-ctl runs this inside Docker."""
import json
import math
import sys
import time

import rclpy
from mobotic_config.configuration import Configuration
from mobotic_interfaces.msg import BatteryPackState, BatterySystemState, VehicleModeState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def finite(value):
    return value if math.isfinite(value) else None


def vehicle_status(msg):
    modes = {getattr(VehicleModeState, name): name for name in (
        'MANUAL', 'AUTONOMOUS', 'KINEMATICOFF', 'SAFETY', 'ERROR', 'UNKNOWN',
    )}
    return {
        'mode': modes.get(msg.current_mode, str(msg.current_mode)),
        'drives_enabled': msg.drives_enabled if msg.readiness_known else None,
        'motion_permitted': msg.motion_permitted,
        'safety_stop_active': msg.safety_stop_active,
        'detail': msg.status_message.removeprefix('WAITING: ').partition('. Action:')[0],
        'reasons': list(msg.reason_codes),
    }


def pack_status(msg):
    supplies = {
        BatteryPackState.POWER_SUPPLY_STATUS_CHARGING: 'charging',
        BatteryPackState.POWER_SUPPLY_STATUS_DISCHARGING: 'discharging',
        BatteryPackState.POWER_SUPPLY_STATUS_NOT_CHARGING: 'idle',
    }
    health = {
        BatteryPackState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE: 'health warning',
        BatteryPackState.POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE: 'telemetry timeout',
    }
    return {
        'soc': finite(msg.percentage),
        'voltage': finite(msg.voltage),
        'present': msg.present,
        'supply': supplies.get(msg.power_supply_status, 'charge/discharge state unknown'),
        'health': health.get(msg.power_supply_health, ''),
    }


def battery_system_status(msg):
    return {
        'ready': msg.system_ready,
        'detail': msg.status_message,
        'stale': list(msg.stale_batteries),
        'faulted': list(msg.faulted_batteries),
    }


def main(namespace):
    prefix = '/' + namespace.strip('/') if namespace.strip('/') else ''
    identifiers = Configuration().parameters('battery')['batteries.ids']
    samples = {'vehicle': None, 'battery_system': None}
    packs = dict.fromkeys(identifiers)
    rclpy.init(args=[])
    node = Node('moboterra_ctl_status', enable_rosout=False, start_parameter_services=False)
    try:
        node.create_subscription(VehicleModeState, prefix + '/vehicle/mode',
                                 lambda msg: samples.update(vehicle=vehicle_status(msg)),
                                 qos_profile_sensor_data)
        node.create_subscription(BatterySystemState, prefix + '/battery/system_state',
                                 lambda msg: samples.update(battery_system=battery_system_status(msg)),
                                 qos_profile_sensor_data)
        for name in identifiers:
            node.create_subscription(BatteryPackState, f'{prefix}/battery/{name}/state',
                                     lambda msg, name=name: packs.update({name: pack_status(msg)}),
                                     qos_profile_sensor_data)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and (None in samples.values() or None in packs.values()):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(dict(samples, packs=packs), allow_nan=False))


if __name__ == '__main__':
    main(sys.argv[1])
