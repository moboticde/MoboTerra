"""Exercise the manual transport graph against virtual drives only."""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from can_msgs.msg import Frame
from geometry_msgs.msg import TwistStamped
from mobotic_interfaces.msg import OperatorState, VehicleModeState, WheelModuleCommandArray
from sensor_msgs.msg import JointState, Joy
from std_srvs.srv import Trigger


def main():
    profile = str(Path(__file__).with_name('virtual-fastdds.xml'))
    os.environ.update(RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT',
        FASTDDS_DEFAULT_PROFILES_FILE=profile, FASTRTPS_DEFAULT_PROFILES_FILE=profile,
        MOBOTERRA_ROMB_DDS_PROFILE=profile)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    os.environ.setdefault('ROS_DOMAIN_ID', '194')
    rclpy.init()
    node = rclpy.create_node('manual_transport_virtual_check')
    samples, received, traction_reads = {}, {}, []
    def receive(key, msg):
        samples[key], received[key] = msg, time.monotonic()
    handles = [node.create_subscription(kind, '/moboterra/' + topic,
        lambda msg, key=key: receive(key, msg), 1) for kind, topic, key in (
            (JointState, 'joint_states', 'joints'),
            (VehicleModeState, 'vehicle/mode', 'mode'),
            (WheelModuleCommandArray, 'wheel_modules/command', 'commands'))]
    def wire(msg):
        if (msg.id in (0x602, 0x604, 0x606, 0x608) and msg.dlc == 8
                and msg.data[0] == 0x40 and msg.data[1] == 0x62 and msg.data[2] == 0x37):
            traction_reads.append(msg)
    handles.append(node.create_subscription(Frame, '/moboterra/can_tx', wire, 100))
    operator = node.create_publisher(OperatorState, '/moboterra/operator/state', 1)
    selector = node.create_publisher(Joy, '/moboterra/operator/scanner_selector', 1)
    command = node.create_publisher(TwistStamped, '/moboterra/operator/cmd_vel', 1)
    body, stop, rp2 = [0., 0., 0.], False, True
    def publish():
        stamp = node.get_clock().now().to_msg()
        state = OperatorState()
        state.header.stamp, state.source_id = stamp, 'virtual_manual_transport_check'
        state.connected = state.command_active = state.estop_state_known = True
        state.controls_neutral, state.estop_pressed = not any(body), stop
        operator.publish(state)
        switch = Joy()
        switch.header.stamp, switch.buttons = stamp, [0] * 10 + [int(rp2)]
        selector.publish(switch)
        msg = TwistStamped()
        msg.header.stamp, msg.header.frame_id = stamp, 'base_link'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = body
        command.publish(msg)
    timer = node.create_timer(.02, publish)
    enable = node.create_client(Trigger, '/moboterra/wheel_modules/enable_drives')
    with tempfile.TemporaryFile(mode='w+') as log:
        launch = subprocess.Popen(['ros2', 'launch', 'mobotic_bringup', 'moboterra.launch.py',
            'stack_type:=virtual', 'virtual_drive_transport:=fleet', 'robot_name:=moboterra',
            'control_mode:=manual_transport', 'pi_control_only:=true',
            'start_manual_interface:=false', 'start_battery:=false', 'start_battery_socketcan:=false',
            'start_scanners:=false', 'start_rviz:=false', 'start_description:=false',
            'start_odometry:=false', 'publish_odom_tf:=false'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        def wait(predicate, seconds=15):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if launch.poll() is not None:
                    raise RuntimeError('Virtual launch exited')
                rclpy.spin_once(node, timeout_sec=.02)
                if predicate():
                    return
            raise RuntimeError('Virtual transport timed out: ' + str(samples.get('mode')))
        def mode_ready():
            return ('mode' in samples and samples['mode'].ready_to_drive
                    and time.monotonic() - received['mode'] < .3)
        def arm():
            wait(enable.service_is_ready)
            deadline, future, retry = time.monotonic() + 40, None, 0
            while not mode_ready() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.02)
                if future is not None and future.done():
                    future.result()
                    future, retry = None, time.monotonic() + 1
                mode = samples.get('mode')
                if (future is None and time.monotonic() > retry and mode is not None
                        and not mode.reset_in_progress and not mode.drives_enabled):
                    future = enable.call_async(Trigger.Request())
            assert mode_ready(), 'Explicit virtual B2 must reach verified standstill'
        try:
            arm()
            names = {name for name, namespace in node.get_node_names_and_namespaces()
                     if namespace == '/moboterra'}
            assert {'mobotic_driver', 'manual_drive_control', 'mobotic_kinematics'} <= names
            assert not names & {'mobotic_supervisor', 'vanguard_battery_monitor', 'platform_diagnostics',
                'scanner_safety_adapter', 'scanner_evaluation_projection', 'sick_safetyscanners2',
                'mobotic_odometry', 'robot_state_publisher', 'rviz2'}
            wait(lambda: 'joints' in samples)
            joints = samples['joints']
            assert len(joints.name) == 8
            assert all(math.isnan(p) if n.endswith('_traction') else math.isfinite(p)
                       for n, p in zip(joints.name, joints.position))
            assert all(math.isfinite(v) for v in joints.velocity)
            for requested in ([1., 0., .05], [0., 1., 0.]):
                body[:] = [0., 0., 0.]
                until = time.monotonic() + .5
                wait(lambda: time.monotonic() >= until)
                samples.pop('commands', None)
                body[:] = requested
                wait(lambda: 'commands' in samples and any(
                    abs(m.traction_velocity) > .005 for m in samples['commands'].modules), 20)
                assert samples['mode'].motion_permitted
                assert len(samples['commands'].modules) == 4
                assert max(abs(m.traction_velocity) for m in samples['commands'].modules) <= .3 + 1e-12
                assert all(math.isfinite(m.steering_position) for m in samples['commands'].modules)
            body[:] = [0., 0., 0.]
            stop = True
            wait(lambda: not samples['mode'].drives_enabled and not samples['mode'].motion_permitted)
            stop = False
            until = time.monotonic() + .5
            wait(lambda: time.monotonic() >= until)
            assert not samples['mode'].ready_to_drive, 'STOP release cannot re-enable automatically'
            arm()
            rp2 = False
            wait(lambda: not samples['mode'].drives_enabled and not samples['mode'].motion_permitted)
            assert not traction_reads, 'No traction position SDO requests allowed'
            assert not any(t.rsplit('/', 1)[-1] in ('tf', 'tf_static')
                           for t, _ in node.get_topic_names_and_types())
            print('PASS: manual transport, normal/crab steering, 0.3 m/s cap, steering feedback, '
                  'no traction position reads, STOP/rearm and RP2 loss; virtual drives only', flush=True)
        except Exception:
            log.seek(0)
            print(log.read()[-20000:], flush=True)
            raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            try:
                os.killpg(launch.pid, signal.SIGINT)
                launch.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait(timeout=5)
            except ProcessLookupError:
                pass


if __name__ == '__main__':
    main()
