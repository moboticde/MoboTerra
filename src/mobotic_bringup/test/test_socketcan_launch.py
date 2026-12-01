"""Exercise actual resolved launch adapters without starting ROS/hardware."""
import ast
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'mobotic_config'))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'mobotic_config/test'))
from launch_harness import factory, resolve

SOURCE = Path(__file__).parents[1] / 'launch/moboterra.launch.py'


def resolved_factory(source):
    def make():
        from launch_harness import Entity
        actions, _ = resolve(factory(source)())
        return Entity('LaunchDescription', actions)
    return make

namespace = {'generate_launch_description': resolved_factory(SOURCE)}


class SocketCanLaunchTest(unittest.TestCase):
    def test_manual_transport_has_only_control_nodes_and_caps_at_driver(self):
        actions, context = resolve(factory(SOURCE)(), dict(
            control_mode='manual_transport', pi_control_only='true', start_rviz='false',
            start_description='false', start_odometry='false', publish_odom_tf='false',
            start_battery='false', start_battery_socketcan='false', start_scanners='false'))
        active = {a.kwargs['name']: a for a in actions if a.kind == 'Node'
                  and ('condition' not in a.kwargs or a.kwargs['condition'].perform(context))}
        self.assertEqual(set(active), {'mobotic_driver', 'romb_kinematics_original',
            'mobotic_kinematics', 'operator', 'manual_drive_control'})
        driver = active['mobotic_driver'].kwargs['parameters'][0]
        self.assertFalse(driver['traction_position_feedback'])
        self.assertLessEqual(driver['max_traction_velocity'], .3)
        adapter = active['mobotic_kinematics'].kwargs['parameters'][0]
        self.assertFalse(adapter['traction_position_feedback'])
        self.assertLessEqual(adapter['max_traction_velocity'], .3)
        controller = active['manual_drive_control'].kwargs['parameters'][0]
        self.assertTrue(controller['transport_mode'])
        self.assertFalse(controller['traction_position_feedback'])
        self.assertLessEqual(controller['max_velocity_linear'], .3)

    def test_manual_transport_rejects_mixed_full_stack_configuration(self):
        with self.assertRaisesRegex(ValueError, 'manual_transport requires'):
            resolve(factory(SOURCE)(), dict(control_mode='manual_transport'))

    def pi_profile(self):
        return resolve(factory(SOURCE)(), dict(pi_control_only='true', start_rviz='false',
            start_description='false', start_odometry='false', publish_odom_tf='false'))

    def test_pi_profile_retains_safety_and_control_parameters(self):
        def normalized(value):
            if isinstance(value, dict):
                return {k: normalized(v) for k, v in value.items()}
            if isinstance(value, (list, tuple)):
                return [normalized(v) for v in value]
            if hasattr(value, 'kind'):
                return value.kind, normalized(value.args), normalized(value.kwargs)
            return value
        ordinary, _ = resolve(factory(SOURCE)(), dict(start_rviz='false', start_description='false',
                                                    start_odometry='false', publish_odom_tf='false'))
        pi, context = self.pi_profile()
        for name in ('mobotic_driver', 'mobotic_supervisor', 'operator', 'vanguard_battery_monitor'):
            before = next(a for a in ordinary if a.kind == 'Node' and a.kwargs['name'] == name)
            after = next(a for a in pi if a.kind == 'Node' and a.kwargs['name'] == name)
            self.assertEqual(normalized(before.kwargs['parameters']), normalized(after.kwargs['parameters']))
        adapter = next(a for a in pi if a.kind == 'Node' and a.kwargs['name'] == 'scanner_safety_adapter')
        self.assertTrue(adapter.kwargs['condition'].perform(context))
        self.assertEqual(adapter.kwargs['parameters'][0]['scanner_input_suffix'], 'raw_data')
        # Field telemetry is still checked by this adapter and the supervisor;
        # only the redundant LaserScan diagnostic subscription is omitted.
        before = next(a for a in ordinary if a.kind == 'Node' and a.kwargs['name'] == 'platform_diagnostics')
        after = next(a for a in pi if a.kind == 'Node' and a.kwargs['name'] == 'platform_diagnostics')
        self.assertEqual(before.kwargs['parameters'][0], after.kwargs['parameters'][0])
        for key in ('host_state_path', 'monitor_manual', 'monitor_odometry'):
            self.assertEqual(normalized(before.kwargs['parameters'][1][key]),
                             normalized(after.kwargs['parameters'][1][key]))
        monitor = after.kwargs['parameters'][1]['monitor_scanners'].args[0]
        self.assertFalse(monitor.perform(context))

    def test_pi_profile_removes_bulk_scan_payloads_and_projection(self):
        actions, context = self.pi_profile()
        projection = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'scanner_evaluation_projection')
        self.assertFalse(projection.kwargs['condition'].perform(context))
        scanners = [a for a in actions if a.kind == 'Node' and a.kwargs.get('package') == 'sick_safetyscanners2']
        self.assertEqual(len(scanners), 2)
        for scanner in scanners:
            self.assertTrue(scanner.kwargs['condition'].perform(context))
            params = scanner.kwargs['parameters'][0]
            self.assertFalse(params['measurement_data'] or params['intrusion_data'])
            self.assertTrue(params['application_io_data'] and params['general_system_state'] and params['derived_settings'])
            self.assertEqual(params['skip'], 0)

    def test_pi_driver_filter_keeps_drive_responses_errors_and_heartbeats(self):
        actions, _ = self.pi_profile()
        group = next(a for a in actions if a.kind == 'GroupAction' and any(
            child.kind == 'IncludeLaunchDescription' and
            child.args[0].args[0].args[0][-1] == 'sdo_socket_can_bridge.launch.py'
            for child in a.kwargs['actions']))
        include = next(a for a in group.kwargs['actions'] if a.kind == 'IncludeLaunchDescription')
        filters = set(dict(include.kwargs['launch_arguments'])['filters'].split(','))
        expected = {f'{base + node:03X}:C00007FF' for base in (0x80, 0x580, 0x700) for node in range(1, 9)}
        self.assertEqual(filters, expected | {'#1FFFFFFF'})
        self.assertNotIn('0:0', filters)

    def test_pi_profile_rejects_optional_publishers(self):
        with self.assertRaisesRegex(ValueError, 'requires RViz'):
            resolve(factory(SOURCE)(), dict(pi_control_only='true'))

    def test_light_fleet_launch_has_all_models_without_optional_publishers(self):
        generate = factory(SOURCE)
        generate.__globals__['render_description'] = Mock(side_effect=AssertionError('description rendered'))
        actions, context = resolve(generate(), {
            'stack_type': 'virtual', 'virtual_drive_transport': 'fleet',
            'start_rviz': 'false', 'start_description': 'false', 'start_odometry': 'false',
            'publish_odom_tf': 'false',
        })
        nodes = [a for a in actions if a.kind == 'Node']
        self.assertFalse(any(a.kwargs.get('executable') == 'virtual_mobotic_drive' for a in nodes))
        fleet = next(a for a in nodes if a.kwargs.get('executable') == 'virtual_can_fleet')
        self.assertTrue(fleet.kwargs['condition'].perform(context))
        self.assertEqual(set(fleet.kwargs['parameters'][0]['node_ids']),
                         {f'0x{i:02X}' for i in range(1, 9)})
        for name in ('rviz2', 'robot_state_publisher', 'mobotic_odometry'):
            node = next(a for a in nodes if a.kwargs.get('executable') == name)
            self.assertFalse(node.kwargs['condition'].perform(context))
        supervisor = next(a for a in nodes if a.kwargs.get('executable') == 'mobotic_supervisor')
        self.assertEqual(supervisor.kwargs['parameters'][0]['required_health_sources'], ['kinematics'])

    def test_optional_rviz_uses_robot_namespace_and_shared_tf_topics(self):
        for enabled in ('false', 'true'):
            actions, context = resolve(factory(SOURCE)(), {
                'start_rviz': enabled, 'rviz_config': '/tmp/example.rviz',
                'robot_name': 'viewer_robot', 'start_odometry': 'true',
                'publish_odom_tf': 'true',
            })
            nodes = [a for a in actions if a.kind == 'Node']
            viewer = next(a for a in nodes if a.kwargs.get('executable') == 'rviz2')
            self.assertEqual(viewer.kwargs['condition'].perform(context), enabled == 'true')
            self.assertEqual(viewer.kwargs['namespace'].perform(context), 'viewer_robot')
            self.assertEqual(viewer.kwargs['arguments'], ['-d', '/tmp/example.rviz'])
            self.assertEqual(viewer.kwargs['remappings'], [('/tf', 'tf'), ('/tf_static', 'tf_static')])
            self.assertFalse(viewer.kwargs['respawn'])
            odometry = next(a for a in nodes if a.kwargs.get('executable') == 'mobotic_odometry')
            self.assertTrue(odometry.kwargs['condition'].perform(context))
            self.assertEqual(odometry.kwargs['parameters'][1]['publish_tf'].args[0].perform(context), 'true')
            description = next(a for a in nodes if a.kwargs.get('executable') == 'robot_state_publisher')
            self.assertEqual(description.kwargs['remappings'], [('/tf', 'tf'), ('/tf_static', 'tf_static')])

    def test_manual_only_replaces_authority_and_keeps_driver_watchdogs(self):
        actions, _ = resolve(factory(SOURCE)(), {'control_mode': 'manual_only'})
        nodes = [a for a in actions if a.kind == 'Node']
        self.assertFalse(any(a.kwargs.get('executable') == 'mobotic_supervisor' for a in nodes))
        controller = next(a for a in nodes if a.kwargs.get('executable') == 'manual_drive_control')
        self.assertFalse(controller.kwargs['respawn'])
        drivers = [a for a in nodes if a.kwargs.get('executable') == 'mobotic_driver']
        self.assertEqual(drivers[0].kwargs['parameters'][0]['supervisor_timeout'], 0.3)
        with self.assertRaisesRegex(ValueError, 'requires start_manual_interface'):
            resolve(factory(SOURCE)(), {'control_mode': 'manual_only', 'start_manual_interface': 'false'})

    def test_sdo_only_driver_profile_supports_hardware_and_virtual(self):
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            overlay = Path(directory) / 'driver-sdo.yaml'
            overlay.write_text('/**:\n  ros__parameters:\n    traction_pdo_enabled: false\n    telemetry_pdo_enabled: false\n')
            overrides = {'driver_parameters_file': str(overlay), 'stack_type': 'hardware'}
            actions, _ = resolve(factory(SOURCE)(), overrides)
            driver = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'mobotic_driver')
            self.assertFalse(driver.kwargs['parameters'][0]['traction_pdo_enabled'])
            self.assertFalse(driver.kwargs['parameters'][0]['telemetry_pdo_enabled'])
            group = next(a for a in actions if a.kind == 'GroupAction' and any(
                child.kind == 'IncludeLaunchDescription' and child.args[0].args[0].args[0][-1]
                == 'sdo_socket_can_bridge.launch.py' for child in a.kwargs['actions']))
            includes = [a for a in group.kwargs['actions'] if a.kind == 'IncludeLaunchDescription']
            self.assertEqual(len(includes), 1)
            self.assertEqual(dict(includes[0].kwargs['launch_arguments'])['tx_max_queue_age_sec'], '0.05')
            virtual, _ = resolve(factory(SOURCE)(), {**overrides, 'stack_type': 'virtual'})
            virtual_driver = next(a for a in virtual if a.kind == 'Node' and a.kwargs['name'] == 'mobotic_driver')
            self.assertFalse(virtual_driver.kwargs['parameters'][0]['traction_pdo_enabled'])
            self.assertFalse(virtual_driver.kwargs['parameters'][0]['telemetry_pdo_enabled'])

    def test_sdo_bridge_has_exactly_one_shared_sender_and_preserves_receiver(self):
        actions, _ = resolve(factory(SOURCE.with_name('sdo_socket_can_bridge.launch.py'))())
        nodes = [a for a in actions if a.kind == 'Node']
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0].kwargs['executable'], 'paced_socket_can_sender')
        includes = [a for a in actions if a.kind == 'IncludeLaunchDescription']
        self.assertEqual(len(includes), 1)
        self.assertEqual(includes[0].args[0].args[0].args[0][-1], 'socket_can_receiver.launch.py')
        self.assertEqual(dict(includes[0].kwargs['launch_arguments'])['use_bus_time'].args, ('use_bus_time',))

    def test_interface_override_cannot_create_two_senders_on_the_same_bus(self):
        group, _, operator, context = self.hardware_operator_receiver(
            {'can_interface': 'can1', 'operator_can_interface': 'can1', 'battery_can_interface': 'can2'})
        sender = next(a for a in group.kwargs['actions'] if a.kind == 'IncludeLaunchDescription' and
                      a.args[0].args[0].args[0][-1] == 'socket_can_sender.launch.py')
        self.assertFalse(sender.kwargs['condition'].perform(context))
        self.assertEqual(operator.kwargs['remappings'], [('can_rx', 'operator_rx/can_rx'),
                                                       ('can_events', 'operator_events/can_rx')])

    def test_stationary_pail_steering_is_enabled_only_for_virtual_can_operator(self):
        for stack in ('hardware', 'virtual'):
            actions, _ = resolve(factory(SOURCE)(), {'stack_type': stack})
            operator = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'operator')
            supervisor = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'mobotic_supervisor')
            self.assertEqual(operator.kwargs['parameters'][0].get('stationary_steering_enabled', False), False)
            self.assertEqual(supervisor.kwargs['parameters'][0].get('manual_stationary_steering_enabled', False), False)

    def hardware_operator_receiver(self, overrides=None):
        actions, context = resolve(factory(SOURCE)(), overrides)
        group = next(a for a in actions if a.kind == 'GroupAction' and any(
            child.kind == 'PushRosNamespace' and child.args == ('operator_rx',)
            for child in a.kwargs['actions']))
        include = next(a for a in group.kwargs['actions'] if a.kind == 'IncludeLaunchDescription')
        operator = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'operator')
        return group, dict(include.kwargs['launch_arguments']), operator, context

    def test_hardware_operator_has_filtered_receive_only_acquisition_channel(self):
        group, arguments, operator, context = self.hardware_operator_receiver()
        self.assertTrue(group.kwargs['condition'].perform(context))
        self.assertEqual(arguments['interface'].perform(context), 'can0')
        self.assertEqual(arguments['use_bus_time'], 'true')
        self.assertNotIn('to_can_bus_topic', arguments)
        import json
        node = json.loads(operator.kwargs['parameters'][0]['remdevice_mapping'])['node_id']
        expected = {f'{base + node:03X}:C00007FF' for base in (0x180, 0x280)}
        self.assertEqual(set(arguments['filters'].split(',')), expected | {'#1FFFFFFF'})
        self.assertEqual(operator.kwargs['remappings'], [('can_rx', 'operator_rx/can_rx'),
                                                       ('can_events', 'operator_events/can_rx')])
        actions, context = resolve(factory(SOURCE)())
        events = next(a for a in actions if a.kind == 'GroupAction' and any(
            child.kind == 'PushRosNamespace' and child.args == ('operator_events',)
            for child in a.kwargs['actions']))
        self.assertTrue(events.kwargs['condition'].perform(context))
        includes = [a for a in events.kwargs['actions'] if a.kind == 'IncludeLaunchDescription']
        self.assertEqual(len(includes), 1)
        self.assertEqual(includes[0].args[0].args[0].args[0][-1], 'socket_can_receiver.launch.py')
        event_args = dict(includes[0].kwargs['launch_arguments'])
        self.assertEqual(event_args['interface'].perform(context), 'can0')
        self.assertEqual(event_args['use_bus_time'], 'true')
        expected_events = {f'{base + node:03X}:C00007FF' for base in (0x80, 0x580, 0x700)}
        self.assertEqual(set(event_args['filters'].split(',')), expected_events | {'#1FFFFFFF'})
        self.assertTrue(expected.isdisjoint(expected_events))

    def test_legacy_usb_profile_does_not_require_a_can_mapping_or_receiver(self):
        import json, tempfile
        from mobotic_config.configuration import Configuration
        profile = Configuration().platform
        profile.pop('operator')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'legacy-usb.json'
            path.write_text(json.dumps(profile))
            group, _, operator, context = self.hardware_operator_receiver({'platform_config': str(path)})
            self.assertFalse(group.kwargs['condition'].perform(context))
            self.assertEqual(operator.kwargs['executable'], 'manual_control')
            self.assertEqual(operator.kwargs['remappings'], [])

    def test_separate_hardware_pail_interface_has_dedicated_transmit_and_receive_topics(self):
        group, arguments, operator, context = self.hardware_operator_receiver(
            {'can_interface': 'can0', 'operator_can_interface': 'can1'})
        self.assertEqual(arguments['interface'], 'can1')
        includes = [child for child in group.kwargs['actions'] if child.kind == 'IncludeLaunchDescription']
        sender = next(child for child in includes
                      if child.args[0].args[0].args[0][-1] == 'socket_can_sender.launch.py')
        self.assertTrue(sender.kwargs['condition'].perform(context))
        self.assertEqual(dict(sender.kwargs['launch_arguments'])['interface'], 'can1')
        self.assertEqual(dict(sender.kwargs['launch_arguments'])['to_can_bus_topic'], 'can_tx')
        self.assertEqual(operator.kwargs['remappings'], [
            ('can_rx', 'operator_rx/can_rx'), ('can_events', 'operator_events/can_rx'),
            ('can_tx', 'operator_rx/can_tx')])
        actions, _ = resolve(factory(SOURCE)(), {'operator_can_interface': 'can1'})
        driver = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'mobotic_driver')
        self.assertNotIn(('can_tx', 'operator_rx/can_tx'), driver.kwargs.get('remappings', []))

    def test_shared_hardware_pail_interface_does_not_add_another_sender(self):
        for interface in ('', 'can0'):
            group, _, operator, context = self.hardware_operator_receiver(
                {'can_interface': 'can0', 'operator_can_interface': interface})
            sender = next(child for child in group.kwargs['actions']
                          if child.kind == 'IncludeLaunchDescription' and
                          child.args[0].args[0].args[0][-1] == 'socket_can_sender.launch.py')
            self.assertFalse(sender.kwargs['condition'].perform(context))
            self.assertEqual(operator.kwargs['remappings'], [('can_rx', 'operator_rx/can_rx'),
                                                           ('can_events', 'operator_events/can_rx')])

    def test_projection_preserves_all_scanner_streams_and_evaluated_output_checks(self):
        actions, context = resolve(factory(SOURCE)())
        projection = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'scanner_evaluation_projection')
        self.assertTrue(projection.kwargs['condition'].perform(context))
        adapter = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'scanner_safety_adapter')
        self.assertEqual(adapter.kwargs['parameters'][0]['scanner_input_suffix'], 'evaluation_data')
        scanners = [a for a in actions if a.kind == 'Node' and a.kwargs['package'] == 'sick_safetyscanners2']
        self.assertEqual(len(scanners), 2)
        for scanner in scanners:
            params = scanner.kwargs['parameters'][0]
            self.assertTrue(params['measurement_data'] and params['intrusion_data'] and params['application_io_data'])
        for override in ({'stack_type': 'virtual'}, {'start_scanners': 'false'}):
            actions, context = resolve(factory(SOURCE)(), override)
            projection = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'scanner_evaluation_projection')
            self.assertFalse(projection.kwargs['condition'].perform(context))

    def test_hardware_operator_receiver_never_runs_in_virtual_or_without_manual(self):
        for overrides in ({'stack_type': 'virtual'}, {'start_manual_interface': 'false'}):
            group, _, _, context = self.hardware_operator_receiver(overrides)
            self.assertFalse(group.kwargs['condition'].perform(context))
            actions, _ = resolve(factory(SOURCE)(), overrides)
            events = next(a for a in actions if a.kind == 'GroupAction' and any(
                child.kind == 'PushRosNamespace' and child.args == ('operator_events',)
                for child in a.kwargs['actions']))
            self.assertFalse(events.kwargs['condition'].perform(context))

    def test_virtual_pail_topics_stay_isolated_without_a_physical_receiver(self):
        actions, context = resolve(factory(SOURCE)(), {'stack_type': 'virtual', 'operator_can_interface': ''})
        operator = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'operator')
        self.assertEqual(operator.kwargs['remappings'], [
            ('can_rx', 'operator_can/can_rx'), ('can_tx', 'operator_can/can_tx'),
            ('can_events', 'operator_can/can_events')])
        receiver = next(a for a in actions if a.kind == 'GroupAction' and any(
            child.kind == 'PushRosNamespace' and child.args == ('operator_can',)
            for child in a.kwargs['actions']))
        self.assertFalse(receiver.kwargs['condition'].perform(context))

    def test_managed_host_state_is_required_and_virtual_launch_has_no_host_dependency(self):
        actions, _ = resolve(factory(SOURCE)(), {'host_state_path': '/run/moboterra-host/state.json'})
        supervisor = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'mobotic_supervisor')
        self.assertIn('host', supervisor.kwargs['parameters'][0]['required_health_sources'])
        diagnostics = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'platform_diagnostics')
        self.assertEqual(diagnostics.kwargs['parameters'][1]['host_state_path'], '/run/moboterra-host/state.json')
        actions, _ = resolve(factory(SOURCE)(), {'stack_type': 'virtual'})
        supervisor = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'mobotic_supervisor')
        self.assertNotIn('host', supervisor.kwargs['parameters'][0]['required_health_sources'])

    def test_odometry_dependency_does_not_erase_configured_health_sources(self):
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            overlay = Path(directory) / 'supervisor.yaml'
            overlay.write_text('/**:\n  ros__parameters:\n    required_health_sources: [custom_monitor]\n')
            actions, _ = resolve(factory(SOURCE)(), {'supervisor_parameters_file': str(overlay)})
            supervisor = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'mobotic_supervisor')
            self.assertEqual(supervisor.kwargs['parameters'][0]['required_health_sources'],
                             ['custom_monitor', 'kinematics', 'odometry'])
    def setUp(self):
        runtime = patch('mobotic_kinematics.launching.runtime_command', return_value=([], {}))
        runtime.start()
        self.addCleanup(runtime.stop)
        description = namespace['generate_launch_description']()
        self.actions = description.args[0]
        self.group = next(
            action for action in description.args[0]
            if action.kind == 'GroupAction'
            and any(child.kind == 'IncludeLaunchDescription' for child in action.kwargs['actions'])
        )
        self.include = next(child for child in self.group.kwargs['actions']
                            if child.kind == 'IncludeLaunchDescription')
        self.arguments = dict(self.include.kwargs['launch_arguments'])

    def battery_receiver(self):
        group = next(action for action in self.actions
                     if action.kind == 'GroupAction'
                     and any(child.kind == 'PushRosNamespace' and child.args == ('battery_can',)
                             for child in action.kwargs['actions']))
        include = next(child for child in group.kwargs['actions']
                       if child.kind == 'IncludeLaunchDescription')
        return group, include, dict(include.kwargs['launch_arguments'])

    def test_can_receive_wait_and_idle_warning_policy_are_consistent(self):
        self.assertEqual(self.arguments['receiver_interval_sec'], '0.1')
        self.assertEqual(self.arguments['warn_on_receive_timeout'], 'false')
        _, _, battery = self.battery_receiver()
        self.assertEqual(battery['interval_sec'], '0.1')
        self.assertEqual(battery['warn_on_receive_timeout'], 'false')
        for name in ('operator_can', 'operator_rx', 'operator_events'):
            group = next(action for action in self.actions if action.kind == 'GroupAction'
                         and any(child.kind == 'PushRosNamespace' and child.args == (name,)
                                 for child in action.kwargs['actions']))
            include = next(child for child in group.kwargs['actions']
                           if child.kind == 'IncludeLaunchDescription')
            arguments = dict(include.kwargs['launch_arguments'])
            self.assertEqual(arguments['interval_sec'], '0.1')
            self.assertEqual(arguments['warn_on_receive_timeout'], 'false')

    def test_default_drive_and_battery_interfaces_share_can0(self):
        arguments = {action.args[0]: action.kwargs for action in self.actions
                     if action.kind == 'DeclareLaunchArgument'}
        self.assertEqual(arguments['can_interface']['default_value'], 'auto')
        self.assertEqual(resolve(factory(SOURCE)())[1]['can_interface'], 'can0')
        self.assertEqual(arguments['battery_can_interface']['default_value'], 'auto')
        self.assertEqual(resolve(factory(SOURCE)())[1]['battery_can_interface'], 'can0')
        self.assertEqual(arguments['start_battery_socketcan']['default_value'], 'true')

    def test_physical_operator_receiver_is_opt_in_and_virtual_only(self):
        for stack in ('hardware', 'virtual'):
            for manual in ('true', 'false'):
                for interface in ('', 'can0'):
                    actions, context = resolve(factory(SOURCE)(), {
                        'stack_type': stack, 'start_manual_interface': manual,
                        'operator_can_interface': interface,
                    })
                    group = next(a for a in actions if a.kind == 'GroupAction' and any(
                        child.kind == 'PushRosNamespace' and child.args == ('operator_can',)
                        for child in a.kwargs['actions']))
                    with self.subTest(stack=stack, manual=manual, interface=interface):
                        self.assertEqual(group.kwargs['condition'].perform(context),
                                         stack == 'virtual' and manual == 'true' and bool(interface))

    def test_virtual_can_operator_cannot_forward_simulated_drive_frames_to_hardware(self):
        actions, _ = resolve(factory(SOURCE)(), {
            'stack_type': 'virtual', 'operator_can_interface': 'can0',
        })
        group = next(a for a in actions if a.kind == 'GroupAction' and any(
            child.kind == 'PushRosNamespace' and child.args == ('operator_can',)
            for child in a.kwargs['actions']))
        includes = [a for a in group.kwargs['actions'] if a.kind == 'IncludeLaunchDescription']
        self.assertEqual(len(includes), 1)
        include = includes[0]
        self.assertEqual(include.args[0].args[0].args[0][-1], 'socket_can_receiver.launch.py')
        arguments = dict(include.kwargs['launch_arguments'])
        self.assertEqual(arguments['interface'], 'can0')
        self.assertEqual(arguments['use_bus_time'], 'true')
        self.assertNotIn('to_can_bus_topic', arguments)
        operator = next(a for a in actions if a.kind == 'Node' and a.kwargs['name'] == 'operator')
        self.assertEqual(operator.kwargs['remappings'], [
            ('can_rx', 'operator_can/can_rx'), ('can_tx', 'operator_can/can_tx'),
            ('can_events', 'operator_can/can_events')])
        for action in actions:
            if action.kind == 'Node' and action.kwargs.get('executable') == 'virtual_mobotic_drive':
                self.assertEqual(action.kwargs['remappings'], [('can_rx', 'can_tx'), ('can_tx', 'can_rx')])
        hardware, _ = resolve(factory(SOURCE)(), {'operator_can_interface': 'can0'})
        operator = next(a for a in hardware if a.kind == 'Node' and a.kwargs['name'] == 'operator')
        self.assertEqual(operator.kwargs['remappings'], [('can_rx', 'operator_rx/can_rx'),
                                                       ('can_events', 'operator_events/can_rx')])

    def test_battery_transport_is_receiver_only_with_acquisition_timestamps(self):
        group, include, arguments = self.battery_receiver()
        self.assertEqual(include.args[0].args[0].args[0][-1], 'socket_can_receiver.launch.py')
        self.assertEqual(arguments['interface'].args, ('battery_can_interface',))
        self.assertEqual(arguments['from_can_bus_topic'], 'can_rx')
        self.assertEqual(arguments['enable_can_fd'], 'false')
        self.assertEqual(arguments['use_bus_time'], 'true')
        from mobotic_config.configuration import Configuration
        self.assertEqual(arguments['filters'], Configuration().battery_can_filters())
        self.assertNotIn('to_can_bus_topic', arguments)
        pushes = [action for action in group.kwargs['actions'] if action.kind == 'PushRosNamespace']
        self.assertEqual(pushes[0].args[0].args, ('robot_name',))
        self.assertEqual(pushes[1].args, ('battery_can',))

    def test_battery_receiver_requires_hardware_and_battery_and_receiver_enabled(self):
        group, _, _ = self.battery_receiver()
        for stack in ('hardware', 'virtual'):
            for battery in ('true', 'false'):
                for receiver in ('true', 'false'):
                    context = {'stack_type': stack, 'start_battery': battery,
                               'start_battery_socketcan': receiver, 'start_socketcan': 'false'}
                    with self.subTest(**context):
                        self.assertEqual(group.kwargs['condition'].perform(context),
                                         stack == 'hardware' and battery == receiver == 'true')

    def test_monitor_uses_battery_topic_even_when_external_receiver_is_selected(self):
        monitor = next(action for action in self.actions if action.kind == 'Node'
                       and action.kwargs.get('executable') == 'vanguard_battery_monitor')
        self.assertEqual(monitor.kwargs['remappings'], [('can_rx', 'battery_can/can_rx')])
        self.assertTrue(monitor.kwargs['condition'].perform({
            'stack_type': 'hardware', 'start_battery': 'true', 'start_battery_socketcan': 'false',
        }))
        self.assertFalse(monitor.kwargs['condition'].perform({
            'stack_type': 'virtual', 'start_battery': 'true',
        }))

    def test_standalone_battery_launch_has_same_receive_only_topic_contract(self):
        source = SOURCE.parents[2] / 'mobotic_vanguard_battery' / 'launch' / 'vanguard_battery.launch.py'
        env = {'generate_launch_description': resolved_factory(source)}
        actions = env['generate_launch_description']().args[0]
        arguments = {action.args[0]: action for action in actions if action.kind == 'DeclareLaunchArgument'}
        self.assertEqual(arguments['can_interface'].kwargs['default_value'], 'auto')
        group = next(action for action in actions if action.kind == 'GroupAction')
        self.assertTrue(group.kwargs['condition'].perform({'start_socketcan': 'true'}))
        self.assertFalse(group.kwargs['condition'].perform({'start_socketcan': 'false'}))
        include = next(action for action in group.kwargs['actions'] if action.kind == 'IncludeLaunchDescription')
        self.assertEqual(include.args[0].args[0].args[0][-1], 'socket_can_receiver.launch.py')
        transport = dict(include.kwargs['launch_arguments'])
        self.assertEqual(transport['interface'], 'can0')
        self.assertEqual(transport['use_bus_time'], 'true')
        self.assertEqual(transport['interval_sec'], '0.1')
        self.assertEqual(transport['warn_on_receive_timeout'], 'false')
        self.assertEqual(transport['from_can_bus_topic'], 'can_rx')
        from mobotic_config.configuration import Configuration
        self.assertEqual(transport['filters'], Configuration().battery_can_filters())
        pushes = [action for action in group.kwargs['actions'] if action.kind == 'PushRosNamespace']
        self.assertEqual(pushes[0].args[0].args, ('robot_name',))
        self.assertEqual(pushes[1].args, ('battery_can',))
        monitor = next(action for action in actions if action.kind == 'Node')
        self.assertEqual(monitor.kwargs['remappings'], [('can_rx', 'battery_can/can_rx')])

    def test_error_frame_reception_is_explicitly_enabled(self):
        filters = self.arguments.get('filters', '0:0').split(',')
        masks = [int(item[1:], 16) for item in filters if item.startswith('#')]
        self.assertEqual(masks, [0x1FFFFFFF])  # Linux CAN_ERR_MASK, all error classes.

    def test_normal_standard_and_extended_traffic_is_preserved(self):
        filters = self.arguments.get('filters', '0:0').split(',')
        normal = [tuple(int(part, 16) for part in item.split(':'))
                  for item in filters if ':' in item]
        self.assertEqual(normal, [(0, 0)])
        for identifier in (0x583, 0x584, 0x707, 0x123, 0x80000000 | 0x18F091F3):
            self.assertTrue(any(identifier & mask == expected & mask for expected, mask in normal))

    def test_topics_namespace_and_acquisition_timestamps_are_unchanged(self):
        self.assertEqual(self.arguments['from_can_bus_topic'], 'can_rx')
        self.assertEqual(self.arguments['to_can_bus_topic'], 'can_tx')
        self.assertEqual(self.arguments['use_bus_time'], 'true')
        self.assertEqual(self.arguments['interface'].args, ('can_interface',))
        namespace_action = self.group.kwargs['actions'][0]
        self.assertEqual(namespace_action.kind, 'PushRosNamespace')
        self.assertEqual(namespace_action.args[0].args, ('robot_name',))

    def test_physical_bridge_is_only_started_when_hardware_and_enabled(self):
        condition = self.group.kwargs['condition']
        for stack, enabled, expected in (
            ('hardware', 'true', True), ('hardware', 'false', False),
            ('virtual', 'true', False), ('virtual', 'false', False),
        ):
            with self.subTest(stack=stack, enabled=enabled):
                self.assertEqual(condition.perform({'stack_type': stack, 'start_socketcan': enabled}), expected)

    def test_virtual_profile_has_all_eight_actuators_with_reference_can_bindings(self):
        nodes = [action for action in namespace['generate_launch_description']().args[0]
                 if action.kind == 'Node' and action.kwargs.get('executable') == 'virtual_mobotic_drive']
        bindings = {node.kwargs['name']: node.kwargs['parameters'][0]['can_node_id'] for node in nodes}
        self.assertEqual(len(nodes), 8)
        self.assertEqual(bindings, {
            'virtual_front_left_steering': '0x01', 'virtual_front_left_traction': '0x02',
            'virtual_front_right_steering': '0x03', 'virtual_front_right_traction': '0x04',
            'virtual_rear_left_steering': '0x07', 'virtual_rear_left_traction': '0x08',
            'virtual_rear_right_steering': '0x05', 'virtual_rear_right_traction': '0x06',
        })
        for node in nodes:
            parameters = node.kwargs['parameters'][0]
            traction = node.kwargs['name'].endswith('_traction')
            self.assertEqual(parameters['drive_type'], 'traction' if traction else 'steering')
            self.assertEqual(parameters['encoder_resolution'], 4096.0 if traction else 121.0)
            self.assertEqual(parameters['gear_ratio'], 42.0 if traction else 121.0)
            self.assertEqual(node.kwargs['remappings'], [('can_rx', 'can_tx'), ('can_tx', 'can_rx')])
            condition = node.kwargs['condition']
            self.assertFalse(condition.perform({'stack_type': 'hardware'}))
            self.assertTrue(condition.perform({'stack_type': 'virtual'}))

    def test_virtual_driver_keeps_the_production_sdo_configuration_and_lease_timeout(self):
        nodes = [action for action in namespace['generate_launch_description']().args[0]
                 if action.kind == 'Node' and action.kwargs.get('executable') == 'mobotic_driver']
        self.assertEqual(len(nodes), 2)
        self.assertEqual(nodes[0].kwargs['parameters'][0], nodes[1].kwargs['parameters'][0])
        self.assertEqual(nodes[0].kwargs['parameters'][0]['sample_skew_budget'], 0.005)
        self.assertEqual(nodes[0].kwargs['parameters'][0]['physical_sample_skew_budget'], 0.1)
        self.assertEqual(nodes[1].kwargs['parameters'][1], {
            'virtual_position_source': True,
            'sample_skew_budget': 0.05,
            'watchdog_timeout': 0.3,
        })

    def test_standalone_virtual_launch_has_explicit_roles_and_reversed_can_topics(self):
        source = SOURCE.parents[2] / 'mobotic_driver' / 'launch' / 'mobotic_drive_virtual.launch.py'
        env = {'generate_launch_description': resolved_factory(source)}
        actions = env['generate_launch_description']().args[0]
        arguments = {action.args[0]: action for action in actions if action.kind == 'DeclareLaunchArgument'}
        self.assertEqual(arguments['can_node_id'].kwargs['default_value'], 'auto')
        self.assertEqual(next(a for a in actions if a.kind == 'Node').kwargs['parameters'][0]['can_node_id'], '0x01')
        self.assertEqual(arguments['drive_type'].kwargs['choices'], ['steering', 'traction'])
        node = next(action for action in actions if action.kind == 'Node')
        self.assertEqual(node.kwargs['remappings'], [('can_rx', 'can_tx'), ('can_tx', 'can_rx')])
        for key in ('encoder_resolution', 'gear_ratio'):
            self.assertIsInstance(node.kwargs['parameters'][0][key], float)

    def test_scanner_adapter_respawn_is_delayed_in_both_launch_files(self):
        integrated = namespace['generate_launch_description']()
        safety_source = SOURCE.parents[2] / 'mobotic_safety' / 'launch' / 'safety.launch.py'
        safety_namespace = {'generate_launch_description': resolved_factory(safety_source)}
        standalone = safety_namespace['generate_launch_description']()
        for description in (integrated, standalone):
            adapter = next(action for action in description.args[0]
                          if action.kind == 'Node'
                          and action.kwargs.get('executable') == 'scanner_safety_adapter')
            self.assertTrue(adapter.kwargs['respawn'])
            self.assertEqual(adapter.kwargs['respawn_delay'], 1.0)

    def test_odometry_is_enabled_for_both_profiles_and_has_single_tf_owner_switch(self):
        arguments = {action.args[0]: action for action in self.actions if action.kind == 'DeclareLaunchArgument'}
        self.assertEqual(arguments['start_odometry'].kwargs['default_value'], 'true')
        self.assertEqual(arguments['publish_odom_tf'].kwargs['default_value'], 'auto')
        node = next(action for action in self.actions if action.kind == 'Node'
                    and action.kwargs.get('executable') == 'mobotic_odometry')
        self.assertEqual(node.kwargs['namespace'].args, ('robot_name',))
        self.assertEqual(node.kwargs['remappings'], [('/tf', 'tf')])
        self.assertFalse(node.kwargs['respawn'])
        self.assertIs(node.kwargs['parameters'][1]['publish_tf'].kwargs['value_type'], bool)
        self.assertEqual(node.kwargs['parameters'][1]['publish_tf'].args[0].args, ('publish_odom_tf',))
        diagnostics = next(action for action in self.actions if action.kind == 'Node'
                           and action.kwargs.get('executable') == 'platform_diagnostics')
        self.assertEqual(diagnostics.kwargs['parameters'][1]['monitor_odometry'].args[0].args, ('start_odometry',))
        for stack in ('hardware', 'virtual'):
            self.assertTrue(node.kwargs['condition'].perform({'stack_type': stack, 'start_odometry': 'true'}))
            self.assertFalse(node.kwargs['condition'].perform({'stack_type': stack, 'start_odometry': 'false'}))

    def test_standalone_odometry_matches_namespaced_tf_and_no_auto_pose_reset(self):
        source = SOURCE.parents[2] / 'mobotic_odometry' / 'launch' / 'odometry.launch.py'
        env = {'generate_launch_description': resolved_factory(source)}
        node = next(action for action in env['generate_launch_description']().args[0] if action.kind == 'Node')
        self.assertEqual(node.kwargs['remappings'], [('/tf', 'tf')])
        self.assertFalse(node.kwargs['respawn'])
        self.assertTrue(node.kwargs['parameters'][0]['publish_tf'])

    def test_both_scanners_expose_separate_raw_and_laser_scan_topics(self):
        scanners = [action for action in self.actions if action.kind == 'Node'
                    and action.kwargs.get('package') == 'sick_safetyscanners2']
        self.assertEqual(len(scanners), 2)
        for node, location in zip(scanners, ('front_left', 'rear_right')):
            remappings = dict(node.kwargs['remappings'])
            # The installed SICK driver publishes relative names, not private
            # ~/scan topics; private remaps leave both sensors on one topic.
            self.assertEqual(remappings['raw_data'], f'scanner/{location}/raw_data')
            self.assertEqual(remappings['scan'], f'scanner/{location}/scan')
            self.assertEqual(remappings['field_data'], f'scanner/{location}/field_data')
            self.assertEqual(remappings['extended_scan'], f'scanner/{location}/extended_laser_scan')
            self.assertEqual(remappings['/diagnostics'], 'diagnostics')

    def test_scanner_field_adapter_uses_real_ethernet_only_on_hardware(self):
        for stack in ('hardware', 'virtual'):
            actions, context = resolve(factory(SOURCE)(), {'stack_type': stack})
            node = next(a for a in actions if a.kind == 'Node'
                        and a.kwargs.get('executable') == 'scanner_safety_adapter')
            mock = next(a for a in actions if a.kind == 'Node'
                        and a.kwargs.get('executable') == 'mock_platform_state')
            self.assertEqual(node.kwargs['parameters'][0]['scanner_input_suffix'], 'evaluation_data')
            self.assertEqual(node.kwargs['condition'].perform(context), stack == 'hardware')
            self.assertEqual(mock.kwargs['condition'].perform(context), stack == 'virtual')
            self.assertTrue(node.kwargs['respawn'])


if __name__ == '__main__':
    unittest.main()
