"""Reset a disabled robot without inventing standstill from missing telemetry."""
import copy
from types import SimpleNamespace
import unittest

import test_enable_gate as harness
import test_interface_update as interfaces


class ResetRecoveryTest(unittest.TestCase):
    def setUp(self):
        self.fixture = interfaces.InterfaceUpdateTest()
        self.fixture.setUp()
        self.platform = self.fixture.fixture
        self.node = self.fixture.node
        del self.node._source_gate
        node = self.node
        node.require_operator_interlock = True
        node.required_health_sources = ['kinematics', 'odometry']
        node.health_timeout = .3
        node.drive_startup_requested = True
        node.drive_startup_completed_at = harness.Time(1)
        node.started_at = harness.Time(1)
        node.startup_grace = 0
        node.fault_codes = {'DRIVE_FAULT:front'}
        node.manual_state = SimpleNamespace(header=SimpleNamespace(stamp=0),
            connected=True, controls_neutral=True, estop_state_known=True,
            estop_pressed=False, command_active=False, status_message='neutral rearm')
        self.inputs(11)

    def inputs(self, seconds, *, enabled=False, motion=False, fault=0x2310, ack=False):
        self.platform.now = harness.Time(seconds)
        now = self.platform.now
        if motion:
            self.platform.feedback()
        node = self.node
        node.manual_state.header.stamp = now.to_msg()
        for name, (state, _) in node.scanner_states.items():
            state.header.stamp = now.to_msg()
            node.scanner_states[name] = (state, now)
        node.manual_state_received = now
        node.battery_state.header.stamp = now.to_msg()
        node.battery_received = now
        node.wheel_status_received = now
        modules = []
        for name, steering, traction in zip(node.expected_module_names,
                node.expected_steering_joint_names, node.expected_traction_joint_names):
            def drive(joint):
                return SimpleNamespace(name=joint, status_known=True, device_state_known=True,
                    enabled=enabled, status_stamp=now.to_msg())
            modules.append(SimpleNamespace(name=name, steering=drive(steering), traction=drive(traction),
                startup_complete=True, startup_pending=False, startup_failed=False, initialized=True,
                sto_state_known=False, sto_active=False,
                enabled=enabled, feedback_fresh=motion, position_valid=motion, error_code=fault,
                reset_id=node.reset_id if ack else 0, reset_acknowledged=ack))
        node.wheel_status = SimpleNamespace(header=SimpleNamespace(stamp=now.to_msg()), modules=modules)
        node.component_health = {name: (SimpleNamespace(header=SimpleNamespace(stamp=now.to_msg()),
            monitoring_valid=motion, fault_active=False), now) for name in node.required_health_sources}

    def request(self):
        return self.node._reset_errors_service(None, SimpleNamespace())

    def acknowledge(self):
        self.assertTrue(self.request().success)
        self.inputs(11.1, fault=0, ack=True)
        self.node._control()
        operation = self.node.module_command_publisher.messages[-1]
        self.assertTrue(operation.enable)
        self.assertEqual(operation.reset_id, 1)
        self.assertTrue(self.node.fault_codes)
        self.assertFalse(self.node.motion_inputs_ready)

    def test_disabled_fault_then_expired_feedback_recovers_without_allowing_motion(self):
        self.assertFalse(self.node._message_fresh(self.node.joint_state,
            self.node.joint_state_received, .3, self.platform.now))
        response = self.request()
        self.assertTrue(response.success)
        self.node._control()
        operation = self.node.module_command_publisher.messages[-1]
        self.assertFalse(operation.enable)
        self.assertEqual(operation.reset_id, 1)
        self.assertFalse(self.platform.states[-1][2])
        self.inputs(11.1, fault=0, ack=True)
        self.node._control()
        self.assertTrue(self.node.module_command_publisher.messages[-1].enable)
        self.assertTrue(self.node.fault_codes)
        self.assertTrue(self.fixture.publish_state().reset_in_progress)
        self.assertFalse(self.fixture.publish_state().motion_permitted)
        self.inputs(11.2, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.assertIsNotNone(self.node.reset_started_at)
        self.assertFalse(self.node.motion_inputs_ready)
        self.inputs(11.45, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.assertIsNone(self.node.reset_started_at)
        self.assertFalse(self.node.fault_codes)
        self.assertIsNone(self.node.manual_command)
        self.assertEqual(self.node.module_command_publisher.messages[-1].reset_id, 0)
        self.assertFalse(self.platform.states[-1][2])  # Still no rearmed manual command.
        for final in self.node.final_command_publisher.messages:
            self.assertTrue(all(m.traction_velocity == 0 and m.steering_profile_velocity == 0 for m in final.modules))

    def test_steering_alignment_waits_for_startup_and_post_alignment_standstill(self):
        self.acknowledge()
        for stamp in (11.2, 11.45):
            self.inputs(stamp, enabled=True, motion=True, fault=0, ack=True)
            for module in self.node.wheel_status.modules:
                module.startup_pending = True
                module.startup_complete = False
            index = self.node.joint_state.name.index(self.node.expected_steering_joint_names[0])
            self.node.joint_state.velocity[index] = 0.3
            self.node._control()
            self.assertTrue(self.node.module_command_publisher.messages[-1].enable)
            self.assertIsNotNone(self.node.reset_started_at)
            self.assertFalse(self.fixture.publish_state().motion_permitted)
            for final in self.node.final_command_publisher.messages:
                self.assertTrue(all(m.traction_velocity == 0 for m in final.modules))
        self.inputs(11.6, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.assertIsNotNone(self.node.reset_started_at)
        self.inputs(11.9, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.assertIsNone(self.node.reset_started_at)
        self.assertFalse(self.node.fault_codes)
        self.assertIsNone(self.node.manual_command)

    def test_new_alignment_failure_ends_recovery_and_requires_a_new_b2(self):
        self.acknowledge()
        self.inputs(11.2, enabled=True, motion=True, fault=0, ack=True)
        for module in self.node.wheel_status.modules:
            module.startup_pending = True
            module.startup_complete = False
        self.node._control()
        self.inputs(11.3, enabled=False, motion=False, fault=0, ack=True)
        for module in self.node.wheel_status.modules:
            module.startup_complete = False
            module.startup_failed = True
        self.node._control()
        self.assertIsNone(self.node.reset_started_at)
        self.assertTrue(self.node.operator_drives_disabled)
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)
        self.assertIn('alignment failed', self.node.reset_result)
        self.assertIn('new B2 press', self.node.reset_result)

    def test_b2_cannot_cancel_active_physical_startup(self):
        self.inputs(11, enabled=True, motion=True, fault=0)
        for module in self.node.wheel_status.modules:
            module.startup_pending = True
            module.startup_complete = False
        response = self.request()
        self.assertFalse(response.success)
        self.assertIn('startup in progress', response.message)
        self.assertIsNone(self.node.reset_started_at)

    def test_toggle_disables_and_requires_new_press_for_recovery(self):
        self.inputs(11, enabled=True, motion=True, fault=0)
        response = self.node._toggle_drives_service(None, SimpleNamespace())
        self.assertTrue(response.success)
        self.assertTrue(self.node.operator_drives_disabled)
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)
        self.inputs(11.1, enabled=False, motion=False, fault=0)
        response = self.node._toggle_drives_service(None, SimpleNamespace())
        self.assertTrue(response.success)
        self.assertFalse(self.node.operator_drives_disabled)
        self.assertIsNotNone(self.node.reset_started_at)

    def test_faulted_auto_can_return_to_manual_then_recover_with_rp2_disabled(self):
        for mode in (harness.MODES.AUTONOMOUS, harness.MODES.KINEMATICOFF):
            with self.subTest(mode=mode):
                self.setUp()
                node = self.node
                node.operator_scanner_override_enabled = True
                node.operator_selector = SimpleNamespace(
                    header=SimpleNamespace(stamp=self.platform.now.to_msg(), frame_id=node.output_frame_id),
                    buttons=[0] * 10 + [1])
                node.operator_selector_received = self.platform.now
                node.manual_state.source_id = 'remdevice'
                node.selected_mode = node.requested_mode = mode
                node.scanner_states = {}
                node.fault_codes = {'SCANNER_MONITOR_LOST:front_left', 'SCANNER_MONITOR_LOST:rear_right'}
                self.assertFalse(self.request().success)
                accepted, started, _ = node._request_mode(harness.MODES.MANUAL)
                self.assertTrue(accepted)
                self.assertFalse(started)
                self.assertEqual(node.selected_mode, harness.MODES.MANUAL)
                self.assertTrue(node.fault_codes)
                self.assertFalse(node._source_gate(self.platform.now)[0])
                self.assertTrue(node._toggle_drives_service(None, SimpleNamespace()).success)
                for seconds in (11.1, 11.2, 11.45):
                    self.inputs(seconds, enabled=True, motion=True, fault=0, ack=True)
                    node.operator_selector.header.stamp = self.platform.now.to_msg()
                    node.operator_selector_received = self.platform.now
                    node._control()
                self.assertIsNone(node.reset_started_at)
                self.assertFalse(node.fault_codes)
                self.assertIsNone(node.manual_command)
                self.assertFalse(self.platform.states[-1][2])
                self.assertEqual(node.cmd_vel_publisher.messages[-1].twist.linear.x, 0)
                self.assertFalse(node._source_gate(self.platform.now)[0])

    def test_faulted_manual_selection_requires_disabled_proof_and_no_known_motion(self):
        for cause in ('enabled', 'stale_status', 'unknown_status', 'moving', 'reset_active'):
            with self.subTest(cause=cause):
                self.setUp()
                node = self.node
                node.selected_mode = node.requested_mode = harness.MODES.AUTONOMOUS
                if cause == 'enabled':
                    node.wheel_status.modules[0].traction.enabled = True
                elif cause == 'stale_status':
                    node.wheel_status.modules[0].steering.status_stamp = 1
                elif cause == 'unknown_status':
                    node.wheel_status.modules[0].steering.status_known = False
                elif cause == 'moving':
                    self.inputs(11, motion=True)
                    node.measured_velocity.twist.linear.x = .5
                else:
                    node.reset_started_at = self.platform.now
                self.assertFalse(node._request_mode(harness.MODES.MANUAL)[0])
                self.assertEqual(node.selected_mode, harness.MODES.AUTONOMOUS)
                self.assertTrue(node.fault_codes)

    def test_second_toggle_cancels_reset_and_latches_disable(self):
        self.assertTrue(self.node._toggle_drives_service(None, SimpleNamespace()).success)
        self.assertIsNotNone(self.node.reset_started_at)
        self.assertTrue(self.node._toggle_drives_service(None, SimpleNamespace()).success)
        self.assertIsNone(self.node.reset_started_at)
        self.assertTrue(self.node.operator_drives_disabled)
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)

    def test_failed_startup_admits_explicit_reset_with_fresh_disabled_states(self):
        self.inputs(11, enabled=False, motion=False, fault=0)
        for module in self.node.wheel_status.modules:
            module.startup_failed = True
            module.startup_complete = False
            module.initialized = False
        self.assertFalse(self.node._enable_gate(self.platform.now)[0])
        self.assertTrue(self.node._toggle_drives_service(None, SimpleNamespace()).success)
        self.inputs(11.1, enabled=False, motion=False, fault=0, ack=True)
        for module in self.node.wheel_status.modules:
            module.startup_failed = True
            module.startup_complete = False
            module.initialized = False
        self.node._control()
        operation = self.node.module_command_publisher.messages[-1]
        self.assertTrue(operation.enable)
        self.assertEqual(operation.reset_id, self.node.reset_id)

    def test_accepted_recovery_initializes_before_fault_clear_without_permitting_joystick_motion(self):
        self.inputs(11, enabled=False, motion=False, fault=0xff10)
        self.assertTrue(self.request().success)
        self.inputs(11.1, enabled=False, motion=False, fault=0xff10, ack=True)
        for module in self.node.wheel_status.modules:
            module.reset_acknowledged = False
            module.startup_complete = False
            module.startup_failed = True
            module.initialized = False
        self.node._control()
        operation = self.node.module_command_publisher.messages[-1]
        self.assertTrue(operation.enable)
        self.assertEqual(operation.reset_id, self.node.reset_id)
        self.assertFalse(self.node._reset_acknowledged(self.platform.now))
        self.assertTrue(self.node.fault_codes)
        self.assertIsNotNone(self.node.reset_started_at)
        self.assertFalse(self.fixture.publish_state().motion_permitted)
        command = harness.TwistStamped()
        command.header.stamp = self.platform.now.to_msg()
        command.twist.linear.x = .3
        self.node._manual_command_callback(command)
        self.assertIsNone(self.node.manual_command)
        for final in self.node.final_command_publisher.messages:
            self.assertTrue(all(m.traction_velocity == 0 and m.steering_profile_velocity == 0 for m in final.modules))

    def test_accepted_recovery_with_drive_fault_still_requires_external_interlocks(self):
        self.assertTrue(self.request().success)
        self.inputs(11.1, fault=0xff10, ack=True)
        for module in self.node.wheel_status.modules:
            module.reset_acknowledged = False
        self.node.manual_state.estop_pressed = True
        self.node._control()
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)
        self.assertTrue(self.node.fault_codes)

    def test_each_native_disabled_state_must_be_known_fresh_and_match_topology(self):
        changes = (
            lambda n: setattr(n.wheel_status.modules[0].steering, 'status_known', False),
            lambda n: setattr(n.wheel_status.modules[0].traction, 'device_state_known', False),
            lambda n: setattr(n.wheel_status.modules[0].steering, 'enabled', True),
            lambda n: setattr(n.wheel_status.modules[0].traction, 'status_stamp', harness.Time(10).to_msg()),
            lambda n: setattr(n.wheel_status.modules[0].traction, 'status_stamp', harness.Time(11.01).to_msg()),
            lambda n: setattr(n.wheel_status.modules[0].steering, 'name', 'wrong_joint'),
            lambda n: setattr(n.wheel_status.modules[0], 'startup_pending', True),
            lambda n: setattr(n.wheel_status.modules[0], 'initialized', False),
            lambda n: setattr(n.wheel_status.modules[0], 'startup_failed', True),
            lambda n: n.wheel_status.modules.pop(),
            lambda n: setattr(n.wheel_status.modules[0], 'name', n.wheel_status.modules[1].name),
        )
        for change in changes:
            with self.subTest(change=change):
                self.setUp()
                change(self.node)
                self.assertFalse(self.request().success)
                self.assertEqual(self.node.reset_id, 0)

    def test_fresh_movement_in_one_channel_cannot_hide_behind_missing_other_channel(self):
        for body in (False, True):
            with self.subTest(body=body):
                self.setUp()
                if body:
                    message = harness.TwistStamped()
                    message.header.stamp = self.platform.now.to_msg()
                    message.twist.linear.x = .03
                    self.node.measured_velocity = message
                    self.node.measured_velocity_received = self.platform.now
                else:
                    self.node.joint_state.header.stamp = self.platform.now.to_msg()
                    self.node.joint_state.velocity[0] = .11
                    self.node.joint_state_received = self.platform.now
                self.assertIn('movement', self.request().message)
                self.assertIsNone(self.node.reset_started_at)

    def test_low_soc_does_not_block_b2_recovery(self):
        for soc in (0.0, .1, .199, .2):
            with self.subTest(soc=soc):
                self.setUp()
                self.node.battery_state.minimum_percentage = soc
                self.assertTrue(self.node._toggle_drives_service(None, SimpleNamespace()).success)
                self.assertIsNotNone(self.node.reset_started_at)

    def test_external_fault_stop_disconnect_or_deflected_controls_block_acceptance(self):
        changes = (
            lambda n: setattr(n.battery_state, 'high_voltage_connected', False),
            lambda n: setattr(n.battery_state, 'faulted_batteries', ['battery1']),
            lambda n: setattr(n.battery_state, 'minimum_percentage', float('nan')),
            lambda n: setattr(n.manual_state, 'connected', False),
            lambda n: setattr(n.manual_state, 'estop_pressed', True),
            lambda n: setattr(n.manual_state, 'estop_state_known', False),
            lambda n: setattr(n.manual_state, 'controls_neutral', False),
            lambda n: setattr(n.wheel_status.modules[0], 'sto_active', True),
        )
        for change in changes:
            with self.subTest(change=change):
                self.setUp()
                self.node.wheel_status.modules[0].sto_state_known = True
                change(self.node)
                self.assertFalse(self.request().success)

    def test_empty_duplicate_or_old_acknowledgements_never_enable_recovery(self):
        for bad_ack in ('empty', 'duplicate', 'old', 'missing'):
            with self.subTest(bad_ack=bad_ack):
                self.setUp()
                self.assertTrue(self.request().success)
                self.inputs(11.1, fault=0, ack=True)
                if bad_ack == 'empty':
                    self.node.wheel_status.modules = []
                elif bad_ack == 'duplicate':
                    self.node.wheel_status.modules[0].name = self.node.wheel_status.modules[1].name
                elif bad_ack == 'old':
                    self.node.wheel_status.header.stamp = harness.Time(11).to_msg()
                else:
                    self.node.wheel_status.modules[0].reset_id = 0
                self.node._control()
                self.assertFalse(self.node.module_command_publisher.messages[-1].enable)
                if bad_ack in ('empty', 'duplicate'):
                    self.assertIsNone(self.node.reset_started_at)
                    self.assertTrue(self.node.operator_drives_disabled)
                else:
                    self.assertIsNotNone(self.node.reset_started_at)

    def test_missing_driver_admission_expires_early_and_a_fresh_b2_can_retry(self):
        self.assertTrue(self.request().success)
        self.inputs(12.99, fault=0)
        self.node._control()
        self.assertEqual(self.node.module_command_publisher.messages[-1].reset_id, 1)
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)

        self.inputs(13, fault=0)
        self.node._control()
        self.assertIsNone(self.node.reset_started_at)
        self.assertIn('RESET_ADMISSION_TIMEOUT', self.node.fault_codes)
        self.assertIn('timed out waiting for the driver to acknowledge B2',
                      self.node._operator_wait_status(self.platform.now))
        self.assertEqual(self.node.module_command_publisher.messages[-1].reset_id, 0)
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)

        self.assertTrue(self.node._enable_drives_service(None, SimpleNamespace()).success)
        self.inputs(13.1, fault=0, ack=True)
        for module in self.node.wheel_status.modules:
            module.reset_id = 1
        self.node._control()
        self.assertEqual(self.node.module_command_publisher.messages[-1].reset_id, 2)
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)

        self.inputs(13.2, fault=0, ack=True)
        self.node._control()
        self.assertTrue(self.node.module_command_publisher.messages[-1].enable)
        self.assertFalse(self.fixture.publish_state().motion_permitted)

        for stamp in (13.3, 13.6):
            self.inputs(stamp, enabled=True, motion=True, fault=0, ack=True)
            self.node._control()
        self.assertIsNone(self.node.reset_started_at)
        self.assertFalse(self.node.fault_codes)
        self.assertFalse(self.platform.states[-1][2])

    def test_frozen_zero_samples_cannot_complete_post_reset_standstill(self):
        self.acknowledge()
        self.inputs(11.2, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.inputs(11.45, enabled=True, motion=False, fault=0, ack=True)
        # Keep health valid to isolate the acquisition-time standstill proof.
        for health, received in self.node.component_health.values():
            health.monitoring_valid = True
        for module in self.node.wheel_status.modules:
            module.feedback_fresh = module.position_valid = True
        self.node._control()
        self.assertIsNotNone(self.node.reset_started_at)
        self.assertTrue(self.node.fault_codes)

    def test_interlock_loss_during_zero_enable_keeps_latch_and_requests_disable(self):
        for field, value in (('estop_pressed', True), ('connected', False)):
            with self.subTest(field=field):
                self.setUp()
                self.acknowledge()
                setattr(self.node.manual_state, field, value)
                self.node._control()
                self.assertFalse(self.node.module_command_publisher.messages[-1].enable)
                self.assertTrue(self.node.fault_codes)
                self.assertIsNone(self.node.reset_started_at)
                self.assertTrue(self.node.operator_drives_disabled)
                self.assertIn('waiting for a new B2 press', self.node.reset_result)

    def test_stick_movement_during_recovery_is_ignored_until_fresh_rearm(self):
        self.acknowledge()
        self.node.manual_state.controls_neutral = False
        self.node._control()
        self.assertTrue(self.node.module_command_publisher.messages[-1].enable)
        self.assertIsNotNone(self.node.reset_started_at)
        self.assertFalse(self.fixture.publish_state().motion_permitted)
        self.inputs(11.2, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.inputs(11.45, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.assertIsNone(self.node.reset_started_at)
        self.assertFalse(self.node.fault_codes)
        self.assertIsNone(self.node.manual_command)
        self.assertFalse(self.node._source_gate(self.platform.now)[0])
        self.assertFalse(self.platform.states[-1][2])

    def test_missing_motion_data_times_out_and_cannot_leave_enable_active(self):
        self.acknowledge()
        self.inputs(16, enabled=True, fault=0, ack=True)
        self.node._control()
        self.assertIsNone(self.node.reset_started_at)
        self.assertIn('RESET_TIMEOUT', self.node.fault_codes)
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)
        self.assertEqual(self.node.module_command_publisher.messages[-1].reset_id, 0)

    def test_movement_between_control_ticks_restarts_the_standstill_hold(self):
        for body in (False, True):
            with self.subTest(body=body):
                self.setUp()
                self.acknowledge()
                self.inputs(11.2, enabled=True, motion=True, fault=0, ack=True)
                self.node._control()
                self.inputs(11.4, enabled=True, motion=True, fault=0, ack=True)
                original = copy.deepcopy(self.node.measured_velocity if body else self.node.joint_state)
                moving = copy.deepcopy(original)
                callback = self.node._velocity_feedback_callback if body else self.node._joint_state_callback
                if body:
                    moving.twist.linear.x = .03
                else:
                    moving.velocity[0] = .11
                callback(moving)
                callback(original)
                self.node._control()
                self.inputs(11.45, enabled=True, motion=True, fault=0, ack=True)
                self.node._control()
                self.assertIsNotNone(self.node.reset_started_at)
                self.inputs(11.65, enabled=True, motion=True, fault=0, ack=True)
                self.node._control()
                self.assertIsNone(self.node.reset_started_at)

    def test_feedback_gap_restarts_the_standstill_hold(self):
        self.acknowledge()
        self.inputs(11.2, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.inputs(11.6, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.assertIsNotNone(self.node.reset_started_at)
        self.inputs(11.85, enabled=True, motion=True, fault=0, ack=True)
        self.node._control()
        self.assertIsNone(self.node.reset_started_at)

    def test_recovery_preserves_each_autonomous_mode_without_replaying_commands(self):
        for mode in (harness.MODES.AUTONOMOUS, harness.MODES.KINEMATICOFF):
            with self.subTest(mode=mode):
                self.setUp()
                self.node.selected_mode = mode
                self.acknowledge()
                for time in (11.2, 11.45):
                    self.inputs(time, enabled=True, motion=True, fault=0, ack=True)
                    self.node._control()
                self.assertIsNone(self.node.reset_started_at)
                self.assertFalse(self.node.fault_codes)
                self.assertEqual(self.node.selected_mode, mode)
                self.assertIsNone(self.node.autonomy_command)
                self.assertIsNone(self.node.autonomy_joint_command)
                self.assertFalse(self.platform.states[-1][2])

    def test_standstill_proof_finishing_at_deadline_does_not_clear_timeout(self):
        self.acknowledge()
        for time in (15.75, 16):
            self.inputs(time, enabled=True, motion=True, fault=0, ack=True)
            self.node._control()
        self.assertIn('RESET_TIMEOUT', self.node.fault_codes)
        self.assertFalse(self.node.module_command_publisher.messages[-1].enable)


if __name__ == '__main__':
    unittest.main()
