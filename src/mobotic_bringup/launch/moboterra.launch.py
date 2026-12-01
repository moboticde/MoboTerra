import json
import os

from mobotic_config.launching import common_arguments, load_from_context, deployment_actions
from mobotic_config.description import render_description
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def _stack_condition(stack_type, expected):
    return IfCondition(
        PythonExpression(["'", stack_type, "' == '", expected, "'"])
    )


def _hardware_component_condition(stack_type, enabled, *other_enabled):
    expression = ["'", stack_type, "' == 'hardware'"]
    for flag in (enabled, *other_enabled):
        expression.extend([" and '", flag, "' == 'true'"])
    return IfCondition(
        PythonExpression(expression)
    )


def _launch_setup(context):
    cfg = load_from_context(context, {
        'driver': 'driver_parameters_file', 'kinematics': 'kinematics_parameters_file',
        'manual': 'manual_parameters_file',
        'battery': 'battery_parameters_file', 'supervisor': 'supervisor_parameters_file',
        'odometry': 'odometry_parameters_file', 'scanners': 'scanner_parameters_file',
        'diagnostics': 'diagnostics_parameters_file',
    })
    resolved = deployment_actions(context, cfg)
    robot_name = LaunchConfiguration('robot_name')
    stack_type = LaunchConfiguration('stack_type')
    can_interface = LaunchConfiguration('can_interface')
    battery_can_interface = LaunchConfiguration('battery_can_interface')
    start_manual_interface = LaunchConfiguration('start_manual_interface')
    start_battery = LaunchConfiguration('start_battery')
    start_socketcan = LaunchConfiguration('start_socketcan')
    start_battery_socketcan = LaunchConfiguration('start_battery_socketcan')
    start_scanners = LaunchConfiguration('start_scanners')
    start_odometry = LaunchConfiguration('start_odometry')
    pi_control_only = LaunchConfiguration('pi_control_only').perform(context) == 'true'
    if pi_control_only and any(LaunchConfiguration(name).perform(context) != 'false'
                               for name in ('start_rviz', 'start_description', 'start_odometry', 'publish_odom_tf')):
        raise ValueError('pi_control_only requires RViz, description, odometry and odometry TF disabled')
    drive_filters = '0:0,#1FFFFFFF'
    if pi_control_only:
        # The commissioned transport is SDO-only. Battery/PAIL retain their
        # existing dedicated readers; they do not enter the drive DDS stream.
        node_ids = [int(str(module[role]['can_node_id']), 0)
                    for module in cfg.platform['modules'] for role in ('steering', 'traction')]
        drive_filters = ','.join(f'{base + node:03X}:C00007FF'
                                 for base in (0x80, 0x580, 0x700) for node in node_ids) + ',#1FFFFFFF'

    transport = LaunchConfiguration('control_mode').perform(context) == 'manual_transport'
    manual_only = transport or LaunchConfiguration('control_mode').perform(context) == 'manual_only'
    if transport:
        if not pi_control_only or any(LaunchConfiguration(name).perform(context) != 'false'
                for name in ('start_battery', 'start_battery_socketcan', 'start_scanners')):
            raise ValueError('manual_transport requires pi_control_only:=true and battery/scanner nodes disabled')
    if (manual_only and start_manual_interface.perform(context) != 'true'
            and not (transport and stack_type.perform(context) == 'virtual')):
        raise ValueError('manual_only requires start_manual_interface:=true')
    if (manual_only and not transport and stack_type.perform(context) == 'hardware'
            and start_scanners.perform(context) != 'true'):
        raise ValueError('manual_only requires start_scanners:=true on hardware')

    driver_config = cfg.parameters('driver')
    kinematics_config = cfg.parameters('kinematics')
    manual_config = cfg.parameters('manual')
    operator_source = cfg.platform.get('operator', {'source': 'usb'})['source']
    if transport:
        if operator_source != 'remdevice':
            raise ValueError('manual_transport requires the commissioned PAIL operator and physical RP2 selector')
        driver_config.update(traction_position_feedback=False,
            max_traction_velocity=min(0.3, driver_config['max_traction_velocity']))
        kinematics_config.update(traction_position_feedback=False,
            max_traction_velocity=min(0.3, kinematics_config['max_traction_velocity']))
        manual_config['max_velocity_linear'] = min(0.3, manual_config['max_velocity_linear'])
    operator_can_interface = LaunchConfiguration('operator_can_interface').perform(context)
    drive_can_interface = can_interface.perform(context)
    if drive_can_interface == 'auto':
        drive_can_interface = cfg.platform['can']['drives']['interface']
    virtual_operator = (LaunchConfiguration('stack_type').perform(context) == 'virtual'
                        and operator_source == 'remdevice')
    virtual_can_operator = virtual_operator and bool(operator_can_interface)
    separate_hardware_operator = (
        LaunchConfiguration('stack_type').perform(context) == 'hardware'
        and operator_source == 'remdevice' and bool(operator_can_interface)
        and operator_can_interface != drive_can_interface)
    battery_config = cfg.parameters('battery')
    supervisor_config = cfg.parameters('supervisor')
    if stack_type.perform(context) == 'hardware' and not manual_only and operator_source == 'remdevice':
        restart_socket = os.environ.get('MOBOTERRA_RESTART_SOCKET', '')
        if os.environ.get('MOBOTERRA_HOST_RESTART') == 'true':
            manual_config['reserve_restart_gesture'] = True
        elif restart_socket:
            bindings = dict(zip(kinematics_config['module_names'], zip(
                kinematics_config['steering_joint_names'], kinematics_config['traction_joint_names'])))
            manual_config.update(
                stack_restart_socket=restart_socket,
                stack_restart_bindings=ParameterValue(json.dumps(bindings), value_type=str),
                stack_restart_status_timeout=supervisor_config['wheel_status_timeout'],
            )
    # The romb's turn axis requests body yaw at zero forward speed too.
    # Use the same kinematics path in virtual and hardware operation.
    if LaunchConfiguration('start_odometry').perform(context) == 'true':
        supervisor_config['required_health_sources'] = list(dict.fromkeys(
            [*supervisor_config['required_health_sources'], 'kinematics', 'odometry']))
    host_state_path = LaunchConfiguration('host_state_path').perform(context)
    if host_state_path:
        supervisor_config['required_health_sources'] = list(dict.fromkeys(
            [*supervisor_config['required_health_sources'], 'host']))

    socketcan = GroupAction(
        condition=_hardware_component_condition(stack_type, start_socketcan),
        actions=[
            PushRosNamespace(robot_name),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare('mobotic_bringup'),
                            'launch',
                            'sdo_socket_can_bridge.launch.py',
                        ]
                    )
                ),
                launch_arguments={
                    'interface': can_interface,
                    'from_can_bus_topic': 'can_rx',
                    'to_can_bus_topic': 'can_tx',
                    # Preserve all data traffic and opt in to SocketCAN errors.
                    'filters': drive_filters,
                    # Maximum blocking receive wait, not a frame-rate limit.
                    # Filtered streams can be quiet normally; component
                    # watchdogs report actual stale data independently.
                    'receiver_interval_sec': '0.1',
                    'warn_on_receive_timeout': 'false',
                    'use_bus_time': 'true',
                    'tx_max_queue_age_sec': str(min(0.05, driver_config['watchdog_timeout'] / 2)),
                }.items(),
            ),
        ],
    )

    battery_socketcan = GroupAction(
        condition=_hardware_component_condition(
            stack_type, start_battery_socketcan, start_battery
        ),
        actions=[
            PushRosNamespace(robot_name),
            PushRosNamespace('battery_can'),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('ros2_socketcan'),
                        'launch',
                        'socket_can_receiver.launch.py',
                    ])
                ),
                launch_arguments={
                    'interface': battery_can_interface,
                    'from_can_bus_topic': 'can_rx',
                    'enable_can_fd': 'false',
                    'filters': cfg.battery_can_filters(),
                    'interval_sec': '0.1',
                    'warn_on_receive_timeout': 'false',
                    'use_bus_time': 'true',
                }.items(),
            ),
        ],
    )

    hardware_driver = Node(
        condition=_stack_condition(stack_type, 'hardware'),
        package='mobotic_driver',
        executable='mobotic_driver',
        name='mobotic_driver',
        namespace=robot_name,
        parameters=[driver_config],
        output='screen',
        respawn=True,
    )
    virtual_driver = Node(
        condition=_stack_condition(stack_type, 'virtual'),
        package='mobotic_driver',
        executable='mobotic_driver',
        name='mobotic_driver',
        namespace=robot_name,
        # All virtual CAN participants share one process scheduler during the
        # installation smoke check.  Its management messages remain subject
        # to the supervisor lease, but may wait up to that lease period in a
        # busy build container.  Keep the tighter physical watchdog in
        # driver_config unchanged for hardware deployments.
        parameters=[driver_config, {
            'virtual_position_source': True,
            # Eight virtual processes can reply more than 5 ms apart on the
            # Pi. Allow 50 ms for a coherent simulated SDO feedback set.
            'sample_skew_budget': 0.05,
            'watchdog_timeout': driver_config['supervisor_timeout'],
        }],
        output='screen',
        respawn=True,
    )

    virtual_drives = [
        Node(
            condition=_stack_condition(stack_type, 'virtual'),
            package='mobotic_driver',
            executable='virtual_mobotic_drive',
            name=f'virtual_{name}',
            namespace=robot_name,
            parameters=[parameters],
            remappings=[('can_rx', 'can_tx'), ('can_tx', 'can_rx')],
            output='screen',
        )
        for name, parameters in (cfg.virtual_drives()
            if LaunchConfiguration('virtual_drive_transport').perform(context) == 'processes' else [])
    ]

    # One CAN subscriber routes requests to all eight independent controller models.
    # This avoids eight DDS deliveries and participants for every virtual frame.
    models = cfg.virtual_drives()
    virtual_fleet = Node(
        condition=IfCondition(PythonExpression(["'", stack_type, "' == 'virtual' and '",
            LaunchConfiguration('virtual_drive_transport'), "' == 'fleet'"])),
        package='mobotic_driver', executable='virtual_can_fleet', name='virtual_can_fleet',
        namespace=robot_name, output='screen',
        parameters=[{
            'node_ids': [p['can_node_id'] for _, p in models],
            'drive_types': [p['drive_type'] for _, p in models],
            'controller_types': [p['controller_type'] for _, p in models],
            'resolutions': [p['encoder_resolution'] for _, p in models],
            'gear_ratios': [p['gear_ratio'] for _, p in models],
        }], remappings=[('can_rx', 'can_tx'), ('can_tx', 'can_rx')])

    mock_platform_state = Node(
        condition=_stack_condition(stack_type, 'virtual'),
        package='mobotic_bringup',
        executable='mock_platform_state',
        name='mock_platform_state',
        namespace=robot_name,
        output='screen',
    )

    from mobotic_kinematics.launching import kinematics_nodes
    kinematics = kinematics_nodes(Node, robot_name, kinematics_config,
        LaunchConfiguration('kinematics_backend').perform(context))
    odometry = Node(
        condition=IfCondition(start_odometry),
        package='mobotic_odometry', executable='mobotic_odometry', name='mobotic_odometry',
        namespace=robot_name, output='screen',
        parameters=[cfg.parameters('odometry'), {
            'publish_tf': ParameterValue(LaunchConfiguration('publish_odom_tf'), value_type=bool),
        }],
        remappings=[('/tf', 'tf')],
        # An automatic restart would silently reset the local pose to its origin.
        respawn=False,
    )
    supervisor = Node(
        package='mobotic_supervisor',
        executable='mobotic_supervisor',
        name='mobotic_supervisor',
        namespace=robot_name,
        parameters=[supervisor_config],
        output='screen',
        respawn=True,
    )

    manual_drive_control = Node(
        package='mobotic_bringup', executable='manual_drive_control',
        name='manual_drive_control', namespace=robot_name, output='screen',
        # Restart requires a new explicit B2 enable; never retain motion authority.
        respawn=False,
        parameters=[{
            'steering_geometry': manual_config['steering_geometry'],
            **{key: kinematics_config[key] for key in (
                'module_names', 'steering_joint_names', 'traction_joint_names',
                'output_frame_id', 'max_steering_velocity', 'max_traction_velocity')},
            **{key: manual_config[key] for key in ('max_velocity_linear', 'max_velocity_angular')},
            'manual_timeout': manual_config['joystick_timeout'],
            'feedback_timeout': driver_config['motion_feedback_timeout'],
            'scanner_timeout': supervisor_config['safety_timeout'],
            'candidate_timeout': min(0.1, driver_config['watchdog_timeout']),
            'reset_timeout': max(20.0, driver_config['startup_timeout'] + 5.0),
            **({'transport_mode': True, 'traction_position_feedback': False} if transport else {}),
        }],
    )

    joystick = Node(
        condition=IfCondition(PythonExpression(["'", start_manual_interface, "' == 'true' and '", operator_source, "' == 'usb'"])),
        package='joy',
        executable=cfg.platform.get('operator', {}).get('usb_driver', 'game_controller_node'),
        name='joystick',
        namespace=robot_name,
        parameters=[cfg.platform['usb_joystick']],
        output='screen',
    )
    # Physical operator input is isolated from the simulated drive CAN topics.
    # No sender is attached: virtual drive commands and operator NMT stay local.
    operator_socketcan = GroupAction(
        condition=IfCondition(PythonExpression([
            "'", stack_type, "' == 'virtual' and '", start_manual_interface,
            "' == 'true' and '", str(virtual_can_operator).lower(), "' == 'true'",
        ])),
        actions=[
            PushRosNamespace(robot_name),
            PushRosNamespace('operator_can'),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('ros2_socketcan'), 'launch', 'socket_can_receiver.launch.py',
                ])),
                launch_arguments={
                    'interface': operator_can_interface,
                    'from_can_bus_topic': 'can_rx',
                    'enable_can_fd': 'false', 'filters': '0:0,#1FFFFFFF',
                    'interval_sec': '0.1', 'use_bus_time': 'true',
                    'warn_on_receive_timeout': 'false',
                }.items(),
            ),
        ],
    )
    # PDOs have their own reader/history: diagnostic bursts must not evict
    # joystick samples before the operator can assemble a fresh pair.
    # A distinct hardware bus also needs its own NMT/SDO sender; the shared
    # interface retains the existing single sender. Acquisition stamps and
    # CAN-error reception are retained in both cases.
    receiver_node_id = cfg.platform['operator']['mapping']['node_id'] if operator_source == 'remdevice' else None
    operator_filters = ','.join(
        f'{base + receiver_node_id:03X}:C00007FF' for base in (0x180, 0x280)
    ) + ',#1FFFFFFF' if receiver_node_id is not None else ''
    hardware_operator_socketcan = GroupAction(
        condition=_hardware_component_condition(
            stack_type, start_manual_interface, str(operator_source == 'remdevice').lower()),
        actions=[
            PushRosNamespace(robot_name),
            PushRosNamespace('operator_rx'),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('ros2_socketcan'), 'launch', 'socket_can_receiver.launch.py',
                ])),
                launch_arguments={
                    'interface': operator_can_interface or can_interface, 'from_can_bus_topic': 'can_rx',
                    'enable_can_fd': 'false', 'filters': operator_filters,
                    'interval_sec': '0.1', 'use_bus_time': 'true',
                    'warn_on_receive_timeout': 'false',
                }.items(),
            ),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('ros2_socketcan'), 'launch', 'socket_can_sender.launch.py',
                ])),
                condition=_hardware_component_condition(
                    stack_type, start_manual_interface, str(separate_hardware_operator).lower()),
                launch_arguments={
                    'interface': operator_can_interface,
                    'to_can_bus_topic': 'can_tx', 'enable_can_fd': 'false',
                    'enable_frame_loopback': 'false', 'timeout_sec': '0.05',
                }.items(),
            ),
        ],
    )
    hardware_operator_events_socketcan = GroupAction(
        condition=_hardware_component_condition(
            stack_type, start_manual_interface, str(operator_source == 'remdevice').lower()),
        actions=[
            PushRosNamespace(robot_name),
            PushRosNamespace('operator_events'),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('ros2_socketcan'), 'launch', 'socket_can_receiver.launch.py',
                ])),
                launch_arguments={
                    'interface': operator_can_interface or can_interface, 'from_can_bus_topic': 'can_rx',
                    'enable_can_fd': 'false', 'filters': ','.join(
                        f'{base + receiver_node_id:03X}:C00007FF' for base in (0x80, 0x580, 0x700)
                    ) + ',#1FFFFFFF' if receiver_node_id is not None else '',
                    'interval_sec': '0.1', 'use_bus_time': 'true',
                    'warn_on_receive_timeout': 'false',
                }.items(),
            ),
        ],
    )
    manual_control = Node(
        condition=IfCondition(start_manual_interface),
        package='mobotic_manual_control',
        executable='remdevice_control' if operator_source == 'remdevice' else 'manual_control',
        name='operator',
        namespace=robot_name,
        parameters=[manual_config],
        remappings=[('can_rx', 'operator_can/can_rx'), ('can_tx', 'operator_can/can_tx'),
                    ('can_events', 'operator_can/can_events')]
                   if virtual_operator else ([('can_rx', 'operator_rx/can_rx'),
                                              ('can_events', 'operator_events/can_rx')]
                       + ([('can_tx', 'operator_rx/can_tx')] if separate_hardware_operator else []))
                   if operator_source == 'remdevice' else [],
        output='screen',
        respawn=True,
    )

    battery_monitor = Node(
        condition=_hardware_component_condition(stack_type, start_battery),
        package='mobotic_vanguard_battery',
        executable='vanguard_battery_monitor',
        name='vanguard_battery_monitor',
        namespace=robot_name,
        parameters=[battery_config],
        remappings=[('can_rx', 'battery_can/can_rx')],
        output='screen',
        respawn=True,
    )

    scanners = [
        Node(
            condition=_hardware_component_condition(stack_type, start_scanners),
            package='sick_safetyscanners2', executable='sick_safetyscanners2_node',
            name=f'{location}_scanner', namespace=robot_name, output='screen', respawn=True,
            parameters=[{**cfg.scanner_parameters(location), **({
                'measurement_data': False, 'intrusion_data': False,
                'general_system_state': True, 'derived_settings': True,
                'application_io_data': True,
            } if pi_control_only else {})}],
            remappings=[('scan', f'scanner/{location}/scan'),
                        ('raw_data', f'scanner/{location}/raw_data'),
                        ('output_paths', f'scanner/{location}/output_paths'),
                        ('field_data', f'scanner/{location}/field_data'),
                        ('extended_scan', f'scanner/{location}/extended_laser_scan'),
                        ('/diagnostics', 'diagnostics')],
        )
        for location, ip_argument in (('front_left', 'front_scanner_ip'), ('rear_right', 'rear_scanner_ip'))
    ]
    diagnostics = Node(
        package='mobotic_bringup', executable='platform_diagnostics',
        name='platform_diagnostics', namespace=robot_name, output='screen', respawn=True,
        parameters=[cfg.diagnostic_parameters(), {
            'host_state_path': host_state_path,
            'monitor_manual': ParameterValue(start_manual_interface, value_type=bool),
            'monitor_odometry': ParameterValue(start_odometry, value_type=bool),
            'monitor_scanners': ParameterValue(PythonExpression([
                "'", stack_type, "' == 'hardware' and '", start_scanners, "' == 'true' and '",
                'false' if pi_control_only else 'true', "' == 'true'"
            ]), value_type=bool),
        }],
    )

    description = Node(
        condition=IfCondition(LaunchConfiguration('start_description')),
        package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
        namespace=robot_name, output='screen',
        parameters=[{'robot_description': ParameterValue(render_description(cfg) if LaunchConfiguration('start_description').perform(context) == 'true' else '', value_type=str)}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
    rviz_config = LaunchConfiguration('rviz_config').perform(context)
    rviz = Node(
        condition=IfCondition(LaunchConfiguration('start_rviz')),
        package='rviz2', executable='rviz2', name='rviz2',
        namespace=robot_name, output='screen', respawn=False,
        arguments=['-d', rviz_config] if rviz_config else [],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
    scanner_projection = Node(
        condition=_hardware_component_condition(stack_type, start_scanners,
                                               'false' if pi_control_only else 'true'),
        package='mobotic_scanner_projection', executable='scanner_evaluation_projection',
        name='scanner_evaluation_projection', namespace=robot_name,
        output='screen', respawn=True, respawn_delay=1.0)
    scanner_adapter = Node(package='mobotic_safety', executable='scanner_safety_adapter',
        name='scanner_safety_adapter', namespace=robot_name, output='screen',
        condition=_hardware_component_condition(stack_type, start_scanners),
        parameters=[{'status_timeout': supervisor_config['safety_timeout'],
                     'scanner_input_suffix': 'raw_data' if pi_control_only else 'evaluation_data'}],
        respawn=True, respawn_delay=1.0)

    return resolved + [
        socketcan,
        battery_socketcan,
        hardware_driver,
        virtual_driver,
        *virtual_drives,
        virtual_fleet,
        *([] if transport else [mock_platform_state]),
        *kinematics,
        odometry,
        joystick,
        operator_socketcan,
        hardware_operator_socketcan,
        hardware_operator_events_socketcan,
        manual_control,
        battery_monitor,
        *scanners,
        *([] if transport else [diagnostics]),
        manual_drive_control if manual_only else supervisor,
        description,
        rviz,
        scanner_projection,
        scanner_adapter,
    ]


def generate_launch_description():
    arguments = common_arguments() + [
        DeclareLaunchArgument('pi_control_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('virtual_drive_transport', default_value='processes', choices=['processes', 'fleet'],
                              description='Virtual CAN topology; fleet keeps all models in one process'),
        DeclareLaunchArgument('control_mode', default_value='supervised',
                              choices=['supervised', 'manual_only', 'manual_transport'],
                              description='Explicit manual-only test authority; independent hardware safety required'),
        DeclareLaunchArgument('kinematics_backend', default_value='romb', choices=['romb'],
                              description='Original customer ROMB kinematics'),
        DeclareLaunchArgument('host_state_path', default_value='',
                              description='Required host health state file for managed deployment'),
        DeclareLaunchArgument('start_rviz', default_value='false', choices=['true', 'false'],
                              description='Optional RViz viewer; closing it does not stop the robot stack'),
        DeclareLaunchArgument('rviz_config', default_value='',
                              description='RViz configuration file; empty uses RViz defaults'),
        DeclareLaunchArgument('start_description', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_odometry', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('publish_odom_tf', default_value='auto', choices=['auto', 'true', 'false'],
                              description='Disable if an external state estimator owns odom -> base_link'),
        DeclareLaunchArgument('odometry_parameters_file', default_value=''),
        DeclareLaunchArgument('start_scanners', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('front_scanner_ip', default_value='auto'),
        DeclareLaunchArgument('rear_scanner_ip', default_value='auto'),
        DeclareLaunchArgument('scanner_host_ip', default_value='auto',
                              description='Host NIC address reachable by both scanners; verify on this machine'),
        DeclareLaunchArgument('scanner_parameters_file', default_value=''),
        DeclareLaunchArgument(
            'stack_type',
            default_value='hardware',
            choices=['hardware', 'virtual'],
            description='Select physical hardware or the local virtual CAN drives',
        ),
        DeclareLaunchArgument(
            'can_interface',
            default_value='auto',
            description='Drive SocketCAN interface used in hardware mode',
        ),
        DeclareLaunchArgument(
            'battery_can_interface',
            default_value='auto',
            description='Receive-only battery SocketCAN receiver; may share the drive interface',
        ),
        DeclareLaunchArgument(
            'start_socketcan',
            default_value='true',
            choices=['true', 'false'],
            description='Start the drive ros2_socketcan bridge in hardware mode',
        ),
        DeclareLaunchArgument(
            'start_battery_socketcan',
            default_value='true',
            choices=['true', 'false'],
            description='Start the battery CAN receiver when hardware battery monitoring is enabled',
        ),
        DeclareLaunchArgument(
            'operator_can_interface',
            default_value='',
            description='PAIL CAN interface; hardware defaults to drive CAN when empty. A separate hardware interface gets dedicated receiver and sender topics. Virtual mode is always receive-only.',
        ),
        DeclareLaunchArgument(
            'start_manual_interface',
            default_value='true',
            choices=['true', 'false'],
            description='Start game_controller_node and mobotic_manual_control',
        ),
        DeclareLaunchArgument(
            'start_battery',
            default_value='true',
            choices=['true', 'false'],
            description='Start the Vanguard monitor in hardware mode',
        ),
        DeclareLaunchArgument(
            'driver_parameters_file',
            default_value='',
            description='Optional driver policy overlay; hardware comes from platform_config',
        ),
        DeclareLaunchArgument(
            'kinematics_parameters_file',
            default_value='',
            description='Optional kinematics policy overlay',
        ),
        DeclareLaunchArgument(
            'manual_parameters_file',
            default_value='',
            description='Optional manual-control policy overlay',
        ),
        DeclareLaunchArgument(
            'battery_parameters_file',
            default_value='',
            description='Optional battery policy overlay; participants come from platform_config',
        ),
        DeclareLaunchArgument(
            'supervisor_parameters_file',
            default_value='',
            description='Optional supervisor policy overlay',
        ),
        DeclareLaunchArgument('diagnostics_parameters_file', default_value=''),
    ]

    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_setup)])
