#!/usr/bin/env python3
"""catch_real_launch.py —— **真机**双机空中交接任务启动（无 Gazebo、无 PX4 SITL）。

支持两种真机模式：
  · 论文双链路物理隔离模式（`paper_mode:=true`，对应 docs/PAPER_SPEC.md §2.2–3.5）：
    - 5 GHz Wi-Fi 仅用于单机私有动捕自定位，B 机不拉起跨机 `relnav_node`；
    - A/B 机间仅通过 USB-TTL 44 B `telemetry_bridge` 全双工数传交互；
    - 自动激活 `ellipsoid_cbf`、`blind_ballistic_intercept`、`room_fence_cbf`、`a_dive=1.6`、`release_gate_mode=certificate`，并透传 `aero_calib_file`。
  · 兼容模式（`paper_mode:=false`，默认）：保留旧版 `relnav_node` 拓扑与既有门禁测试兼容。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import hashlib
import json
import os
import re
import socket
import subprocess
from payload_catch.fleet_runtime import load_fleet
import yaml
from payload_catch.payload_servo import ServoConfig, servo_signature
from payload_catch.telemetry_codec import required_release_lead


def _f(a):
    return ParameterValue(LaunchConfiguration(a), value_type=float)


def _i(a):
    return ParameterValue(LaunchConfiguration(a), value_type=int)


def _b(a):
    return ParameterValue(LaunchConfiguration(a), value_type=bool)


def generate_launch_description(default_role='both'):
    a_hover = LaunchConfiguration('a_hover')
    b_standby = LaunchConfiguration('b_standby')
    b_offset = LaunchConfiguration('b_offset')

    args = {
        'deployment_role': default_role,
        'fleet_config': '',
        'release_id': '',
        'servo_external': 'false',
        'servo_config': str(Path(get_package_share_directory('payload_catch')) / 'config/payload_servo.yaml'),
        'preflight_report': '',
        'preflight_require_gps': 'true',
        'a_require_battery': 'true',
        'b_require_battery': 'false',
        'a_hover': '[0.0,0.0,-4.5]',
        'b_standby': '[0.0,0.0,-3.5]',
        'b_offset': '[0.0,0.0,0.0]',
        # 相对定位驱动
        'source': 'rtk',               # rtk | px4（均要求真实观测和标定）
        'a_rtk_topic': '/rtk/a', 'b_rtk_topic': '/rtk/b',
        'rtk_type': 'navsatfix', 'use_geodetic': 'true',
        'origin_lat': '0.0', 'origin_lon': '0.0', 'origin_alt': '0.0',
        'a_lever': '[0.0,0.0,0.0]', 'b_lever': '[0.0,0.0,0.0]',
        'a_lpos_topic': '/fmu/out/vehicle_local_position',
        'b_lpos_topic': '/px4_1/fmu/out/vehicle_local_position',
        'b_att_topic': '/px4_1/fmu/out/vehicle_attitude',
        # 末端/捕获（托盘默认）
        'funnel_mouth_radius': '0.15', 'funnel_eff_radius': '0.12',
        'funnel_mount_height': '0.21', 'funnel_depth': '0.05',
        'funnel_restitution': '0.15', 'v_retain': '6.60',
        'px4_z_bias': '0.24', 'catch_z_tol': '0.10',
        'a_dive': '3.0', 'auto_min_dive': 'true', 'a_brake': '6.0',
        # 相对不确定度模型（真机用 relative + 公共抵消 ρ）
        'sigma_model': 'relative', 'sigma_rho': '0.8', 'sigma_a': '0.15', 'sigma_sensor': '0.03',
        'lever_a': '0.2', 'lever_b': '0.21', 'sigma_att_a': '0.05', 'sigma_att_b': '0.05',
        'gate_use_relative': 'true',
        # 真机接触检测
        'contact_detect': 'true', 'contact_accel_thresh': '15.0',
        'contact_topic': '/payload/contact', 'contact_timeout_s': '0.30',
        # 安全
        'safety_geofence_xy': '50.0', 'safety_geofence_alt': '30.0',
        'safety_alt_min': '-1.0', 'safety_auto_kill': 'false',
        # 协同
        'coord_mode': 'handshake',
        'land_after_catch_s': '6.0',
        # ── 论文双链路物理隔离模式（docs/PAPER_SPEC.md §2.2–3.5，默认 false 保持旧配置兼容）──
        'paper_mode': 'false',
        'telemetry_bridge_enable': 'auto',
        'telemetry_transport': 'serial',        # serial | udp
        'telemetry_serial_port': '/dev/ttyUSB0',
        'telemetry_serial_baud': '115200',
        'telemetry_local_host': '127.0.0.1',
        'telemetry_local_port': '14601',
        'telemetry_peer_host': '127.0.0.1',
        'telemetry_peer_port': '14602',
        'telemetry_k_burst': '5',
        'telemetry_burst_dt_s': '0.03',
        'telemetry_inject_delay_s': '0.0',
        'telemetry_inject_jitter_s': '0.0',
        'telemetry_inject_drop_prob': '0.0',
        'aero_calib_file': '',
        'release_gate_mode': 'heuristic',       # paper_mode 下自动切换为 certificate
        'm0_kg': '2.0',
        'payload_mass_init': '0.20',
        'online_mass_id': 'true',
        'hover_throttle_empty': '0.45',
        'adaptive_gap_enable': 'false',
        'b_base_alt': '1.80',
        'aero_debias_enable': 'true',
        'use_abs_sigma': 'false',
        'sigma_tau_servo': '0.0504',
        'servo_delay_mean_s': '0.8106',
        'comm_delay_max_s': '0.20',
        'pre_release_level_window_s': '0.20',
        'weight_loss_ff_enable': 'true',
        'weight_loss_ff_s': '0.35',
        'escape_pitch_forward': 'true',
        'escape_speed_xy': '1.4',
        'escape_climb_vz': '0.8',
        'escape_duration_s': '1.5',
        'keepout_mode': 'repulse',              # paper_mode 下自动切换为 ellipsoid_cbf
        'ellipsoid_a': '0.70',
        'ellipsoid_c': '1.10',
        'ellipsoid_a_xy_max': '1.5',
        'ellipsoid_a_z_max': '0.5',
        'room_fence_cbf': 'false',
        'room_x_bounds': '[-4.5, 4.5]',
        'room_y_bounds': '[-3.0, 3.0]',
        'room_z_bounds': '[-4.0, -0.5]',
        'blind_ballistic_intercept': 'false',
        'payload_drag_quad': '0.018',
        'm_hat_prior': '0.20',
        'admittance_soft_catch': 'true',
        'release_fuse_margin_s': '0.25',
        'net_lever_arm_ned': '[0.0, 0.0, -0.27]',
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]

    return LaunchDescription([*decls, OpaqueFunction(function=_nodes)])


def _nodes(context):
    a_hover=LaunchConfiguration('a_hover')
    b_standby=LaunchConfiguration('b_standby')
    b_offset=LaunchConfiguration('b_offset')
    role=LaunchConfiguration('deployment_role').perform(context)
    if role not in ('a','b','both'):raise ValueError('deployment_role must be a, b or both')
    fingerprint=''
    if role!='both':
        fleet_path=LaunchConfiguration('fleet_config').perform(context)
        fleet,servo_path,digest=load_fleet(fleet_path)
        release_id=LaunchConfiguration('release_id').perform(context)
        if not re.fullmatch(r'[0-9a-f]{64}',release_id):raise ValueError('verified release_id required')
        if os.environ.get('ROS_DOMAIN_ID')!=str(fleet['domain_id']) or os.environ.get('ROS_LOCALHOST_ONLY')!='0':
            raise ValueError('load generated fleet network.env first')
        if os.environ.get('RMW_IMPLEMENTATION')!='rmw_fastrtps_cpp':raise ValueError('fleet requires Fast DDS')
        if os.environ.get('FLEET_CONFIG_DIGEST')!=digest or os.environ.get('FLEET_ROLE')!=role:
            raise ValueError('regenerate network.env for this configuration and role')
        host=fleet['hosts'][role]
        if socket.gethostname()!=host['hostname']:raise ValueError('wrong host for requested role')
        addresses=json.loads(subprocess.check_output(['ip','-j','-4','address'],text=True))
        if not any(a.get('local')==host['ip'] for link in addresses for a in link.get('addr_info',[])):
            raise ValueError('configured flight network IP missing')
        allowed=set(context.launch_configurations)-{'deployment_role','fleet_config','release_id','preflight_report','servo_config','servo_external'}
        for key,value in fleet['launch'].items():
            if key not in allowed:raise ValueError('unsupported fleet launch setting: '+key)
            context.launch_configurations[key]=(json.dumps(value) if isinstance(value,list) else str(value).lower() if type(value) is bool else str(value))
        context.launch_configurations['servo_config']=str(servo_path)
        fingerprint=hashlib.sha256((release_id+digest).encode()).hexdigest()
    config_path=LaunchConfiguration('servo_config').perform(context)
    values=yaml.safe_load(Path(config_path).read_text())['payload_servo']['ros__parameters']
    cfg=ServoConfig(**{k:v for k,v in values.items() if k in ServoConfig.__dataclass_fields__})
    cfg.validate()
    if values.get('backend','jetson')!='jetson':
        raise ValueError('real launch requires jetson backend; mock uses isolated test topics')
    if cfg.enabled and not cfg.calibrated:
        raise ValueError('servo enabled without measured latch calibration')
    if cfg.enabled and LaunchConfiguration('coord_mode').perform(context)!='handshake':
        raise ValueError('PWM flight release requires the dual-aircraft handshake')
    # Plans always describe actual detachment; readiness still blocks disabled hardware.
    delay=cfg.release_delay_s
    paper_mode = LaunchConfiguration('paper_mode').perform(context).lower() == 'true'
    bridge_arg = LaunchConfiguration('telemetry_bridge_enable').perform(context).lower()
    bridge_en = paper_mode if bridge_arg == 'auto' else (bridge_arg == 'true')
    release_lead = delay + .2
    if paper_mode:
        # 论文双链路物理隔离预设（仅在保持旧默认值时升级，显式传参优先）
        paper_defaults = {
            'a_dive': ('3.0', '1.6'),
            'keepout_mode': ('repulse', 'ellipsoid_cbf'),
            'blind_ballistic_intercept': ('false', 'true'),
            'room_fence_cbf': ('false', 'true'),
            'adaptive_gap_enable': ('false', 'true'),
            'release_gate_mode': ('heuristic', 'certificate'),
        }
        for key, (old_default, new_default) in paper_defaults.items():
            if context.launch_configurations.get(key) == old_default:
                context.launch_configurations[key] = new_default
        # C2 闭式释放提前量：覆盖 d_max + max(τ_servo, T_burst) + 0.24s（含 3σ 抖动与取消窗余量）
        d_max = float(LaunchConfiguration('comm_delay_max_s').perform(context))
        k_burst = int(LaunchConfiguration('telemetry_k_burst').perform(context))
        burst_dt = float(LaunchConfiguration('telemetry_burst_dt_s').perform(context))
        t_burst = max(0, k_burst - 1) * burst_dt
        release_lead = max(
            release_lead,
            required_release_lead(d_max=d_max, tau_servo_mean=delay, t_burst=t_burst, t_margin=0.24),
        )

    relnav = Node(package='payload_catch', executable='relnav_node', name='relnav_node',
                  output='screen',
                  parameters=[{
                      'source': LaunchConfiguration('source'),
                      'out_topic': '/drone_a/state',
                      'a_rtk_topic': LaunchConfiguration('a_rtk_topic'),
                      'b_rtk_topic': LaunchConfiguration('b_rtk_topic'),
                      'rtk_type': LaunchConfiguration('rtk_type'),
                      'use_geodetic': _b('use_geodetic'),
                      'origin_lat': _f('origin_lat'), 'origin_lon': _f('origin_lon'),
                      'origin_alt': _f('origin_alt'),
                      'a_lever': LaunchConfiguration('a_lever'),
                      'b_lever': LaunchConfiguration('b_lever'),
                      'a_lpos_topic': LaunchConfiguration('a_lpos_topic'),
                      'b_lpos_topic': LaunchConfiguration('b_lpos_topic'),
                      'b_att_topic': LaunchConfiguration('b_att_topic'),
                      'b_world_offset': b_offset,
                  }])

    isolated_paper = paper_mode and role in ('a', 'b')
    a_req_batt = _b('a_require_battery') if paper_mode else True
    b_req_batt = _b('b_require_battery') if paper_mode else True

    a = Node(package='payload_catch', executable='a_node', name='a_node', output='screen',
             parameters=[{'release_confirmation_mode':cfg.confirmation_mode,
                           'expected_servo_signature':servo_signature(cfg),
                           'expected_release_id':LaunchConfiguration('release_id'),
                           'require_fleet_link':(role!='both' and not isolated_paper),
                           'drone_id': 0, 'hover_world': a_hover,
                           'preflight_report': LaunchConfiguration('preflight_report'),
                           'preflight_require_gps': _b('preflight_require_gps'),
                           'preflight_require_rc': True,
                           'preflight_require_battery': a_req_batt,
                           'preflight_local_only': isolated_paper,
                          'release_lead': release_lead,
                          'publish_state': bridge_en,   # 双链路数传隔离下 A 发布本机状态给本机 telemetry_bridge
                          'gate_use_relative': _b('gate_use_relative'),
                          'release_gate_mode': LaunchConfiguration('release_gate_mode'),
                          'coord_mode': LaunchConfiguration('coord_mode'),
                          'm0_kg': _f('m0_kg'),
                          'payload_mass_init': _f('payload_mass_init'),
                          'online_mass_id': _b('online_mass_id'),
                          'hover_throttle_empty': _f('hover_throttle_empty'),
                          'adaptive_gap_enable': _b('adaptive_gap_enable'),
                          'b_base_alt': _f('b_base_alt'),
                          'aero_debias_enable': _b('aero_debias_enable'),
                          'aero_calib_file': LaunchConfiguration('aero_calib_file'),
                          'use_abs_sigma': _b('use_abs_sigma'),
                          'sigma_tau_servo': _f('sigma_tau_servo'),
                          'servo_delay_mean_s': _f('servo_delay_mean_s'),
                          'comm_delay_max_s': _f('comm_delay_max_s'),
                          'pre_release_level_window_s': _f('pre_release_level_window_s'),
                          'weight_loss_ff_enable': _b('weight_loss_ff_enable'),
                          'weight_loss_ff_s': _f('weight_loss_ff_s'),
                          'escape_pitch_forward': _b('escape_pitch_forward'),
                          'escape_speed_xy': _f('escape_speed_xy'),
                          'escape_climb_vz': _f('escape_climb_vz'),
                          'escape_duration_s': _f('escape_duration_s'),
                          'safety_kill_topic': '/safety/kill_a',
                          'safety_geofence_xy': _f('safety_geofence_xy'),
                          'safety_geofence_alt': _f('safety_geofence_alt'),
                          'safety_alt_min': _f('safety_alt_min'),
                          'auto_land': True}])

    b = Node(package='payload_catch', executable='b_node', name='b_node', output='screen',
             parameters=[{
                  'release_confirmation_mode':cfg.confirmation_mode,
                  'expected_servo_signature':servo_signature(cfg) if role!='both' else '',
                  'expected_release_id':LaunchConfiguration('release_id') if role!='both' else '',
                  'require_fleet_link':(role!='both' and not isolated_paper), 'drone_id': 1, 'mode': 'stack',
                  'preflight_report': LaunchConfiguration('preflight_report'),
                  'preflight_require_gps': _b('preflight_require_gps'),
                  'preflight_require_rc': True,
                  'preflight_require_battery': b_req_batt,
                  'preflight_local_only': isolated_paper,
                  'peer_loss_hold_s': .5, 'peer_loss_land_s': 3.,
                  'require_hardware_status': True, 'release_lead': release_lead,
                  'require_payload_before_release': True, 'require_physical_capture': True,
                 'standby_world': b_standby, 'world_offset': b_offset,
                 'a_state_topic': '/drone_a/state',
                 'rel_pos_sigma': 0.0, 'rel_latency': 0.0, 'rel_jitter': 0.0,
                 'rel_dropout': 0.0, 'rel_bias': 0.0,
                 'payload_meas_sigma': 0.0, 'payload_meas_latency': 0.0,
                 'funnel_mouth_radius': _f('funnel_mouth_radius'),
                 'funnel_eff_radius': _f('funnel_eff_radius'),
                 'funnel_mount_height': _f('funnel_mount_height'),
                 'funnel_depth': _f('funnel_depth'),
                 'funnel_restitution': _f('funnel_restitution'),
                 'v_retain': _f('v_retain'),
                 'px4_z_bias': _f('px4_z_bias'), 'catch_z_tol': _f('catch_z_tol'),
                 'a_dive': _f('a_dive'), 'auto_min_dive': _b('auto_min_dive'),
                 'a_brake': _f('a_brake'),
                 'sigma_model': LaunchConfiguration('sigma_model'),
                 'sigma_a': _f('sigma_a'), 'sigma_rho': _f('sigma_rho'),
                 'sigma_sensor': _f('sigma_sensor'),
                 'lever_a': _f('lever_a'), 'lever_b': _f('lever_b'),
                 'sigma_att_a': _f('sigma_att_a'), 'sigma_att_b': _f('sigma_att_b'),
                 'keepout_mode': LaunchConfiguration('keepout_mode'),
                 'ellipsoid_a': _f('ellipsoid_a'),
                 'ellipsoid_c': _f('ellipsoid_c'),
                 'ellipsoid_a_xy_max': _f('ellipsoid_a_xy_max'),
                 'ellipsoid_a_z_max': _f('ellipsoid_a_z_max'),
                 'room_fence_cbf': _b('room_fence_cbf'),
                 'room_x_bounds': LaunchConfiguration('room_x_bounds'),
                 'room_y_bounds': LaunchConfiguration('room_y_bounds'),
                 'room_z_bounds': LaunchConfiguration('room_z_bounds'),
                 'blind_ballistic_intercept': _b('blind_ballistic_intercept'),
                 'payload_drag_quad': _f('payload_drag_quad'),
                 'm0_kg': _f('m0_kg'),
                 'm_hat_prior': _f('m_hat_prior'),
                 'admittance_soft_catch': _b('admittance_soft_catch'),
                 'release_fuse_margin_s': _f('release_fuse_margin_s'),
                 'net_lever_arm_ned': LaunchConfiguration('net_lever_arm_ned'),
                 'aero_calib_file': LaunchConfiguration('aero_calib_file'),
                 'contact_detect': _b('contact_detect'),
                 'contact_accel_thresh': _f('contact_accel_thresh'),
                 'contact_topic': LaunchConfiguration('contact_topic'),
                 'contact_timeout_s': _f('contact_timeout_s'),
                 'coord_mode': LaunchConfiguration('coord_mode'),
                 'safety_kill_topic': '/safety/kill_b',
                 'safety_geofence_xy': _f('safety_geofence_xy'),
                 'safety_geofence_alt': _f('safety_geofence_alt'),
                 'safety_alt_min': _f('safety_alt_min'),
                 'auto_land': True, 'land_after_catch_s': _f('land_after_catch_s'),
             }])

    def _make_bridge(bridge_role: str):
        return Node(
            package='payload_catch', executable='telemetry_bridge',
            name=f'telemetry_bridge_{bridge_role}', output='screen',
            parameters=[{
                'role': bridge_role,
                'transport': LaunchConfiguration('telemetry_transport'),
                'serial_port': LaunchConfiguration('telemetry_serial_port'),
                'serial_baud': _i('telemetry_serial_baud'),
                'local_host': LaunchConfiguration('telemetry_local_host'),
                'local_port': _i('telemetry_local_port'),
                'peer_host': LaunchConfiguration('telemetry_peer_host'),
                'peer_port': _i('telemetry_peer_port'),
                'k_burst': _i('telemetry_k_burst'),
                'burst_dt_s': _f('telemetry_burst_dt_s'),
                'inject_delay_s': _f('telemetry_inject_delay_s'),
                'inject_jitter_s': _f('telemetry_inject_jitter_s'),
                'inject_drop_prob': _f('telemetry_inject_drop_prob'),
            }],
        )

    def _make_safety(monitored, require_batt):
        return Node(package='payload_catch', executable='safety_supervisor', output='screen',
                    parameters=[{'require_rc': True,
                                 'monitored_drones': monitored,
                                 'require_battery': require_batt}])

    safety=_make_safety([0, 1], True)
    release=Node(package='payload_catch',executable='release_guard',output='screen',parameters=[{
        'release_delay_s': delay,
        'authority':ParameterValue(PythonExpression(["0 if '",LaunchConfiguration('coord_mode'),"' == 'handshake' else 1"]),value_type=int)}])
    servo=Node(package='payload_catch',executable='payload_servo',name='payload_servo',
        output='screen',parameters=[config_path,{'owner':0,'release_id':LaunchConfiguration('release_id')}])
    if role=='both':
        if bridge_en:
            return [safety, release, servo, _make_bridge('a'), _make_bridge('b'), a, b]
        return [safety, release, servo, relnav, a, b]
    monitor=Node(package='payload_catch',executable='fleet_link',name='fleet_link_'+role,
        output='screen',parameters=[{'role':role,'fingerprint':fingerprint}])
    external=LaunchConfiguration('servo_external').perform(context)=='true'
    if role=='a':
        if isolated_paper:
            # 论文双链路物理隔离：A 机本机独立监督 d0（保留 40% 电池硬门禁），机间仅走 44 B 数传桥
            nodes = [_make_safety([0], a_req_batt), release, a] + ([] if external else [servo])
            if bridge_en:
                nodes.append(_make_bridge('a'))
            return nodes
        nodes = [monitor, safety, release, a] + ([] if external else [servo])
        if bridge_en:
            nodes.append(_make_bridge('a'))
        return nodes
    if isolated_paper:
        # 论文双链路物理隔离：B 机本机独立监督 d1（默认免电池硬件检查），严禁拉起跨机 relnav_node
        nodes = [_make_safety([1], b_req_batt), b]
        if bridge_en:
            nodes.append(_make_bridge('b'))
        return nodes
    if bridge_en:
        # 双链路物理隔离：B 机严禁拉起跨机 relnav_node，A 状态仅经 44 B 数传桥进入
        return [monitor, _make_bridge('b'), b]
    return [monitor, relnav, b]
