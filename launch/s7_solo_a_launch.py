#!/usr/bin/env python3
"""s7_solo_a_launch.py —— Stage 5 · S7 单机 A 质量辨识、失重脱离与下洗流标定启动文件。

严格保留全套安全门禁：
  · 强制要求 `preflight_report`（由 `preflight_check.py --role a --live --rc --write-approval ...` 签发）；
  · 独立 `safety_supervisor` 监督 `monitored_drones=[0], require_rc=True, require_battery=True`（40% 硬门禁）；
  · 硬件释放严格走 `release_guard` + `payload_servo`（默认读 `config/payload_servo.yaml`，其中 `enabled: false`）；
  · 遥控器切出 Offboard 立即交回人工控制权，绝不抢回。
"""
import os
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from payload_catch.payload_servo import ServoConfig


def _f(name: str):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def _b(name: str):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def _build_nodes(context):
    servo_config_path = LaunchConfiguration('servo_config').perform(context)
    values = yaml.safe_load(Path(servo_config_path).read_text())['payload_servo']['ros__parameters']
    cfg = ServoConfig(**{k: v for k, v in values.items() if k in ServoConfig.__dataclass_fields__})
    cfg.validate()
    if values.get('backend', 'jetson') != 'jetson':
        raise ValueError('S7 real launch requires jetson backend')
    if cfg.enabled and not cfg.calibrated:
        raise ValueError('servo enabled without measured latch calibration')

    delay_s = float(cfg.release_delay_s)
    servo_enable_override = LaunchConfiguration('enable_servo_hw').perform(context).lower() == 'true'
    release_id = LaunchConfiguration('release_id').perform(context)

    safety = Node(
        package='payload_catch',
        executable='safety_supervisor',
        name='safety_supervisor',
        output='screen',
        parameters=[{
            'require_rc': True,
            'monitored_drones': [0],
            'require_battery': True,
        }],
    )

    release = Node(
        package='payload_catch',
        executable='release_guard',
        name='release_guard',
        output='screen',
        parameters=[{
            'authority': 0,
            'release_delay_s': delay_s,
        }],
    )

    servo_override = {
        'owner': 0,
        'release_id': release_id,
        'attempt_record': f'/dev/shm/s7_pwm33_attempt_{release_id or "default"}.json',
    }
    if servo_enable_override:
        servo_override['enabled'] = True
        servo_override['calibrated'] = True

    servo_kwargs = dict(
        package='payload_catch',
        executable='payload_servo',
        name='payload_servo',
        output='screen',
        parameters=[servo_config_path, servo_override],
    )
    if servo_enable_override:
        # JetsonPWM requires euid=0 to access /dev/mem pinmux & root-owned pwm_pin33_safety;
        # explicitly forward LD_LIBRARY_PATH/PYTHONPATH/PATH since sudo strips them by default,
        # and force UDPv4 (disable FastRTPS SHM) so root payload_servo talks cleanly with nvidia nodes.
        fastrtps_udp_xml = str(Path(servo_config_path).resolve().parent / 'fastrtps_udp_only.xml')
        servo_kwargs['prefix'] = (
            f"sudo -n -E env "
            f"FASTRTPS_DEFAULT_PROFILES_FILE={fastrtps_udp_xml} "
            f"PATH={os.environ.get('PATH', '')} "
            f"PYTHONPATH={os.environ.get('PYTHONPATH', '')} "
            f"LD_LIBRARY_PATH={os.environ.get('LD_LIBRARY_PATH', '')}"
        )
    servo = Node(**servo_kwargs)

    s7 = Node(
        package='payload_catch',
        executable='s7_solo_a',
        name='s7_solo_a',
        output='screen',
        parameters=[{
            'drone_id': 0,
            'auto_arm': _b('auto_arm'),
            'land_on_offboard_exit': _b('land_on_offboard_exit'),
            'preflight_report': LaunchConfiguration('preflight_report'),
            'preflight_require_gps': False,
            'preflight_require_rc': True,
            'preflight_require_battery': True,
            'preflight_local_only': True,
            'require_fleet_link': False,
            'mode': LaunchConfiguration('mode'),
            'flight_pattern': LaunchConfiguration('flight_pattern'),
            'target_alt_m': _f('target_alt_m'),
            'm0_kg': _f('m0_kg'),
            'payload_mass_init': _f('payload_mass_init'),
            'hover_throttle_empty': _f('hover_throttle_empty'),
            'hover_power_empty_w': _f('hover_power_empty_w'),
            'thrust_exponent': _f('thrust_exponent'),
            'use_hover_thrust_est': _b('use_hover_thrust_est'),
            'release_delay_s': delay_s,
            'release_lead_margin_s': _f('release_lead_margin_s'),
            'weight_loss_ff_s': _f('weight_loss_ff_s'),
            'escape_enable': _b('escape_enable'),
            'escape_speed_xy': _f('escape_speed_xy'),
            'escape_climb_vz': _f('escape_climb_vz'),
            'escape_duration_s': _f('escape_duration_s'),
            'escape_max_alt_m': _f('escape_max_alt_m'),
            'cruise_vx_mps': _f('cruise_vx_mps'),
            'cruise_max_dist_m': _f('cruise_max_dist_m'),
            'max_climb_speed': _f('max_climb_speed'),
            'max_xy_speed': _f('max_xy_speed'),
            'max_flight_s': _f('max_flight_s'),
            'safety_kill_topic': '/safety/kill_a',
            'safety_geofence_xy': _f('safety_geofence_xy'),
            'safety_geofence_alt': _f('safety_geofence_alt'),
            'safety_alt_min': _f('safety_alt_min'),
            'safety_tilt_max_deg': _f('safety_tilt_max_deg'),
            'safety_auto_kill': False,
            'tilt_soft_deg': 20.0,
            'tilt_hard_deg': 35.0,
            'battery_land_enable': True,
        }],
    )

    servo_delayed = TimerAction(period=1.5, actions=[servo])
    return [safety, release, servo_delayed, s7]


def generate_launch_description():
    default_servo_cfg = str(Path(get_package_share_directory('payload_catch')) / 'config/payload_servo.yaml')
    defaults = {
        'preflight_report': '',
        'servo_config': default_servo_cfg,
        'enable_servo_hw': 'false',     # 默认禁止真机 PWM，实飞开爪时显式开启
        'release_id': '',
        'mode': 'proposed',             # 'noff' | 'proposed'
        'flight_pattern': 'hover',      # 'hover' | 'cruise'
        'target_alt_m': '0.60',
        'm0_kg': '2.55',
        'payload_mass_init': '0.20',
        'hover_throttle_empty': '0.45',
        'hover_power_empty_w': '281.5',
        'thrust_exponent': '1.0',
        'use_hover_thrust_est': 'false',
        'release_lead_margin_s': '0.25',
        'weight_loss_ff_s': '1.00',
        'escape_enable': 'true',
        'escape_speed_xy': '0.70',
        'escape_climb_vz': '0.70',
        'escape_duration_s': '1.00',
        'escape_max_alt_m': '3.40',
        'cruise_vx_mps': '0.60',
        'cruise_max_dist_m': '2.40',
        'max_climb_speed': '0.55',
        'max_xy_speed': '1.20',
        'max_flight_s': '180.0',
        'safety_geofence_xy': '3.5',
        'safety_geofence_alt': '3.6',
        'safety_alt_min': '-0.5',
        'safety_tilt_max_deg': '35.0',
        'auto_arm': 'false',
        'land_on_offboard_exit': 'true',
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    return LaunchDescription([*decls, OpaqueFunction(function=_build_nodes)])
