#!/usr/bin/env python3
"""s6_solo_b_launch.py —— Stage 5 · S6 单机 B 软网接载启动（独立 safety_supervisor + s6_solo_b）。

严格保留全套安全门禁：
  · 强制要求 `preflight_report`（由 `preflight_check.py --role b --live --no-battery --rc --param-profile indoor --param-mavlink-b serial:/dev/ttyUSB0:57600 --write-approval ...` 签发）；
  · 独立 `safety_supervisor` 监督 `monitored_drones=[1], require_rc=True, require_battery=False`；
  · 支持 `/safety/land_b`、`/safety/kill_b`、`/s6/land`、`/s6/reset_catch`、`/s6/dive`；
  · 遥控器切出 Offboard 立即交回人工控制权，绝不抢回。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _f(name: str):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def _b(name: str):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def generate_launch_description():
    defaults = {
        'preflight_report': '',
        'mode': 'noff',                 # 'noff' | 'proposed'
        'target_alt_m': '0.40',
        'm0_kg': '2.0',
        'm_hat_prior': '0.20',
        'max_climb_speed': '0.35',
        'max_xy_speed': '0.60',
        'max_flight_s': '180.0',
        'contact_imu_thresh': '8.0',
        'contact_vz_thresh': '0.22',
        'a_dive': '1.6',
        'dive_duration_s': '0.45',
        'dive_min_alt_m': '0.30',
        'safety_geofence_xy': '3.5',
        'safety_geofence_alt': '2.5',
        'safety_alt_min': '-0.5',
        'safety_tilt_max_deg': '35.0',
        'auto_arm': 'false',
        'land_on_offboard_exit': 'true',
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]

    safety = Node(
        package='payload_catch',
        executable='safety_supervisor',
        name='safety_supervisor',
        output='screen',
        parameters=[{
            'require_rc': True,
            'monitored_drones': [1],
            'require_battery': False,
        }],
    )

    s6 = Node(
        package='payload_catch',
        executable='s6_solo_b',
        name='s6_solo_b',
        output='screen',
        parameters=[{
            'drone_id': 1,
            'auto_arm': _b('auto_arm'),
            'land_on_offboard_exit': _b('land_on_offboard_exit'),
            'preflight_report': LaunchConfiguration('preflight_report'),
            'preflight_require_gps': False,
            'preflight_require_rc': True,
            'preflight_require_battery': False,
            'preflight_local_only': True,
            'require_fleet_link': False,
            'mode': LaunchConfiguration('mode'),
            'target_alt_m': _f('target_alt_m'),
            'm0_kg': _f('m0_kg'),
            'm_hat_prior': _f('m_hat_prior'),
            'max_climb_speed': _f('max_climb_speed'),
            'max_xy_speed': _f('max_xy_speed'),
            'max_flight_s': _f('max_flight_s'),
            'contact_imu_thresh': _f('contact_imu_thresh'),
            'contact_vz_thresh': _f('contact_vz_thresh'),
            'a_dive': _f('a_dive'),
            'dive_duration_s': _f('dive_duration_s'),
            'dive_min_alt_m': _f('dive_min_alt_m'),
            'safety_kill_topic': '/safety/kill_b',
            'safety_geofence_xy': _f('safety_geofence_xy'),
            'safety_geofence_alt': _f('safety_geofence_alt'),
            'safety_alt_min': _f('safety_alt_min'),
            'safety_tilt_max_deg': _f('safety_tilt_max_deg'),
            'safety_auto_kill': False,
            'tilt_soft_deg': 20.0,
            'tilt_hard_deg': 35.0,
            'battery_land_enable': False,
        }],
    )

    return LaunchDescription([*decls, safety, s6])
