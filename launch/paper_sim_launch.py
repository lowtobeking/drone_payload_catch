#!/usr/bin/env python3
"""Unified ROS 2 Launch for Paper Simulation (C1-C5 + RViz2 Overlay).

Wraps `catch_stack_launch.py` with paper-aligned defaults (manuscript_cn.md §5.1)
and launches `handoff_viz_node` (and optionally RViz2).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _f(arg):
    return ParameterValue(LaunchConfiguration(arg), value_type=float)


def generate_launch_description():
    pkg_share = get_package_share_directory("payload_catch")
    stack_launch = os.path.join(pkg_share, "launch", "catch_stack_launch.py")
    default_rviz = os.path.join(pkg_share, "config", "paper_sim", "handoff_viz.rviz")

    viz_args = [
        DeclareLaunchArgument("enable_viz", default_value="true"),
        DeclareLaunchArgument("launch_rviz", default_value="false"),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),
        DeclareLaunchArgument("cbf_shape", default_value="ellipsoid"),
        DeclareLaunchArgument("true_mass_g", default_value="300.0"),
        DeclareLaunchArgument("method_label", default_value="Full_Proposed"),
        DeclareLaunchArgument("scene_label", default_value="Scene1_Nominal"),
        DeclareLaunchArgument("viz_delay_s", default_value="0.20"),
        DeclareLaunchArgument("viz_b_offset", default_value="[5.0, 0.0, 0.0]"),
        DeclareLaunchArgument("viz_ellipsoid_a", default_value="0.70"),
        DeclareLaunchArgument("viz_ellipsoid_c", default_value="1.10"),
        DeclareLaunchArgument("viz_basket_radius", default_value="0.25"),
    ]

    include_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(stack_launch)
    )

    viz_node = Node(
        package="payload_catch",
        executable="handoff_viz",
        name="handoff_viz_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_viz")),
        parameters=[{
            "b_offset": LaunchConfiguration("viz_b_offset"),
            "ellipsoid_a": _f("viz_ellipsoid_a"),
            "ellipsoid_c": _f("viz_ellipsoid_c"),
            "cbf_shape": LaunchConfiguration("cbf_shape"),
            "delay_s": _f("viz_delay_s"),
            "basket_radius": _f("viz_basket_radius"),
            "true_mass_g": _f("true_mass_g"),
            "method_label": LaunchConfiguration("method_label"),
            "scene_label": LaunchConfiguration("scene_label"),
        }],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="paper_rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_rviz")),
    )

    return LaunchDescription([
        *viz_args,
        include_stack,
        viz_node,
        rviz_node,
    ])
