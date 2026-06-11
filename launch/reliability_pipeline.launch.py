"""
reliability_pipeline.launch.py
==============================
Brings up the full SENTINEL reliability extraction pipeline:

  reliability_monitor       -> /reliability/lidar        (geometric score)
  cross_modal_consistency   -> /reliability/cross_modal  (cross-modal score)
  reliability_adapter       -> /reliability/combined, /scan_adapted

Usage:
  ros2 launch sentinel_reliability reliability_pipeline.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    reliability_monitor = Node(
        package='sentinel_reliability',
        executable='reliability_monitor',
        name='reliability_monitor',
        output='screen',
        emulate_tty=True,
    )

    cross_modal_consistency = Node(
        package='sentinel_reliability',
        executable='cross_modal_consistency',
        name='cross_modal_consistency',
        output='screen',
        emulate_tty=True,
    )

    reliability_adapter = Node(
        package='sentinel_reliability',
        executable='reliability_adapter',
        name='reliability_adapter',
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        reliability_monitor,
        cross_modal_consistency,
        reliability_adapter,
    ])
