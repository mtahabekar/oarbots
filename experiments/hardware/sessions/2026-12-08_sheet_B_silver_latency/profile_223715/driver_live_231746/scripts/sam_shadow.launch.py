"""Live compute workload with twin commands disabled and robot command routes redirected."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    compute = Path(__file__).resolve().parents[2]/'src/fabric_cell/launch/compute.launch.py'
    remaps = [SetRemap(src=f'/oarbot_{robot}/fabric_cbf/cmd_world',
                      dst=f'/fabric/sam_shadow/blocked_commands/{robot}') for robot in ('blue', 'silver')]
    remaps += [SetRemap(src='/fabric/twin/enable_commands', dst='/fabric/sam_shadow/enable_commands'),
               SetRemap(src='/fabric/twin/warmup', dst='/fabric/sam_shadow/warmup')]
    return LaunchDescription([DeclareLaunchArgument('cell_dir'), GroupAction(remaps+[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(compute)), launch_arguments={
            'cell_dir': LaunchConfiguration('cell_dir'), 'commands': 'false', 'nominal_grips': 'true',
            'bank': 'false', 'rviz': 'false', 'record': ''}.items())])])
