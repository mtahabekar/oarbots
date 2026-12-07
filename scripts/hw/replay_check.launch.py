"""The laptop's compute launch (fabric_cell compute.launch.py) on simulated time, for `fabric_run.sh replay-check`.

A recorded hardware bag's inputs (camera observations and gloves, TF, joint states, wrist forces) are played with
--clock; every node here runs with use_sim_time, so the estimator, hand fusion and the twin see the run as it happened.
Commands are never sent (commands:=false is forced); nominal_grips:=true as `fabric_run.sh go` launches it.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    compute = Path(FindPackageShare('fabric_cell').find('fabric_cell')) / 'launch' / 'compute.launch.py'
    args = ('cell_dir', 'record', 'twin')
    return LaunchDescription([*(DeclareLaunchArgument(a, default_value='true' if a == 'twin' else '') for a in args),
                              GroupAction([SetParameter(name='use_sim_time', value=True),
                                           IncludeLaunchDescription(PythonLaunchDescriptionSource(str(compute)), launch_arguments={
                                               **{a: LaunchConfiguration(a) for a in args},
                                               'commands': 'false', 'nominal_grips': 'true', 'bank': 'false', 'rviz': 'false', 'record_bag': 'false',
                                               'record_depth': 'false'}.items())])])
