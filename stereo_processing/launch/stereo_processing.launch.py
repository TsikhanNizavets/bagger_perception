import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import SetParameter
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    stereo_launch = os.path.join(
        get_package_share_directory('stereo_image_proc'),
        'launch',
        'stereo_image_proc.launch.py',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
        ),

        GroupAction([
            SetParameter(
                name='use_sim_time',
                value=ParameterValue(
                    LaunchConfiguration('use_sim_time'),
                    value_type=bool,
                ),
            ),

            SetParameter(
                name='approximate_sync_tolerance_seconds',
                value=0.05,
            ),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(stereo_launch),
                launch_arguments={
                    'namespace': 'stereo',
                    'left_namespace': 'left',
                    'right_namespace': 'right',
                    'launch_image_proc': 'true',
                    'approximate_sync': 'false',
                    'stereo_algorithm': '1',
                    'disparity_range': '64',
                    'use_color': 'false',
                    'avoid_point_cloud_padding': 'true',
                }.items(),
            ),
        ]),
    ])