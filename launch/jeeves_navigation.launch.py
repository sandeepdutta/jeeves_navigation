## Copyright (c) 2022, NVIDIA CORPORATION. All rights reserved.
## NVIDIA CORPORATION and its licensors retain all intellectual property
## and proprietary rights in and to this software, related documentation
## and any modifications thereto.  Any use, reproduction, disclosure or
## distribution of this software and related documentation without an express
## license agreement from NVIDIA CORPORATION is strictly prohibited.

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription, LogInfo, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch.conditions import IfCondition,UnlessCondition

def generate_launch_description():

    use_hardware = LaunchConfiguration("use_hardware", default="False")
    if (PythonExpression(use_hardware)):
        param_file = "jeeves_navigation_params_hardware.yaml"
        use_sim_time = LaunchConfiguration("use_sim_time", default="False")
        use_simt = "false"
    else:
        param_file = "jeeves_navigation_params.yaml"
        use_sim_time = LaunchConfiguration("use_sim_time", default="True")
        use_simt = "true"

    map_dir = LaunchConfiguration(
        "map",
        default="/home/sandeep/Desktop/jeeves_humble_ws/upper_corridor.yaml"
#        default=os.path.join(
#            get_package_share_directory("jeeves_navigation"), "maps", "jeeves_warehouse_navigation.yaml"
#            get_package_share_directory("jeeves_navigation"), "maps", "my_map.yaml"
#        ),
    )

    param_dir = LaunchConfiguration(
        "params_file",
        default=os.path.join(
            get_package_share_directory("jeeves_navigation"), "params", param_file
        ),
    )

    nav2_bringup_launch_dir = os.path.join(get_package_share_directory("nav2_bringup"), "launch")

    rviz_config_dir = os.path.join(get_package_share_directory("jeeves_navigation"), "rviz2", "jeeves_navigation.rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument("map", default_value=map_dir, description="Full path to map file to load"),
            DeclareLaunchArgument(
                "params_file", default_value=param_dir, description="Full path to param file to load"
            ),
            DeclareLaunchArgument(
                "use_sim_time", default_value=use_simt, description="Use simulation (Omniverse Isaac Sim) clock if true"
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_bringup_launch_dir, "rviz_launch.py")),
                condition=UnlessCondition(use_hardware),
                launch_arguments={"namespace": "", "use_namespace": "False", "rviz_config": rviz_config_dir}.items(),
            ),
            GroupAction(
                actions=[
                    SetRemap(src='/cmd_vel', dst='/diffbot_base_controller/cmd_vel_unstamped'),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_launch_dir, "bringup_launch.py")),
                        launch_arguments={"map": map_dir, 
                                        "use_sim_time": use_sim_time, 
                                        "params_file": param_dir,
                                        "default_nav_through_poses_bt_xml" : os.path.join(get_package_share_directory('jeeves_navigation'),
                                                                                'params', 'navigate_w_replanning_and_recovery_and_speed.xml')}.items(),
                    ),
                ]
            )
        ]
    )
