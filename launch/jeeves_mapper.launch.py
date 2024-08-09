import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.launch_context import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.actions import IncludeLaunchDescription, LogInfo, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch.conditions import IfCondition,UnlessCondition
from nav2_common.launch import RewrittenYaml
from launch_ros.descriptions import ComposableNode, ParameterFile

def get_map_gen(context):
    return LaunchConfiguration('map_gen').perform(context) 

def generate_launch_description():
    ir_vslam_launch_dir = os.path.join(get_package_share_directory("isaac_ros_visual_slam"), "launch")
    pcl_to_scan_launch_dir = os.path.join(get_package_share_directory("pointcloud_to_laserscan"), "launch")
    jn_params_dir = os.path.join(get_package_share_directory("jeeves_navigation"),"params")
    map_gen = LaunchConfiguration("map_gen")
    use_respawn = LaunchConfiguration('use_respawn')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    namespace = LaunchConfiguration('namespace')

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'map_gen', default_value='False',
        description='Generate costmap or serve map. True : generate costmap, False : server map from yaml_filename')
    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn', default_value='False',
        description='Whether to respawn if a node crashes. Applied when composition is disabled.')
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')
    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(jn_params_dir,'jeeves_mapper.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes')
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')
    
    lifecycle_nodes = ['nav2_costmap_2d']
    
    ir_vslam = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(ir_vslam_launch_dir, "isaac_ros_visual_slam_zedm.launch.py"))
            )
    pcl_to_scan = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pcl_to_scan_launch_dir, "pointcloud_to_laserscan_rs.launch.py"))
            )
    p_file = os.path.join(jn_params_dir, 'jeeves_mapper.yaml')
    with open(p_file, 'r') as f:
    #    gen_params = yaml.safe_load(f)['local_costmap']['ros__parameters']
        gen_params = yaml.safe_load(f)['costmap']['ros__parameters']
        f.seek(0)
        map_params = yaml.safe_load(f)['map_server']['ros__parameters']
    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'autostart': autostart}
    
    costmap = Node (package='nav2_costmap_2d',
                    executable='nav2_costmap_2d',
                    condition=IfCondition(map_gen),
                    name='mapper',
                    namespace = namespace,
                    output='screen',
                    parameters=[gen_params],
                    respawn=use_respawn,
                    respawn_delay=2.0)
    
    map_server = Node (package='nav2_map_server',
                       executable='map_server',
                       condition=UnlessCondition(map_gen),
                       name='mapper',
                       namespace=namespace,
                       output='screen',
                       parameters=[map_params],
                       respawn=use_respawn,
                       respawn_delay=2.0)
    
    lc_cm_manager = Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_mapper',
                namespace=namespace,
                condition=IfCondition(map_gen),
                output='screen',
                arguments=['--ros-args', '--log-level', 'info'],
                parameters=[{'use_sim_time': use_sim_time},
                            {'autostart': autostart},
                            {'node_names': ['mapper']}])
    
    # Create the launch description and populate
    ld = LaunchDescription()
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_namespace_cmd)
    #ld.add_action(ir_vslam)
    ld.add_action(pcl_to_scan)
    ld.add_action(costmap)
    ld.add_action(map_server)
    ld.add_action(lc_cm_manager)

    return ld