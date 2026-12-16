# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable,
                            SetLaunchConfiguration)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LoadComposableNodes, Node, PushRosNamespace
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import ReplaceString, RewrittenYaml


def configure_corridor_mask(context):
    mask_argument = LaunchConfiguration('corridor_mask').perform(context)
    if not mask_argument:
        return []

    mask_file = Path(mask_argument).expanduser().resolve()
    if not mask_file.is_file():
        raise FileNotFoundError(f'Corridor mask YAML file not found: {mask_file}')
    params_path = Path(LaunchConfiguration('params_file').perform(context)).expanduser()
    with params_path.open() as stream:
        params = yaml.safe_load(stream)

    map_server_params = params.get('map_server', {}).get('ros__parameters', {})
    namespace = context.launch_configurations.get('ros_namespace', '').rstrip('/')
    mask_topic = f'{namespace}/corridor_mask'
    info_topic = f'{namespace}/corridor_filter_info'
    costmap = params['global_costmap']['global_costmap']['ros__parameters']
    filters = costmap.setdefault('filters', [])
    if 'corridor_preference' not in filters:
        filters.append('corridor_preference')
    costmap['corridor_preference'] = {
        'plugin': 'nav2_costmap_2d::KeepoutFilter',
        'enabled': True,
        'filter_info_topic': info_topic,
    }

    temporary_dir = TemporaryDirectory(prefix='nav2-corridor-')
    enabled_params = Path(temporary_dir.name) / 'nav2_params.yaml'
    with enabled_params.open('w') as stream:
        yaml.safe_dump(params, stream)

    use_sim_time = LaunchConfiguration('use_sim_time')
    servers = [
        ('nav2_map_server', 'map_server', 'nav2_map_server::MapServer',
         'corridor_mask_server', {
             'yaml_filename': str(mask_file),
             'topic_name': mask_topic,
             'frame_id': map_server_params.get('frame_id', 'map'),
             'use_sim_time': use_sim_time,
         }),
        ('nav2_map_server', 'costmap_filter_info_server',
         'nav2_map_server::CostmapFilterInfoServer', 'corridor_filter_info_server', {
             'type': 0,
             'mask_topic': mask_topic,
             'filter_info_topic': info_topic,
             'use_sim_time': use_sim_time,
         }),
        ('nav2_lifecycle_manager', 'lifecycle_manager', 'nav2_lifecycle_manager::LifecycleManager',
         'lifecycle_manager_corridor_mask', {
             'use_sim_time': use_sim_time,
             'autostart': LaunchConfiguration('autostart'),
             'bond_timeout': 0.0,
             'node_names': ['corridor_mask_server', 'corridor_filter_info_server'],
         }),
    ]
    actions = [
        RegisterEventHandler(OnShutdown(
            on_shutdown=OpaqueFunction(function=lambda _: temporary_dir.cleanup()))),
        SetLaunchConfiguration('params_file', str(enabled_params)),
    ]
    if IfCondition(LaunchConfiguration('use_composition')).evaluate(context):
        actions.append(LoadComposableNodes(
            target_container=f'{namespace}/nav2_container',
            composable_node_descriptions=[
                ComposableNode(package=package, plugin=plugin, name=name, parameters=[values])
                for package, _, plugin, name, values in servers
            ]))
    else:
        actions.extend(
            Node(package=package, executable=executable, name=name,
                 parameters=[values], output='screen')
            for package, executable, _, name, values in servers
        )
    return actions


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('nav2_bringup')
    launch_dir = os.path.join(bringup_dir, 'launch')

    # 로봇 모델(URDF) 파일의 경로를 찾습니다.
    description_pkg_dir = get_package_share_directory('my_robot_description')
    urdf_file = os.path.join(description_pkg_dir, 'urdf', 'robot.urdf')

    # Create the launch configuration variables
    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')
    slam = LaunchConfiguration('slam')
    map_yaml_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [('/tf', 'tf'),
                  ('/tf_static', 'tf_static')]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'yaml_filename': map_yaml_file}

    # robot_state_publisher 노드를 정의합니다.
    start_robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': open(urdf_file).read(),
        }],
        remappings=remappings)

    # Only it applys when `use_namespace` is True.
    # '<robot_namespace>' keyword shall be replaced by 'namespace' launch argument
    # in config file 'nav2_multirobot_params.yaml' as a default & example.
    # User defined config file should contain '<robot_namespace>' keyword for the replacements.
    params_file = ReplaceString(
        source_file=params_file,
        replacements={'<robot_namespace>': ('/', namespace)},
        condition=IfCondition(use_namespace))

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True)

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace',
        default_value='false',
        description='Whether to apply a namespace to the navigation stack')

    declare_slam_cmd = DeclareLaunchArgument(
        'slam',
        default_value='False',
        description='Whether run a SLAM')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        description='Full path to map yaml file to load')

    declare_corridor_mask_cmd = DeclareLaunchArgument(
        'corridor_mask', default_value='',
        description='Path to a corridor preference mask YAML aligned with the navigation map')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir, 'params', 'nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition', default_value='True',
        description='Whether to use composed bringup')

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn', default_value='False',
        description='Whether to respawn if a node crashes. Applied when composition is disabled.')

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info',
        description='log level')

    # Specify the actions
    bringup_cmd_group = GroupAction([
        PushRosNamespace(
            condition=IfCondition(use_namespace),
            namespace=namespace),

        OpaqueFunction(function=configure_corridor_mask),

        Node(
            condition=IfCondition(use_composition),
            name='nav2_container',
            package='rclcpp_components',
            executable='component_container_isolated',
            parameters=[configured_params, {'autostart': autostart}],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
            output='screen'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'slam_launch.py')),
            condition=IfCondition(slam),
            launch_arguments={'namespace': namespace,
                              'use_sim_time': use_sim_time,
                              'autostart': autostart,
                              'use_respawn': use_respawn,
                              'params_file': params_file}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir,
                                                       'localization_launch.py')),
            condition=IfCondition(PythonExpression(['not ', slam])),
            launch_arguments={'namespace': namespace,
                              'map': map_yaml_file,
                              'use_sim_time': use_sim_time,
                              'autostart': autostart,
                              'params_file': params_file,
                              'use_composition': use_composition,
                              'use_respawn': use_respawn,
                              'container_name': 'nav2_container'}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation_launch.py')),
            launch_arguments={'namespace': namespace,
                              'use_sim_time': use_sim_time,
                              'autostart': autostart,
                              'params_file': params_file,
                              'use_composition': use_composition,
                              'use_respawn': use_respawn,
                              'container_name': 'nav2_container'}.items()),

        # # --- Dynamic obstacle detector node ---
        # Node(
        #     package='dynamic_obstacle_detector',
        #     executable='detector_node',
        #     name='detector_node',
        #     output='screen',
        #     parameters=[configured_params, {'use_sim_time': use_sim_time}],
        #     remappings=remappings,
        #     respawn=use_respawn
        # ),

        # # --- Dynamic obstacle tracker node ---
        # Node(
        #     package='dynamic_obstacle_tracker',
        #     executable='tracker_node',
        #     name='tracker_node',
        #     output='screen',
        #     parameters=[configured_params, {'use_sim_time': use_sim_time}],
        #     remappings=remappings,
        #     respawn=use_respawn
        # ),
    ])

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_corridor_mask_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)

    rviz_config_file = os.path.join(bringup_dir, 'rviz', 'nav2_default_view.rviz')
    start_rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen')

    # Add the actions to launch all of the navigation nodes
    ld.add_action(bringup_cmd_group)

    # 생성한 robot_state_publisher 노드를 LaunchDescription에 추가합니다.
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_rviz_cmd)
    
    return ld
