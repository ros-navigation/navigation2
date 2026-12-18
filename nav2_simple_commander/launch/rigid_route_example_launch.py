# Copyright (c) 2026 Hello Robot Inc. (Ola Ghattas)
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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    sim_dir = get_package_share_directory('nav2_minimal_tb4_sim')

    world = os.path.join(sim_dir, 'worlds', 'warehouse.sdf')
    map_yaml_file = os.path.join(nav2_bringup_dir, 'maps', 'warehouse.yaml')
    graph_filepath = os.path.join(nav2_bringup_dir, 'graphs', 'warehouse_grid_graph.geojson')
    bt_xml_file = os.path.join(
        get_package_share_directory('nav2_bt_navigator'),
        'behavior_trees', 'navigate_on_route_graph_rigid.xml')

    # Launch configuration variables
    headless = LaunchConfiguration('headless')
    params_file = LaunchConfiguration('params_file')

    # Declare the launch arguments
    declare_headless_cmd = DeclareLaunchArgument(
        'headless', default_value='False', description='Whether to execute gzclient)'
    )
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            get_package_share_directory('nav2_simple_commander'), 'rigid_route_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    )

    # start the simulation, the visualization and navigation
    simulation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'tb4_simulation_launch.py')),
        launch_arguments={'world': world,
                          'map': map_yaml_file,
                          'graph': graph_filepath,
                          'params_file': params_file,
                          'use_keepout_zones': 'False',
                          'use_speed_zones': 'False',
                          'headless': headless,
                          'x_pose': '2.0',
                          'y_pose': '-19.65',
                          'z_pose': '0.01',
                          'roll': '0.0',
                          'pitch': '0.0',
                          'yaw': '0.0'}.items())

    # start the demo autonomy task
    demo_cmd = Node(
        package='nav2_simple_commander',
        executable='example_rigid_route',
        parameters=[{
            'behavior_tree': bt_xml_file,
            'reroute': True,
        }],
        emulate_tty=True,
        output='screen')

    ld = LaunchDescription()
    ld.add_action(declare_headless_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(simulation_cmd)
    ld.add_action(demo_cmd)
    return ld
