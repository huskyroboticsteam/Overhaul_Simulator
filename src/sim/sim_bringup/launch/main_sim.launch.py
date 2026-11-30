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

"""Visualize the simplified dy2026 rover (boxes and cylinders) in Rerun.

The URDF is generated from the Onshape export by
sim_description/tools/simplify_dy2026.py.

Start the viewer on your machine (`rerun`), then run this launch file.
From the Docker container the default rerun_url reaches the host's viewer.

Everything runs in the /dy2026_simple namespace (robot_description, joint_states), so
it can run alongside dy2026_display.launch.py without the two models mixing; TF is
global, and the link names don't overlap.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node, PushRosNamespace

import xacro

MODEL_NAME = 'dy2026_simple'


def generate_launch_description():
    pkg_description = get_package_share_directory('sim_description')
    pkg_gazebo = get_package_share_directory('sim_gazebo')
    pkg_rover = get_package_share_directory('rover')
    pkg_bringup = get_package_share_directory('sim_bringup')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')


    urdf_file = os.path.join(pkg_description, 'models', MODEL_NAME, 'urdf', 'dy2026.urdf.xacro')
    controllers_file = os.path.join(pkg_bringup, 'config', 'dy2026_controllers.yaml')
    robot_desc = xacro.process_file(
        urdf_file, mappings={'controllers_file': controllers_file}).toxml()
    world = os.path.join(pkg_gazebo, 'worlds', 'dy2026.sdf')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': PythonExpression([
            "'-r ", "' + ('' if '", LaunchConfiguration('gui'), "' == 'true' else '-s ') + '",
            world, "'"])}.items(),
    )

    # Overhaul Nodes
    rover = Node(
        package='rover',
        executable='Rover',
        name='rover',
        output='both',
        parameters=[{'peripheral': 'launch'}],)

    drive = Node(
        package='rover',
        executable='Drive',
        name='Drive',
        output='both',)

     # Bridge ROS topics and Gazebo messages for establishing communication
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_bringup, 'config', 'sim_bridge.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
        }],
        output='screen'
    )

    # Takes the description and joint angles as inputs and publishes the 3D poses of the links
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            {'use_sim_time': True},
            {'robot_description': robot_desc},
        ],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', MODEL_NAME, '-z', '0.05'],
        output='screen',
    )

    # The rover stands on the map origin
    map_to_footprint = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_base_footprint',
        arguments=['--frame-id', 'map', '--child-frame-id', 'base_footprint'],
    )

    # Stream the model to a Rerun viewer (C++ node, needs the Rerun C++ SDK at build time)
    urdf_to_rerun = Node(
        package='sim_bringup',
        executable='urdf_to_rerun',
        name='urdf_to_rerun',
        output='screen',
        parameters=[{
            'rerun_url': LaunchConfiguration('rerun_url'),
            'application_id': MODEL_NAME,
            'fixed_frame': 'map',
            'entity_root': MODEL_NAME,
        }],
    )

    # Controllers come up once the robot (and with it the controller manager) exists
    controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', 'mast_controller', 'gripper_controller',
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )
    # Gazebo and Controller Nodes do not shutdown when using ctrl + c, so this enforces they do. 
    shutdown_on_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=rover,
            on_exit=[Shutdown(reason='Main node exited, stopping Gazebo.')]
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('rerun_url',
                              default_value='rerun+http://host.docker.internal:9876/proxy',
                              description='gRPC address of the Rerun viewer.'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open the Gazebo GUI (false: server only).'),
            robot_state_publisher,
            map_to_footprint,
            bridge,
            gz_sim,
            drive, 
            rover,
            urdf_to_rerun,
            spawn, 
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
            shutdown_on_exit
    ])
