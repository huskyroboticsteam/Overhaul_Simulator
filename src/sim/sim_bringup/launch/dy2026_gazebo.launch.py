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

"""Simulate the dy2026 rover in Gazebo (Ignition Fortress).

Spawns sim_description's dy2026.urdf.xacro into worlds/dy2026.sdf and starts the
ros2_control controllers for the arm, mast and claws. The drive (wheels + steering) is
left to the swerve controller, which isn't wired up yet.

Try:
    ros2 topic pub --once /mast_controller/commands std_msgs/msg/Float64MultiArray \
        "{data: [0.1, 0.1]}"
    ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray \
        "{data: [-0.03]}"
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node

import xacro

MODEL_NAME = 'dy2026_simple'


def generate_launch_description():
    pkg_description = get_package_share_directory('sim_description')
    pkg_gazebo = get_package_share_directory('sim_gazebo')
    pkg_bringup = get_package_share_directory('sim_bringup')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    urdf_file = os.path.join(pkg_description, 'models', MODEL_NAME, 'urdf', 'dy2026.urdf.xacro')
    controllers_file = os.path.join(pkg_bringup, 'config', 'dy2026_controllers.yaml')
    robot_desc = xacro.process_file(
        urdf_file, mappings={'controllers_file': controllers_file}).toxml()
    world = os.path.join(pkg_gazebo, 'worlds', 'dy2026.sdf')

    # -r: start running; -s: server only (no GUI window)
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': PythonExpression([
            "'-r ", "' + ('' if '", LaunchConfiguration('gui'), "' == 'true' else '-s ') + '",
            world, "'"])}.items(),
    )

    # Publishes the link poses from /joint_states; ign_ros2_control also reads the
    # robot description from this node
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', MODEL_NAME, '-z', '0.05'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(pkg_bringup, 'config', 'sim_bridge.yaml')}],
        output='screen',
    )

    # Controllers come up once the robot (and with it the controller manager) exists
    controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', 'mast_controller', 'gripper_controller',
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo GUI (false: server only).'),
        gz_sim,
        bridge,
        robot_state_publisher,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
    ])
