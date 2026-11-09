import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # 1. Fetch the URDF, SRDF, and kinematics from the setup package.
    moveit_config = MoveItConfigsBuilder(
        'moveit_robot_setup', package_name='moveit_robot_setup'
    ).to_moveit_configs()

    default_params_file = os.path.join(
        get_package_share_directory('robot_move'), 'config', 'pick_place.yaml'
    )

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # 2. Run the C++ node and inject the required parameters.
    move_node = Node(
        package='robot_move',
        executable='robot_move_execute',  # Must match CMakeLists.txt.
        name='control_node',
        output='screen',
        parameters=[
            params_file,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file',
                default_value=default_params_file,
                description='YAML file with the pick-and-place parameters.',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                description='Use the Gazebo simulation clock.',
            ),
            move_node,
        ]
    )
