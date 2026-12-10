# This launch file starts MoveIt, Gazebo, the controllers and (optionally) RViz.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # Define the correct paths.
    ur_desc_share = get_package_share_directory('ur_description')
    gripper_share = get_package_share_directory('robot_gripper')

    ur_sim_path = os.path.dirname(ur_desc_share)
    gripper_sim_path = os.path.dirname(gripper_share)

    existing_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = f'{ur_sim_path}:{gripper_sim_path}'
    if existing_path:
        gz_resource_path += f':{existing_path}'

    set_gz_resource_path = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', gz_resource_path
    )

    # Launch arguments.
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    world = LaunchConfiguration('world')

    # MoveIt config package created with the Setup Assistant.
    # Pin the planning pipelines explicitly. OMPL stays the default; Pilz is
    # loaded with the settings from pilz_industrial_motion_planner_planning.yaml.
    moveit_config = MoveItConfigsBuilder(
        'moveit_robot_setup', package_name='moveit_robot_setup'
    ).planning_pipelines(
        default_planning_pipeline='ompl',
        pipelines=['ompl', 'pilz_industrial_motion_planner'],
    ).to_moveit_configs()

    rviz_config_file_path = os.path.join(
        get_package_share_directory('moveit_robot_setup'), 'config', 'moveit.rviz'
    )
    pathGazebo = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py'
    )

    # Gazebo with GUI.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pathGazebo),
        launch_arguments={'gz_args': ['-r ', world]}.items(),
        condition=UnlessCondition(headless),
    )

    # Gazebo server only (used by the headless integration test).
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pathGazebo),
        launch_arguments={'gz_args': ['-r -s ', world]}.items(),
        condition=IfCondition(headless),
    )

    # Bridge the Gazebo simulation clock into ROS.
    clock_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    ros_gz_sim_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'robot_gripper'],
        output='screen',
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[moveit_config.robot_description, {'use_sim_time': True}],
    )

    # Controller spawners.
    joint_state_br = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '60',
        ],
        output='screen',
    )
    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '60',
        ],
        output='screen',
    )
    grip_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '60',
        ],
        output='screen',
    )

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file_path],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {'use_sim_time': True},
        ],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'headless',
                default_value='false',
                description='Run Gazebo server only (no GUI).',
            ),
            DeclareLaunchArgument(
                'use_rviz',
                default_value='true',
                description='Start RViz with the MoveIt configuration.',
            ),
            DeclareLaunchArgument(
                'world',
                default_value=os.path.join(
                    get_package_share_directory('robot_move'), 'worlds', 'empty.sdf'
                ),
                description='Gazebo world file.',
            ),
            set_gz_resource_path,
            gazebo,
            gazebo_headless,
            clock_bridge_node,
            robot_state_publisher_node,
            ros_gz_sim_node,
            joint_state_br,
            arm_controller,
            grip_controller,
            move_group_node,
            rviz_node,
        ]
    )
