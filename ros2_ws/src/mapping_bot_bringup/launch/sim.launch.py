import shlex
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    default_world = Path(get_package_share_directory('mapping_bot_bringup')) / 'worlds' / 'workshop.sdf'
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'fixed_camera', default_value='true', choices=['true', 'false'],
            description='Fix the camera mount in its forward-facing pose.',
        ),
        DeclareLaunchArgument(
            'visual_motion_monitor', default_value='true', choices=['true', 'false'],
            description='Compare camera motion against wheel odometry and the gyro.',
        ),
        DeclareLaunchArgument(
            'visual_ekf_fusion', default_value='true', choices=['true', 'false'],
            description='Use confirmed visual stationarity to condition EKF forward speed.',
        ),
        DeclareLaunchArgument(
            'world_file', default_value=str(default_world),
            description='SDF world file. The world must be named flat.',
        ),
        DeclareLaunchArgument(
            'left_encoder_counts_per_rev', default_value='256',
            description='Decoded counts per left wheel revolution. Use 0 for ideal feedback.',
        ),
        DeclareLaunchArgument(
            'right_encoder_counts_per_rev', default_value='256',
            description='Decoded counts per right wheel revolution. Use 0 for ideal feedback.',
        ),
        OpaqueFunction(function=launch_simulation),
    ])


def launch_simulation(context):
    bringup = Path(get_package_share_directory('mapping_bot_bringup'))
    description = Path(get_package_share_directory('mapping_bot_description'))
    gazebo = Path(get_package_share_directory('ros_gz_sim'))
    fixed_camera = LaunchConfiguration('fixed_camera').perform(context)
    visual_fusion = (LaunchConfiguration('visual_ekf_fusion').perform(context) == 'true'
                     and LaunchConfiguration('visual_motion_monitor').perform(context) == 'true'
                     and fixed_camera == 'true')
    model = xacro.process_file(
        str(description / 'urdf' / 'mapping_bot.urdf.xacro'),
        mappings={
            'sim': 'true',
            'fixed_camera': fixed_camera,
            'controllers_file': str(bringup / 'config' / 'controllers.yaml'),
            'left_encoder_counts_per_rev': LaunchConfiguration('left_encoder_counts_per_rev').perform(context),
            'right_encoder_counts_per_rev': LaunchConfiguration('right_encoder_counts_per_rev').perform(context),
        },
    ).toxml()
    clock = {'use_sim_time': True}

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'flat', '-name', 'mapping_bot', '-topic', '/robot_description',
            '-z', '0.045',
        ],
        output='screen',
    )
    controller_names = ['joint_state_broadcaster', 'diff_drive_controller']
    if fixed_camera == 'false':
        controller_names.append('camera_position_controller')
    controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            *controller_names,
            '--controller-manager-timeout', '30', '--switch-timeout', '10',
        ],
        output='screen',
    )

    def after_spawn(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [Shutdown(reason='Unable to spawn the robot in Gazebo')]
        return [controllers]

    def after_controllers(event, context):
        if event.returncode != 0 and not context.is_shutdown:
            return [Shutdown(reason='Unable to activate the ROS 2 controllers')]
        return []

    world = shlex.quote(LaunchConfiguration('world_file').perform(context))
    server_only = PythonExpression(["'' if '", LaunchConfiguration('gui'), "' == 'true' else ' -s'"])

    return [
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=after_controllers)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r ', world, server_only],
                'on_exit_shutdown': 'true',
            }.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/imu/gazebo@sensor_msgs/msg/Imu[gz.msgs.IMU',
            ],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[clock, {'robot_description': model}],
            output='screen',
        ),
        Node(
            package='mapping_bot_bringup',
            executable='imu_slip_monitor',
            parameters=[clock, str(bringup / 'config' / 'localization.yaml')],
            output='screen',
        ),
        Node(
            package='mapping_bot_bringup',
            executable='visual_motion_monitor',
            parameters=[clock, str(bringup / 'config' / 'localization.yaml'),
                        {'check_camera_joints': fixed_camera == 'false',
                         'condition_wheel_twist': visual_fusion}],
            condition=IfCondition(LaunchConfiguration('visual_motion_monitor')),
            respawn=visual_fusion,
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[clock, str(bringup / 'config' / 'localization.yaml')],
            remappings=[('/odom', '/odom/visual_conditioned')] if visual_fusion else [],
            output='screen',
        ),
        spawn,
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(bringup / 'config' / 'mapping_bot.rviz')],
            parameters=[clock],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ]
