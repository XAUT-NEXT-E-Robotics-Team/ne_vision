from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer


def generate_launch_description():
    bringup_share = Path(get_package_share_directory('ne_vision_bringup'))
    stdout_linebuf_envvar = SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1')
    colorized_output_envvar = SetEnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', '1')

    use_composition = LaunchConfiguration('use_composition')
    declare_composition_cmd = DeclareLaunchArgument(
        'use_composition', default_value='true', choices=['true', 'false'],
        description='Load serial and vision into one ComposableNodeContainer for zero-copy IPC')
    declare_serial_params_cmd = DeclareLaunchArgument(
        'serial_params_file',
        default_value=str(bringup_share / 'config' / 'serial_ros2.yaml'),
        description='ROS 2 parameter YAML file for ne_serial_ros2')
    declare_vision_params_cmd = DeclareLaunchArgument(
        'vision_params_file',
        default_value=str(bringup_share / 'config' / 'vision_ros2.yaml'),
        description='Pure ROS 2 parameter YAML file for ne_vision_ros2')
    declare_sim_cmd = DeclareLaunchArgument('use_sim_serial', default_value='')
    declare_nav_cmd = DeclareLaunchArgument('enable_nav_protocol', default_value='')
    declare_twist_cmd = DeclareLaunchArgument('enable_twist_bridge', default_value='')
    declare_camera_cmd = DeclareLaunchArgument('enable_camera', default_value='')
    declare_share_dir_cmd = DeclareLaunchArgument('share_dir', default_value='')

    container_name = 'ne_vision_container'
    container_cmd = ComposableNodeContainer(
        condition=IfCondition(use_composition),
        name=container_name,
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[],
        output='screen',
    )
    target_container = IfElseSubstitution(
        use_composition, if_value='/' + container_name, else_value='')

    include_serial_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup_share / 'launch' / 'serial_ros2.launch.py')),
        launch_arguments={
            'serial_params_file': LaunchConfiguration('serial_params_file'),
            'container_name': target_container,
            'use_sim_serial': LaunchConfiguration('use_sim_serial'),
            'enable_nav_protocol': LaunchConfiguration('enable_nav_protocol'),
            'enable_twist_bridge': LaunchConfiguration('enable_twist_bridge'),
        }.items(),
    )
    include_vision_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup_share / 'launch' / 'vision_ros2.launch.py')),
        launch_arguments={
            'vision_params_file': LaunchConfiguration('vision_params_file'),
            'container_name': target_container,
            'enable_camera': LaunchConfiguration('enable_camera'),
            'share_dir': LaunchConfiguration('share_dir'),
        }.items(),
    )

    ld = LaunchDescription()
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)
    ld.add_action(declare_composition_cmd)
    ld.add_action(declare_serial_params_cmd)
    ld.add_action(declare_vision_params_cmd)
    ld.add_action(declare_sim_cmd)
    ld.add_action(declare_nav_cmd)
    ld.add_action(declare_twist_cmd)
    ld.add_action(declare_camera_cmd)
    ld.add_action(declare_share_dir_cmd)
    ld.add_action(container_cmd)
    ld.add_action(include_serial_cmd)
    ld.add_action(include_vision_cmd)
    return ld
