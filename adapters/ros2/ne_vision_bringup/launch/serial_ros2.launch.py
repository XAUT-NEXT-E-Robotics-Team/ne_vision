from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterValue


BRINGUP_PACKAGE = 'ne_vision_bringup'
NODE_PACKAGE = 'ne_serial_ros2'
OVERRIDES = {
    'use_sim_serial': bool,
    'enable_nav_protocol': bool,
    'enable_twist_bridge': bool,
    'serial_port': str,
    'baud_rate': int,
    'autoaim_tx_hz': float,
    'nav_tx_hz': float,
    'autoaim_tx_timeout_ms': int,
    'nav_tx_timeout_ms': int,
}


def launch_node(context):
    # 仅将显式传入的启动参数覆盖到 YAML 参数文件之上。
    params = [LaunchConfiguration('serial_params_file'), {
        name: ParameterValue(LaunchConfiguration(name), value_type=kind)
        for name, kind in OVERRIDES.items() if LaunchConfiguration(name).perform(context)
    }]
    container = LaunchConfiguration('container_name').perform(context)
    if container:
        component = ComposableNode(
            package=NODE_PACKAGE,
            plugin=NODE_PACKAGE + '::NeSerialNode',
            name=NODE_PACKAGE,
            parameters=params,
            extra_arguments=[{'use_intra_process_comms': True}],
        )
        return [LoadComposableNodes(target_container=container,
                                    composable_node_descriptions=[component])]
    return [Node(package=NODE_PACKAGE, executable=NODE_PACKAGE + '_node', name=NODE_PACKAGE,
                 parameters=params, output='screen')]


def generate_launch_description():
    config = Path(get_package_share_directory(BRINGUP_PACKAGE)) / 'config' / 'serial_ros2.yaml'
    stdout_linebuf_envvar = SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1')
    colorized_output_envvar = SetEnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', '1')
    declare_params_cmd = DeclareLaunchArgument(
        'serial_params_file', default_value=str(config),
        description='ROS 2 parameter YAML file for ne_serial_ros2')
    declare_container_cmd = DeclareLaunchArgument(
        'container_name', default_value='',
        description='Target ComposableNodeContainer name; empty launches standalone executable')

    ld = LaunchDescription()
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)
    ld.add_action(declare_params_cmd)
    ld.add_action(declare_container_cmd)
    for name in OVERRIDES:
        ld.add_action(DeclareLaunchArgument(name, default_value=''))
    ld.add_action(OpaqueFunction(function=launch_node))
    return ld
