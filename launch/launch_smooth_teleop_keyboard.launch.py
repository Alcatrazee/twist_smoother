import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_name = 'smooth_teleop_twist'
    pkg_share = get_package_share_directory(pkg_name)

    # 参数文件路径（位于 config/ 目录）
    default_cpp_param_file = PathJoinSubstitution(
        [pkg_share, 'config', 'motion_profile.yaml']
    )

    # 声明参数文件（可通过命令行替换）
    cpp_params_arg = DeclareLaunchArgument(
        'motion_profile',
        default_value=default_cpp_param_file,
        description='Path to the YAML parameter file for the C++ node'
    )

    # 启动 C++ 节点，读取参数文件
    cpp_node = Node(
        package=pkg_name,
        executable='vel_smoother',
        name='vel_smoother_node',
        output='screen',
        parameters=[LaunchConfiguration('motion_profile')]
    )

    return LaunchDescription([
        cpp_params_arg,
        cpp_node
    ])
