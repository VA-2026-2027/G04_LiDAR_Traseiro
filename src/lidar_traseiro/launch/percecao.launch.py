from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PASTA = '/ws/src/lidar_traseiro/lidar_traseiro/'
PARAMS = PASTA + 'params.yaml'

def generate_launch_description():
    gravacao = LaunchConfiguration('gravacao')

    descricao = ParameterValue(
        Command(['xacro ', '/ws/models/atlascar2_visual.urdf.xacro']), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('gravacao', default_value='/data/g00_velodyne_20261119_110805_teste'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': descricao}]),

        ExecuteProcess(
            cmd=['python3', PASTA + 'segmentacao_solo_obst.py', '--ros-args',
                 '--params-file', PARAMS,
                 '-p', 'use_sim_time:=true', '-p', 'continuidade_por_anel:=true'],
            output='screen'),

        ExecuteProcess(
            cmd=['python3', PASTA + 'classificacao_objetos.py', '--ros-args',
                 '--params-file', PARAMS,
                 '-p', 'use_sim_time:=true'],
            output='screen'),

        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', gravacao, '--topics', '/velodyne_points',
                 '--clock', '--loop', '--rate', '1.0'],
            output='screen'),
    ])