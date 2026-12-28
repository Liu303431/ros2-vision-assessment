from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model = get_package_share_path('training_control') / 'urdf/controlled.xacro'
    launch = get_package_share_path('training_bringup') / 'launch/sim.launch.py'
    defaults = {'gui': 'true', 'sensors': 'true', 'spawn': 'start', 'run_directory': ''}
    args = {name: LaunchConfiguration(name) for name in defaults}
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),
                                   launch_arguments=dict(args, robot_xacro=str(model)).items())
    controllers = Node(package='controller_manager', executable='spawner',
                       arguments=['joint_state_broadcaster', 'base', 'arm',
                                  '-p', str(model.parents[1] / 'config/controllers.yaml'), '--controller-manager-timeout', '120'], output='screen')
    arm_server = Node(package='training_control', executable='pickup_cpp',
                      condition=IfCondition(args['sensors']),
                      parameters=[{'use_sim_time': True, 'serve': True}], output='screen')
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v)
                                for k, v in defaults.items()), sim, controllers, arm_server])
