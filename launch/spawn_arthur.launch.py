from launch import LaunchDescription

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch.substitutions import LaunchConfiguration, EnvironmentVariable, PathJoinSubstitution, Command
from launch.actions import SetEnvironmentVariable, IncludeLaunchDescription, ExecuteProcess, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
  # Arguments
  edu_robot_namespace = LaunchConfiguration('edu_robot_namespace')
  edu_robot_namespace_arg = DeclareLaunchArgument('edu_robot_namespace', default_value='eduard')

  pos_x = LaunchConfiguration('pos_x')
  pos_x_arg = DeclareLaunchArgument('pos_x', default_value='0.0')

  pos_y = LaunchConfiguration('pos_y')
  pos_y_arg = DeclareLaunchArgument('pos_y', default_value='0.0')

  pos_z = LaunchConfiguration('pos_z')
  pos_z_arg = DeclareLaunchArgument('pos_z', default_value='0.07')

  yaw = LaunchConfiguration('yaw')
  yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0')

  # Spawn Robot based on URDF File
  simulation_package = FindPackageShare('edu_simulation')
  arthur_xacro_file = PathJoinSubstitution([simulation_package, 'robot', 'arthur', 'arthur.urdf.xacro'])

  spawner = Node(
    package='ros_gz_sim',
    executable='create',
    arguments=[
      '-name', edu_robot_namespace,
      '-x', pos_x,
      '-y', pos_y,
      '-z', pos_z,
      '-Y', yaw,
      '-string', Command([
        'xacro', ' ', arthur_xacro_file, ' ',
        'robot_name:=', edu_robot_namespace, ' ',
      ])
    ]
  )

  return LaunchDescription([
    edu_robot_namespace_arg,
    pos_x_arg,
    pos_y_arg,
    pos_z_arg,
    yaw_arg,
    spawner
  ])