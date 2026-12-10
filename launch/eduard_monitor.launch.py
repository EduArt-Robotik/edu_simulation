import os

from launch import LaunchDescription

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, EnvironmentVariable, PathJoinSubstitution

def generate_launch_description():
    # launch file arguments
    # robot namespace
    edu_robot_namespace = LaunchConfiguration('edu_robot_namespace')
    edu_robot_namespace_arg = DeclareLaunchArgument(
        'edu_robot_namespace', default_value=os.getenv('EDU_ROBOT_NAMESPACE', default='eduard')
    )

    use_rviz = LaunchConfiguration('use_rviz')
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Start RViz'
    )

    rviz_config_file = LaunchConfiguration('rviz_config_file')
    rviz_config_file_arg = DeclareLaunchArgument('rviz_config_file', default_value='config.rviz')

    # RViz Config
    rviz_config = PathJoinSubstitution([
      FindPackageShare('edu_simulation'),
      'config',
      rviz_config_file
    ])

    rviz_node = Node(
      package='rviz2',
      executable='rviz2',
      name='rviz2',
      condition=IfCondition(use_rviz),
      namespace=edu_robot_namespace,
      arguments=['-d', rviz_config],
      parameters=[
        {'use_sim_time': True}
      ],
      remappings=[
        ('/goal_pose', 'goal_pose'),
        ('/initialpose', 'initialpose')
      ]
    )

    # Robot Description for Eduard
    robot_description_launch_file = PathJoinSubstitution([
      FindPackageShare('edu_simulation'),
      'launch',
      'eduard_robot_description.launch.py'
    ])
    robot_description = IncludeLaunchDescription(
      PythonLaunchDescriptionSource(robot_description_launch_file),
      launch_arguments={
        'edu_robot_namespace': edu_robot_namespace
      }.items()
    )

    return LaunchDescription([
      edu_robot_namespace_arg,
      use_rviz_arg,
      rviz_config_file_arg,
      rviz_node,
      robot_description
    ])
