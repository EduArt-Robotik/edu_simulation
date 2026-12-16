import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    launch_directory = PathJoinSubstitution([
        FindPackageShare('edu_simulation'), 'launch'
    ])

    # Arguments
    world = LaunchConfiguration('world')
    world_arg = DeclareLaunchArgument('world', default_value='depot.world')

    headless = LaunchConfiguration('headless')
    headless_arg = DeclareLaunchArgument('headless', default_value='false')

    edu_robot_namespace = LaunchConfiguration('edu_robot_namespace')
    edu_robot_namespace_arg = DeclareLaunchArgument('edu_robot_namespace', default_value='eduard')

    use_rviz = LaunchConfiguration('use_rviz')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true', description='Start RViz')

    rviz_config_file = LaunchConfiguration('rviz_config_file')
    rviz_config_file_arg = DeclareLaunchArgument('rviz_config_file', default_value='config.rviz')

    wheel_type = LaunchConfiguration('wheel_type')
    wheel_type_arg = DeclareLaunchArgument('wheel_type', default_value='mecanum', choices=['mecanum', 'offroad'])

    lidar_type = LaunchConfiguration('lidar_type')
    lidar_type_arg = DeclareLaunchArgument('lidar_type', default_value='rplidar_a2m12', choices=['rplidar_a2m12', 'livox_mid360', 'none'])

    tof_sensor_configuration = LaunchConfiguration('tof_sensor_configuration')
    tof_sensor_configuration_arg = DeclareLaunchArgument(
    'tof_sensor_configuration', default_value='lights_only', choices=['full', 'lights_only'])

    tof_sensor_resolution = LaunchConfiguration('tof_sensor_resolution')
    tof_sensor_resolution_arg = DeclareLaunchArgument('tof_sensor_resolution', default_value='8', description='Resolution of the ToF sensor ring[value x value]; lights only support 8x8')

    pos_x = LaunchConfiguration('pos_x')
    pos_x_arg = DeclareLaunchArgument('pos_x', default_value='0.0')

    pos_y = LaunchConfiguration('pos_y')
    pos_y_arg = DeclareLaunchArgument('pos_y', default_value='0.0')

    pos_z = LaunchConfiguration('pos_z')
    pos_z_arg = DeclareLaunchArgument('pos_z', default_value='0.07')

    yaw = LaunchConfiguration('yaw')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0')

    export_pose = LaunchConfiguration('export_pose')
    export_pose_arg = DeclareLaunchArgument('export_pose', default_value='false')

    # Include Gazebo launch file
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            launch_directory, 'gazebo.launch.py'
        ])),
        launch_arguments={
            'world': world,
            'headless': headless
        }.items()
    )

    # Include Robot launch file
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            launch_directory, 'eduard.launch.py'
        ])),
        launch_arguments={
            'edu_robot_namespace': edu_robot_namespace,
            'wheel_type': wheel_type,
            'lidar_type': lidar_type,
            'tof_sensor_configuration': tof_sensor_configuration,
            'tof_sensor_resolution': tof_sensor_resolution,
            'pos_x': pos_x,
            'pos_y': pos_y,
            'pos_z': pos_z,
            'yaw': yaw,
            'export_pose': export_pose
        }.items()
    )

    # Include Monitor launch file
    monitor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            launch_directory, 'eduard_monitor.launch.py'
        ])),
        launch_arguments={
            'edu_robot_namespace': edu_robot_namespace,
            'use_rviz': use_rviz,
            'rviz_config_file': rviz_config_file
        }.items()
    )

    # Wait until Gazebo exposes its create service
    wait_for_gazebo = ExecuteProcess(
        cmd=[
            'bash', '-c',
            """
            until gz service -l | grep -Eq '^/world/[^/]+/create$'; do
                sleep 0.2
                echo "Waiting for Gazebo create service..."
            done
            echo "Finished Waiting for Gazebo create service"
            """
        ],
        output='screen'
    )


    return LaunchDescription([
        # Arguments
        world_arg,
        headless_arg,
        edu_robot_namespace_arg,
        use_rviz_arg,
        rviz_config_file_arg,
        wheel_type_arg,
        lidar_type_arg,
        tof_sensor_configuration_arg,
        tof_sensor_resolution_arg,
        pos_x_arg,
        pos_y_arg,
        pos_z_arg,
        yaw_arg,
        export_pose_arg,

        # Launch files
        gazebo_launch,
        RegisterEventHandler(
            OnProcessExit(
                target_action=wait_for_gazebo,
                on_exit=[robot_launch]
            )
        ),
        wait_for_gazebo,
        monitor_launch,
    ])
