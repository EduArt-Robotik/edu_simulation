# edu_simulation

Contains Gazebo simulation models for all EduArt's robots. At the moment it works on Ubuntu 24.04 with ROS2-Jazzy only.

**Table of contents**
1. [Installation](#1-installation)
2. [Launching the Simulation](#2-launching-the-simulator)
3. [Launch arguments](#3-launch-arguments)
4. [Controlling the Robot](#4-controlling-the-robot)
5. [Gazebo in Virtual Machines](#5-gazebo-in-virtual-machines)
6. [Autonomous Driving](#6-autonomous-driving)
7. [Models](#7-models)
8. [Worlds](#8-worlds)
9. [Robots](#9-robots)

## 1. Installation

### On MAC

#### using Docker

>**Note:** EXPERIMENTAL!!!

On MAC a possible way to run the simulation is using a Docker container with X11 forwarding. The container will be isolated with the provided configuration!

For activating or allowing the X11 forwarding please follow these steps:
* installing XQuartz and open it.
* XQuartz -> Preferences -> Security: activate "Allow connections from network clients".
* Restart XQuartz
* Allowing connection to Docker container
  * Open a terminal
  * type in "xhost + 127.0.0.1"

Now the Docker container can be started by:

```bash
cd <a place you like for the simulation>
git clone https://github.com/EduArt-Robotik/edu_simulation.git
cd edu_simulation/docker/mac
docker compose up
```

At this point the container is running and ready to use. For additional commands please open a new terminal and connect to the running container by:

```bash
docker exec -it eduart-simulation-0.4.0 bash
```

For launching the simulation please see section [Launching Simulator](#launching-simulator).

### On Ubuntu (Recommended)

Before compiling and installing the simulation it is required to clone this repository and also to clone EduArt dependencies into your ROS2 workspace.

```bash
cd ~/<your ros2 workspace>/src
git clone https://github.com/EduArt-Robotik/edu_robot.git --recursive
git clone https://github.com/EduArt-Robotik/edu_robot_control.git
git clone https://github.com/EduArt-Robotik/edu_simulation.git
cd ..
```

To be able to compile the cloned repositories following packages must be installed. First the Gazebo Harmonic 

```bash
sudo apt-get install curl
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update
sudo apt-get install gz-harmonic
```

and

```bash
sudo apt install -y \
  ros-jazzy-hardware-interface \
  ros-jazzy-laser-geometry \
  ros-jazzy-gz-sim-vendor \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-xacro \
  ros-jazzy-rviz2
```

### Compiling

```bash
cd ~/<your ros2 workspace>
colcon build --symlink-install --packages-select edu_robot edu_robot_control edu_simulation --event-handlers console_direct+
```

## 2. Launching the Simulator

> If you are using a Virtual Machine (Virtual Box, VMWare,...)  and experience the error that the simulation viewport stays gray or black, see [this note!](#gazebo-in-virtual-machines)

>**Note**: The simulator could need some time for launching.

After the package was built Gazebo it can be launched using a provided ROS2 launch files. These files add all content coming with this package.

1. Source your ROS2 environment if not already done;

```bash
source ~/<your ros2 workspace>/install/setup.bash
```

### Complete simulation

2. Launch the complete simulation using one command:

```bash
ros2 launch edu_simulation simulation.launch.py
```
this launches
- gazebo 
- spawns the robot in the simulation
- tools to visualize the robot (rviz, robot-state-publisher)


The launch file waits for the gazebo create service to be available before spawning the robot. Otherwise the are rendering Problems

### Launching components separately

2. Launch Gazebo
```bash
ros2 launch edu_simulation gazebo.launch.py
```

3. spawn the robot
```bash
ros2 launch edu_simulation eduard.launch.py
```
you can specify the configuration of the robot. Refer to [Launch arguments](#launch-arguments)

4. (Optional) Launch visualization Tools
```bash
ros2 launch edu_simulation eduard_monitor.launch.py edu_robot_namespace:=eduard/blue
```
If your robot model stays gray and you do not see any measurement values you might need to adjust the fixed frame to `eduard/blue/base_link`.

### in both cases

5. press the Play button on the bottom-left Corner of the Gazebo Window to start the simulation

6. observe Sensor measurements inside RViZ

## 3. Launch arguments

### gazebo.launch.py
**world [str]**
- select the world that is launched
- only worlds provided in the [world-folder](world/) are valid
- example: `ros2 launch edu_simulation gazebo.launch.py world:=maze.world`

**headless [bool]**
- launches gazebo as server only -> no GUI. This helps to save performance
- defaults to: false

### eduard.launch.py
**edu_robot_namespace [str]**
- namespace that the robot will use
- defaults to: 'eduard'

**wheel_type [str]**
- what wheels to mount on the robot
- possible values: 'mecanum', 'offroad'
- defaults to: 'mecanum'

**lidar_type [str]**
- what type of LiDAR to mount on the robot
- possible values: 'rplidar_a2m12', 'livox_mid360', 'none'
- defaults to: 'rplidar_a2m12'

**tof_sensor_configuration [str]**
- how the tof sensors of the Sensorring are configured. Refer to [this](documentation/sensorring.md) for more information
- possible values: 'full', 'lights_only'
- defaults to: 'lights_only'

**tof_sensor_resolution [int]**
- the resolution of the mounted ToF-Sensors. Sensors have 'value x value' Points. Refer to [this](documentation/sensorring.md) for more information
- possible values: all positive integers; currently sensors with 8x8 or 32x32 points are mounted to the real robots
- defaults to: 8

**pos_x [float]**
- initial x-Position of the robot inside the simulation
- defaults to: 0.0

**pos_y [float]**
- initial y-Position of the robot inside the simulation
- defaults to: 0.0

**pos_z [float]**
- initial z-Position of the robot inside the simulation
- defaults to: 0.07

**yaw [float]**
- initial yaw-Rotation of the robot inside the simulation
- defaults to: 0.0

**export_pose [bool]**
- enable this to log the current poses of the robot into a seperate file. Can be used as ground truth when testing Localization
- defaults to: false

### eduard_monitor.launch.py
**edu_robot_namespace [str]**
- namespace that the robot will use
- defaults to: 'eduard'

**use_rviz [bool]**
- whether to open RViZ alongside the simulation. Disable this if you want to launch RViZ at a different place
- defaults to: true

**rviz_config_file [str]**
- the name of the rviz config file that will be used
- possible values: only the name of files that are located in the [config](config/)-folder are valid
- defaults to: 'config.rviz'

### simulation.launch.py
this launch file combines the 3 Files above, so all of their Arguments are valid

## 4. Controlling the Robot

You may notice that not much is happening in there. But before we can move around we first have to enable the motors:

### With the virtual Joystick (Recommended)

The virtual Joystick Package provides a Web Interface to control the Robot

Clone [the Repository](https://github.com/EduArt-Robotik/edu_virtual_joy.git) and follow the Instruction to launch from docker container

> make sure virtual-Joystick launches with the same namespace as the robot inside the simulation. Otherwise you won't be able to control the robot.

### With a Controller

Refer to the [Edu_Robot_Control](https://github.com/EduArt-Robotik/edu_robot_control) Repository for more information on how to launch the controller

### With the Command Line

```bash
ros2 service call /eduard/blue/set_mode edu_robot/srv/SetMode
" mode:
  mode: 2
  drive_kinematic: 0
  feature_mode: 0
  disable_feature: 0" 
```

By default the mode is 0, which tells us the motors are disabled. We set the mode to 2, to enable the motors.  
Now the time has come to send a little movement command to our robot. For this we use the following command:

```bash
ros2 topic pub /eduard/blue/cmd_vel geometry_msgs/msg/Twist
"linear:
  x: 0.1
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.0" -r 10 -p 100
```

We set the linear x velocity to 0.1 and further add -r 10 and -p 100 at the end. The option -r 10 repeats the command 10 times per second and -p 100 just shows us 1 out of every 100 commands sent this way. The reason this is necessary lies in a safety mechanism integrated in the eduard robot, if it receives no movement command for 200ms (even if it tells it to not move at all) it will cease all movement.

## 5. Gazebo in Virtual Machines
When using Gazebo in a Virtual Machine you probably need to set the environment variable `LIBGL_DRI3_DISABLE` to `true`. Either do this when calling the launch-file or inside the launch-description of the launch file. <br>

### Modify Launch File 
In the `gazebo.launch.py` file:
```python
  return LaunchDescription([
    world_arg,
    SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=model_path),
    SetEnvironmentVariable(name='GZ_SIM_SYSTEM_PLUGIN_PATH', value=plugin_path),
    SetEnvironmentVariable(name='LIBGL_DRI3_DISABLE', value='true'),  # Add this line
    gz_sim,
    bridge
  ])
```
### Pass Variable on Launch: 
```bash
LIBGL_DRI3_DISABLE=true ros2 launch edu_simulation gazebo.launch.py
```

## 6. Autonomous Driving

For launch files and instructions regarding autonomous driving with nav2, please refer to the [edu_fleet](https://github.com/EduArt-Robotik/edu_fleet) Repository

## 7. Models

Find a List of all model that are currently available [here](documentation/models.md)

## 8. Worlds

Find a List of all model that are currently available [here](documentation/worlds.md)

## 9. Robots

The following Robots are available to be used:

### Eduard

This is the default Robot that can be equipped with different wheel types to suit all types of Terrains. For more Information refer to the [Product Page](https://eduart-robotik.com/de/products/rd-platform-eduard.html)


The Robot can optionally be equipped with multiple distance sensors to measure objects all around. Refer to [this document](documentation/sensorring.md) for more information on how to configure and select these sensors