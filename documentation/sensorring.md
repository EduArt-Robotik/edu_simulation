# Possible configurations

The Simulation currently supports 2 configurations:
- only the front and rear lights
- a complete 360-degree view around the robot based on [these positions](https://github.com/EduArt-Robotik/edu_sensorring_ros2/blob/9b5f2b4b6b3c778db4cda060a4d507679ee5fe80/params/custom_bot_params.yaml)

## select configuration

by default a robot with only the light sensors is loaded.

You can configure the behavior with the following launch parameters:
```bash
ros2 launch edu_simulation spawn_eduard.launch.py tof_sensor_configuration:=full tof_sensor_resolution:=32
```

**tof_sensor_configuration**:  
select the desired configuration; possible values: 'full', 'lights_only'


**tof_sensor_resolution**:  
the resolution of the sensor (value x value); light sensors only support resolution of 8!


# Modify or add Configuration

1. Setup new Xacro-macro in the [sensorring urdf-file](../model/eduard/sensorring.urdf)
2. Add new condition in the [eduard urdf-file](../model/eduard/eduard.urdf) for the new configuration
3. add the configuration from the Xacro-Macro into the [hardware-component-factory](../src/eduard_hardware_component_factory.cpp)  
You can use [this calculator](https://www.vcalc.com/wiki/roll-pitch-yaw-to-quaternion) to convert between rpy and quaternion  
**make shure these position and angle values match the values specified in the urdf**