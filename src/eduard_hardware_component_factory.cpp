#include "edu_simulation/eduard_hardware_component_factory.hpp"
#include "edu_simulation/gazebo_motor_controller.hpp"
#include "edu_simulation/gazebo_lighting.hpp"
#include "edu_simulation/gazebo_imu_sensor.hpp"
#include "edu_simulation/gazebo_hardware_adapter.hpp"
#include "edu_simulation/gazebo_tof_ring_sensor.hpp"

#include <edu_robot/hardware/can_gateway/sensor_point_cloud_fusion.hpp>

#include <gz/sim/Model.hh>
#include <string>
#include <stdexcept>

namespace eduart {
namespace simulation {

static std::string get_joint_name(const sdf::ElementConstPtr sdf, const std::string& motor_name)
{
  for (auto joint = sdf->FindElement("joint"); joint != nullptr; joint = joint->GetNextElement("joint")) {
    if (joint->GetNextElement("child")->GetValue()->GetAsString() == motor_name) {
      return joint->GetAttribute("name")->GetAsString();
    }
  }

  throw std::invalid_argument("Not joint found with child tag that matches given motor name.");
}

EduardHardwareComponentFactory::EduardHardwareComponentFactory(
  std::shared_ptr<GazeboHardwareAdapter> hardware_adapter, const gz::sim::Entity& entity,
  const std::shared_ptr<const sdf::Element>& sdf, gz::sim::EntityComponentManager& ecm, rclcpp::Node& ros_node)
{
  const auto model_name = gz::sim::Model(entity).Name(ecm);

  // Motor Controller
  for (auto motor = sdf->FindElement("motor"); motor != nullptr; motor = motor->GetNextElement("motor")) {
    const auto& name = motor->GetAttribute("name")->GetAsString();
    const auto& joint_name = motor->GetAttribute("joint_name")->GetAsString();
    
    std::cout << "motor name = " << name << std::endl;
    std::cout << "joint name = " << joint_name << std::endl;
  
    auto motor_controller_hardware = std::make_shared<GazeboMotorController>(
      name,
      model_name + "/" + joint_name + "/" + "set_joint_velocity",
      model_name + "/" + joint_name + "/" + "get_joint_velocity"
    );

    _motor_controller_hardware.push_back(motor_controller_hardware);
    hardware_adapter->registerMotorController(motor_controller_hardware);
  }

  // Distance Sensor creation
  // fetch sensorring configuration [full, lights_only]
  std::string sensor_configuration = "full";
  if (const auto element = sdf->FindElement("tof_sensor_configuration"); element != nullptr) {
    sensor_configuration = element->Get<std::string>();
  }
  if (sensor_configuration != "full" && sensor_configuration != "lights_only") {
    throw std::invalid_argument(
      "unsupported tof_sensor_configuration: " + sensor_configuration +
      " (expected 'full' or 'lights_only')");
  }
  if (sensor_configuration == "lights_only") {
    RCLCPP_INFO(ros_node.get_logger(), "Creating lights only configuration...");
    createLightsOnly(entity, sdf, ecm, ros_node, model_name);
  }
  else if (sensor_configuration == "full") {
    RCLCPP_INFO(ros_node.get_logger(), "Creating full sensorring configuration...");
    createSensorring(entity, sdf, ecm, ros_node, model_name);
  }

  // IMU Sensor
  _hardware["imu"] = std::make_shared<GazeboImuSensor>(model_name + "/imu", model_name + "/imu");

  _hardware["head"] = std::make_shared<GazeboLighting>();
  _hardware["right_side"] = std::make_shared<GazeboLighting>();
  _hardware["left_side"] = std::make_shared<GazeboLighting>();
  _hardware["back"] = std::make_shared<GazeboLighting>();
  _hardware["all"] = std::make_shared<GazeboLighting>();
}

void EduardHardwareComponentFactory::createLightsOnly(
  const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
  gz::sim::EntityComponentManager& ecm, rclcpp::Node& ros_node, const std::string model_name)
{
  // Tof and Range Sensor
  const std::vector<std::string> tof_sensors_left  = {"front", "rear"};
  const std::vector<std::string> tof_sensors_right = {"front", "rear"};

  // Left Ring
  auto parameter_left = SensorTofRingHardware::get_parameter(
    "tof_sensor_ring_left", tof_sensors_left,8, ros_node //lights always have resolution 8
  );

  parameter_left.tof_sensor[0].name = "range.front.left";
  parameter_left.tof_sensor[0].virtual_range_sensor = true;
  parameter_left.tof_sensor[0].gz_feedback_topic_name = model_name + "/range/front/left/points";
  parameter_left.tof_sensor[0].transform.setOrigin({0.17, 0.063, 0.045});
  parameter_left.tof_sensor[0].transform.setRotation(tf2::Quaternion(0.0, 0.0, 0.0, 1.0));

  parameter_left.tof_sensor[1].name = "range.rear.left";
  parameter_left.tof_sensor[1].virtual_range_sensor = true;
  parameter_left.tof_sensor[1].gz_feedback_topic_name = model_name + "/range/rear/left/points";
  parameter_left.tof_sensor[1].transform.setOrigin({-0.17, 0.063, 0.05});
  parameter_left.tof_sensor[1].transform.setRotation(tf2::Quaternion(0.0, 0.0, 1.0, 0.0));

  auto left_ring = std::make_shared<SensorTofRingHardware>("tof_sensor_ring_left", parameter_left, ros_node);

  // Right Ring
  auto parameter_right = SensorTofRingHardware::get_parameter(
    "tof_sensor_ring_right", tof_sensors_right, 8, ros_node // lights always have resolution 8
  );

  parameter_right.tof_sensor[0].name = "range.front.right";
  parameter_right.tof_sensor[0].virtual_range_sensor = true;
  parameter_right.tof_sensor[0].gz_feedback_topic_name = model_name + "/range/front/right/points";
  parameter_right.tof_sensor[0].transform.setOrigin({0.17, -0.063, 0.045});
  parameter_right.tof_sensor[0].transform.setRotation(tf2::Quaternion(0.0, 0.0, 0.0, 1.0));

  parameter_right.tof_sensor[1].name = "range.rear.right";
  parameter_right.tof_sensor[1].virtual_range_sensor = true;
  parameter_right.tof_sensor[1].gz_feedback_topic_name = model_name + "/range/rear/right/points";
  parameter_right.tof_sensor[1].transform.setOrigin({-0.17, -0.063, 0.05});
  parameter_right.tof_sensor[1].transform.setRotation(tf2::Quaternion(0.0, 0.0, 1.0, 0.0));

  auto right_ring = std::make_shared<SensorTofRingHardware>("tof_sensor_ring_right", parameter_right, ros_node);
  std::vector<std::shared_ptr<robot::SensorPointCloud::SensorInterface>> ring = { left_ring, right_ring };
  _hardware["tof_sensor_ring"] = std::make_shared<robot::hardware::can_gateway::SensorPointCloudFusion>(ring);
  _hardware.insert(left_ring->virtualRangeSensor().begin(), left_ring->virtualRangeSensor().end());
  _hardware.insert(right_ring->virtualRangeSensor().begin(), right_ring->virtualRangeSensor().end());
}

void EduardHardwareComponentFactory::createSensorring(
  const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
  gz::sim::EntityComponentManager& ecm, rclcpp::Node& ros_node, const std::string model_name)
{
  int sensor_resolution = 32;
  if (const auto element = sdf->FindElement("tof_sensor_resolution"); element != nullptr) {
    sensor_resolution = element->Get<int>();
  }
  if (sensor_resolution <= 0) {
    throw std::invalid_argument("tof_sensor_resolution must be greater than zero");
  }
  RCLCPP_INFO(ros_node.get_logger(), "ToF sensor resolution set to %d", sensor_resolution);

  // Tof and Range Sensor
  const std::vector<std::string> tof_sensors_left = std::vector<std::string>{"headlight", "taillight", "board_0", "sidepanel", "board_3", "board_4"};
  const std::vector<std::string> tof_sensors_right = std::vector<std::string>{"headlight", "taillight", "board_5", "sidepanel", "board_2", "board_3"};

  // Left Ring
  auto parameter_left = SensorTofRingHardware::get_parameter(
    "tof_sensor_ring_left", tof_sensors_left, static_cast<std::size_t>(sensor_resolution), ros_node
  );

  parameter_left.tof_sensor[0].name = "range.front.left";
  parameter_left.tof_sensor[0].virtual_range_sensor = true;
  parameter_left.tof_sensor[0].gz_feedback_topic_name = model_name + "/range/front/left/points";
  parameter_left.tof_sensor[0].transform.setOrigin({0.185, 0.066, 0.040});
  parameter_left.tof_sensor[0].transform.setRotation(tf2::Quaternion(0.696364,0.122788,0.122788,0.696364));

  parameter_left.tof_sensor[1].name = "range.rear.left";
  parameter_left.tof_sensor[1].virtual_range_sensor = true;
  parameter_left.tof_sensor[1].gz_feedback_topic_name = model_name + "/range/rear/left/points";
  parameter_left.tof_sensor[1].transform.setOrigin({-0.185, 0.066, 0.050});
  parameter_left.tof_sensor[1].transform.setRotation(tf2::Quaternion(0,0,0.984808, 0.173648));

  parameter_left.tof_sensor[2].name = "range.board_0.left";
  parameter_left.tof_sensor[2].virtual_range_sensor = false;
  parameter_left.tof_sensor[2].gz_feedback_topic_name = model_name + "/range/board_0/left/points";
  parameter_left.tof_sensor[2].transform.setOrigin({0.185, 0.000, 0.0735});
  parameter_left.tof_sensor[2].transform.setRotation(tf2::Quaternion(0, -0.0735602, 0, 0.9972908));

  parameter_left.tof_sensor[3].name = "range.sidepanel.left";
  parameter_left.tof_sensor[3].virtual_range_sensor = false;
  parameter_left.tof_sensor[3].gz_feedback_topic_name = model_name + "/range/sidepanel/left/points";
  parameter_left.tof_sensor[3].transform.setOrigin({0.025,0.107,0.070});
  parameter_left.tof_sensor[3].transform.setRotation(tf2::Quaternion(0, 0, 0.707106781,0.707106781 ));

  parameter_left.tof_sensor[4].name = "range.board_3.left";
  parameter_left.tof_sensor[4].virtual_range_sensor = false;
  parameter_left.tof_sensor[4].gz_feedback_topic_name = model_name + "/range/board_3/left/points";
  parameter_left.tof_sensor[4].transform.setOrigin({0.050, 0.109, 0.1125});
  parameter_left.tof_sensor[4].transform.setRotation(tf2::Quaternion(0.0339663, -0.0652487, 0.4604976, 0.8846077 ));

  parameter_left.tof_sensor[5].name = "range.board_4.left";
  parameter_left.tof_sensor[5].virtual_range_sensor = false;
  parameter_left.tof_sensor[5].gz_feedback_topic_name = model_name + "/range/board_4/left/points";
  parameter_left.tof_sensor[5].transform.setOrigin({0.0, 0.109, 0.1125});
  parameter_left.tof_sensor[5].transform.setRotation(tf2::Quaternion(0.065249,-0.033966,0.884608, 0.460498));

  auto left_ring = std::make_shared<SensorTofRingHardware>("tof_sensor_ring_left", parameter_left, ros_node);

  // Right Ring
  auto parameter_right = SensorTofRingHardware::get_parameter(
    "tof_sensor_ring_right", tof_sensors_right, static_cast<std::size_t>(sensor_resolution), ros_node
  );

  parameter_right.tof_sensor[0].name = "range.front.right";
  parameter_right.tof_sensor[0].virtual_range_sensor = true;
  parameter_right.tof_sensor[0].gz_feedback_topic_name = model_name + "/range/front/right/points";
  parameter_right.tof_sensor[0].transform.setOrigin({0.185, -0.066, 0.040});
  parameter_right.tof_sensor[0].transform.setRotation(tf2::Quaternion(0.696364,-0.122788,-0.122788, 0.696364));

  parameter_right.tof_sensor[1].name = "range.rear.right";
  parameter_right.tof_sensor[1].virtual_range_sensor = true;
  parameter_right.tof_sensor[1].gz_feedback_topic_name = model_name + "/range/rear/right/points";
  parameter_right.tof_sensor[1].transform.setOrigin({-0.185, -0.066, 0.050});
  parameter_right.tof_sensor[1].transform.setRotation(tf2::Quaternion(0,0,-0.984808, 0.173648));

  parameter_right.tof_sensor[2].name = "range.board_5.right";
  parameter_right.tof_sensor[2].virtual_range_sensor = true;
  parameter_right.tof_sensor[2].gz_feedback_topic_name = model_name + "/range/board_5/right/points";
  parameter_right.tof_sensor[2].transform.setOrigin({-0.185, 0.000, 0.0735});
  parameter_right.tof_sensor[2].transform.setRotation(tf2::Quaternion(-0.07356,0,-0.997291, 0));

  parameter_right.tof_sensor[3].name = "range.sidepanel.right";
  parameter_right.tof_sensor[3].virtual_range_sensor = true;
  parameter_right.tof_sensor[3].gz_feedback_topic_name = model_name + "/range/sidepanel/right/points";
  parameter_right.tof_sensor[3].transform.setOrigin({0.025, -0.107, 0.070});
  parameter_right.tof_sensor[3].transform.setRotation(tf2::Quaternion(0,0,-0.707107,0.707107));

  parameter_right.tof_sensor[4].name = "range.board_2.right";
  parameter_right.tof_sensor[4].virtual_range_sensor = true;
  parameter_right.tof_sensor[4].gz_feedback_topic_name = model_name + "/range/board_2/right/points";
  parameter_right.tof_sensor[4].transform.setOrigin({0.050, -0.109, 0.1125});
  parameter_right.tof_sensor[4].transform.setRotation(tf2::Quaternion(-0.033966,-0.065249,-0.460498,0.884608));

  parameter_right.tof_sensor[5].name = "range.board_3.right";
  parameter_right.tof_sensor[5].virtual_range_sensor = true;
  parameter_right.tof_sensor[5].gz_feedback_topic_name = model_name + "/range/board_3/right/points";
  parameter_right.tof_sensor[5].transform.setOrigin({0.000, -0.109, 0.1125});
  parameter_right.tof_sensor[5].transform.setRotation(tf2::Quaternion(-0.065249,-0.033966,-0.884608,0.460498));
  

  auto right_ring = std::make_shared<SensorTofRingHardware>("tof_sensor_ring_right", parameter_right, ros_node);
  std::vector<std::shared_ptr<robot::SensorPointCloud::SensorInterface>> ring = { left_ring, right_ring };
  _hardware["tof_sensor_ring"] = std::make_shared<robot::hardware::can_gateway::SensorPointCloudFusion>(ring);
  _hardware.insert(left_ring->virtualRangeSensor().begin(), left_ring->virtualRangeSensor().end());
  _hardware.insert(right_ring->virtualRangeSensor().begin(), right_ring->virtualRangeSensor().end());
}

} // end namespace simulation
} // end namespace eduart
