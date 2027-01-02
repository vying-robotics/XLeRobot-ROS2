// XLeRobot servos as a ros2_control system (see xlerobot_system.hpp)
#include "xlerobot_hardware/xlerobot_system.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace xlerobot_hardware
{

namespace
{
const rclcpp::Logger kLogger = rclcpp::get_logger("XLeRobotSystem");
constexpr int kMaxConsecutiveFailures = 3;   // bus timeouts tolerated in a row before ros2_control gets an error
constexpr int kHealthWarnEvery = 50;         // health-read failures: warn on the first and every 50th
// Extra state interfaces (servo health): custom names, so /dynamic_joint_states carries them, /joint_states doesn't
constexpr const char * kIfLoad = "load";
constexpr const char * kIfVoltage = "voltage";
constexpr const char * kIfTemperature = "temperature";
constexpr const char * kIfStatus = "status";
constexpr const char * kIfCurrent = "current";

// twin_bridge.yaml order of the 12 arm joints (its signs / offsets lists)
const std::vector<std::string> kArmJoints = {
  "Rotation_L", "Pitch_L", "Elbow_L", "Wrist_Pitch_L", "Wrist_Roll_L", "Jaw_L",
  "Rotation_R", "Pitch_R", "Elbow_R", "Wrist_Pitch_R", "Wrist_Roll_R", "Jaw_R"};

std::string param(const hardware_interface::HardwareInfo & info, const std::string & key, const std::string & fallback)
{
  const auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() ? fallback : it->second;
}

std::string expand_home(const std::string & path)
{
  if (path.rfind("~/", 0) == 0) {
    if (const char * home = std::getenv("HOME")) {
      return std::string(home) + path.substr(1);
    }
  }
  return path;
}
}  // namespace

CallbackReturn XLeRobotSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & info = info_;
  try {
    max_step_deg_ = std::stod(param(info, "max_step_deg", "15.0"));
    wheel_max_raw_ = std::stoi(param(info, "wheel_max_raw", "3000"));
    check_eeprom_ = param(info, "check_eeprom", "true") == "true";
    bus2_acceleration_ = std::stoi(param(info, "bus2_acceleration", "254"));
    disable_torque_on_deactivate_ = param(info, "disable_torque_on_deactivate", "true") == "true";
    health_every_ = std::stoi(param(info, "health_every", "25"));
    if (health_every_ < 0) {
      RCLCPP_ERROR(kLogger, "health_every must be >= 0 (0 = off)");
      return CallbackReturn::ERROR;
    }
    std::stringstream pid(param(info, "expected_pid", "16,43,0"));
    char comma;
    pid >> expected_p_ >> comma >> expected_d_ >> comma >> expected_i_;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(kLogger, "bad hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  const int baudrate = std::stoi(param(info, "baudrate", "1000000"));
  const int timeout_ms = std::stoi(param(info, "timeout_ms", "50"));
  buses_.clear();
  buses_.push_back(std::make_unique<FeetechBus>(param(info, "port1", "/dev/xlerobot_left"), baudrate, timeout_ms));
  buses_.push_back(std::make_unique<FeetechBus>(param(info, "port2", "/dev/xlerobot_right"), baudrate, timeout_ms));

  // LeRobot calibration (range_min / range_max per motor) and twin_bridge.yaml (signs, offsets, gripper angles)
  nlohmann::json calibration;
  YAML::Node joint_map;
  const std::string calibration_file = expand_home(param(info, "calibration_file", ""));
  const std::string joint_map_file = expand_home(param(info, "joint_map_file", ""));
  try {
    std::ifstream f(calibration_file);
    if (!f) {
      RCLCPP_ERROR(kLogger, "cannot read calibration_file '%s'", calibration_file.c_str());
      return CallbackReturn::ERROR;
    }
    calibration = nlohmann::json::parse(f);
    joint_map = YAML::LoadFile(joint_map_file)["twin_bridge"]["ros__parameters"];
  } catch (const std::exception & e) {
    RCLCPP_ERROR(kLogger, "calibration / joint map: %s", e.what());
    return CallbackReturn::ERROR;
  }
  const auto signs = joint_map["signs"].as<std::vector<double>>();
  const auto offsets = joint_map["offsets"].as<std::vector<double>>();
  if (signs.size() != kArmJoints.size() || offsets.size() != kArmJoints.size()) {
    RCLCPP_ERROR(kLogger, "joint map needs %zu signs and offsets", kArmJoints.size());
    return CallbackReturn::ERROR;
  }
  if (joint_map["swap_sides"] && joint_map["swap_sides"].as<bool>()) {
    RCLCPP_ERROR(kLogger, "swap_sides is true in the joint map: set each joint's motor in the URDF instead");
    return CallbackReturn::ERROR;
  }

  joints_.clear();
  for (const auto & joint : info.joints) {
    ServoJoint j;
    j.name = joint.name;
    try {
      j.bus = std::stoi(joint.parameters.at("bus"));
      j.id = static_cast<uint8_t>(std::stoi(joint.parameters.at("id")));
      j.motor = joint.parameters.at("motor");
    } catch (const std::exception &) {
      RCLCPP_ERROR(kLogger, "joint %s needs bus, id and motor parameters", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (j.bus != 1 && j.bus != 2) {
      RCLCPP_ERROR(kLogger, "joint %s: bus must be 1 or 2", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    j.wheel = j.motor.rfind("base_", 0) == 0;
    const std::string expected_command = j.wheel ? hardware_interface::HW_IF_VELOCITY : hardware_interface::HW_IF_POSITION;
    if (joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != expected_command) {
      RCLCPP_ERROR(kLogger, "joint %s needs one %s command interface", joint.name.c_str(), expected_command.c_str());
      return CallbackReturn::ERROR;
    }
    if (!j.wheel) {
      if (!calibration.contains(j.motor)) {
        RCLCPP_ERROR(kLogger, "no calibration for motor %s (joint %s)", j.motor.c_str(), j.name.c_str());
        return CallbackReturn::ERROR;
      }
      const auto & c = calibration[j.motor];
      j.calibration = {c.at("id").get<int>(), c.at("drive_mode").get<int>(), c.at("homing_offset").get<int>(),
        c.at("range_min").get<int>(), c.at("range_max").get<int>()};
      if (j.calibration.id != j.id) {
        RCLCPP_ERROR(kLogger, "joint %s: URDF id %d but calibration id %d", j.name.c_str(), j.id, j.calibration.id);
        return CallbackReturn::ERROR;
      }
      const auto it = std::find(kArmJoints.begin(), kArmJoints.end(), j.name);
      if (it == kArmJoints.end()) {
        RCLCPP_ERROR(kLogger, "joint %s isn't one of the twin's arm joints", j.name.c_str());
        return CallbackReturn::ERROR;
      }
      const auto k = static_cast<size_t>(it - kArmJoints.begin());
      j.map.gripper = j.motor.find("gripper") != std::string::npos;
      j.mode = j.map.gripper ? NormMode::kRange0To100 : NormMode::kDegrees;
      j.map.sign = signs[k];
      j.map.offset = offsets[k];
      j.map.gripper_closed = joint_map["gripper_closed"].as<double>(-0.37);
      j.map.gripper_open = joint_map["gripper_open"].as<double>(1.33);
    }
    j.command = std::numeric_limits<double>::quiet_NaN();
    joints_.push_back(j);
  }
  RCLCPP_INFO(kLogger, "%zu joints on %s and %s", joints_.size(), bus(1).port().c_str(), bus(2).port().c_str());
  return CallbackReturn::SUCCESS;
}

std::vector<uint8_t> XLeRobotSystem::ids(int bus_index) const
{
  std::vector<uint8_t> out;
  for (const auto & j : joints_) {
    if (j.bus == bus_index) {
      out.push_back(j.id);
    }
  }
  return out;
}

CallbackReturn XLeRobotSystem::on_configure(const rclcpp_lifecycle::State &)
{
  for (int b = 1; b <= 2; ++b) {
    if (!bus(b).open()) {
      RCLCPP_ERROR(kLogger, "%s", bus(b).last_error().c_str());
      return CallbackReturn::ERROR;
    }
    for (const auto id : ids(b)) {
      const auto model = bus(b).model_number(id);
      if (!model || *model != kSts3215ModelNumber) {
        RCLCPP_ERROR(kLogger, "bus %d (%s): servo %d %s", b, bus(b).port().c_str(), id,
          model ? ("is model " + std::to_string(*model) + ", not STS3215").c_str() : "doesn't answer");
        return CallbackReturn::ERROR;
      }
    }
  }
  RCLCPP_INFO(kLogger, "all %zu servos answered", joints_.size());
  return CallbackReturn::SUCCESS;
}

CallbackReturn XLeRobotSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  for (auto & b : buses_) {
    b->close();
  }
  return CallbackReturn::SUCCESS;
}

bool XLeRobotSystem::check_eeprom()
{
  bool ok = true;
  for (const auto & j : joints_) {
    std::vector<uint8_t> mode;
    if (!bus(j.bus).read(j.id, reg::kOperatingMode, 1, &mode)) {
      RCLCPP_ERROR(kLogger, "%s: %s", j.name.c_str(), bus(j.bus).last_error().c_str());
      return false;
    }
    const int expected_mode = j.wheel ? 1 : 0;
    if (mode[0] != expected_mode) {
      RCLCPP_ERROR(kLogger, "%s (bus %d id %d): operating mode %d, expected %d", j.name.c_str(), j.bus, j.id, mode[0],
        expected_mode);
      ok = false;
    }
    if (j.wheel) {
      continue;
    }
    std::vector<uint8_t> pdi;
    if (!bus(j.bus).read(j.id, reg::kPCoefficient, 3, &pdi)) {
      RCLCPP_ERROR(kLogger, "%s: %s", j.name.c_str(), bus(j.bus).last_error().c_str());
      return false;
    }
    if (pdi[0] != expected_p_ || pdi[1] != expected_d_ || pdi[2] != expected_i_) {
      RCLCPP_ERROR(kLogger, "%s (bus %d id %d): P/D/I %d/%d/%d, expected %d/%d/%d", j.name.c_str(), j.bus, j.id, pdi[0],
        pdi[1], pdi[2], expected_p_, expected_d_, expected_i_);
      ok = false;
    }
  }
  if (!ok) {
    RCLCPP_ERROR(kLogger, "servo EEPROM differs from LeRobot's configure: run the LeRobot driver once "
      "(xlerobot_driver or lerobot-record), or set check_eeprom false. This plugin never writes EEPROM");
  }
  return ok;
}

bool XLeRobotSystem::read_states(double dt)
{
  for (int b = 1; b <= 2; ++b) {
    std::map<uint8_t, std::vector<uint8_t>> data;
    if (!bus(b).sync_read(reg::kPresentPosition, 4, ids(b), &data)) {   // position and velocity in one read
      RCLCPP_WARN(kLogger, "%s", bus(b).last_error().c_str());
      return false;
    }
    for (auto & j : joints_) {
      if (j.bus != b) {
        continue;
      }
      const auto & bytes = data.at(j.id);
      const int raw_position = protocol::from_word(bytes.data());
      const int raw_velocity = protocol::from_word(bytes.data() + 2);
      if (j.wheel) {
        j.velocity = wheel_raw_to_radps(raw_velocity, j.motor == "base_left_wheel");
        j.position += j.velocity * dt;   // velocity mode: integrate for diff_drive_controller's position feedback
        continue;
      }
      j.lerobot_position = lerobot_normalize(raw_position, j.calibration, j.mode);
      j.position = lerobot_to_urdf(j.lerobot_position, j.map);
      // Joint speed from the servo: steps/s -> deg/s -> URDF rad/s (sign as the joint map); grippers report 0
      j.velocity = j.map.gripper ? 0.0 : j.map.sign * (raw_velocity * 360.0 / (kResolution - 1)) * (3.14159265358979323846 / 180.0);   // LeRobot's degree scale
    }
  }
  return true;
}

bool XLeRobotSystem::read_health(int b)
{
  std::map<uint8_t, std::vector<uint8_t>> data;
  const bool ok = bus(b).sync_read(reg::kPresentLoad, kHealthLength, ids(b), &data);
  for (auto & j : joints_) {
    const auto it = data.find(j.id);
    if (j.bus != b || it == data.end()) {
      continue;
    }
    const ServoHealth h = decode_health(it->second.data());
    j.load = h.load;
    j.voltage = h.voltage;
    j.temperature = h.temperature;
    j.status = h.status;
    j.current = h.current;
  }
  if (!ok && health_failures_++ % kHealthWarnEvery == 0) {
    RCLCPP_WARN(kLogger, "health read on bus %d: %s (control reads unaffected; %d failed so far)", b,
      bus(b).last_error().c_str(), health_failures_);
  }
  return ok;
}

bool XLeRobotSystem::send_torque(bool enabled)
{
  for (int b = 1; b <= 2; ++b) {
    std::map<uint8_t, std::vector<uint8_t>> data;
    for (const auto id : ids(b)) {
      data[id] = {static_cast<uint8_t>(enabled ? 1 : 0)};
    }
    if (!bus(b).sync_write(reg::kTorqueEnable, 1, data)) {
      RCLCPP_ERROR(kLogger, "%s", bus(b).last_error().c_str());
      return false;
    }
  }
  return true;
}

bool XLeRobotSystem::stop_wheels()
{
  std::map<uint8_t, std::vector<uint8_t>> data;
  for (auto & j : joints_) {
    if (j.wheel) {
      data[j.id] = protocol::word(0);
      j.command = 0.0;
    }
  }
  return data.empty() || bus(2).sync_write(reg::kGoalVelocity, 2, data);
}

CallbackReturn XLeRobotSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (check_eeprom_ && !check_eeprom()) {
    return CallbackReturn::ERROR;
  }
  if (bus2_acceleration_ >= 0) {   // RAM, lost at power off: LeRobot's configure_motors writes it (bus 2 only)
    std::map<uint8_t, std::vector<uint8_t>> data;
    for (const auto id : ids(2)) {
      data[id] = {static_cast<uint8_t>(bus2_acceleration_)};
    }
    bus(2).sync_write(reg::kAcceleration, 1, data);
  }
  if (!read_states(0.0)) {
    return CallbackReturn::ERROR;
  }
  if (health_every_ > 0) {   // first health values right away (failure only warns)
    read_health(1);
    read_health(2);
    health_cycle_ = 0;
    health_bus_ = 1;
  }
  // Goals = present positions before torque on: nothing moves on activation
  for (int b = 1; b <= 2; ++b) {
    std::map<uint8_t, std::vector<uint8_t>> goals;
    for (auto & j : joints_) {
      if (j.bus == b && !j.wheel) {
        j.command = j.position;
        goals[j.id] = protocol::word(lerobot_unnormalize(j.lerobot_position, j.calibration, j.mode));
      }
    }
    if (!goals.empty() && !bus(b).sync_write(reg::kGoalPosition, 2, goals)) {
      return CallbackReturn::ERROR;
    }
  }
  if (!stop_wheels() || !send_torque(true)) {
    return CallbackReturn::ERROR;
  }
  consecutive_failures_ = 0;
  RCLCPP_INFO(kLogger, "torque on, holding the present pose");
  return CallbackReturn::SUCCESS;
}

CallbackReturn XLeRobotSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  bool ok = stop_wheels();
  if (disable_torque_on_deactivate_) {
    ok = send_torque(false) && ok;   // arms go limp, as xlerobot_driver on disconnect
  }
  return ok ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

CallbackReturn XLeRobotSystem::on_shutdown(const rclcpp_lifecycle::State & state)
{
  if (bus(2).is_open()) {
    on_deactivate(state);
  }
  return on_cleanup(state);
}

std::vector<hardware_interface::StateInterface> XLeRobotSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (auto & j : joints_) {
    out.emplace_back(j.name, hardware_interface::HW_IF_POSITION, &j.position);
    out.emplace_back(j.name, hardware_interface::HW_IF_VELOCITY, &j.velocity);
    if (health_every_ > 0) {
      out.emplace_back(j.name, kIfLoad, &j.load);
      out.emplace_back(j.name, kIfVoltage, &j.voltage);
      out.emplace_back(j.name, kIfTemperature, &j.temperature);
      out.emplace_back(j.name, kIfStatus, &j.status);
      out.emplace_back(j.name, kIfCurrent, &j.current);
    }
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> XLeRobotSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (auto & j : joints_) {
    out.emplace_back(j.name, j.wheel ? hardware_interface::HW_IF_VELOCITY : hardware_interface::HW_IF_POSITION, &j.command);
  }
  return out;
}

return_type XLeRobotSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (!read_states(period.seconds())) {
    return ++consecutive_failures_ > kMaxConsecutiveFailures ? return_type::ERROR : return_type::OK;
  }
  consecutive_failures_ = 0;
  // Health: one extra sync read on one bus every health_every cycles, buses alternating (each every 2x health_every);
  //   its failures never fail the control read
  if (health_every_ > 0 && ++health_cycle_ >= health_every_) {
    health_cycle_ = 0;
    read_health(health_bus_);
    health_bus_ = 3 - health_bus_;
  }
  return return_type::OK;
}

return_type XLeRobotSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  bool ok = true;
  for (int b = 1; b <= 2; ++b) {
    std::map<uint8_t, std::vector<uint8_t>> goals;
    for (const auto & j : joints_) {
      if (j.bus != b || j.wheel || std::isnan(j.command)) {
        continue;
      }
      // Step bound in LeRobot units around the last read, as xlerobot_driver's max_relative_target_degrees
      const double target = urdf_to_lerobot(j.command, j.map);
      const double bounded = std::clamp(target, j.lerobot_position - max_step_deg_, j.lerobot_position + max_step_deg_);
      goals[j.id] = protocol::word(lerobot_unnormalize(bounded, j.calibration, j.mode));
    }
    if (!goals.empty()) {
      ok = bus(b).sync_write(reg::kGoalPosition, 2, goals) && ok;
    }
  }
  double left = 0.0, right = 0.0;
  bool have_wheels = false;
  for (const auto & j : joints_) {
    if (j.wheel && !std::isnan(j.command)) {
      (j.motor == "base_left_wheel" ? left : right) = j.command;
      have_wheels = true;
    }
  }
  if (have_wheels) {
    const auto [left_raw, right_raw] = wheels_to_raw(left, right, wheel_max_raw_);
    std::map<uint8_t, std::vector<uint8_t>> data;
    for (const auto & j : joints_) {
      if (j.wheel) {
        data[j.id] = protocol::word(j.motor == "base_left_wheel" ? left_raw : right_raw);
      }
    }
    ok = bus(2).sync_write(reg::kGoalVelocity, 2, data) && ok;
  }
  return ok ? return_type::OK : return_type::ERROR;
}

}  // namespace xlerobot_hardware

PLUGINLIB_EXPORT_CLASS(xlerobot_hardware::XLeRobotSystem, hardware_interface::SystemInterface)
