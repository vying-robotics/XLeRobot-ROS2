// XLeRobotSystem through its lifecycle on two fake buses (pseudo-terminals): init, configure (ping), activate
//   (EEPROM check, goals = present, torque on), read / write in URDF units, step bound, wheels, deactivate,
//   servo health (extra state interfaces, read at a low rate on alternating buses)
//   Calibration and joint map come from the fixture (the robot's LeRobot calibration and twin_bridge.yaml)
#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>

#include "fake_servo.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "xlerobot_hardware/xlerobot_system.hpp"

using namespace xlerobot_hardware;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;

namespace
{
const std::vector<std::string> kSides = {"left", "right"};
const std::vector<std::string> kMotors = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll",
  "gripper"};
const std::vector<std::string> kUrdf = {"Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw"};

nlohmann::json fixture()
{
  std::ifstream f(std::string(FIXTURES) + "/conversions.json");
  return nlohmann::json::parse(f);
}

hardware_interface::ComponentInfo joint(const std::string & name, const std::string & command, int bus, int id,
  const std::string & motor)
{
  hardware_interface::ComponentInfo c;
  c.name = name;
  c.type = "joint";
  hardware_interface::InterfaceInfo cmd;
  cmd.name = command;
  c.command_interfaces.push_back(cmd);
  for (const auto & s : {HW_IF_POSITION, HW_IF_VELOCITY}) {
    hardware_interface::InterfaceInfo state;
    state.name = s;
    c.state_interfaces.push_back(state);
  }
  c.parameters = {{"bus", std::to_string(bus)}, {"id", std::to_string(id)}, {"motor", motor}};
  return c;
}

class SystemTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    fx_ = fixture();
    dir_ = ::testing::TempDir();
    calibration_file_ = dir_ + "/xlerobot_calibration.json";
    std::ofstream(calibration_file_) << fx_["calibration"].dump();
    const auto & jm = fx_["joint_map"];
    joint_map_file_ = dir_ + "/twin_bridge.yaml";
    std::ofstream yaml(joint_map_file_);
    yaml << "twin_bridge:\n  ros__parameters:\n    swap_sides: false\n    signs: " << jm["signs"].dump()
         << "\n    offsets: " << jm["offsets"].dump() << "\n    gripper_closed: " << jm["gripper_closed"]
         << "\n    gripper_open: " << jm["gripper_open"] << "\n";
    yaml.close();

    bus1_ = std::make_unique<test::FakeServoBus>(std::vector<uint8_t>{1, 2, 3, 4, 5, 6});
    bus2_ = std::make_unique<test::FakeServoBus>(std::vector<uint8_t>{1, 2, 3, 4, 5, 6, 9, 10});
    // Servo state as LeRobot's configure leaves it: position mode, P/D/I 16/43/0 on the arms, velocity mode wheels
    for (auto * fake : {bus1_.get(), bus2_.get()}) {
      for (uint8_t id = 1; id <= 6; ++id) {
        fake->set(id, reg::kPCoefficient, 16);
        fake->set(id, reg::kPCoefficient + 1, 43);
        fake->set(id, reg::kPCoefficient + 2, 0);
      }
    }
    for (uint8_t id : {9, 10}) {
      bus2_->set(id, reg::kOperatingMode, 1);
    }
    // Arms resting at each motor's mid range plus a little, so positions differ per joint
    for (size_t s = 0; s < 2; ++s) {
      auto * fake = s ? bus2_.get() : bus1_.get();
      for (size_t m = 0; m < kMotors.size(); ++m) {
        const auto & c = fx_["calibration"][kSides[s] + "_arm_" + kMotors[m]];
        fake->set_word(static_cast<uint8_t>(m + 1), reg::kPresentPosition,
          (c["range_min"].get<int>() + c["range_max"].get<int>()) / 2 + 37 * static_cast<int>(m));
      }
    }

    info_.name = "XLeRobotSystem";
    info_.type = "system";
    info_.hardware_plugin_name = "xlerobot_hardware/XLeRobotSystem";
    info_.hardware_parameters = {{"port1", bus1_->slave_name()}, {"port2", bus2_->slave_name()},
      {"timeout_ms", "30"}, {"calibration_file", calibration_file_}, {"joint_map_file", joint_map_file_},
      {"max_step_deg", "15.0"}, {"expected_pid", "16,43,0"}, {"check_eeprom", "true"}};
    for (size_t s = 0; s < 2; ++s) {
      for (size_t m = 0; m < kMotors.size(); ++m) {
        info_.joints.push_back(joint(kUrdf[m] + (s ? "_R" : "_L"), HW_IF_POSITION, static_cast<int>(s + 1),
          static_cast<int>(m + 1), kSides[s] + "_arm_" + kMotors[m]));
      }
    }
    info_.joints.push_back(joint("left_wheel_joint", HW_IF_VELOCITY, 2, 9, "base_left_wheel"));
    info_.joints.push_back(joint("right_wheel_joint", HW_IF_VELOCITY, 2, 10, "base_right_wheel"));
  }

  CallbackReturn init()
  {
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = info_;
    return system_.on_init(params);
  }

  void bring_up()
  {
    ASSERT_EQ(init(), CallbackReturn::SUCCESS);
    ASSERT_EQ(system_.on_configure(state_), CallbackReturn::SUCCESS);
    ASSERT_EQ(system_.on_activate(state_), CallbackReturn::SUCCESS);
    states_ = system_.export_state_interfaces();
    commands_ = system_.export_command_interfaces();
  }

  // URDF value the Python stack (LeRobot normalize + driver + twin_bridge) gives for a raw position
  double expected_urdf(const std::string & motor, int raw)
  {
    const auto & m = fx_["motors"][motor];
    for (size_t i = 0; i < m["raws"].size(); ++i) {
      if (m["raws"][i].get<int>() == raw) {
        return m["urdf"][i].get<double>();
      }
    }
    return std::nan("");
  }

  hardware_interface::CommandInterface & command(const std::string & name)
  {
    for (auto & c : commands_) {
      if (c.get_prefix_name() == name) {
        return c;
      }
    }
    throw std::runtime_error("no command interface for " + name);
  }

  const ServoJoint & state(const std::string & name)
  {
    for (const auto & j : system_.joints()) {
      if (j.name == name) {
        return j;
      }
    }
    throw std::runtime_error("no joint " + name);
  }

  nlohmann::json fx_;
  std::string dir_, calibration_file_, joint_map_file_;
  std::unique_ptr<test::FakeServoBus> bus1_, bus2_;
  hardware_interface::HardwareInfo info_;
  XLeRobotSystem system_;
  rclcpp_lifecycle::State state_;
  std::vector<hardware_interface::StateInterface> states_;
  std::vector<hardware_interface::CommandInterface> commands_;
};
}  // namespace

TEST_F(SystemTest, InitRejectsMissingCalibration)
{
  info_.hardware_parameters["calibration_file"] = dir_ + "/missing.json";
  EXPECT_EQ(init(), CallbackReturn::ERROR);
}

TEST_F(SystemTest, InitRejectsUnknownJoint)
{
  info_.joints.push_back(joint("Extra", HW_IF_POSITION, 1, 7, "head_motor_1"));   // not one of the twin's arm joints
  EXPECT_EQ(init(), CallbackReturn::ERROR);
}

TEST_F(SystemTest, ConfigureFailsWhenServoMissing)
{
  bus1_ = std::make_unique<test::FakeServoBus>(std::vector<uint8_t>{1, 2, 3, 4, 5});   // left gripper unplugged
  info_.hardware_parameters["port1"] = bus1_->slave_name();
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  EXPECT_EQ(system_.on_configure(state_), CallbackReturn::ERROR);
}

TEST_F(SystemTest, ActivateHoldsPresentPoseAndNeverWritesEeprom)
{
  bring_up();
  EXPECT_EQ(states_.size(), 98u);   // 14 joints x (position, velocity + 5 health interfaces, on by default)
  EXPECT_EQ(commands_.size(), 14u);
  EXPECT_FALSE(bus1_->any_eeprom_write());
  EXPECT_FALSE(bus2_->any_eeprom_write());
  for (uint8_t id = 1; id <= 6; ++id) {
    EXPECT_EQ(bus1_->get(id, reg::kTorqueEnable), 1);
    EXPECT_EQ(bus1_->get_word(id, reg::kGoalPosition), bus1_->get_word(id, reg::kPresentPosition)) << int(id);
    EXPECT_EQ(bus2_->get_word(id, reg::kGoalPosition), bus2_->get_word(id, reg::kPresentPosition)) << int(id);
  }
  EXPECT_EQ(bus2_->get(9, reg::kAcceleration), 254);   // LeRobot's configure_motors value on bus 2
}

TEST_F(SystemTest, ActivateRefusesWrongEeprom)
{
  bus2_->set(3, reg::kPCoefficient, 32);   // factory P: LeRobot's configure never ran
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_EQ(system_.on_configure(state_), CallbackReturn::SUCCESS);
  EXPECT_EQ(system_.on_activate(state_), CallbackReturn::ERROR);
  EXPECT_FALSE(bus2_->any_eeprom_write());
}

TEST_F(SystemTest, ReadMatchesPythonStack)
{
  bring_up();
  ASSERT_EQ(system_.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)), hardware_interface::return_type::OK);
  for (size_t s = 0; s < 2; ++s) {
    auto * fake = s ? bus2_.get() : bus1_.get();
    for (size_t m = 0; m < kMotors.size(); ++m) {
      const std::string motor = kSides[s] + "_arm_" + kMotors[m];
      const int raw = fake->get_word(static_cast<uint8_t>(m + 1), reg::kPresentPosition);
      const double want = expected_urdf(motor, raw);
      const auto & j = state(kUrdf[m] + (s ? "_R" : "_L"));
      if (!std::isnan(want)) {   // raw in the fixture's grid: bit-exact
        EXPECT_EQ(j.position, want) << motor << " raw " << raw;
      }
      EXPECT_NEAR(j.position, lerobot_to_urdf(lerobot_normalize(raw, j.calibration, j.mode), j.map), 1e-12);
    }
  }
}

TEST_F(SystemTest, WriteMovesArmWithinStepBound)
{
  bring_up();
  const auto & j = state("Elbow_R");
  const double start_deg = j.lerobot_position;
  // Small move (5 deg): goes through as LeRobot would send it
  ASSERT_TRUE(command("Elbow_R").set_value(lerobot_to_urdf(start_deg + 5.0, j.map)));
  ASSERT_EQ(system_.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)), hardware_interface::return_type::OK);
  usleep(20000);
  // +-1 tick: the URDF round trip can land either side of int()'s truncation
  EXPECT_NEAR(bus2_->get_word(3, reg::kGoalPosition), lerobot_unnormalize(start_deg + 5.0, j.calibration, j.mode), 1);
  // Large jump (40 deg) from the last read: clamped to +15 deg
  ASSERT_EQ(system_.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)), hardware_interface::return_type::OK);
  const double now_deg = state("Elbow_R").lerobot_position;
  ASSERT_TRUE(command("Elbow_R").set_value(lerobot_to_urdf(now_deg + 40.0, j.map)));
  ASSERT_EQ(system_.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)), hardware_interface::return_type::OK);
  usleep(20000);
  EXPECT_NEAR(bus2_->get_word(3, reg::kGoalPosition), lerobot_unnormalize(now_deg + 15.0, j.calibration, j.mode), 1);
  EXPECT_FALSE(bus2_->any_eeprom_write());
}

TEST_F(SystemTest, WheelsAsPluginAndStopOnDeactivate)
{
  bring_up();
  ASSERT_TRUE(command("left_wheel_joint").set_value(2.0));    // rad/s, forward
  ASSERT_TRUE(command("right_wheel_joint").set_value(3.0));
  ASSERT_EQ(system_.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)), hardware_interface::return_type::OK);
  usleep(20000);
  const auto [left_raw, right_raw] = wheels_to_raw(2.0, 3.0, 3000);
  EXPECT_EQ(bus2_->get_word(9, reg::kGoalVelocity), left_raw);
  EXPECT_EQ(bus2_->get_word(10, reg::kGoalVelocity), right_raw);
  EXPECT_LT(left_raw, 0);   // left motor mirrored
  ASSERT_EQ(system_.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)), hardware_interface::return_type::OK);
  EXPECT_NEAR(state("left_wheel_joint").velocity, 2.0, 0.01);   // within one raw step
  EXPECT_NEAR(state("right_wheel_joint").velocity, 3.0, 0.01);

  ASSERT_EQ(system_.on_deactivate(state_), CallbackReturn::SUCCESS);
  usleep(20000);
  EXPECT_EQ(bus2_->get_word(9, reg::kGoalVelocity), 0);
  EXPECT_EQ(bus2_->get_word(10, reg::kGoalVelocity), 0);
  EXPECT_EQ(bus1_->get(1, reg::kTorqueEnable), 0);
}

TEST_F(SystemTest, HealthOffExportsOnlyPositionAndVelocity)
{
  info_.hardware_parameters["health_every"] = "0";
  bring_up();
  EXPECT_EQ(states_.size(), 28u);
  EXPECT_TRUE(std::isnan(state("Elbow_L").voltage));
}

TEST_F(SystemTest, HealthOnActivateThenEveryNCyclesAlternatingBuses)
{
  info_.hardware_parameters["health_every"] = "2";
  for (uint8_t id = 1; id <= 6; ++id) {
    bus1_->set(id, reg::kPresentVoltage, 121);
    bus2_->set(id, reg::kPresentVoltage, 122);
  }
  for (uint8_t id : {9, 10}) {
    bus2_->set(id, reg::kPresentVoltage, 122);
  }
  bus1_->set(3, reg::kPresentLoad, 0xFA);       // 250 ...
  bus1_->set(3, reg::kPresentLoad + 1, 0x04);   // ... with direction bit 10: -25.0 %
  bus1_->set(3, reg::kPresentTemperature, 35);
  bus1_->set(3, reg::kPresentCurrent, 20);      // 0.13 A
  bring_up();
  EXPECT_EQ(states_.size(), 98u);
  int health = 0;
  for (const auto & s : states_) {
    health += s.get_prefix_name() == "Elbow_L" && s.get_interface_name() != HW_IF_POSITION &&
      s.get_interface_name() != HW_IF_VELOCITY;
  }
  EXPECT_EQ(health, 5);
  // Activate reads both buses' health
  EXPECT_DOUBLE_EQ(state("Elbow_L").voltage, 12.1);
  EXPECT_DOUBLE_EQ(state("Elbow_L").load, -25.0);
  EXPECT_DOUBLE_EQ(state("Elbow_L").temperature, 35.0);
  EXPECT_DOUBLE_EQ(state("Elbow_L").current, 0.13);
  EXPECT_DOUBLE_EQ(state("Elbow_L").status, 0.0);
  EXPECT_DOUBLE_EQ(state("left_wheel_joint").voltage, 12.2);
  // Then every 2nd read, buses alternating: bus 1 on read 2, bus 2 on read 4
  bus1_->set(3, reg::kPresentVoltage, 118);
  bus2_->set(3, reg::kPresentVoltage, 117);
  const auto read = [this] {return system_.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.02));};
  ASSERT_EQ(read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(state("Elbow_L").voltage, 12.1);
  ASSERT_EQ(read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(state("Elbow_L").voltage, 11.8);
  EXPECT_DOUBLE_EQ(state("Elbow_R").voltage, 12.2);
  ASSERT_EQ(read(), hardware_interface::return_type::OK);
  ASSERT_EQ(read(), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(state("Elbow_R").voltage, 11.7);
  EXPECT_FALSE(bus1_->any_eeprom_write());
}
