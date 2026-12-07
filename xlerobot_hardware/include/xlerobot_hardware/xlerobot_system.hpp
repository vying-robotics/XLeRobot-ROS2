// XLeRobot servos as a ros2_control system:
//   both arms (position) and two wheels (velocity) on two Feetech buses
//   Joints, interfaces, and controllers are the twin's (xlerobot_description/urdf/xlerobot_ros2_control.xacro)
//   Units match Python stack exactly (conversions.hpp), so policies, datasets ,and twin see the same angles
//   Never writes EEPROM: gains and operating modes set by LeRobot's configure are checked on activate instead
#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "xlerobot_hardware/conversions.hpp"
#include "xlerobot_hardware/feetech_bus.hpp"

namespace xlerobot_hardware
{

using hardware_interface::return_type;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

struct ServoJoint
{
  std::string name;        // URDF joint
  std::string motor;       // LeRobot motor (calibration key)
  int bus{1};              // 1 or 2
  uint8_t id{0};
  bool wheel{false};
  MotorCalibration calibration;
  NormMode mode{NormMode::kDegrees};
  JointMap map;
  // ros2_control interfaces (URDF units: rad, rad/s)
  double position{0.0};
  double velocity{0.0};
  double command{0.0};
  // last read, LeRobot units (degrees / percent), for the step bound
  double lerobot_position{0.0};
};

class XLeRobotSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(XLeRobotSystem)

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  const std::vector<ServoJoint> & joints() const {return joints_;}   // for tests

private:
  FeetechBus & bus(int index) {return *buses_.at(index - 1);}
  std::vector<uint8_t> ids(int bus_index) const;
  bool check_eeprom();
  bool read_states(double dt);
  bool send_torque(bool enabled);
  bool stop_wheels();

  std::vector<ServoJoint> joints_;
  std::vector<std::unique_ptr<FeetechBus>> buses_;
  double max_step_deg_{15.0};
  int wheel_max_raw_{3000};
  int expected_p_{16}, expected_d_{43}, expected_i_{0};
  bool check_eeprom_{true};
  int bus2_acceleration_{254};
  bool disable_torque_on_deactivate_{true};
  int consecutive_failures_{0};
};

}  // namespace xlerobot_hardware
