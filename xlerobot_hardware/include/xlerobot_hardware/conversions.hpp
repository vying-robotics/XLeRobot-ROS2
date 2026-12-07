// Unit conversions, identical to Python stack the policies and datasets use:
//   raw ticks <-> LeRobot values   LeRobot 0.7 SerialMotorsBus._normalize / _unnormalize (degrees; gripper 0-100)
//   LeRobot values <-> URDF        xlerobot_driver (math.radians / degrees, gripper / 100) + twin_bridge (sign, offset)
//   wheel raw <-> wheel rad/s      xlerobot_2wheels _degps_to_raw / _raw_to_degps, left motor mirrored
// Same operation order as Python, so doubles round the same way (tested against LeRobot-generated values)
#pragma once

#include <string>
#include <utility>

namespace xlerobot_hardware
{

constexpr int kResolution = 4096;   // STS3215 ticks per turn

struct MotorCalibration
{
  int id{0};
  int drive_mode{0};
  int homing_offset{0};   // already in the servo (EEPROM); not used by the conversions
  int range_min{0};
  int range_max{kResolution - 1};
};

enum class NormMode { kDegrees, kRange0To100 };

double lerobot_normalize(int raw, const MotorCalibration & cal, NormMode mode);
int lerobot_unnormalize(double value, const MotorCalibration & cal, NormMode mode);

struct JointMap
{
  double sign{1.0};
  double offset{0.0};
  bool gripper{false};
  double gripper_closed{-0.37};   // URDF jaw angle at opening 0 (rad)
  double gripper_open{1.33};      // URDF jaw angle at opening 1 (rad)
};

double lerobot_to_urdf(double value, const JointMap & map);   // degrees or gripper percent -> URDF rad
double urdf_to_lerobot(double angle, const JointMap & map);   // URDF rad -> degrees or gripper percent

// Wheels: joint speed (rad/s, positive drives the robot forward) <-> Goal / Present_Velocity raw (steps/s)
// Both wheels scaled together when one exceeds max_raw, as _body_to_wheel_raw
std::pair<int, int> wheels_to_raw(double left_radps, double right_radps, int max_raw);
double wheel_raw_to_radps(int raw, bool mirrored);

}  // namespace xlerobot_hardware
