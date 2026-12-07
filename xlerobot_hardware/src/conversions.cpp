// Unit conversions identical to LeRobot / xlerobot_driver / twin_bridge / xlerobot_2wheels (see conversions.hpp)
#include "xlerobot_hardware/conversions.hpp"

#include <algorithm>
#include <cmath>

namespace xlerobot_hardware
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;   // CPython math.radians
constexpr double kRadToDeg = 180.0 / kPi;   // CPython math.degrees
constexpr double kStepsPerDeg = 4096.0 / 360.0;   // xlerobot_2wheels

// Python int(): truncate toward zero
int py_int(double x) {return static_cast<int>(std::trunc(x));}

// Python round(): half to even
int py_round(double x) {return static_cast<int>(std::nearbyint(x));}

int degps_to_raw(double degps)   // _degps_to_raw
{
  const double speed_in_steps = degps * kStepsPerDeg;
  const int speed_int = py_round(speed_in_steps);
  return std::clamp(speed_int, -0x8000, 0x7FFF);
}
}  // namespace

double lerobot_normalize(int raw, const MotorCalibration & cal, NormMode mode)
{
  const double min = cal.range_min;
  const double max = cal.range_max;
  if (mode == NormMode::kDegrees) {   // no bounding and no drive mode in DEGREES
    const double mid = (min + max) / 2;
    const int max_res = kResolution - 1;
    return (raw - mid) * 360 / max_res;
  }
  const double bounded = std::min(max, std::max(min, static_cast<double>(raw)));
  const double norm = ((bounded - min) / (max - min)) * 100;
  return cal.drive_mode ? 100 - norm : norm;
}

int lerobot_unnormalize(double value, const MotorCalibration & cal, NormMode mode)
{
  const double min = cal.range_min;
  const double max = cal.range_max;
  if (mode == NormMode::kDegrees) {
    const double mid = (min + max) / 2;
    const int max_res = kResolution - 1;
    return py_int((value * max_res / 360) + mid);
  }
  if (cal.drive_mode) {
    value = 100 - value;
  }
  const double bounded = std::min(100.0, std::max(0.0, value));
  return py_int((bounded / 100) * (max - min) + min);
}

double lerobot_to_urdf(double value, const JointMap & map)
{
  if (map.gripper) {
    const double ros = std::min(1.0, std::max(0.0, value / 100.0));   // xlerobot_driver hardware_to_ros_position
    const double opening = std::min(1.0, std::max(0.0, ros));          // twin_bridge to_twin
    return map.gripper_closed + opening * (map.gripper_open - map.gripper_closed);
  }
  return map.sign * (value * kDegToRad) + map.offset;
}

double urdf_to_lerobot(double angle, const JointMap & map)
{
  if (map.gripper) {
    const double opening = (angle - map.gripper_closed) / (map.gripper_open - map.gripper_closed);
    return std::min(100.0, std::max(0.0, opening * 100.0));   // xlerobot_driver ros_to_hardware_position
  }
  return ((angle - map.offset) / map.sign) * kRadToDeg;
}

std::pair<int, int> wheels_to_raw(double left_radps, double right_radps, int max_raw)
{
  // _body_to_wheel_raw after its kinematics: left motor mirrored, rad/s -> deg/s, scale both to max_raw, round
  double left_degps = -left_radps * (180.0 / kPi);
  double right_degps = right_radps * (180.0 / kPi);
  const double max_raw_computed = std::max(std::abs(left_degps) * kStepsPerDeg, std::abs(right_degps) * kStepsPerDeg);
  if (max_raw_computed > max_raw) {
    const double scale = max_raw / max_raw_computed;
    left_degps = left_degps * scale;
    right_degps = right_degps * scale;
  }
  return {degps_to_raw(left_degps), degps_to_raw(right_degps)};
}

double wheel_raw_to_radps(int raw, bool mirrored)
{
  const double degps = (mirrored ? -1.0 : 1.0) * (raw / kStepsPerDeg);   // _raw_to_degps, mirrored for the left
  return degps * (kPi / 180.0);
}

}  // namespace xlerobot_hardware
