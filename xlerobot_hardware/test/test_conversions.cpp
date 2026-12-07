// C++ conversions against values the Python stack produced (test/generate_fixture.py: LeRobot 0.7.0 normalize /
//   unnormalize on the robot's calibration, xlerobot_driver + twin_bridge, xlerobot_2wheels wheel functions)
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>

#include "xlerobot_hardware/conversions.hpp"

using namespace xlerobot_hardware;

namespace
{
nlohmann::json fixture()
{
  std::ifstream f(std::string(FIXTURES) + "/conversions.json");
  return nlohmann::json::parse(f);
}

MotorCalibration calibration(const nlohmann::json & c)
{
  return {c["id"].get<int>(), c["drive_mode"].get<int>(), c["homing_offset"].get<int>(), c["range_min"].get<int>(),
    c["range_max"].get<int>()};
}

const std::vector<std::string> kArm = {
  "Rotation_L", "Pitch_L", "Elbow_L", "Wrist_Pitch_L", "Wrist_Roll_L", "Jaw_L",
  "Rotation_R", "Pitch_R", "Elbow_R", "Wrist_Pitch_R", "Wrist_Roll_R", "Jaw_R"};
}  // namespace

TEST(Conversions, MatchLeRobotAndTwinExactly)
{
  const auto fx = fixture();
  const auto & jm = fx["joint_map"];
  int checked = 0;
  for (const auto & [motor, m] : fx["motors"].items()) {
    const bool gripper = motor.find("gripper") != std::string::npos;
    const auto mode = gripper ? NormMode::kRange0To100 : NormMode::kDegrees;
    const auto cal = calibration(fx["calibration"][motor]);
    const auto k = static_cast<size_t>(std::find(kArm.begin(), kArm.end(), m["joint"].get<std::string>()) - kArm.begin());
    JointMap map{jm["signs"][k].get<double>(), jm["offsets"][k].get<double>(), gripper,
      jm["gripper_closed"].get<double>(), jm["gripper_open"].get<double>()};
    for (size_t i = 0; i < m["raws"].size(); ++i) {
      const double norm = lerobot_normalize(m["raws"][i].get<int>(), cal, mode);
      EXPECT_EQ(norm, m["normalized"][i].get<double>()) << motor << " raw " << m["raws"][i];   // bit-exact
      EXPECT_EQ(lerobot_to_urdf(norm, map), m["urdf"][i].get<double>()) << motor << " raw " << m["raws"][i];
      ++checked;
    }
    for (size_t i = 0; i < m["values"].size(); ++i) {
      EXPECT_EQ(lerobot_unnormalize(m["values"][i].get<double>(), cal, mode), m["unnormalized"][i].get<int>())
        << motor << " value " << m["values"][i];
      ++checked;
    }
  }
  EXPECT_GT(checked, 6000);
}

TEST(Conversions, UrdfRoundTrip)
{
  const auto fx = fixture();
  const auto & jm = fx["joint_map"];
  for (size_t k = 0; k < kArm.size(); ++k) {
    const bool gripper = kArm[k].rfind("Jaw", 0) == 0;
    JointMap map{jm["signs"][k].get<double>(), jm["offsets"][k].get<double>(), gripper,
      jm["gripper_closed"].get<double>(), jm["gripper_open"].get<double>()};
    for (double v = gripper ? 0.0 : -170.0; v <= (gripper ? 100.0 : 170.0); v += 0.37) {
      EXPECT_NEAR(urdf_to_lerobot(lerobot_to_urdf(v, map), map), v, 1e-9) << kArm[k];
    }
  }
}

TEST(Conversions, WheelsMatchPlugin)
{
  const auto fx = fixture();
  for (const auto & p : fx["wheels"]["to_raw"]) {
    const auto [left, right] = wheels_to_raw(p[0].get<double>(), p[1].get<double>(), 3000);
    EXPECT_EQ(left, p[2].get<int>()) << p;
    EXPECT_EQ(right, p[3].get<int>()) << p;
  }
  for (const auto & p : fx["wheels"]["raw_to_degps"]) {
    const double degps = p[1].get<double>();
    EXPECT_DOUBLE_EQ(wheel_raw_to_radps(p[0].get<int>(), false), degps * (M_PI / 180.0));
    EXPECT_DOUBLE_EQ(wheel_raw_to_radps(p[0].get<int>(), true), -degps * (M_PI / 180.0));
  }
}
