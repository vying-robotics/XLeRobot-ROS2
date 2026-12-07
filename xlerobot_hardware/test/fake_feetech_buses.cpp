// Two fake XLeRobot servo buses for running ros2_control without servos (test/cm_smoke.sh)
//   fake_feetech_buses <port1 symlink> <port2 symlink>: servos configured as LeRobot's configure leaves them,
//   arms at mid range; runs until killed
#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>

#include "fake_servo.hpp"

namespace
{
std::atomic<bool> g_run{true};
void on_signal(int) {g_run = false;}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::fprintf(stderr, "usage: %s <port1 symlink> <port2 symlink>\n", argv[0]);
    return 2;
  }
  using xlerobot_hardware::test::FakeServoBus;
  namespace reg = xlerobot_hardware::reg;
  std::ifstream f(std::string(FIXTURES) + "/conversions.json");
  const auto calibration = nlohmann::json::parse(f)["calibration"];
  FakeServoBus bus1({1, 2, 3, 4, 5, 6});
  FakeServoBus bus2({1, 2, 3, 4, 5, 6, 9, 10});
  const char * motors[] = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};
  for (int s = 0; s < 2; ++s) {
    auto & bus = s ? bus2 : bus1;
    for (uint8_t id = 1; id <= 6; ++id) {
      bus.set(id, reg::kPCoefficient, 16);
      bus.set(id, reg::kPCoefficient + 1, 43);
      const auto & c = calibration[std::string(s ? "right" : "left") + "_arm_" + motors[id - 1]];
      bus.set_word(id, reg::kPresentPosition, (c["range_min"].get<int>() + c["range_max"].get<int>()) / 2);
    }
  }
  bus2.set(9, reg::kOperatingMode, 1);
  bus2.set(10, reg::kOperatingMode, 1);

  for (int k = 0; k < 2; ++k) {
    unlink(argv[k + 1]);
    if (symlink((k ? bus2 : bus1).slave_name().c_str(), argv[k + 1]) != 0) {
      std::perror("symlink");
      return 1;
    }
  }
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);
  std::printf("fake buses: %s -> %s, %s -> %s\n", argv[1], bus1.slave_name().c_str(), argv[2],
    bus2.slave_name().c_str());
  std::fflush(stdout);
  while (g_run) {
    usleep(100000);
  }
  unlink(argv[1]);
  unlink(argv[2]);
  return 0;
}
