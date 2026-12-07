// FeetechBus end to end against the fake servo bus (pseudo-terminal)
#include <gtest/gtest.h>

#include "fake_servo.hpp"
#include "xlerobot_hardware/feetech_bus.hpp"

using namespace xlerobot_hardware;

TEST(FakeBus, ModelNumberReadWrite)
{
  test::FakeServoBus fake({1, 2, 9});
  FeetechBus bus(fake.slave_name());
  ASSERT_TRUE(bus.open()) << bus.last_error();
  EXPECT_EQ(bus.model_number(2), kSts3215ModelNumber);
  EXPECT_FALSE(bus.model_number(5).has_value());   // no such servo: timeout
  EXPECT_TRUE(bus.write(1, reg::kTorqueEnable, {1}));
  EXPECT_EQ(fake.get(1, reg::kTorqueEnable), 1);
}

TEST(FakeBus, SyncReadWrite)
{
  test::FakeServoBus fake({1, 2, 3});
  for (uint8_t id = 1; id <= 3; ++id) {
    fake.set(id, reg::kTorqueEnable, 1);
  }
  FeetechBus bus(fake.slave_name());
  ASSERT_TRUE(bus.open());
  ASSERT_TRUE(bus.sync_write(reg::kGoalPosition, 2, {{1, protocol::word(100)}, {2, protocol::word(2048)},
    {3, protocol::word(-7)}}));
  std::map<uint8_t, std::vector<uint8_t>> data;
  for (int attempt = 0; attempt < 50 && fake.get_word(3, reg::kPresentPosition) != -7; ++attempt) {
    usleep(1000);
  }
  ASSERT_TRUE(bus.sync_read(reg::kPresentPosition, 4, {1, 2, 3}, &data)) << bus.last_error();
  EXPECT_EQ(protocol::from_word(data[1].data()), 100);
  EXPECT_EQ(protocol::from_word(data[2].data()), 2048);
  EXPECT_EQ(protocol::from_word(data[3].data()), -7);
  EXPECT_FALSE(bus.sync_read(reg::kPresentPosition, 2, {1, 4}, &data));   // id 4 missing
  EXPECT_EQ(data.size(), 1u);
}

TEST(FakeBus, EchoingAdapter)
{
  // Half-duplex adapter that hears its own transmission: the echo is skipped, replies still parse
  test::FakeServoBus fake({1, 2}, true);
  FeetechBus bus(fake.slave_name());
  ASSERT_TRUE(bus.open());
  EXPECT_EQ(bus.model_number(1), kSts3215ModelNumber);
  EXPECT_TRUE(bus.write(2, reg::kTorqueEnable, {1}));   // reply shorter than the packet
  std::map<uint8_t, std::vector<uint8_t>> data;
  EXPECT_TRUE(bus.sync_read(reg::kPresentPosition, 4, {1, 2}, &data)) << bus.last_error();
}
