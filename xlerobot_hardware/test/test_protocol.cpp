// Feetech packets: framing, checksum, sign-magnitude, status parsing
#include <gtest/gtest.h>

#include "xlerobot_hardware/feetech_bus.hpp"

using namespace xlerobot_hardware;

TEST(Protocol, PingPacket)
{
  // Feetech documentation example: ping id 1 -> FF FF 01 02 01 FB
  EXPECT_EQ(protocol::make_packet(1, protocol::kPing, {}), (std::vector<uint8_t>{0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB}));
}

TEST(Protocol, SignMagnitude)
{
  EXPECT_EQ(protocol::encode_sign_magnitude(5), 0x0005);
  EXPECT_EQ(protocol::encode_sign_magnitude(-5), 0x8005);
  EXPECT_EQ(protocol::decode_sign_magnitude(0x8005), -5);
  EXPECT_EQ(protocol::encode_sign_magnitude(40000), 0x7FFF);   // magnitude capped
  for (int v = -3000; v <= 3000; v += 17) {
    const auto w = protocol::word(v);
    EXPECT_EQ(protocol::from_word(w.data()), v);
  }
}

TEST(Protocol, ParseStatusSkipsGarbageAndBadChecksum)
{
  auto good = protocol::make_packet(3, 0, {0x10, 0x20});   // status: error byte 0, two params
  std::vector<uint8_t> buf{0x00, 0xFF, 0x12};
  auto bad = good;
  bad.back() ^= 0xFF;
  buf.insert(buf.end(), bad.begin(), bad.end());
  buf.insert(buf.end(), good.begin(), good.end());
  size_t pos = 0;
  const auto status = protocol::parse_status(buf, pos);
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(status->id, 3);
  EXPECT_EQ(status->params, (std::vector<uint8_t>{0x10, 0x20}));
  EXPECT_EQ(pos, buf.size());
}

TEST(Protocol, ParseStatusWaitsForCompletePacket)
{
  auto packet = protocol::make_packet(2, 0, {1, 2, 3});
  std::vector<uint8_t> partial(packet.begin(), packet.end() - 2);
  size_t pos = 0;
  EXPECT_FALSE(protocol::parse_status(partial, pos).has_value());
  EXPECT_EQ(pos, 0u);
}

TEST(Protocol, DecodeHealth)
{
  // Registers 60-70 as one sync read returns them: load, voltage, temperature, (64), status, (66-68), current
  std::vector<uint8_t> bytes(kHealthLength, 0);
  const auto put16 = [&bytes](uint8_t address, uint16_t v) {
      bytes[address - reg::kPresentLoad] = v & 0xFF;
      bytes[address - reg::kPresentLoad + 1] = v >> 8;
    };
  put16(reg::kPresentLoad, 0x0400 | 250);   // direction bit 10 set: -25.0 %
  bytes[reg::kPresentVoltage - reg::kPresentLoad] = 121;
  bytes[reg::kPresentTemperature - reg::kPresentLoad] = 35;
  bytes[reg::kStatus - reg::kPresentLoad] = 0x20;   // an error bit
  put16(reg::kPresentCurrent, 20);
  auto h = decode_health(bytes.data());
  EXPECT_DOUBLE_EQ(h.load, -25.0);
  EXPECT_DOUBLE_EQ(h.voltage, 12.1);
  EXPECT_DOUBLE_EQ(h.temperature, 35.0);
  EXPECT_DOUBLE_EQ(h.status, 32.0);
  EXPECT_DOUBLE_EQ(h.current, 0.13);
  put16(reg::kPresentLoad, 1000);   // full load, positive direction
  EXPECT_DOUBLE_EQ(decode_health(bytes.data()).load, 100.0);
  EXPECT_EQ(kHealthLength, 11);
}
