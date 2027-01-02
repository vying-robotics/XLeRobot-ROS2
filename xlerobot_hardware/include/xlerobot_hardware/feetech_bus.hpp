// Feetech STS3215 serial bus: protocol packets and a blocking bus with read / write / sync read / sync write
//   Control table and encodings as LeRobot 0.7 uses them (rustypot 1.14 STS3215 definition): little-endian words,
//   positions and velocities in sign-magnitude with the sign at bit 15
//   Only RAM registers are ever written (torque, acceleration, goals); EEPROM ones (gains, mode, calibration) are read
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace xlerobot_hardware
{

namespace reg
{
constexpr uint8_t kModelNumber = 3;       // 2 bytes, read only
constexpr uint8_t kPCoefficient = 21;     // EEPROM, then D (22) and I (23): checked, never written
constexpr uint8_t kOperatingMode = 33;    // EEPROM: 0 position, 1 velocity
constexpr uint8_t kTorqueEnable = 40;     // RAM
constexpr uint8_t kAcceleration = 41;     // RAM
constexpr uint8_t kGoalPosition = 42;     // RAM, 2 bytes, sign-magnitude
constexpr uint8_t kGoalVelocity = 46;     // RAM, 2 bytes, sign-magnitude
constexpr uint8_t kPresentPosition = 56;  // 2 bytes, sign-magnitude; Present_Velocity follows at 58
constexpr uint8_t kPresentVelocity = 58;  // 2 bytes, sign-magnitude
// Health registers, read together (kPresentLoad .. kPresentCurrent + 1) at a low rate:
//   addresses as LeRobot 0.7's table, scales from Feetech's STS memory table (LeRobot reads them raw)
constexpr uint8_t kPresentLoad = 60;         // 2 bytes: 0.1 % of max torque per step, direction at bit 10
constexpr uint8_t kPresentVoltage = 62;      // 0.1 V per step (as xlerobot-tools' check_voltage.py)
constexpr uint8_t kPresentTemperature = 63;  // deg C
constexpr uint8_t kStatus = 65;              // error bits (0 = none)
constexpr uint8_t kPresentCurrent = 69;      // 2 bytes: 6.5 mA per step
}  // namespace reg

// 11 bytes, registers 60-70
constexpr uint8_t kHealthLength = reg::kPresentCurrent + 2 - reg::kPresentLoad;

// One servo's health registers in SI units and percent
struct ServoHealth
{
  double load{0.0};          // % of max torque, signed
  double voltage{0.0};       // V
  double temperature{0.0};   // deg C
  double status{0.0};        // Status error bits as a number
  double current{0.0};       // A
};

// bytes: kHealthLength bytes from register 60 on (a sync read of reg::kPresentLoad)
ServoHealth decode_health(const uint8_t * bytes);

constexpr uint16_t kSts3215ModelNumber = 777;
constexpr uint8_t kBroadcastId = 0xFE;

namespace protocol
{
constexpr uint8_t kPing = 0x01;
constexpr uint8_t kRead = 0x02;
constexpr uint8_t kWrite = 0x03;
constexpr uint8_t kSyncRead = 0x82;
constexpr uint8_t kSyncWrite = 0x83;

// 0xFF 0xFF id length instruction params checksum; length = params + 2; checksum = ~(id + length + instruction + params)
std::vector<uint8_t> make_packet(uint8_t id, uint8_t instruction, const std::vector<uint8_t> & params);

struct Status
{
  uint8_t id{0};
  uint8_t error{0};
  std::vector<uint8_t> params;
};

// First complete, valid status packet in buf from pos on; pos moves past it (or past garbage).
// nullopt when buf holds no complete packet yet
std::optional<Status> parse_status(const std::vector<uint8_t> & buf, size_t & pos);

uint16_t encode_sign_magnitude(int value, int sign_bit = 15);
int decode_sign_magnitude(uint16_t raw, int sign_bit = 15);
std::vector<uint8_t> word(int value);   // sign-magnitude, little endian
int from_word(const uint8_t * bytes);   // little endian, sign-magnitude
}  // namespace protocol

class FeetechBus
{
public:
  explicit FeetechBus(std::string port, int baudrate = 1000000, int timeout_ms = 50);
  ~FeetechBus();
  FeetechBus(const FeetechBus &) = delete;
  FeetechBus & operator=(const FeetechBus &) = delete;

  bool open();
  void close();
  bool is_open() const {return fd_ >= 0;}
  const std::string & port() const {return port_;}
  const std::string & last_error() const {return error_;}

  std::optional<uint16_t> model_number(uint8_t id);
  bool read(uint8_t id, uint8_t address, uint8_t length, std::vector<uint8_t> * data);
  bool write(uint8_t id, uint8_t address, const std::vector<uint8_t> & data);
  // Broadcast, no reply: same length of data for every id
  bool sync_write(uint8_t address, uint8_t length, const std::map<uint8_t, std::vector<uint8_t>> & data);
  // Every id answers with its own status packet; false if any is missing (data still holds the others)
  bool sync_read(
    uint8_t address, uint8_t length, const std::vector<uint8_t> & ids,
    std::map<uint8_t, std::vector<uint8_t>> * data);

private:
  bool send(const std::vector<uint8_t> & packet);
  // Collects status packets until every id in `ids` answered with `length` bytes or timeout
  bool receive(const std::vector<uint8_t> & sent, const std::vector<uint8_t> & ids, size_t length,
    std::map<uint8_t, protocol::Status> * replies);

  std::string port_;
  int baudrate_;
  int timeout_ms_;
  int fd_{-1};
  std::string error_;
};

}  // namespace xlerobot_hardware
