// Fake Feetech STS3215 bus on a pseudo-terminal, for tests without servos
//   FeetechBus opens slave_name(); this side answers like the servos (read, write, sync read / write, register memory)
//   With torque on, Goal_Position goes straight to Present_Position and Goal_Velocity to Present_Velocity
//   echo: send every received byte back first, as half-duplex adapters that hear their own transmission
#pragma once

#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "xlerobot_hardware/feetech_bus.hpp"

namespace xlerobot_hardware::test
{

class FakeServoBus
{
public:
  explicit FakeServoBus(const std::vector<uint8_t> & ids, bool echo = false)
  : echo_(echo)
  {
    char name[256];
    if (openpty(&master_, &slave_, name, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    termios tty{};
    tcgetattr(slave_, &tty);
    cfmakeraw(&tty);
    tcsetattr(slave_, TCSANOW, &tty);
    slave_name_ = name;
    for (auto id : ids) {
      auto & r = regs_[id];
      r.fill(0);
      r[reg::kModelNumber] = kSts3215ModelNumber & 0xFF;
      r[reg::kModelNumber + 1] = kSts3215ModelNumber >> 8;
    }
    thread_ = std::thread([this] {loop();});
  }

  ~FakeServoBus()
  {
    running_ = false;
    thread_.join();
    close(master_);
    close(slave_);
  }

  const std::string & slave_name() const {return slave_name_;}

  void set(uint8_t id, uint8_t address, uint8_t value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    regs_.at(id)[address] = value;
  }
  void set_word(uint8_t id, uint8_t address, int value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto bytes = protocol::word(value);
    regs_.at(id)[address] = bytes[0];
    regs_.at(id)[address + 1] = bytes[1];
  }
  uint8_t get(uint8_t id, uint8_t address)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return regs_.at(id)[address];
  }
  int get_word(uint8_t id, uint8_t address)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return protocol::from_word(&regs_.at(id)[address]);
  }
  int writes(uint8_t address)   // single and sync writes seen at this address (any id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return writes_[address];
  }
  bool any_eeprom_write()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & [address, n] : writes_) {
      if (address < reg::kTorqueEnable && n > 0) {
        return true;
      }
    }
    return false;
  }

private:
  void reply(uint8_t id, const std::vector<uint8_t> & params)
  {
    std::vector<uint8_t> out{0xFF, 0xFF, id, static_cast<uint8_t>(params.size() + 2), 0};
    unsigned sum = id + out[3];
    for (auto p : params) {
      out.push_back(p);
      sum += p;
    }
    out.push_back(static_cast<uint8_t>(~sum & 0xFF));
    (void)!::write(master_, out.data(), out.size());
  }

  void store(uint8_t id, uint8_t address, const uint8_t * data, size_t n)
  {
    auto & r = regs_[id];
    for (size_t i = 0; i < n; ++i) {
      r[address + i] = data[i];
    }
    ++writes_[address];
    if (r[reg::kTorqueEnable]) {
      r[reg::kPresentPosition] = r[reg::kGoalPosition];
      r[reg::kPresentPosition + 1] = r[reg::kGoalPosition + 1];
      r[reg::kPresentVelocity] = r[reg::kGoalVelocity];
      r[reg::kPresentVelocity + 1] = r[reg::kGoalVelocity + 1];
    }
  }

  void handle(const protocol::Status & packet)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint8_t instruction = packet.error;   // parse_status puts the 5th byte there
    const auto & p = packet.params;
    const bool known = regs_.count(packet.id) > 0;
    if (instruction == protocol::kRead && known && p.size() == 2 && p[0] + p[1] <= kRegisters) {
      const auto & r = regs_[packet.id];
      reply(packet.id, std::vector<uint8_t>(r.begin() + p[0], r.begin() + p[0] + p[1]));
    } else if (instruction == protocol::kWrite && known && !p.empty() && p[0] + p.size() - 1 <= kRegisters) {
      store(packet.id, p[0], p.data() + 1, p.size() - 1);
      reply(packet.id, {});
    } else if (instruction == protocol::kPing && known) {
      reply(packet.id, {});
    } else if (instruction == protocol::kSyncWrite && p.size() >= 2 && p[0] + p[1] <= kRegisters) {
      const uint8_t address = p[0], length = p[1];
      for (size_t i = 2; i + length < p.size(); i += length + 1) {   // id at i, its bytes at i + 1 .. i + length
        if (regs_.count(p[i])) {
          store(p[i], address, p.data() + i + 1, length);
        }
      }
    } else if (instruction == protocol::kSyncRead && p.size() >= 2 && p[0] + p[1] <= kRegisters) {
      for (size_t i = 2; i < p.size(); ++i) {
        if (regs_.count(p[i])) {
          const auto & r = regs_[p[i]];
          reply(p[i], std::vector<uint8_t>(r.begin() + p[0], r.begin() + p[0] + p[1]));
        }
      }
    }
  }

  void loop()
  {
    std::vector<uint8_t> buf;
    while (running_) {
      pollfd pfd{master_, POLLIN, 0};
      if (poll(&pfd, 1, 10) <= 0) {
        continue;
      }
      uint8_t chunk[512];
      const ssize_t n = ::read(master_, chunk, sizeof(chunk));
      if (n <= 0) {
        continue;
      }
      if (echo_) {
        (void)!::write(master_, chunk, static_cast<size_t>(n));
      }
      buf.insert(buf.end(), chunk, chunk + n);
      size_t pos = 0;
      while (auto packet = protocol::parse_status(buf, pos)) {
        handle(*packet);
      }
      buf.erase(buf.begin(), buf.begin() + static_cast<long>(pos));
    }
  }

  static constexpr size_t kRegisters = 128;
  bool echo_{false};
  int master_{-1}, slave_{-1};
  std::string slave_name_;
  std::map<uint8_t, std::array<uint8_t, kRegisters>> regs_;
  std::map<uint8_t, int> writes_;
  std::mutex mutex_;
  std::atomic<bool> running_{true};
  std::thread thread_;
};

}  // namespace xlerobot_hardware::test
