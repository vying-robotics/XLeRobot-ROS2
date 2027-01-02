// Feetech STS3215 serial bus (see feetech_bus.hpp)
#include "xlerobot_hardware/feetech_bus.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <utility>

namespace xlerobot_hardware
{

namespace protocol
{

std::vector<uint8_t> make_packet(uint8_t id, uint8_t instruction, const std::vector<uint8_t> & params)
{
  const auto length = static_cast<uint8_t>(params.size() + 2);
  std::vector<uint8_t> packet{0xFF, 0xFF, id, length, instruction};
  unsigned sum = id + length + instruction;
  for (auto p : params) {
    packet.push_back(p);
    sum += p;
  }
  packet.push_back(static_cast<uint8_t>(~sum & 0xFF));
  return packet;
}

std::optional<Status> parse_status(const std::vector<uint8_t> & buf, size_t & pos)
{
  while (pos + 6 <= buf.size()) {
    if (buf[pos] != 0xFF || buf[pos + 1] != 0xFF || buf[pos + 2] == 0xFF) {
      ++pos;
      continue;
    }
    const uint8_t id = buf[pos + 2];
    const uint8_t length = buf[pos + 3];
    if (length < 2) {
      ++pos;
      continue;
    }
    const size_t end = pos + 4 + length;   // index past checksum
    if (end > buf.size()) {
      return std::nullopt;   // incomplete: wait for more bytes
    }
    unsigned sum = 0;
    for (size_t i = pos + 2; i < end - 1; ++i) {
      sum += buf[i];
    }
    if (static_cast<uint8_t>(~sum & 0xFF) != buf[end - 1]) {
      ++pos;   // bad checksum: resync on the next header
      continue;
    }
    Status status;
    status.id = id;
    status.error = buf[pos + 4];
    status.params.assign(buf.begin() + static_cast<long>(pos) + 5, buf.begin() + static_cast<long>(end) - 1);
    pos = end;
    return status;
  }
  return std::nullopt;
}

uint16_t encode_sign_magnitude(int value, int sign_bit)
{
  const int max_magnitude = (1 << sign_bit) - 1;
  const int magnitude = std::min(std::abs(value), max_magnitude);
  return static_cast<uint16_t>(value < 0 ? (magnitude | (1 << sign_bit)) : magnitude);
}

int decode_sign_magnitude(uint16_t raw, int sign_bit)
{
  const int magnitude = raw & ((1 << sign_bit) - 1);
  return (raw >> sign_bit) & 1 ? -magnitude : magnitude;
}

std::vector<uint8_t> word(int value)
{
  const uint16_t raw = encode_sign_magnitude(value);
  return {static_cast<uint8_t>(raw & 0xFF), static_cast<uint8_t>(raw >> 8)};
}

int from_word(const uint8_t * bytes)
{
  return decode_sign_magnitude(static_cast<uint16_t>(bytes[0] | (bytes[1] << 8)));
}

}  // namespace protocol

ServoHealth decode_health(const uint8_t * bytes)
{
  const auto at = [bytes](uint8_t address) {return bytes + (address - reg::kPresentLoad);};
  const auto le16 = [](const uint8_t * b) {return static_cast<uint16_t>(b[0] | (b[1] << 8));};
  ServoHealth h;

  h.load = protocol::decode_sign_magnitude(le16(at(reg::kPresentLoad)), 10) * 0.1;
  h.voltage = *at(reg::kPresentVoltage) * 0.1;
  h.temperature = *at(reg::kPresentTemperature);
  h.status = *at(reg::kStatus);
  h.current = protocol::from_word(at(reg::kPresentCurrent)) * 0.0065;
  return h;
}

namespace
{
speed_t baud_constant(int baudrate)
{
  switch (baudrate) {
    case 1000000: return B1000000;
    case 500000: return B500000;
    case 115200: return B115200;
    default: return B0;
  }
}
}  // namespace

FeetechBus::FeetechBus(std::string port, int baudrate, int timeout_ms)
: port_(std::move(port)), baudrate_(baudrate), timeout_ms_(timeout_ms) {}

FeetechBus::~FeetechBus() {close();}

bool FeetechBus::open()
{
  close();
  const speed_t speed = baud_constant(baudrate_);
  if (speed == B0) {
    error_ = "unsupported baudrate " + std::to_string(baudrate_);
    return false;
  }
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    error_ = "cannot open " + port_ + ": " + std::strerror(errno);
    return false;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    error_ = "tcgetattr " + port_ + ": " + std::strerror(errno);
    close();
    return false;
  }
  cfmakeraw(&tty);
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error_ = "tcsetattr " + port_ + ": " + std::strerror(errno);
    close();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void FeetechBus::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool FeetechBus::send(const std::vector<uint8_t> & packet)
{
  if (fd_ < 0) {
    error_ = port_ + " not open";
    return false;
  }
  tcflush(fd_, TCIFLUSH);   // drop stale replies
  size_t done = 0;
  while (done < packet.size()) {
    const ssize_t n = ::write(fd_, packet.data() + done, packet.size() - done);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) {
        continue;
      }
      error_ = "write " + port_ + ": " + std::strerror(errno);
      return false;
    }
    done += static_cast<size_t>(n);
  }
  return true;
}

bool FeetechBus::receive(
  const std::vector<uint8_t> & sent, const std::vector<uint8_t> & ids, size_t length,
  std::map<uint8_t, protocol::Status> * replies)
{
  using clock = std::chrono::steady_clock;
  const auto deadline = clock::now() + std::chrono::milliseconds(timeout_ms_);
  std::vector<uint8_t> buf;
  size_t pos = 0;
  bool echo_checked = false;
  while (replies->size() < ids.size()) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - clock::now()).count();
    if (left <= 0) {
      break;
    }
    pollfd pfd{fd_, POLLIN, 0};
    if (poll(&pfd, 1, static_cast<int>(left)) <= 0) {
      continue;
    }
    uint8_t chunk[256];
    const ssize_t n = ::read(fd_, chunk, sizeof(chunk));
    if (n <= 0) {
      continue;
    }
    buf.insert(buf.end(), chunk, chunk + n);
    // Half-duplex adapters may echo the instruction: skip it before parsing statuses. Decided as soon as the bytes
    // differ from the sent packet (no echo: a status differs by its 5th byte at the latest), so short replies such as
    // write acknowledgements are never held back waiting for a full packet's worth of bytes
    if (!echo_checked) {
      const size_t n_cmp = std::min(buf.size(), sent.size());
      if (!std::equal(sent.begin(), sent.begin() + static_cast<long>(n_cmp), buf.begin())) {
        echo_checked = true;   // no echo
      } else if (buf.size() >= sent.size()) {
        echo_checked = true;
        pos = sent.size();
      } else {
        continue;
      }
    }
    while (auto status = protocol::parse_status(buf, pos)) {
      if (std::find(ids.begin(), ids.end(), status->id) != ids.end() && status->params.size() == length) {
        (*replies)[status->id] = std::move(*status);
      }
    }
  }
  if (replies->size() < ids.size()) {
    error_ = port_ + ": " + std::to_string(ids.size() - replies->size()) + " of " + std::to_string(ids.size()) +
      " servos did not answer";
    return false;
  }
  return true;
}

std::optional<uint16_t> FeetechBus::model_number(uint8_t id)
{
  std::vector<uint8_t> data;
  if (!read(id, reg::kModelNumber, 2, &data)) {
    return std::nullopt;
  }
  return static_cast<uint16_t>(data[0] | (data[1] << 8));
}

bool FeetechBus::read(uint8_t id, uint8_t address, uint8_t length, std::vector<uint8_t> * data)
{
  const auto packet = protocol::make_packet(id, protocol::kRead, {address, length});
  std::map<uint8_t, protocol::Status> replies;
  if (!send(packet) || !receive(packet, {id}, length, &replies)) {
    return false;
  }
  *data = replies[id].params;
  return true;
}

bool FeetechBus::write(uint8_t id, uint8_t address, const std::vector<uint8_t> & data)
{
  std::vector<uint8_t> params{address};
  params.insert(params.end(), data.begin(), data.end());
  const auto packet = protocol::make_packet(id, protocol::kWrite, params);
  std::map<uint8_t, protocol::Status> replies;
  return send(packet) && receive(packet, {id}, 0, &replies);
}

bool FeetechBus::sync_write(uint8_t address, uint8_t length, const std::map<uint8_t, std::vector<uint8_t>> & data)
{
  std::vector<uint8_t> params{address, length};
  for (const auto & [id, bytes] : data) {
    if (bytes.size() != length) {
      error_ = "sync_write: id " + std::to_string(id) + " has " + std::to_string(bytes.size()) + " bytes";
      return false;
    }
    params.push_back(id);
    params.insert(params.end(), bytes.begin(), bytes.end());
  }
  return send(protocol::make_packet(kBroadcastId, protocol::kSyncWrite, params));
}

bool FeetechBus::sync_read(
  uint8_t address, uint8_t length, const std::vector<uint8_t> & ids,
  std::map<uint8_t, std::vector<uint8_t>> * data)
{
  std::vector<uint8_t> params{address, length};
  params.insert(params.end(), ids.begin(), ids.end());
  const auto packet = protocol::make_packet(kBroadcastId, protocol::kSyncRead, params);
  std::map<uint8_t, protocol::Status> replies;
  const bool ok = send(packet) && receive(packet, ids, length, &replies);
  data->clear();
  for (auto & [id, status] : replies) {
    (*data)[id] = std::move(status.params);
  }
  return ok;
}

}  // namespace xlerobot_hardware
