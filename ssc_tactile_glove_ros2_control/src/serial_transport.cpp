// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
//
// Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
// display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
// purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
// SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
// WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
// NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
// INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
// OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
// be subject to different terms.
// ********************************************************************************************************************

#include "ssc_tactile_glove_ros2_control/serial_transport.hpp"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <fstream>
#include <regex>
#include <sstream>
#include <thread>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace ssc_tactile_glove_ros2_control
{

namespace
{
constexpr const char * kLogger = "SscTactileGloveSerialTransport";

// Decode a Python-style bytes literal body (the text between the b'...'
// delimiters) into raw bytes. Supports:
//   - \xNN        hex escape
//   - \\ \' \"    literal escapes
//   - \n \r \t    whitespace escapes
//   - any other printable character is passed through as its ASCII byte.
bool decode_python_bytes_literal(const std::string & literal, std::vector<uint8_t> & out)
{
  out.clear();
  out.reserve(literal.size());
  for (size_t i = 0; i < literal.size(); ++i) {
    unsigned char c = static_cast<unsigned char>(literal[i]);
    if (c != '\\') {
      out.push_back(c);
      continue;
    }
    if (i + 1 >= literal.size()) {
      return false;
    }
    char esc = literal[++i];
    switch (esc) {
      case 'x': {
        if (i + 2 >= literal.size()) {
          return false;
        }
        auto hex_val = [](char h) -> int {
          if (h >= '0' && h <= '9') return h - '0';
          if (h >= 'a' && h <= 'f') return 10 + (h - 'a');
          if (h >= 'A' && h <= 'F') return 10 + (h - 'A');
          return -1;
        };
        int hi = hex_val(literal[i + 1]);
        int lo = hex_val(literal[i + 2]);
        if (hi < 0 || lo < 0) {
          return false;
        }
        out.push_back(static_cast<uint8_t>((hi << 4) | lo));
        i += 2;
        break;
      }
      case 'n':
        out.push_back(0x0A);
        break;
      case 'r':
        out.push_back(0x0D);
        break;
      case 't':
        out.push_back(0x09);
        break;
      case '\\':
      case '\'':
      case '"':
        out.push_back(static_cast<uint8_t>(esc));
        break;
      default:
        // Unknown escape – keep the literal byte so we don't silently drop data.
        out.push_back(static_cast<uint8_t>(esc));
        break;
    }
  }
  return true;
}

}  // namespace

SerialTransport::SerialTransport(std::string serial_port, std::string init_sequence_file)
: serial_port_(std::move(serial_port)), init_sequence_file_(std::move(init_sequence_file))
{
}

SerialTransport::~SerialTransport() { close(); }

bool SerialTransport::open()
{
  serial_fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (serial_fd_ < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "Error opening %s: %s", serial_port_.c_str(), strerror(errno));
    return false;
  }

  struct termios tty;
  if (::tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "tcgetattr failed: %s", strerror(errno));
    return false;
  }

  // The RAA2S470XEVB firmware is fixed at 115200 8N1.
  cfsetospeed(&tty, B115200);
  cfsetispeed(&tty, B115200);

  // 8N1, raw mode
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_iflag &= ~IGNBRK;
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 10;  // 1 s inter-byte timeout

  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  if (::tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "tcsetattr failed: %s", strerror(errno));
    return false;
  }

  ::tcflush(serial_fd_, TCIOFLUSH);
  RCLCPP_INFO(rclcpp::get_logger(kLogger), "Opened %s at 115200 8N1.", serial_port_.c_str());
  return true;
}

void SerialTransport::close()
{
  if (serial_fd_ >= 0) {
    ::close(serial_fd_);
    serial_fd_ = -1;
  }
}

bool SerialTransport::initialize() { return send_init_sequence(); }

bool SerialTransport::load_init_sequence(std::vector<std::vector<uint8_t>> & commands) const
{
  commands.clear();
  if (init_sequence_file_.empty()) {
    RCLCPP_WARN(rclcpp::get_logger(kLogger), "No init_sequence_file configured; skipping init.");
    return true;
  }

  std::ifstream in(init_sequence_file_);
  if (!in.is_open()) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "Failed to open init_sequence_file '%s'.",
      init_sequence_file_.c_str());
    return false;
  }

  std::stringstream buf;
  buf << in.rdbuf();
  const std::string text = buf.str();

  // Match lines of the form: TX:bytearray(b'...')
  const std::regex re(R"(TX:bytearray\(b'(.*?)'\))");
  auto begin = std::sregex_iterator(text.begin(), text.end(), re);
  auto end = std::sregex_iterator();

  for (auto it = begin; it != end; ++it) {
    std::vector<uint8_t> bytes;
    if (!decode_python_bytes_literal((*it)[1].str(), bytes)) {
      RCLCPP_WARN(
        rclcpp::get_logger(kLogger), "Failed to decode init command literal: %s",
        (*it)[1].str().c_str());
      continue;
    }
    if (!bytes.empty()) {
      commands.push_back(std::move(bytes));
    }
  }

  RCLCPP_INFO(
    rclcpp::get_logger(kLogger), "Loaded %zu init commands from '%s'.", commands.size(),
    init_sequence_file_.c_str());
  return true;
}

bool SerialTransport::send_init_sequence()
{
  std::vector<std::vector<uint8_t>> commands;
  if (!load_init_sequence(commands)) {
    return false;
  }

  for (const auto & cmd : commands) {
    ::tcflush(serial_fd_, TCIFLUSH);
    ssize_t written = ::write(serial_fd_, cmd.data(), cmd.size());
    if (written != static_cast<ssize_t>(cmd.size())) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger), "Failed to write init command (%zd/%zu bytes).", written,
        cmd.size());
      return false;
    }

    // Drain any response; not strictly parsed here (firmware returns a short ACK).
    std::vector<uint8_t> response;
    read_response_frame(response);  // Best-effort; ignore failures during init.

    std::this_thread::sleep_for(std::chrono::milliseconds(INIT_CMD_DELAY_MS));
  }
  return true;
}

bool SerialTransport::send_measurement_request()
{
  ::tcflush(serial_fd_, TCIFLUSH);
  ssize_t written = ::write(serial_fd_, MEAS_READ_FRAME.data(), MEAS_READ_FRAME.size());
  if (written != static_cast<ssize_t>(MEAS_READ_FRAME.size())) {
    RCLCPP_WARN(rclcpp::get_logger(kLogger), "Failed to send measurement request.");
    return false;
  }
  return true;
}

bool SerialTransport::read_response_frame(std::vector<uint8_t> & frame, size_t min_size)
{
  frame.clear();
  frame.reserve(128);

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  uint8_t byte = 0;

  while (std::chrono::steady_clock::now() < deadline) {
    ssize_t n = ::read(serial_fd_, &byte, 1);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      return false;
    }
    if (n == 0) {
      continue;  // VTIME expired; keep trying until deadline.
    }

    if (frame.empty()) {
      if (byte != FRAME_START) {
        continue;  // Skip garbage until we see a start-of-frame.
      }
    }
    frame.push_back(byte);

    if (frame.size() > MAX_FRAME_SIZE) {
      return false;
    }

    // Prefer the protocol end-of-frame marker when present: last byte is
    // FRAME_END (0x04) and the run of trailing 0x1B bytes immediately before
    // it is of even length (so the 0x04 is not an escaped literal). The
    // caller-provided `min_size` lets the measurement path reject short ACK
    // frames while the init path accepts them (matching the reference GUI).
    if (frame.size() >= min_size && byte == FRAME_END) {
      size_t escape_count = 0;
      for (size_t k = frame.size() - 1; k > 0; --k) {
        if (frame[k - 1] == FRAME_ESCAPE) {
          ++escape_count;
        } else {
          break;
        }
      }
      if ((escape_count % 2) == 0) {
        return true;
      }
    }

    // Fallback for firmware revisions that emit fixed-length measurement
    // frames without a trailing FRAME_END byte.
    if (frame.size() >= EXPECTED_FRAME_SIZE) {
      return true;
    }
  }
  return false;
}

void SerialTransport::deescape_payload(
  const std::vector<uint8_t> & frame, std::vector<uint8_t> & payload)
{
  payload.clear();
  payload.reserve(frame.size());
  for (size_t i = 0; i < frame.size(); ++i) {
    if (frame[i] == FRAME_ESCAPE && i + 1 < frame.size()) {
      const uint8_t next = frame[i + 1];
      if (next == FRAME_ESCAPE || next == FRAME_START || next == FRAME_END) {
        continue;  // Skip the escape byte; keep the next byte as payload.
      }
    }
    payload.push_back(frame[i]);
  }
}

void SerialTransport::parse_measurements(
  const std::vector<uint8_t> & payload, std::array<int16_t, NUM_PADS> & i_values,
  std::array<int16_t, NUM_PADS> & q_values)
{
  for (size_t ch = 0; ch < NUM_PADS; ++ch) {
    const size_t base = MEAS_I_SB_OFFSET + ch * BYTES_PER_PAD;

    const uint16_t i_raw = static_cast<uint16_t>((payload[base] << 8) | payload[base + 1]);
    const uint16_t q_raw = static_cast<uint16_t>((payload[base + 2] << 8) | payload[base + 3]);

    i_values[ch] = static_cast<int16_t>(i_raw);
    q_values[ch] = static_cast<int16_t>(q_raw);
  }
}

bool SerialTransport::read_pad_iq(
  std::array<int16_t, NUM_PADS> & i_values, std::array<int16_t, NUM_PADS> & q_values)
{
  if (serial_fd_ < 0) {
    return false;
  }
  if (!send_measurement_request()) {
    return false;
  }

  std::vector<uint8_t> frame;
  if (!read_response_frame(frame, MIN_PAYLOAD_SIZE)) {
    return false;
  }

  std::vector<uint8_t> payload;
  deescape_payload(frame, payload);

  if (payload.size() < MIN_PAYLOAD_SIZE) {
    RCLCPP_WARN_THROTTLE(
      rclcpp::get_logger(kLogger), *rclcpp::Clock::make_shared(), 1000,
      "Measurement payload too short (%zu bytes, expected >=%zu).", payload.size(),
      MIN_PAYLOAD_SIZE);
    return false;
  }

  parse_measurements(payload, i_values, q_values);
  return true;
}

}  // namespace ssc_tactile_glove_ros2_control
