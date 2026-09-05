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
//
// USB-CDC backend for the SSC tactile glove. Talks to the EVB MCU firmware
// (raa2p_com_fw-tenaci) at 115200 8N1, sends `Get_ABI_Buff` (opcode 0x23)
// requests, de-escapes the response, and extracts I/Q for 7 pads.
//
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "ssc_tactile_glove_ros2_control/transport.hpp"
#include "ssc_tactile_glove_ros2_control/visibility_control.hpp"

namespace ssc_tactile_glove_ros2_control
{

class SerialTransport : public Transport
{
public:
  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  SerialTransport(std::string serial_port, std::string init_sequence_file);

  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  ~SerialTransport() override;

  bool open() override;
  bool initialize() override;
  void close() override;
  bool read_pad_iq(
    std::array<int16_t, NUM_PADS> & i_values, std::array<int16_t, NUM_PADS> & q_values) override;

private:
  // Protocol constants (RAA2S470XEVB).
  static constexpr uint8_t FRAME_START = 0x02;
  static constexpr uint8_t FRAME_END = 0x04;
  static constexpr uint8_t FRAME_ESCAPE = 0x1B;

  // Each pad uses 4 bytes: I_SB, I_EB, Q_SB, Q_EB (big-endian int16).
  static constexpr size_t MEAS_I_SB_OFFSET = 44;
  static constexpr size_t BYTES_PER_PAD = 4;
  static constexpr size_t MIN_PAYLOAD_SIZE = MEAS_I_SB_OFFSET + NUM_PADS * BYTES_PER_PAD;

  // Measurement request frame: 0x02 0x00 0x01 '#' 0x04
  static constexpr std::array<uint8_t, 5> MEAS_READ_FRAME{0x02, 0x00, 0x01, 0x23, 0x04};

  // Safety cap and observed measurement-frame length.
  static constexpr size_t MAX_FRAME_SIZE = 512;
  static constexpr size_t EXPECTED_FRAME_SIZE = 96;

  // Time to wait between init-sequence commands.
  static constexpr int INIT_CMD_DELAY_MS = 100;

  std::string serial_port_;
  std::string init_sequence_file_;
  int serial_fd_{-1};

  bool load_init_sequence(std::vector<std::vector<uint8_t>> & commands) const;
  bool send_init_sequence();
  bool send_measurement_request();
  bool read_response_frame(std::vector<uint8_t> & frame, size_t min_size = 2);
  static void deescape_payload(const std::vector<uint8_t> & frame, std::vector<uint8_t> & payload);
  static void parse_measurements(
    const std::vector<uint8_t> & payload, std::array<int16_t, NUM_PADS> & i_values,
    std::array<int16_t, NUM_PADS> & q_values);
};

}  // namespace ssc_tactile_glove_ros2_control
