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
// Direct-SPI backend for the SSC tactile glove. Talks to the Tenaci IC over
// Linux spidev (default /dev/spidev1.0), bypassing the EVB MCU. Replicates
// the firmware's bring-up and per-measurement protocol from
// ref/raa2p_com_fw-tenaci/src/DRV/Tenaci/Tenaci.c and
// ref/raa2p_com_fw-tenaci/src/APP/SensorIF/wrappers_TenaciSPI.c.
//
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "ssc_tactile_glove_ros2_control/transport.hpp"
#include "ssc_tactile_glove_ros2_control/visibility_control.hpp"

namespace ssc_tactile_glove_ros2_control
{

class SpiTransport : public Transport
{
public:
  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  SpiTransport(std::string device, uint32_t speed_hz, uint8_t mode);

  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  ~SpiTransport() override;

  bool open() override;
  bool initialize() override;
  void close() override;
  bool read_pad_iq(
    std::array<int16_t, NUM_PADS> & i_values, std::array<int16_t, NUM_PADS> & q_values) override;

private:
  std::string device_;
  uint32_t speed_hz_;
  uint8_t mode_;
  int fd_{-1};
  bool measurement_pending_{false};
  std::chrono::steady_clock::time_point measurement_ready_time_{};

  // Run a single full-duplex SPI transfer. Returns false on ioctl error.
  bool spi_xfer(const uint8_t * tx, uint8_t * rx, std::size_t len);

  // Tenaci application-write: 8-byte transfer = CF(2) + DF(2) + CRC(2) +
  // OOF(2). Verifies echo-back and CRC. Mirrors Tenaci_Write_blk.
  bool tenaci_write(uint16_t reg_addr, uint16_t data);

  // Tenaci application-read: builds a CF+WCF+CRC + N×data + CRC frame,
  // returns N 16-bit register values in `out_words`. Mirrors Tenaci_Read.
  bool tenaci_read(uint16_t reg_addr, uint16_t num_words, std::vector<uint16_t> & out_words);

  // Authenticate APP, DBG and TRACE register banks. Mirrors
  // Tenaci_AuthWrAccess.
  bool auth_wr_access();

  // Replay the RICBox_Settings.log WriteData register prelude that configures
  // the Tenaci IC before SelectSensorIF/StartSensor are issued. Caller must
  // run auth_wr_access() first.
  bool apply_ric_box_register_config();

  // Firmware bring-up tail applied after auth and the RICBox prelude
  // (mirrors wrappers_TenaciSPI.c:38-146 minus the leading auth):
  // SignRst -> WrIrqm(IRQML_DEFAULT) -> WrPwrCfg(POWER_CFG_DEFAULT). Caller
  // must run auth_wr_access() first.
  bool tenaci_bringup();

  // Trigger a measurement using the RICBox StartSensor settings and remember
  // when the result may be read. Mirrors Tenaci_DoMsmt + read_pending.
  bool start_measurement();

  // Wait for the current measurement deadline. Mirrors the firmware's timer
  // period plus IRQ/read_pending scheduling without polling MSMT_STATUS.
  bool wait_for_measurement_ready();
};

}  // namespace ssc_tactile_glove_ros2_control
