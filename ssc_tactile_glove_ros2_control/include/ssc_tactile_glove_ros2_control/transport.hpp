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
// Backend abstraction for the SSC tactile-glove hardware interface. Two
// concrete implementations live alongside this header:
//   - SerialTransport: USB-CDC byte-stuffed protocol (the EVB MCU firmware).
//   - SpiTransport:    direct Tenaci IC access over Linux spidev.
//
// Both backends produce raw int16 I/Q values per pad. The hardware interface
// converts those to amplitude/contact, so threshold semantics stay identical
// across transports.
//
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace ssc_tactile_glove_ros2_control
{

inline constexpr std::size_t NUM_PADS = 7;

class Transport
{
public:
  virtual ~Transport() = default;

  // Bring up the underlying device (open the FD, configure it). Called from
  // on_activate(). Returns false on error; the hardware interface will then
  // refuse to activate.
  virtual bool open() = 0;

  // Run any post-open initialization required before measurements can be
  // streamed (Tenaci auth + register config for SPI; canned RICBox init
  // commands for serial). Called immediately after open().
  virtual bool initialize() = 0;

  // Tear down the device. Idempotent. Called from on_deactivate().
  virtual void close() = 0;

  // Acquire one measurement frame. Fills both arrays indexed by *channel*
  // (0..6). The hardware interface re-orders to URDF/pad order. Returns
  // false on transport / framing error.
  virtual bool read_pad_iq(
    std::array<int16_t, NUM_PADS> & i_values, std::array<int16_t, NUM_PADS> & q_values) = 0;
};

}  // namespace ssc_tactile_glove_ros2_control
