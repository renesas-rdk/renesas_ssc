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
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/sensor_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "ssc_tactile_glove_ros2_control/transport.hpp"
#include "ssc_tactile_glove_ros2_control/visibility_control.hpp"

namespace ssc_tactile_glove_ros2_control
{

class SscTactileGloveHardwareInterface : public hardware_interface::SensorInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SscTactileGloveHardwareInterface)

  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  SSC_TACTILE_GLOVE_ROS2_CONTROL_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr size_t NUM_INTERFACES_PER_PAD = 4;  // amplitude, contact, i, q

  // ------------------------------------------------------------------------
  // Parameters
  // ------------------------------------------------------------------------
  double amp_upper_limit_{10000.0};
  std::array<double, NUM_PADS> pad_amp_refs_{};

  // Ordered pad names (matches URDF / sensor tag order).
  std::array<std::string, NUM_PADS> pad_names_{
    {"pinky", "ring", "middle", "index", "thumb", "palm", "aux"}};

  // Mapping from pad index (URDF order above) to measurement channel index
  // (0..6) from the RAA2S470XEVB. Based on ref/.../gui/visualizer.py
  // `fingers` list which maps channels 0..6 to
  // [little_finger, ring_finger, middle_finger, index_finger, thumb_bend, palm, aux].
  std::array<size_t, NUM_PADS> pad_to_channel_{{0, 1, 2, 3, 4, 5, 6}};

  // ------------------------------------------------------------------------
  // Backend + state
  // ------------------------------------------------------------------------
  std::unique_ptr<Transport> transport_;

  // Live state values (pointed at by exported StateInterfaces).
  std::array<double, NUM_PADS> amplitudes_{};
  std::array<double, NUM_PADS> contacts_{};
  std::array<double, NUM_PADS> i_values_{};
  std::array<double, NUM_PADS> q_values_{};

  // Index-to-pad mapping built from HardwareInfo::sensors so that exports
  // match the URDF sensor declaration order.
  std::vector<size_t> sensor_order_;
};

}  // namespace ssc_tactile_glove_ros2_control
