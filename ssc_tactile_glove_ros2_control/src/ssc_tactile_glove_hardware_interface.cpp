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

#include "ssc_tactile_glove_ros2_control/ssc_tactile_glove_hardware_interface.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ssc_tactile_glove_ros2_control/serial_transport.hpp"
#include "ssc_tactile_glove_ros2_control/spi_transport.hpp"

namespace ssc_tactile_glove_ros2_control
{

namespace
{
constexpr const char * kLogger = "SscTactileGloveHardwareInterface";
}  // namespace

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

hardware_interface::CallbackReturn SscTactileGloveHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SensorInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  auto get_param = [this](const std::string & key, const std::string & default_value) {
    auto it = info_.hardware_parameters.find(key);
    return it != info_.hardware_parameters.end() ? it->second : default_value;
  };

  // Common params.
  amp_upper_limit_ = std::stod(get_param("amp_upper_limit", "10000.0"));
  for (size_t i = 0; i < NUM_PADS; ++i) {
    const std::string key = "pad_" + pad_names_[i] + "_amp_ref";
    pad_amp_refs_[i] = std::stod(get_param(key, "0.0"));
  }

  // Backend selection.
  const std::string transport_kind = get_param("transport", "serial");

  if (transport_kind == "serial") {
    const std::string serial_port = get_param("serial_port", "/dev/ttyUSB0");
    const std::string init_sequence_file = get_param("init_sequence_file", "");
    transport_ = std::make_unique<SerialTransport>(serial_port, init_sequence_file);
    RCLCPP_INFO(
      rclcpp::get_logger(kLogger),
      "Configured serial backend: port=%s (115200 8N1), init_sequence_file=%s", serial_port.c_str(),
      init_sequence_file.c_str());
  } else if (transport_kind == "spi") {
    const std::string spi_device = get_param("spi_device", "/dev/spidev1.0");
    // Captured RICBox SelectIF payload `05 00 0a 00` selects HS-SPI CH1 at
    // speed index 0 (7.5 MHz). Its mode byte 0x0a maps through the firmware
    // driver to SPI mode 0 with MSB-first transfer, which is Linux spidev's
    // default bit order with spi_mode=0.
    const uint32_t spi_speed_hz =
      static_cast<uint32_t>(std::stoul(get_param("spi_speed_hz", "7500000")));
    const uint8_t spi_mode = static_cast<uint8_t>(std::stoul(get_param("spi_mode", "0")));
    transport_ = std::make_unique<SpiTransport>(spi_device, spi_speed_hz, spi_mode);
    RCLCPP_INFO(
      rclcpp::get_logger(kLogger), "Configured SPI backend: device=%s, speed=%u Hz, mode=%u",
      spi_device.c_str(), static_cast<unsigned>(spi_speed_hz), static_cast<unsigned>(spi_mode));
  } else {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "Unknown transport '%s'. Supported: serial, spi.",
      transport_kind.c_str());
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    rclcpp::get_logger(kLogger), "amp_upper_limit=%.1f, pads=%zu", amp_upper_limit_, NUM_PADS);

  // Map declared sensors (URDF <sensor> blocks) to pad indices.
  sensor_order_.clear();
  sensor_order_.reserve(info_.sensors.size());
  for (const auto & sensor : info_.sensors) {
    size_t matched = NUM_PADS;
    for (size_t i = 0; i < NUM_PADS; ++i) {
      const std::string suffix = "pad_" + pad_names_[i];
      if (
        sensor.name == suffix ||
        (sensor.name.size() >= suffix.size() &&
         sensor.name.compare(sensor.name.size() - suffix.size(), suffix.size(), suffix) == 0)) {
        matched = i;
        break;
      }
    }
    if (matched == NUM_PADS) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger),
        "Sensor '%s' does not match any known pad (pinky, ring, middle, index, thumb, palm, aux).",
        sensor.name.c_str());
      return CallbackReturn::ERROR;
    }
    sensor_order_.push_back(matched);
  }

  if (sensor_order_.size() != NUM_PADS) {
    RCLCPP_WARN(
      rclcpp::get_logger(kLogger),
      "Expected %zu <sensor> entries, URDF declared %zu. Missing pads will not publish.", NUM_PADS,
      sensor_order_.size());
  }

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
SscTactileGloveHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.reserve(info_.sensors.size() * NUM_INTERFACES_PER_PAD);

  for (size_t s = 0; s < info_.sensors.size(); ++s) {
    const auto & sensor = info_.sensors[s];
    const size_t pad_idx = sensor_order_[s];
    for (const auto & iface : sensor.state_interfaces) {
      double * target = nullptr;
      if (iface.name == "amplitude") {
        target = &amplitudes_[pad_idx];
      } else if (iface.name == "contact") {
        target = &contacts_[pad_idx];
      } else if (iface.name == "i") {
        target = &i_values_[pad_idx];
      } else if (iface.name == "q") {
        target = &q_values_[pad_idx];
      } else {
        RCLCPP_WARN(
          rclcpp::get_logger(kLogger),
          "Sensor '%s' requested unknown state interface '%s' – ignored.", sensor.name.c_str(),
          iface.name.c_str());
        continue;
      }
      state_interfaces.emplace_back(
        hardware_interface::StateInterface(sensor.name, iface.name, target));
    }
  }
  return state_interfaces;
}

hardware_interface::CallbackReturn SscTactileGloveHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger(kLogger), "Activating tactile glove sensor...");

  amplitudes_.fill(0.0);
  contacts_.fill(0.0);
  i_values_.fill(0.0);
  q_values_.fill(0.0);

  if (!transport_) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "No transport configured.");
    return CallbackReturn::ERROR;
  }
  if (!transport_->open()) {
    return CallbackReturn::ERROR;
  }
  if (!transport_->initialize()) {
    transport_->close();
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger(kLogger), "Activation complete.");
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SscTactileGloveHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger(kLogger), "Deactivating tactile glove sensor...");
  if (transport_) {
    transport_->close();
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type SscTactileGloveHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!transport_) {
    return hardware_interface::return_type::ERROR;
  }

  std::array<int16_t, NUM_PADS> i_raw{};
  std::array<int16_t, NUM_PADS> q_raw{};
  if (!transport_->read_pad_iq(i_raw, q_raw)) {
    return hardware_interface::return_type::ERROR;
  }

  for (size_t pad_idx = 0; pad_idx < NUM_PADS; ++pad_idx) {
    const size_t ch = pad_to_channel_[pad_idx];
    const double i_val = static_cast<double>(i_raw[ch]);
    const double q_val = static_cast<double>(q_raw[ch]);
    const double amp = std::hypot(i_val, q_val);

    i_values_[pad_idx] = i_val;
    q_values_[pad_idx] = q_val;
    amplitudes_[pad_idx] = amp;
    contacts_[pad_idx] = (amp > pad_amp_refs_[pad_idx] && amp < amp_upper_limit_) ? 1.0 : 0.0;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace ssc_tactile_glove_ros2_control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  ssc_tactile_glove_ros2_control::SscTactileGloveHardwareInterface,
  hardware_interface::SensorInterface)
