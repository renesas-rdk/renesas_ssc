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

#include "ssc_tactile_glove_ros2_control/spi_transport.hpp"

#include <errno.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <chrono>
#include <iterator>
#include <thread>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "ssc_tactile_glove_ros2_control/tenaci_protocol.hpp"

namespace ssc_tactile_glove_ros2_control
{

namespace
{
constexpr const char * kLogger = "SscTactileGloveSpiTransport";
constexpr uint8_t kBitsPerWord = 8;
// Captured RICBox StartSensor mask. Bit 6/channel 6 (pad_aux) is not enabled
// for this glove, so aux is exposed for interface compatibility but remains
// unused/stale in strict RICBox-aligned SPI mode.
constexpr uint16_t kRicBoxMeasurementMask = 0x003F;
constexpr uint16_t kRicBoxMeasurementTimeUs = 0x096D;
constexpr uint16_t kTenaciMeasurementExtraMs = 3;
constexpr auto kRicBoxMeasurementPeriod =
  std::chrono::milliseconds((kRicBoxMeasurementTimeUs / 1000) + kTenaciMeasurementExtraMs);

struct TenaciRegisterWrite
{
  uint16_t reg_addr;
  uint16_t data;
};

// Tenaci register configuration prelude, decoded from the WriteData (0x16)
// frames in `config/ric_box_settings.log`. In the EVB MCU firmware these
// writes are issued through Data_Wr.c::WriteData() -> Tenaci_Write_blk()
// before SelectSensorIF/StartSensor trigger the firmware's own bring-up.
// The canonical bring-up alone (auth, SignRst, WrIrqm, WrPwrCfg) does not
// produce usable measurements without this per-glove configuration.
//
// The leading auth writes (APP_0/1, TRACE_0/1) and the trailing re-auth +
// FSRST that appear in the original log are factored out into
// auth_wr_access() and tenaci_bringup() respectively, so this table is
// purely register configuration. auth_wr_access() must run before this
// table is replayed.
constexpr TenaciRegisterWrite kRicBoxRegisterConfig[] = {
  {0x0009, 0x0000}, {0x000A, 0x0000}, {0x000B, 0x0000}, {0x000C, 0x0000}, {0x000D, 0x0000},
  {0x000E, 0x0000}, {0x000F, 0x0000}, {0x0010, 0x0000}, {0x0011, 0x3FBF}, {0x0013, 0x0001},
  {0x0014, 0x0077}, {0x0015, 0x0400}, {0x0016, 0x0401}, {0x0017, 0x0402}, {0x0018, 0x0403},
  {0x0019, 0x0404}, {0x001A, 0x0405}, {0x001B, 0x0406}, {0x001C, 0x0400}, {0x001D, 0x0400},
  {0x001E, 0x0400}, {0x001F, 0x0400}, {0x0020, 0x0400}, {0x0021, 0x0400}, {0x0022, 0x0400},
  {0x0023, 0x0400}, {0x0024, 0x0400}, {0x0027, 0x0000}, {0x0028, 0x0000}, {0x0029, 0x0000},
  {0x002A, 0x0000}, {0x002B, 0x0000}, {0x002C, 0x000F}, {0x002D, 0x003B}, {0x002E, 0x003B},
  {0x002F, 0x003B}, {0x0030, 0x003B}, {0x0031, 0x0600}, {0x0032, 0x0000}, {0x0033, 0x0000},
  {0x0034, 0x0000}, {0x0035, 0x0000}, {0x0036, 0x0000}, {0x0037, 0x0000}, {0x0038, 0x0000},
  {0x0039, 0x0000}, {0x003A, 0x0000}, {0x003B, 0x0000}, {0x003C, 0x0000}, {0x003D, 0x0000},
  {0x003E, 0x0000}, {0x003F, 0x0000}, {0x0040, 0x0000}, {0x0041, 0x0000}, {0x0E03, 0x0C10},
};
}  // namespace

SpiTransport::SpiTransport(std::string device, uint32_t speed_hz, uint8_t mode)
: device_(std::move(device)), speed_hz_(speed_hz), mode_(mode)
{
}

SpiTransport::~SpiTransport() { close(); }

bool SpiTransport::open()
{
  fd_ = ::open(device_.c_str(), O_RDWR);
  if (fd_ < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "Error opening %s: %s", device_.c_str(), strerror(errno));
    return false;
  }

  uint8_t mode = mode_;
  if (::ioctl(fd_, SPI_IOC_WR_MODE, &mode) < 0) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "SPI_IOC_WR_MODE failed: %s", strerror(errno));
    close();
    return false;
  }

  uint8_t bits = kBitsPerWord;
  if (::ioctl(fd_, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "SPI_IOC_WR_BITS_PER_WORD failed: %s", strerror(errno));
    close();
    return false;
  }

  uint32_t speed = speed_hz_;
  if (::ioctl(fd_, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "SPI_IOC_WR_MAX_SPEED_HZ failed: %s", strerror(errno));
    close();
    return false;
  }

  RCLCPP_INFO(
    rclcpp::get_logger(kLogger), "Opened %s mode=%u, %u Hz, %u bits/word.", device_.c_str(),
    static_cast<unsigned>(mode_), static_cast<unsigned>(speed_hz_),
    static_cast<unsigned>(kBitsPerWord));
  return true;
}

void SpiTransport::close()
{
  measurement_pending_ = false;
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SpiTransport::spi_xfer(const uint8_t * tx, uint8_t * rx, std::size_t len)
{
  spi_ioc_transfer xfer{};
  xfer.tx_buf = reinterpret_cast<__u64>(tx);
  xfer.rx_buf = reinterpret_cast<__u64>(rx);
  xfer.len = static_cast<uint32_t>(len);
  xfer.speed_hz = speed_hz_;
  xfer.bits_per_word = kBitsPerWord;
  xfer.cs_change = 0;

  if (::ioctl(fd_, SPI_IOC_MESSAGE(1), &xfer) < 0) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "SPI_IOC_MESSAGE failed: %s", strerror(errno));
    return false;
  }
  return true;
}

bool SpiTransport::tenaci_write(uint16_t reg_addr, uint16_t data)
{
  // Frame layout mirrors Tenaci_Write_blk (Tenaci.c:209-275). 8-byte
  // full-duplex transfer:
  //   TX: CF_MSB CF_LSB DF_MSB DF_LSB CRC_MSB CRC_LSB 0x00 0x00
  //   RX: OOF    OOF    CF'    CF'    DF'     DF'     CRC' CRC'
  uint16_t cf = static_cast<uint16_t>((tenaci::CMD_APP_WR << 8) | reg_addr);

  uint8_t tx[tenaci::SPI_WRITE_LEN] = {};
  tx[0] = static_cast<uint8_t>(cf >> 8);
  tx[1] = static_cast<uint8_t>(cf);
  tx[2] = static_cast<uint8_t>(data >> 8);
  tx[3] = static_cast<uint8_t>(data);

  const uint16_t mosi_crc = tenaci::crc16_0x755B(tx, tenaci::CF_WCF_LEN);
  tx[4] = static_cast<uint8_t>(mosi_crc >> 8);
  tx[5] = static_cast<uint8_t>(mosi_crc);

  uint8_t rx[tenaci::SPI_WRITE_LEN] = {};
  if (!spi_xfer(tx, rx, tenaci::SPI_WRITE_LEN)) {
    return false;
  }

  // Slave echoes CF+DF starting after 2 OOF bytes.
  if (::memcmp(tx, rx + tenaci::OOF_LEN, tenaci::CF_WCF_LEN) != 0) {
    RCLCPP_WARN(
      rclcpp::get_logger(kLogger), "Tenaci write echo mismatch (reg=0x%03X).",
      static_cast<unsigned>(reg_addr));
    return false;
  }

  const uint16_t miso_crc = static_cast<uint16_t>(
    (rx[tenaci::OOF_LEN + tenaci::CF_WCF_LEN] << 8) | rx[tenaci::OOF_LEN + tenaci::CF_WCF_LEN + 1]);
  if (miso_crc != mosi_crc) {
    RCLCPP_WARN(
      rclcpp::get_logger(kLogger),
      "Tenaci write CRC mismatch (reg=0x%03X, mosi=0x%04X, miso=0x%04X).",
      static_cast<unsigned>(reg_addr), static_cast<unsigned>(mosi_crc),
      static_cast<unsigned>(miso_crc));
    return false;
  }

  return true;
}

bool SpiTransport::tenaci_read(
  uint16_t reg_addr, uint16_t num_words, std::vector<uint16_t> & out_words)
{
  // Frame layout mirrors Tenaci_Read (Tenaci.c:300-408):
  //   TX: CF_MSB CF_LSB WCF_MSB WCF_LSB CRC_MSB CRC_LSB 0..(2N+2 zeros)
  //   RX: OOF    OOF    CF'     CF'     WCF'    WCF'    data*2N CRC'(2)
  const size_t len_bytes = static_cast<size_t>(num_words) * 2;
  const size_t spi_len = tenaci::OOF_LEN + tenaci::CF_WCF_LEN + len_bytes + tenaci::CRC_LEN;

  std::vector<uint8_t> tx(spi_len, 0x00);
  std::vector<uint8_t> rx(spi_len, 0x00);

  const uint16_t cf = static_cast<uint16_t>((tenaci::CMD_APP_RD << 8) | reg_addr);
  tx[0] = static_cast<uint8_t>(cf >> 8);
  tx[1] = static_cast<uint8_t>(cf);
  tx[2] = static_cast<uint8_t>(num_words >> 8);
  tx[3] = static_cast<uint8_t>(num_words);

  const uint16_t mosi_crc = tenaci::crc16_0x755B(tx.data(), tenaci::CF_WCF_LEN);
  tx[4] = static_cast<uint8_t>(mosi_crc >> 8);
  tx[5] = static_cast<uint8_t>(mosi_crc);

  if (!spi_xfer(tx.data(), rx.data(), spi_len)) {
    return false;
  }

  // CF+WCF echo check.
  if (::memcmp(tx.data(), rx.data() + tenaci::OOF_LEN, tenaci::CF_WCF_LEN) != 0) {
    RCLCPP_WARN(
      rclcpp::get_logger(kLogger), "Tenaci read echo mismatch (reg=0x%03X, n=%u).",
      static_cast<unsigned>(reg_addr), static_cast<unsigned>(num_words));
    return false;
  }

  // CRC over CF+WCF+data, computed by both sides over the slave's response.
  const size_t crc_payload_off = tenaci::OOF_LEN;
  const size_t crc_payload_len = tenaci::CF_WCF_LEN + len_bytes;
  const uint16_t gen_crc = tenaci::crc16_0x755B(rx.data() + crc_payload_off, crc_payload_len);

  const size_t miso_crc_pos = tenaci::OOF_LEN + tenaci::CF_WCF_LEN + len_bytes;
  const uint16_t miso_crc = static_cast<uint16_t>((rx[miso_crc_pos] << 8) | rx[miso_crc_pos + 1]);
  if (gen_crc != miso_crc) {
    RCLCPP_WARN(
      rclcpp::get_logger(kLogger),
      "Tenaci read CRC mismatch (reg=0x%03X, calc=0x%04X, miso=0x%04X).",
      static_cast<unsigned>(reg_addr), static_cast<unsigned>(gen_crc),
      static_cast<unsigned>(miso_crc));
    return false;
  }

  out_words.resize(num_words);
  const size_t data_off = tenaci::OOF_LEN + tenaci::CF_WCF_LEN;
  for (size_t w = 0; w < num_words; ++w) {
    const size_t b = data_off + 2 * w;
    out_words[w] = static_cast<uint16_t>((rx[b] << 8) | rx[b + 1]);
  }
  return true;
}

bool SpiTransport::auth_wr_access()
{
  // Mirrors Tenaci_AuthWrAccess (Tenaci.c:480-549) for APP, DBG and TRACE
  // banks (matches sensorIF_Select_TenaciSPI:39-44). 1 ms gap between the
  // two halves of each magic-key pair, matching firmware vTaskDelay(1).
  constexpr auto kAuthGap = std::chrono::milliseconds(1);

  if (!tenaci_write(tenaci::REG_AUTH_APP_0, tenaci::AUTH_KEY_APP_0)) return false;
  std::this_thread::sleep_for(kAuthGap);
  if (!tenaci_write(tenaci::REG_AUTH_APP_1, tenaci::AUTH_KEY_APP_1)) return false;

  if (!tenaci_write(tenaci::REG_AUTH_DBG_0, tenaci::AUTH_KEY_DBG_0)) return false;
  std::this_thread::sleep_for(kAuthGap);
  if (!tenaci_write(tenaci::REG_AUTH_DBG_1, tenaci::AUTH_KEY_DBG_1)) return false;

  if (!tenaci_write(tenaci::REG_AUTH_TRACE_0, tenaci::AUTH_KEY_TRACE_0)) return false;
  std::this_thread::sleep_for(kAuthGap);
  if (!tenaci_write(tenaci::REG_AUTH_TRACE_1, tenaci::AUTH_KEY_TRACE_1)) return false;

  return true;
}

bool SpiTransport::apply_ric_box_register_config()
{
  RCLCPP_INFO(
    rclcpp::get_logger(kLogger),
    "Applying RICBox Tenaci register prelude (%zu writes from config/ric_box_settings.log).",
    std::size(kRicBoxRegisterConfig));

  for (const auto & write : kRicBoxRegisterConfig) {
    if (!tenaci_write(write.reg_addr, write.data)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger), "RICBox register config failed (reg=0x%03X, data=0x%04X).",
        static_cast<unsigned>(write.reg_addr), static_cast<unsigned>(write.data));
      return false;
    }
  }
  return true;
}

bool SpiTransport::tenaci_bringup()
{
  // Caller (initialize()) must have already run auth_wr_access(); the prelude
  // and the writes below all live in banks unlocked by that call.

  // SignRst - Tenaci_SignRst (Tenaci.c:558-562).
  if (!tenaci_write(tenaci::REG_FSRST, tenaci::SIGN_RST_VALUE)) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "Tenaci SignRst failed.");
    return false;
  }

  // WrIrqm - IRQML and IRQMH must be inverses (Tenaci.c:615-632).
  const uint16_t irqml = tenaci::IRQML_DEFAULT & tenaci::IRQM_RESERVED_MASK;
  const uint16_t irqmh =
    static_cast<uint16_t>((~tenaci::IRQML_DEFAULT) & tenaci::IRQM_RESERVED_MASK);
  if (!tenaci_write(tenaci::REG_IRQML, irqml)) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "Tenaci WrIrqm(IRQML) failed.");
    return false;
  }
  if (!tenaci_write(tenaci::REG_IRQMH, irqmh)) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "Tenaci WrIrqm(IRQMH) failed.");
    return false;
  }

  // WrPwrCfg - Tenaci_WrPwrCfg (Tenaci.c:573-588).
  if (!tenaci_write(tenaci::REG_POWER_CFG, tenaci::POWER_CFG_DEFAULT)) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "Tenaci WrPwrCfg failed.");
    return false;
  }

  RCLCPP_INFO(rclcpp::get_logger(kLogger), "Tenaci bring-up complete.");
  return true;
}

bool SpiTransport::initialize()
{
  // Auth APP/DBG/TRACE banks once up front so both the RICBox prelude
  // (which touches APP/TRACE plus the undocumented 0x0E03 register) and
  // tenaci_bringup() (which writes IRQML/IRQMH/POWER_CFG in APP) can run
  // without re-issuing the auth keys.
  if (!auth_wr_access()) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "Tenaci auth failed.");
    return false;
  }
  if (!apply_ric_box_register_config()) {
    return false;
  }
  if (!tenaci_bringup()) {
    return false;
  }
  return start_measurement();
}

bool SpiTransport::start_measurement()
{
  // RICBox StartSensor sends meas_config=0x003f and meas_time_us=0x096d.
  // Firmware truncates 2413 us to 2 ms, adds TENACI_MSMT_PERIOD_EXTRA_TIME_MS,
  // and drives Tenaci_DoMsmt from that periodic timer.
  if (!tenaci_write(tenaci::REG_MSMT_EXECUTE, kRicBoxMeasurementMask)) {
    return false;
  }

  measurement_pending_ = true;
  measurement_ready_time_ = std::chrono::steady_clock::now() + kRicBoxMeasurementPeriod;
  return true;
}

bool SpiTransport::wait_for_measurement_ready()
{
  if (!measurement_pending_ && !start_measurement()) {
    return false;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now < measurement_ready_time_) {
    std::this_thread::sleep_until(measurement_ready_time_);
  }

  measurement_pending_ = false;
  return true;
}

bool SpiTransport::read_pad_iq(
  std::array<int16_t, NUM_PADS> & i_values, std::array<int16_t, NUM_PADS> & q_values)
{
  if (fd_ < 0) {
    return false;
  }

  if (!wait_for_measurement_ready()) {
    return false;
  }

  // Read 14 registers starting at 0x214 — covers I/Q for pads 0..6 only.
  // Layout: [I0 Q0 I1 Q1 ... I6 Q6], each 16-bit big-endian, already
  // host-endian after tenaci_read which does the byte-swap.
  std::vector<uint16_t> words;
  if (!tenaci_read(tenaci::REG_PAD0_I, tenaci::PAD_IQ_COUNT_REGS, words)) {
    return false;
  }
  if (words.size() != tenaci::PAD_IQ_COUNT_REGS) {
    return false;
  }

  if (!start_measurement()) {
    return false;
  }

  for (size_t ch = 0; ch < NUM_PADS; ++ch) {
    i_values[ch] = static_cast<int16_t>(words[2 * ch]);
    q_values[ch] = static_cast<int16_t>(words[2 * ch + 1]);
  }
  return true;
}

}  // namespace ssc_tactile_glove_ros2_control
