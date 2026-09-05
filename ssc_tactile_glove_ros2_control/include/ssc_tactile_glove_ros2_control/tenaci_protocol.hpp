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
// Tenaci IC SPI protocol constants and CRC-16 helper, ported from the
// raa2p_com_fw-tenaci firmware. Mirrors:
//   ref/raa2p_com_fw-tenaci/src/DRV/Tenaci/Tenaci.h
//   ref/raa2p_com_fw-tenaci/src/DRV/Tenaci/Tenaci_reg.h
//   ref/raa2p_com_fw-tenaci/src/DRV/Tenaci/Tenaci_cfg.h
//   ref/raa2p_com_fw-tenaci/src/APP/DATA_RW/Data_RW_CRC.c (poly 0x755B LUT)
//
#pragma once

#include <cstddef>
#include <cstdint>

namespace ssc_tactile_glove_ros2_control::tenaci
{

// Tenaci application register addresses (Tenaci_reg.h).
inline constexpr uint16_t REG_IRQML = 0x004;
inline constexpr uint16_t REG_IRQMH = 0x005;
inline constexpr uint16_t REG_POWER_CFG = 0x008;
inline constexpr uint16_t REG_MSMT_EXECUTE = 0x025;
inline constexpr uint16_t REG_MSMT_STATUS = 0x026;
inline constexpr uint16_t REG_IRE = 0x200;
inline constexpr uint16_t REG_FSRST = 0x213;

// Authorization (write-access unlock) registers (Tenaci_reg.h).
inline constexpr uint16_t REG_AUTH_APP_0 = 0x7F0;
inline constexpr uint16_t REG_AUTH_APP_1 = 0x7F1;
inline constexpr uint16_t REG_AUTH_DBG_0 = 0x7F2;
inline constexpr uint16_t REG_AUTH_DBG_1 = 0x7F3;
inline constexpr uint16_t REG_AUTH_TRACE_0 = 0x7F6;
inline constexpr uint16_t REG_AUTH_TRACE_1 = 0x7F7;

// Magic auth keys (Tenaci.c lines 487, 494, 503, 510, 535, 542).
inline constexpr uint16_t AUTH_KEY_APP_0 = 0xA10F;
inline constexpr uint16_t AUTH_KEY_APP_1 = 0x4ECD;
inline constexpr uint16_t AUTH_KEY_DBG_0 = 0x734D;
inline constexpr uint16_t AUTH_KEY_DBG_1 = 0x4665;
inline constexpr uint16_t AUTH_KEY_TRACE_0 = 0xD806;
inline constexpr uint16_t AUTH_KEY_TRACE_1 = 0x4DCF;

// Default config values (Tenaci_cfg.h:77, 99 and Tenaci.c:78).
inline constexpr uint16_t POWER_CFG_DEFAULT = 0x001F;  // PTAT|FADC|ADC|SNS|DAC enabled
inline constexpr uint16_t IRQML_DEFAULT = 0x0010;      // MEND
inline constexpr uint16_t IRQM_RESERVED_MASK = 0x81FF;
inline constexpr uint16_t SIGN_RST_VALUE = 0xFFFF;
inline constexpr uint16_t MSMT_EXECUTE_ALL = 0xFFFF;  // matches firmware default

// SPI command bytes — top byte of the Command Frame (Tenaci.c:64-67).
inline constexpr uint8_t CMD_APP_WR = 0x30;  // application write (CRC-protected)
inline constexpr uint8_t CMD_APP_RD = 0xC0;  // application read  (CRC-protected)

// Frame layout (Tenaci.h:69-71, Tenaci.c:83).
inline constexpr size_t OOF_LEN = 2;        // out-of-frame leading dummy bytes from Tenaci
inline constexpr size_t CF_WCF_LEN = 4;     // command frame + word-count/data frame
inline constexpr size_t CRC_LEN = 2;        // CRC-16 frame
inline constexpr size_t SPI_WRITE_LEN = 8;  // CF(2)+DF(2)+CRC(2)+OOF(2) — full write transfer

// Number of pads exposed by the glove (kept here so tenaci_protocol stays
// self-contained; mirrors NUM_PADS in the hardware interface).
inline constexpr size_t NUM_PADS = 7;

// Channel-to-register mapping. The host's existing serial parser at
// ssc_tactile_glove_hardware_interface.cpp:501-519 reads I/Q from de-escaped
// frame offset 44 = payload byte 40 = Tenaci register word index 20 =
// register address 0x214. Pads 0..6 occupy registers 0x214..0x221 with I/Q
// interleaved. So pad N has I at REG_IRE + 0x14 + 2*N, Q at REG_IRE + 0x15 +
// 2*N.
inline constexpr uint16_t REG_PAD0_I = REG_IRE + 0x14;
inline constexpr size_t PAD_IQ_COUNT_REGS = NUM_PADS * 2;  // 14 16-bit registers

// CRC-16 with polynomial 0x755B, lookup-table version. Verbatim port of
// crc16_0x755B / crc16_0x755B_lut from
// ref/raa2p_com_fw-tenaci/src/APP/DATA_RW/Data_RW_CRC.c (lines 297-326).
inline constexpr uint16_t kCrc16_0x755B_Lut[256] = {
  0x0000, 0x755B, 0xEAB6, 0x9FED, 0xA037, 0xD56C, 0x4A81, 0x3FDA, 0x3535, 0x406E, 0xDF83, 0xAAD8,
  0x9502, 0xE059, 0x7FB4, 0x0AEF, 0x6A6A, 0x1F31, 0x80DC, 0xF587, 0xCA5D, 0xBF06, 0x20EB, 0x55B0,
  0x5F5F, 0x2A04, 0xB5E9, 0xC0B2, 0xFF68, 0x8A33, 0x15DE, 0x6085, 0xD4D4, 0xA18F, 0x3E62, 0x4B39,
  0x74E3, 0x01B8, 0x9E55, 0xEB0E, 0xE1E1, 0x94BA, 0x0B57, 0x7E0C, 0x41D6, 0x348D, 0xAB60, 0xDE3B,
  0xBEBE, 0xCBE5, 0x5408, 0x2153, 0x1E89, 0x6BD2, 0xF43F, 0x8164, 0x8B8B, 0xFED0, 0x613D, 0x1466,
  0x2BBC, 0x5EE7, 0xC10A, 0xB451, 0xDCF3, 0xA9A8, 0x3645, 0x431E, 0x7CC4, 0x099F, 0x9672, 0xE329,
  0xE9C6, 0x9C9D, 0x0370, 0x762B, 0x49F1, 0x3CAA, 0xA347, 0xD61C, 0xB699, 0xC3C2, 0x5C2F, 0x2974,
  0x16AE, 0x63F5, 0xFC18, 0x8943, 0x83AC, 0xF6F7, 0x691A, 0x1C41, 0x239B, 0x56C0, 0xC92D, 0xBC76,
  0x0827, 0x7D7C, 0xE291, 0x97CA, 0xA810, 0xDD4B, 0x42A6, 0x37FD, 0x3D12, 0x4849, 0xD7A4, 0xA2FF,
  0x9D25, 0xE87E, 0x7793, 0x02C8, 0x624D, 0x1716, 0x88FB, 0xFDA0, 0xC27A, 0xB721, 0x28CC, 0x5D97,
  0x5778, 0x2223, 0xBDCE, 0xC895, 0xF74F, 0x8214, 0x1DF9, 0x68A2, 0xCCBD, 0xB9E6, 0x260B, 0x5350,
  0x6C8A, 0x19D1, 0x863C, 0xF367, 0xF988, 0x8CD3, 0x133E, 0x6665, 0x59BF, 0x2CE4, 0xB309, 0xC652,
  0xA6D7, 0xD38C, 0x4C61, 0x393A, 0x06E0, 0x73BB, 0xEC56, 0x990D, 0x93E2, 0xE6B9, 0x7954, 0x0C0F,
  0x33D5, 0x468E, 0xD963, 0xAC38, 0x1869, 0x6D32, 0xF2DF, 0x8784, 0xB85E, 0xCD05, 0x52E8, 0x27B3,
  0x2D5C, 0x5807, 0xC7EA, 0xB2B1, 0x8D6B, 0xF830, 0x67DD, 0x1286, 0x7203, 0x0758, 0x98B5, 0xEDEE,
  0xD234, 0xA76F, 0x3882, 0x4DD9, 0x4736, 0x326D, 0xAD80, 0xD8DB, 0xE701, 0x925A, 0x0DB7, 0x78EC,
  0x104E, 0x6515, 0xFAF8, 0x8FA3, 0xB079, 0xC522, 0x5ACF, 0x2F94, 0x257B, 0x5020, 0xCFCD, 0xBA96,
  0x854C, 0xF017, 0x6FFA, 0x1AA1, 0x7A24, 0x0F7F, 0x9092, 0xE5C9, 0xDA13, 0xAF48, 0x30A5, 0x45FE,
  0x4F11, 0x3A4A, 0xA5A7, 0xD0FC, 0xEF26, 0x9A7D, 0x0590, 0x70CB, 0xC49A, 0xB1C1, 0x2E2C, 0x5B77,
  0x64AD, 0x11F6, 0x8E1B, 0xFB40, 0xF1AF, 0x84F4, 0x1B19, 0x6E42, 0x5198, 0x24C3, 0xBB2E, 0xCE75,
  0xAEF0, 0xDBAB, 0x4446, 0x311D, 0x0EC7, 0x7B9C, 0xE471, 0x912A, 0x9BC5, 0xEE9E, 0x7173, 0x0428,
  0x3BF2, 0x4EA9, 0xD144, 0xA41F,
};

inline uint16_t crc16_0x755B(const uint8_t * data, size_t size)
{
  uint16_t remainder = 0;
  for (size_t i = 0; i < size; ++i) {
    const uint8_t pos = static_cast<uint8_t>((remainder >> 8) ^ data[i]);
    remainder = static_cast<uint16_t>((remainder << 8) ^ kCrc16_0x755B_Lut[pos]);
  }
  return remainder;
}

}  // namespace ssc_tactile_glove_ros2_control::tenaci
