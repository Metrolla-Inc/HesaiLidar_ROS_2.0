// Drives the vendor SDK's own UdpParser (libhesai/UdpParser/udp_parser.cc, as the image builds it:
// with or without patches/sdk/0001) the way Lidar::Init does before a decoder exists: every packet
// goes to DecodePacket, which hands it to CreatGeneralParser. Prints one "key value" per line.
//
// Packets (layouts from the SDK's headers, confirmed on a real AT128P capture, AGENTS.md):
//   fault    99 B, FaultMessageVersion4_3 (udp_protocol_v4_3.h): sob 0xCD 0xDC, version 3, UTC 6,
//            timestamp 4, operate/fault state, code type, rolling counter (byte 16), ..., CRC-32 of
//            bytes 0-62 little-endian at 63-66, 32 bytes of cyber security
//   someip   the same fault message after a 21-byte SOME/IP header (SOMEIP_OFFSET)
//   garbage  1118 B starting 0x00 0x00 (no delimiter at all: not data, not a fault message)
//   data     1118 B starting 0xEE 0xFF 4 3 (AT128 point-cloud protocol 4.3)
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "manager/fault_message.hpp"
#include "udp_parser.h"

using namespace hesai::lidar;

static int g_delimiter_warnings = 0;
static int g_other_warnings = 0;

static uint32_t Crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

static UdpPacket FaultPacket(uint8_t rolling, size_t offset) {
  uint8_t fault[99];
  std::memset(fault, 0, sizeof(fault));
  fault[0] = 0xCD;
  fault[1] = 0xDC;
  fault[2] = 3;      // version_info
  fault[13] = 0x02;  // operate_state
  fault[14] = 0x05;  // fault_state
  fault[15] = 0x01;  // fault_code_type
  fault[16] = rolling;
  const uint32_t crc = Crc32(fault, 63);
  for (int i = 0; i < 4; ++i) fault[63 + i] = static_cast<uint8_t>(crc >> (8 * i));
  UdpPacket packet;
  std::memcpy(packet.buffer + offset, fault, sizeof(fault));
  for (size_t i = 0; i < offset; ++i) packet.buffer[i] = static_cast<uint8_t>(0x10 + i);
  packet.packet_len = static_cast<uint16_t>(offset + sizeof(fault));
  return packet;
}

static UdpPacket Packet(uint8_t b0, uint8_t b1, uint8_t major, uint8_t minor) {
  UdpPacket packet;
  packet.buffer[0] = b0;
  packet.buffer[1] = b1;
  packet.buffer[2] = major;
  packet.buffer[3] = minor;
  packet.packet_len = 1118;
  return packet;
}

int main() {
  Logger::GetInstance().setLogLevelRule(HESAI_LOG_DEBUG | HESAI_LOG_INFO | HESAI_LOG_WARNING |
                                        HESAI_LOG_ERROR | HESAI_LOG_FATAL);
  Logger::GetInstance().bindLogCallback(
      [](LOGLEVEL level, const char*, int, const char*, char* msg) {
        if (level != HESAI_LOG_WARNING) return;
        if (std::string(msg) == "Packet with invaild delimiter") {
          ++g_delimiter_warnings;
        } else {
          ++g_other_warnings;
        }
      });

  UdpParser<LidarPointXYZIRT> parser;
  LidarDecodedFrame<LidarPointXYZIRT> frame;

  for (uint8_t i = 0; i < 5; ++i) {
    UdpPacket fault = FaultPacket(static_cast<uint8_t>(0x5f + i), 0);
    parser.DecodePacket(frame, fault);
  }
  UdpPacket someip = FaultPacket(0x64, SOMEIP_OFFSET);
  parser.DecodePacket(frame, someip);
  std::printf("after-faults warnings=%d skipped=%llu decoder=%s\n", g_delimiter_warnings,
              static_cast<unsigned long long>(metrolla::FaultMessagesBeforeDecoder().load()),
              parser.GetGeneralParser() == nullptr ? "none" : parser.GetLidarType().c_str());

  UdpPacket garbage = Packet(0x00, 0x00, 0, 0);
  parser.DecodePacket(frame, garbage);
  parser.DecodePacket(frame, garbage);
  std::printf("after-garbage warnings=%d skipped=%llu decoder=%s\n", g_delimiter_warnings,
              static_cast<unsigned long long>(metrolla::FaultMessagesBeforeDecoder().load()),
              parser.GetGeneralParser() == nullptr ? "none" : parser.GetLidarType().c_str());

  UdpPacket data = Packet(0xEE, 0xFF, 4, 3);
  parser.DecodePacket(frame, data);
  std::printf("after-data warnings=%d skipped=%llu decoder=%s other-warnings=%d\n",
              g_delimiter_warnings,
              static_cast<unsigned long long>(metrolla::FaultMessagesBeforeDecoder().load()),
              parser.GetGeneralParser() == nullptr ? "none" : parser.GetLidarType().c_str(),
              g_other_warnings);
  return 0;
}
