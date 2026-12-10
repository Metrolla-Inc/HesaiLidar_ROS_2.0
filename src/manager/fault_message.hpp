// Metrolla: Hesai fault-message packets on the data port (C++14, no ROS, no SDK).
//
// An AT128 sends its fault messages to the data port too (a real AT128P, firmware 4.50.19: 99-byte
// packets, about 200 a second, beside the 1118-byte data packets). A fault message starts with the
// delimiter 0xCD 0xDC (`sob` of FaultMessageVersion4_3 in the SDK's
// libhesai/UdpProtocol/udp_protocol_v4_3.h; the SDK's processing thread, HesaiLidarSdk::Run, routes
// packets with it to ParserFaultMessage), a data packet with 0xEE 0xFF. Either may follow a SOME/IP
// header (the SDK's SOMEIP_OFFSET).
//
// Before the SDK has a decoder, Lidar::Init hands every packet to UdpParser::CreatGeneralParser,
// which warned "Packet with invaild delimiter" for each fault message. patches/sdk/0001 makes it
// skip and count them here instead; any other packet without a data delimiter is still warned.
#ifndef METROLLA_FAULT_MESSAGE_HPP_
#define METROLLA_FAULT_MESSAGE_HPP_

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace metrolla {

constexpr uint8_t kFaultDelimiter0 = 0xCD;
constexpr uint8_t kFaultDelimiter1 = 0xDC;

// True when the packet starts with the fault-message delimiter, at byte 0 or after a SOME/IP
// header of someip_offset bytes.
inline bool IsFaultMessage(const uint8_t* packet, std::size_t len, std::size_t someip_offset) {
  if (packet == nullptr) return false;
  if (len >= 2 && packet[0] == kFaultDelimiter0 && packet[1] == kFaultDelimiter1) return true;
  return len >= someip_offset + 2 && packet[someip_offset] == kFaultDelimiter0 &&
         packet[someip_offset + 1] == kFaultDelimiter1;
}

// Fault messages skipped before the decoder existed (one counter for the process: one sensor per
// driver). Reported once, in the driver's first-cloud line.
inline std::atomic<uint64_t>& FaultMessagesBeforeDecoder() {
  static std::atomic<uint64_t> count{0};
  return count;
}

}  // namespace metrolla

#endif  // METROLLA_FAULT_MESSAGE_HPP_
