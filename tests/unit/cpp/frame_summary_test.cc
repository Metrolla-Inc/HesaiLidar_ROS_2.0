// Drives src/manager/frame_summary.hpp and fault_message.hpp (no ROS, no SDK). Prints one
// "step: line" per line printed by the summary, "step: -" when it prints nothing.
#include <cstdint>
#include <cstdio>
#include <string>

#include "manager/fault_message.hpp"
#include "manager/frame_summary.hpp"

static void Show(const char* step, const std::string& line) {
  std::printf("%s: %s\n", step, line.empty() ? "-" : line.c_str());
}

int main() {
  // A 10 Hz sensor: 625 packets a cloud, 200 fault messages a second, 6 before the decoder.
  metrolla::FrameSummary summary;
  long ms = 1000000;  // whole milliseconds, so 600 x 0.1 s is exactly 60 s
  uint32_t frame = 193;
  uint64_t seq = 0, lost = 0;
  Show("first", summary.OnFrame(ms / 1000.0, frame, 160000, 625, seq += 625, lost, 6));
  int printed = 0;
  // 599 more clouds 0.1 s apart (59.9 s): nothing printed.
  for (int i = 1; i < 600; ++i) {
    for (int k = 0; k < 20; ++k) summary.OnFaultMessage();
    ms += 100;
    if (!summary.OnFrame(ms / 1000.0, ++frame, 160000, 625, seq += 625, lost, 6).empty()) ++printed;
  }
  std::printf("printed-in-first-minute: %d\n", printed);
  // The 601st cloud, 60.0 s after the first: the summary.
  for (int k = 0; k < 20; ++k) summary.OnFaultMessage();
  ms += 100;
  Show("minute-1", summary.OnFrame(ms / 1000.0, ++frame, 160000, 625, seq += 625, lost, 6));
  // Next minute: frames 2 and 3 of every 100 missing (SDK dropped them), 5 packets lost.
  printed = 0;
  for (int i = 0; i < 590; ++i) {
    ms += 100;
    frame += (i % 100 == 0) ? 3 : 1;
    if (i == 7) lost += 5;
    if (!summary.OnFrame(ms / 1000.0, frame, 160000, 625, seq += 625, lost, 6).empty()) ++printed;
  }
  std::printf("printed-in-second-minute: %d\n", printed);
  ms += 1000;  // a gap in the stream: the window closes at the next cloud
  Show("minute-2", summary.OnFrame(ms / 1000.0, ++frame, 160000, 625, seq += 625, lost, 6));
  // The SDK's frame count starts again (a restart of its count): not counted as missing.
  ms += 61000;
  Show("restart", summary.OnFrame(ms / 1000.0, 1, 160000, 625, seq += 625, lost, 6));

  // A decoder without sequence counting (enable_packet_loss_tool off): loss not counted.
  metrolla::FrameSummary uncounted(60.0);
  Show("uncounted-first", uncounted.OnFrame(0.0, 1, 1000, 250, 0, 0, 0));
  Show("uncounted-minute", uncounted.OnFrame(60.0, 2, 1000, 250, 0, 0, 0));

  // fault_message.hpp: the delimiter at byte 0 or after a SOME/IP header, nothing else.
  const uint8_t fault[4] = {0xCD, 0xDC, 3, 0};
  const uint8_t data[4] = {0xEE, 0xFF, 4, 3};
  uint8_t someip[25] = {0};
  someip[21] = 0xCD;
  someip[22] = 0xDC;
  const uint8_t swapped[2] = {0xDC, 0xCD};
  std::printf("is-fault: %d %d %d %d %d %d %d\n", metrolla::IsFaultMessage(fault, 4, 21),
              metrolla::IsFaultMessage(data, 4, 21), metrolla::IsFaultMessage(someip, 25, 21),
              metrolla::IsFaultMessage(someip, 22, 21), metrolla::IsFaultMessage(fault, 1, 21),
              metrolla::IsFaultMessage(swapped, 2, 21), metrolla::IsFaultMessage(nullptr, 99, 21));
  return 0;
}
