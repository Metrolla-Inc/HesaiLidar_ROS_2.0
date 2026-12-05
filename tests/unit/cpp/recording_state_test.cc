// Drives src/manager/recording_state.hpp (the node's playback state writer) without ROS.
// Usage: recording_state_test STATE_FILE  -- prints one line per step; tests/unit/test_recording_state.py checks them.
#include "manager/recording_state.hpp"

#include <fstream>
#include <iostream>
#include <sstream>

static std::string Read(const std::string& path) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

int main(int argc, char** argv) {
  using metrolla::RecordingState;
  if (argc != 2) return 2;
  const std::string path = argv[1];
  RecordingState& state = RecordingState::Get();
  state.Configure(path, "2026-12-04T23:10:05Z");
  auto t0 = RecordingState::Clock::now();
  for (double t = 100.0; t < 101.0; t += 0.1) state.OnFrame(t, false);  // one play, 10 clouds
  state.Poll(t0);
  std::cout << "no-loop-yet " << state.Loops() << " " << (Read(path).empty() ? "none" : Read(path));
  if (Read(path).empty()) std::cout << "\n";
  state.OnFrame(100.0, false);  // rewound
  state.Poll(t0);
  std::cout << "after-loop-1 " << Read(path);
  state.OnFrame(100.1, false);
  state.OnFrame(100.0, false);  // a second rewind within the same second
  state.Poll(t0 + std::chrono::milliseconds(500));
  std::cout << "rate-limited " << Read(path);
  state.Poll(t0 + std::chrono::milliseconds(1100));
  std::cout << "after-a-second " << Read(path);
  state.End(1796425865);
  std::cout << "ended " << Read(path);
  state.End(1796425999);  // only once
  state.OnFrame(1.0, false);
  state.Poll(t0 + std::chrono::seconds(10));
  std::cout << "still-ended " << Read(path);
  std::cout << "rfc3339 " << metrolla::Rfc3339Utc(0) << "\n";
  // Pacing: 6 clouds 0.1 s apart take 0.5 s; a rewind re-anchors (no wait); a jump of 5 s too.
  RecordingState pacer;
  auto p0 = RecordingState::Clock::now();
  for (int i = 0; i < 6; i++) pacer.OnFrame(200.0 + 0.1 * i);
  auto p1 = RecordingState::Clock::now();
  pacer.OnFrame(200.0);
  pacer.OnFrame(205.0);
  auto p2 = RecordingState::Clock::now();
  std::cout << "paced-ms " << std::chrono::duration_cast<std::chrono::milliseconds>(p1 - p0).count()
            << " " << std::chrono::duration_cast<std::chrono::milliseconds>(p2 - p1).count() << "\n";
  return 0;
}
