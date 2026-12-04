// Metrolla: the playback state of a recording (RECORDING_STATE_FILE, AGENTS.md "Recording
// playback"). Not vendor code.
//
// The SDK gives no hook for the end of a pcap file or for a rewind: PcapSource::next() rewinds
// silently (pcap_source.cc, is_loop) and only sets is_pcap_end when it stops (Lidar::IsPlayEnded).
// Its source is private to Lidar, and the SDK is the vendor's submodule, so it is not changed.
// So: the end of a single play is Lidar::IsPlayEnded(); a rewind is a cloud whose start time (the
// packets' own clock, TIME_MODE is never "host" with a recording) is earlier than the one before.
//
// The file is written atomically: a temporary file in the same directory, fsync, rename.
//
// Pacing: the SDK's own pcap_play_synchronization (udp_parser.cc, every 50 packets) takes the host
// time for the next window before it sleeps, so every other window sleeps nothing and a file plays
// at about twice its speed (measured with the v2.0.10 SDK on a real XT32 capture: 19 clouds/s for
// a 10 Hz sensor). OnFrame therefore also holds each cloud until the host clock reaches the cloud's
// recorded start (anchored at the first cloud and again after a rewind or a jump of over 1 s). It
// runs in the SDK's decoding thread (the cloud callback), so the decoding waits too.
#pragma once

#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

namespace metrolla {

inline std::string Rfc3339Utc(std::time_t when) {
  std::tm tm_utc{};
  gmtime_r(&when, &tm_utc);
  char text[32];
  std::strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
  return text;
}

class RecordingState {
 public:
  using Clock = std::chrono::steady_clock;

  static RecordingState& Get() {
    static RecordingState state;
    return state;
  }

  // path: RECORDING_STATE_FILE ("" writes nothing); started_at: the time the contract wrote the
  // first state ("playing", 0 loops) before the node started.
  void Configure(const std::string& path, const std::string& started_at) {
    std::lock_guard<std::mutex> lock(mutex_);
    path_ = path;
    started_at_ = started_at.empty() ? Rfc3339Utc(std::time(nullptr)) : started_at;
  }

  // Each decoded cloud of a recording, with its start time in seconds (the packets' own clock).
  // Returns when the cloud is due (pace = true: real time).
  void OnFrame(double start, bool pace = true, Clock::time_point now = Clock::now()) {
    Clock::time_point due;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const bool rewound = have_last_ && start < last_start_ - 0.001;
      if (rewound) {
        ++loops_;  // the file was rewound: one more complete play
      }
      if (!have_last_ || rewound || start - last_start_ > 1.0) {
        anchor_wall_ = now;
        anchor_start_ = start;
      }
      last_start_ = start;
      have_last_ = true;
      due = anchor_wall_ + std::chrono::duration_cast<Clock::duration>(
                               std::chrono::duration<double>(start - anchor_start_));
    }
    if (pace && due > Clock::now()) std::this_thread::sleep_until(due);
  }

  // Called by the node's main loop: after a loop, writes "playing" with the count, at most once
  // a second (a burst of short loops is written as one).
  void Poll(Clock::time_point now = Clock::now()) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (path_.empty() || ended_ || loops_ == written_loops_) return;
    if (wrote_once_ && now - last_write_ < std::chrono::seconds(1)) return;
    WriteLocked("playing", loops_, "");
    written_loops_ = loops_;
    last_write_ = now;
    wrote_once_ = true;
  }

  // The end of a single play (RECORDING_LOOP=0): "ended", every play counted, once.
  void End(std::time_t when = std::time(nullptr)) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (ended_) return;
    ended_ = true;
    if (!path_.empty()) WriteLocked("ended", loops_ + 1, Rfc3339Utc(when));
  }

  uint64_t Loops() {
    std::lock_guard<std::mutex> lock(mutex_);
    return loops_;
  }

 private:
  void WriteLocked(const char* state, uint64_t loops, const std::string& ended_at) {
    std::string body = std::string("{\"state\": \"") + state + "\", \"loops_done\": " +
                       std::to_string(loops) + ", \"started_at\": \"" + started_at_ + "\"";
    if (!ended_at.empty()) body += ", \"ended_at\": \"" + ended_at + "\"";
    body += "}\n";
    const std::string::size_type slash = path_.rfind('/');
    const std::string dir = slash == std::string::npos ? "." : path_.substr(0, slash);
    const std::string base = slash == std::string::npos ? path_ : path_.substr(slash + 1);
    const std::string tmp = dir + "/." + base + "." + std::to_string(getpid()) + ".tmp";
    FILE* out = std::fopen(tmp.c_str(), "w");
    bool ok = out != nullptr;
    if (ok) {
      ok = std::fwrite(body.data(), 1, body.size(), out) == body.size();
      ok = std::fflush(out) == 0 && ok;
      ok = fsync(fileno(out)) == 0 && ok;
      ok = std::fclose(out) == 0 && ok;
    }
    ok = ok && chmod(tmp.c_str(), 0644) == 0 && std::rename(tmp.c_str(), path_.c_str()) == 0;
    if (!ok) {
      std::remove(tmp.c_str());
      if (!warned_) {
        std::cerr << "hesai-driver: cannot write the recording state file " << path_ << std::endl;
        warned_ = true;
      }
    }
  }

  std::mutex mutex_;
  std::string path_;
  std::string started_at_;
  bool have_last_ = false;
  double last_start_ = 0;
  Clock::time_point anchor_wall_{};
  double anchor_start_ = 0;
  uint64_t loops_ = 0;
  uint64_t written_loops_ = 0;
  bool wrote_once_ = false;
  bool ended_ = false;
  bool warned_ = false;
  Clock::time_point last_write_{};
};

}  // namespace metrolla
