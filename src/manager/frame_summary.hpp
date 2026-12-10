// Metrolla: the driver's periodic summary instead of one log line per cloud (C++14, no ROS, no
// SDK). Not vendor code.
//
// The vendor driver printed "frame:N points:P packet:K start time:S end time:E" for every cloud:
// 10 lines a second in `docker logs` for a 10 Hz sensor. That line is now at ROS debug level
// (`--ros-args --log-level hesai_ros_driver_node:=debug` shows it again), and the driver prints
//
//   hesai-driver: first cloud: frame N, P points, K packets; F fault-message packets skipped before it; then a summary once a minute
//   hesai-driver: last 60 s: C clouds (frames A-B, M missing), K packets, L lost, F fault messages
//
// "missing" counts frame numbers skipped between clouds (a frame the SDK dropped or did not
// publish); "lost" is the SDK's own sequence-number count (enable_packet_loss_tool, on in every
// model configuration; "loss not counted" when the SDK counted nothing); "fault messages" are the
// ones the SDK decoded (AT128 and ATX; the other decoders ignore them).
//
// OnFrame and OnFaultMessage are called from the SDK's processing thread (the callbacks).
#ifndef METROLLA_FRAME_SUMMARY_HPP_
#define METROLLA_FRAME_SUMMARY_HPP_

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <string>

namespace metrolla {

class FrameSummary {
 public:
  explicit FrameSummary(double period_s = 60.0) : period_s_(period_s) {}

  void OnFaultMessage() { fault_messages_.fetch_add(1, std::memory_order_relaxed); }

  // One published cloud. now_s: a monotonic clock in seconds (the host's, not the packets': a
  // recording goes back in time at each loop). seq_total/seq_lost: the SDK's cumulative
  // sequence-number counts (packets seen, packets lost). faults_before_decoder: FaultMessagesBeforeDecoder(). Returns the line
  // to print, or "" (at most one line per period after the first cloud's).
  std::string OnFrame(double now_s, uint32_t frame_index, uint32_t points, uint32_t packets,
                      uint64_t seq_total, uint64_t seq_lost, uint64_t faults_before_decoder) {
    std::string line;
    if (!started_) {
      started_ = true;
      window_start_s_ = now_s;
      seq_total_at_start_ = seq_total;
      seq_lost_at_start_ = seq_lost;
      fault_at_start_ = fault_messages_.load(std::memory_order_relaxed);
      line = Format("hesai-driver: first cloud: frame %u, %u points, %u packets; %llu fault-message "
                    "packets skipped before it; then a summary once a minute",
                    frame_index, points, packets,
                    static_cast<unsigned long long>(faults_before_decoder));
    } else if (frame_index > last_index_ + 1) {
      missing_ += frame_index - last_index_ - 1;
    }
    if (clouds_ == 0) first_index_ = frame_index;  // the window's first cloud
    // A frame number that does not grow (the SDK restarted its count) is not counted as missing.
    last_index_ = frame_index;
    clouds_ += 1;
    packets_ += packets;
    const double elapsed = now_s - window_start_s_;
    if (line.empty() && elapsed >= period_s_) {
      const uint64_t faults = fault_messages_.load(std::memory_order_relaxed);
      const std::string lost =
          seq_total == 0
              ? std::string("loss not counted")
              : Format("%llu lost", static_cast<unsigned long long>(seq_lost - seq_lost_at_start_));
      line = Format("hesai-driver: last %.0f s: %llu clouds (frames %u-%u, %llu missing), %llu packets, "
                    "%s, %llu fault messages",
                    elapsed, static_cast<unsigned long long>(clouds_), first_index_, frame_index,
                    static_cast<unsigned long long>(missing_),
                    static_cast<unsigned long long>(packets_), lost.c_str(),
                    static_cast<unsigned long long>(faults - fault_at_start_));
      // The next window starts after this cloud.
      window_start_s_ = now_s;
      clouds_ = 0;
      packets_ = 0;
      missing_ = 0;
      seq_total_at_start_ = seq_total;
      seq_lost_at_start_ = seq_lost;
      fault_at_start_ = faults;
    }
    return line;
  }

 private:
  template <typename... Args>
  static std::string Format(const char* format, Args... args) {
    char text[320];
    std::snprintf(text, sizeof(text), format, args...);
    return text;
  }

  double period_s_;
  bool started_ = false;
  double window_start_s_ = 0;
  uint32_t first_index_ = 0;
  uint32_t last_index_ = 0;
  uint64_t clouds_ = 0;
  uint64_t packets_ = 0;
  uint64_t missing_ = 0;
  uint64_t seq_total_at_start_ = 0;
  uint64_t seq_lost_at_start_ = 0;
  uint64_t fault_at_start_ = 0;
  std::atomic<uint64_t> fault_messages_{0};
};

}  // namespace metrolla

#endif  // METROLLA_FRAME_SUMMARY_HPP_
