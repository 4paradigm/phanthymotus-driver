#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <optional>

namespace motus::openxr_capture {

struct FrameTiming {
  using Clock = std::chrono::steady_clock;
  Clock::duration wait{}, render{}, sync{}, end{}, send{};
  bool sent{false};
};

struct StageTiming {
  FrameTiming::Clock::duration total{}, peak{};

  void Add(FrameTiming::Clock::duration elapsed) {
    total += elapsed;
    peak = std::max(peak, elapsed);
  }

  double MeanMs(unsigned count) const {
    return std::chrono::duration<double, std::milli>(total).count() / count;
  }
  double PeakMs() const {
    return std::chrono::duration<double, std::milli>(peak).count();
  }
};

struct FrameTimingReport {
  unsigned intervals{0}, sent{0};
  std::int64_t elapsed_ns{0}, peak_gap_ns{0};
  StageTiming wait, render, sync, end, send;

  double SampleHz() const { return intervals * 1e9 / elapsed_ns; }
};

// Only aggregate durations and counts. Use the actual acquisition clock, not
// the render rate or the number of messages observed by a remote subscriber.
class FrameTimingWindow {
 public:
  void Reset() {
    previous_ns_.reset();
    report_ = {};
  }

  std::optional<FrameTimingReport> Observe(
      std::int64_t sample_ns, const FrameTiming& frame) {
    if (!previous_ns_ || sample_ns <= *previous_ns_) {
      Reset();
      previous_ns_ = sample_ns;
      return std::nullopt;
    }
    const auto gap = sample_ns - *previous_ns_;
    previous_ns_ = sample_ns;
    report_.elapsed_ns += gap;
    report_.peak_gap_ns = std::max(report_.peak_gap_ns, gap);
    ++report_.intervals;
    report_.sent += frame.sent;
    report_.wait.Add(frame.wait);
    report_.render.Add(frame.render);
    report_.sync.Add(frame.sync);
    report_.end.Add(frame.end);
    report_.send.Add(frame.send);
    if (report_.elapsed_ns < 2'000'000'000LL) return std::nullopt;

    // The last sample becomes the next window's anchor. No missing interval.
    const auto complete = report_;
    report_ = {};
    return complete;
  }

 private:
  std::optional<std::int64_t> previous_ns_;
  FrameTimingReport report_;
};

}  // namespace motus::openxr_capture
