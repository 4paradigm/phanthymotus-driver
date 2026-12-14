#include "frame_timing.hpp"

#include <cassert>
#include <cmath>

using namespace motus::openxr_capture;
using namespace std::chrono_literals;

int main() {
  FrameTimingWindow window;
  FrameTiming frame{10ms, 80ms, 1ms, 5ms, 500us, true};

  // 21 intervals at 97.2 ms should report 10.29 Hz even if RTC is not ready
  // on every call. Counting the first anchor as a full interval biases this.
  std::int64_t now = 1;
  assert(!window.Observe(now, frame));
  for (int i = 0; i < 20; ++i) {
    now += 97'200'000;
    assert(!window.Observe(now, frame));
  }
  now += 97'200'000;
  frame.sent = false;
  frame.render = 59ms;
  const auto slow = window.Observe(now, frame);
  assert(slow && slow->intervals == 21 && slow->sent == 20);
  assert(std::abs(slow->SampleHz() - 1000.0 / 97.2) < 1e-6);
  assert(slow->peak_gap_ns == 97'200'000);
  assert(slow->wait.MeanMs(21) == 10);
  assert(slow->render.MeanMs(21) == 79 && slow->render.PeakMs() == 80);
  assert(slow->sync.PeakMs() == 1 && slow->end.PeakMs() == 5);
  assert(slow->send.MeanMs(21) == 0.5);

  // Two adjacent windows share only the anchor, including a long final gap.
  for (int i = 0; i < 190; ++i) {
    now += 10'000'000;
    assert(!window.Observe(now, {}));
  }
  now += 100'000'000;
  const auto fast = window.Observe(now, {});
  assert(fast && fast->SampleHz() == 95.5 && fast->peak_gap_ns == 100'000'000);
  assert(fast->sent == 0 && fast->render.PeakMs() == 0);

  // No gap or timing history from a previous focus period or clock epoch.
  assert(!window.Observe(now + 100'000'000, frame));
  window.Reset();
  now += 20'000'000'000LL;
  assert(!window.Observe(now, frame));
  assert(!window.Observe(now + 1'950'000'000, frame));
  assert(!window.Observe(1, {}));
  assert(!window.Observe(1'000'000'001, {}));
  const auto restarted = window.Observe(2'000'000'001, {});
  assert(restarted && restarted->intervals == 2 && restarted->SampleHz() == 1);
  assert(restarted->wait.PeakMs() == 0 && restarted->peak_gap_ns == 1'000'000'000);
}
