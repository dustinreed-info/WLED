#pragma once

#include <atomic>
#include <cstdint>

// A single post-limiter frame. Never expose individual pixel values or pointers.
struct StripOutput {
  uint32_t sums[5]; // R, G, B, W (or warm white), cool white
  uint32_t wireUs;
  uint16_t start, length;
  uint8_t type, index, phases, limit, channels;
};

struct StripFrame {
  static constexpr unsigned CAPACITY = 8;
  StripOutput outputs[CAPACITY];
  uint32_t at, shows;
  uint8_t count;
  bool more;
};

// The renderer owns the buses. HTTP readers request the next frame and copy
// only a completed snapshot. A busy reader or writer never delays a show.
class StripMonitor {
public:
  bool request(StripFrame& out) {
    _requested.store(true, std::memory_order_relaxed);
    if (_busy.test_and_set(std::memory_order_acquire)) return false;
    const bool valid = _generation.load(std::memory_order_relaxed) == _captured;
    if (valid) out = _frame;
    _busy.clear(std::memory_order_release);
    return valid;
  }

  void invalidate() { _generation.fetch_add(1, std::memory_order_relaxed); }

  template<class Capture>
  void onShow(uint32_t now, Capture capture) {
    const uint32_t shows = _shows.fetch_add(1, std::memory_order_relaxed) + 1U;
    if (!_requested.load(std::memory_order_relaxed)) return;
    if (_busy.test_and_set(std::memory_order_acquire)) return;
    const uint32_t generation = _generation.load(std::memory_order_relaxed);
    if (generation == _captured && uint32_t(now - _frame.at) < MIN_INTERVAL_MS) {
      _busy.clear(std::memory_order_release);
      return;
    }
    _requested.store(false, std::memory_order_relaxed);
    _captured = generation;
    _frame.at = now;
    _frame.shows = shows;
    _frame.count = 0;
    _frame.more = false;
    capture(_frame);
    _busy.clear(std::memory_order_release);
  }

private:
  static constexpr uint32_t MIN_INTERVAL_MS = 250;
  std::atomic_flag _busy = ATOMIC_FLAG_INIT;
  std::atomic<bool> _requested{false};
  std::atomic<uint32_t> _generation{1};
  std::atomic<uint32_t> _shows{0};
  uint32_t _captured = 0;
  StripFrame _frame{};
};
