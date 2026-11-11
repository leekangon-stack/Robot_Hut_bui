#pragma once
#include <cstddef>
#include <cstdint>

namespace robot {
// Log history for the WiFi log page. Pure logic (host-tested); the caller does the locking.
//
// Every byte ever appended has an absolute number (sequence). The ring keeps the newest
// N bytes. A reader asks "give me bytes from sequence X" and gets back the next sequence
// to ask for, so several browsers can read at their own pace and nothing is sent twice.
// Writing never waits and never fails for a normal line: whole old lines are forgotten.
template <std::size_t N>
class LogRingT {
 public:
  static constexpr std::size_t kCapacity = N;

  // Appends a whole line. Text longer than the ring is dropped (counted), never cut.
  bool append(const char* text, std::size_t length) {
    if (length > N) { ++dropped_; return false; }
    // Make room by forgetting whole old lines, so the history always starts at a line start.
    while (head_ + length - oldest_ > N) {
      while (oldest_ < head_ && data_[oldest_ % N] != '\n') ++oldest_;
      if (oldest_ < head_) ++oldest_;
    }
    for (std::size_t i = 0; i < length; ++i) data_[(head_ + i) % N] = text[i];
    head_ += length;
    return true;
  }

  // Copies up to max bytes starting at `from` into out and returns how many were copied.
  // next = sequence to ask for next time.
  // gap  = true if `from` was already forgotten (the reader was too slow, or "Xoá log") or
  //        is in the future (robot restarted). Reading then starts at the oldest line kept.
  std::size_t read(uint64_t from, char* out, std::size_t max, uint64_t& next, bool& gap) const {
    gap = from < oldest_ || from > head_;
    const uint64_t start = gap ? oldest_ : from;
    std::size_t count = static_cast<std::size_t>(head_ - start);
    if (count > max) count = max;
    for (std::size_t i = 0; i < count; ++i) out[i] = data_[(start + i) % N];
    next = start + count;
    return count;
  }

  // "Xoá log": forget the history (new readers start empty). Sequence keeps counting.
  void clear() { oldest_ = head_; }

  uint64_t head() const { return head_; }
  uint64_t oldest() const { return oldest_; }
  uint32_t dropped() const { return dropped_; }

 private:
  char data_[N]{};
  uint64_t head_ = 0, oldest_ = 0;
  uint32_t dropped_ = 0;
};

// 32 KB: about 80 s of FW/ZZ/EVENT lines (~400 B/s) kept on the robot for a page that
// connects late. The page itself keeps a much longer history in the browser.
using LogRing = LogRingT<32768>;
}  // namespace robot
