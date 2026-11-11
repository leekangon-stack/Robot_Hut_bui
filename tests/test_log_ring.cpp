#include "log_ring.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
using namespace robot;

void check(bool ok, const char* message) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
void put(LogRingT<32>& ring, const char* text) { ring.append(text, std::strlen(text)); }
std::string get(const LogRingT<32>& ring, uint64_t from, uint64_t& next, bool& gap,
                std::size_t max = 64) {
  char out[64];
  const std::size_t n = ring.read(from, out, max, next, gap);
  return std::string(out, n);
}

int main() {
  uint64_t next = 0;
  bool gap = true;
  {
    LogRingT<32> ring;
    check(get(ring, 0, next, gap).empty() && next == 0 && !gap, "empty ring reads nothing");
    put(ring, "A1\n");
    put(ring, "B22\n");
    check(get(ring, 0, next, gap) == "A1\nB22\n" && next == 7 && !gap, "reads all lines");
    check(get(ring, next, next, gap).empty() && next == 7, "nothing new -> empty, same next");
    put(ring, "C3\n");
    check(get(ring, 7, next, gap) == "C3\n" && next == 10, "reads only new bytes");
    check(get(ring, 0, next, gap, 4) == "A1\nB" && next == 4, "max limits one read");
    check(get(ring, next, next, gap) == "22\nC3\n" && next == 10, "continues where it stopped");
  }
  {
    LogRingT<32> ring;
    for (int i = 0; i < 10; ++i) put(ring, "L-12345\n");  // 80 bytes into a 32-byte ring
    check(ring.head() == 80 && ring.oldest() == 48, "oldest bytes overwritten");
    const std::string text = get(ring, 0, next, gap);
    check(gap, "reader too slow -> gap");
    check(text == "L-12345\nL-12345\nL-12345\nL-12345\n",
          "after a gap the reader starts at a whole line");
    check(next == 80, "after a gap next = head");
    put(ring, "X\n");
    check(get(ring, 999, next, gap) .back() == '\n' && gap, "future sequence (reboot) -> gap");
  }
  {
    LogRingT<32> ring;
    for (int i = 0; i < 9; ++i) put(ring, "abc\n");  // 36 bytes: first line forgotten
    put(ring, "z\n");                                 // needs 2 more bytes: a whole line goes
    check(ring.oldest() == 8, "overwrite forgets whole lines, never half a line");
    const std::string text = get(ring, 0, next, gap);
    check(gap && text.substr(0, 4) == "abc\n" && text.size() == 30, "history starts at a line");
  }
  {
    LogRingT<32> ring;
    put(ring, "old\n");
    ring.clear();
    check(get(ring, 0, next, gap).empty() && next == 4, "clear: new readers start empty");
    put(ring, "new\n");
    check(get(ring, 4, next, gap) == "new\n" && !gap, "clear keeps sequence counting");
    check(get(ring, 0, next, gap) == "new\n" && gap, "old reader after clear gets only new");
  }
  {
    LogRingT<32> ring;
    char big[40];
    std::memset(big, 'x', sizeof big);
    check(!ring.append(big, sizeof big) && ring.dropped() == 1 && ring.head() == 0,
          "too-long text dropped whole, never cut");
  }
  std::puts("log ring tests passed");
}
