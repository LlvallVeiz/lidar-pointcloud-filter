#pragma once
// Tiny dependency-free test harness: CHECK / CHECK_NEAR count assertions,
// failures print file:line and make main() return non-zero.
#include <cmath>
#include <cstdio>

namespace test {
inline int& checks() { static int n = 0; return n; }
inline int& failures() { static int n = 0; return n; }
inline void report(bool ok, const char* expr, const char* file, int line) {
  ++checks();
  if (!ok) {
    ++failures();
    std::printf("FAIL %s:%d  %s\n", file, line, expr);
  }
}
}  // namespace test

#define CHECK(cond) ::test::report(static_cast<bool>(cond), #cond, __FILE__, __LINE__)
#define CHECK_NEAR(a, b, eps)                                        \
  ::test::report(std::abs((a) - (b)) <= (eps), #a " ~= " #b, __FILE__, \
                 __LINE__)
