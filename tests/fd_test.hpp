#pragma once
// A deliberately tiny test harness (no external dependency). Test names are "suite/case" and
// the runner takes an optional substring filter, which CTest uses to run one suite at a time.

#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

#include "fd/core/math.hpp"

namespace fdtest {

struct Case {
  const char* name;
  const char* file;
  int line;
  void (*fn)();
};

std::vector<Case>& registry();
void record_check(bool ok, const char* file, int line, const std::string& message);
struct RequireFailed {};

struct Registrar {
  Registrar(const char* name, const char* file, int line, void (*fn)()) { registry().push_back({name, file, line, fn}); }
};

inline std::string str(float v) {
  std::ostringstream os;
  os.precision(9);
  os << v;
  return os.str();
}
inline std::string str(fd::Vec3 v) { return "(" + str(v.x) + ", " + str(v.y) + ", " + str(v.z) + ")"; }
inline std::string str(fd::Quat q) { return "(" + str(q.x) + ", " + str(q.y) + ", " + str(q.z) + ", " + str(q.w) + ")"; }

}  // namespace fdtest

#define FD_TEST_CAT2(a, b) a##b
#define FD_TEST_CAT(a, b) FD_TEST_CAT2(a, b)

#define TEST_CASE(name)                                                                           \
  static void FD_TEST_CAT(fd_test_fn_, __LINE__)();                                               \
  static const ::fdtest::Registrar FD_TEST_CAT(fd_test_reg_, __LINE__)(name, __FILE__, __LINE__, \
                                                                       &FD_TEST_CAT(fd_test_fn_, __LINE__)); \
  static void FD_TEST_CAT(fd_test_fn_, __LINE__)()

#define CHECK(expr) ::fdtest::record_check(static_cast<bool>(expr), __FILE__, __LINE__, #expr)

#define REQUIRE(expr)                                                         \
  do {                                                                        \
    const bool fd_ok_ = static_cast<bool>(expr);                              \
    ::fdtest::record_check(fd_ok_, __FILE__, __LINE__, "REQUIRE " #expr);     \
    if (!fd_ok_) throw ::fdtest::RequireFailed{};                             \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                                    \
  do {                                                                                           \
    const float fd_a_ = static_cast<float>(a), fd_b_ = static_cast<float>(b);                    \
    ::fdtest::record_check(std::fabs(fd_a_ - fd_b_) <= static_cast<float>(tol), __FILE__, __LINE__, \
                           #a " ~= " #b "  [" + ::fdtest::str(fd_a_) + " vs " + ::fdtest::str(fd_b_) + "]"); \
  } while (0)

#define CHECK_VEC_NEAR(a, b, tol)                                                                 \
  do {                                                                                            \
    const ::fd::Vec3 fd_a_ = (a), fd_b_ = (b);                                                    \
    ::fdtest::record_check(::fd::near_equal(fd_a_, fd_b_, static_cast<float>(tol)), __FILE__, __LINE__, \
                           #a " ~= " #b "  [" + ::fdtest::str(fd_a_) + " vs " + ::fdtest::str(fd_b_) + "]"); \
  } while (0)

#define CHECK_QUAT_NEAR(a, b, tol)                                                                \
  do {                                                                                            \
    const ::fd::Quat fd_a_ = (a), fd_b_ = (b);                                                    \
    ::fdtest::record_check(::fd::near_equal(fd_a_, fd_b_, static_cast<float>(tol)), __FILE__, __LINE__, \
                           #a " ~= " #b "  [" + ::fdtest::str(fd_a_) + " vs " + ::fdtest::str(fd_b_) + "]"); \
  } while (0)
