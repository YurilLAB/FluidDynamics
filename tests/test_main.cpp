#include <chrono>
#include <cstring>
#include <exception>

#include "fd_test.hpp"

namespace fdtest {

namespace {
int g_checks = 0;
int g_failures = 0;
int g_case_failures = 0;
const char* g_current = "";
}  // namespace

std::vector<Case>& registry() {
  static std::vector<Case> cases;
  return cases;
}

void record_check(bool ok, const char* file, int line, const std::string& message) {
  ++g_checks;
  if (ok) return;
  ++g_failures;
  ++g_case_failures;
  if (g_case_failures <= 10) std::printf("  FAIL %s\n    %s:%d: %s\n", g_current, file, line, message.c_str());
}

}  // namespace fdtest

int main(int argc, char** argv) {
  using namespace fdtest;
  const char* filter = argc > 1 ? argv[1] : nullptr;
  int ran = 0, failed_cases = 0;
  const auto t0 = std::chrono::steady_clock::now();
  for (const Case& c : registry()) {
    if (filter != nullptr && std::strstr(c.name, filter) == nullptr) continue;
    ++ran;
    g_current = c.name;
    g_case_failures = 0;
    try {
      c.fn();
    } catch (const RequireFailed&) {
    } catch (const std::exception& e) {
      record_check(false, c.file, c.line, std::string("unhandled exception: ") + e.what());
    }
    if (g_case_failures > 0) ++failed_cases;
  }
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::printf("%d test cases, %d checks, %d failed checks in %d cases (%.1f ms)\n", ran, g_checks, g_failures,
              failed_cases, ms);
  if (ran == 0) {
    std::printf("no test matched filter '%s'\n", filter ? filter : "");
    return 2;
  }
  return g_failures == 0 ? 0 : 1;
}
