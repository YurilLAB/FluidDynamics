#include "fd/core/status.hpp"

namespace fd {

std::string_view to_string(Errc code) {
  switch (code) {
    case Errc::ok: return "ok";
    case Errc::invalid_argument: return "invalid_argument";
    case Errc::out_of_range: return "out_of_range";
    case Errc::not_found: return "not_found";
    case Errc::already_exists: return "already_exists";
    case Errc::cycle_detected: return "cycle_detected";
    case Errc::bad_hierarchy: return "bad_hierarchy";
    case Errc::size_mismatch: return "size_mismatch";
    case Errc::non_finite: return "non_finite";
    case Errc::parse_error: return "parse_error";
    case Errc::io_error: return "io_error";
    case Errc::unsupported: return "unsupported";
  }
  return "unknown";
}

std::string Status::to_string() const {
  std::string s(fd::to_string(code_));
  if (!message_.empty()) {
    s += ": ";
    s += message_;
  }
  return s;
}

}  // namespace fd
