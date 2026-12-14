#pragma once
// Error handling. FluidDynamics does not throw on the per-frame path: set-up functions return
// `Status` or `Result<T>`, and per-frame functions report problems in their result structs.

#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>

namespace fd {

enum class Errc {
  ok = 0,
  invalid_argument,
  out_of_range,
  not_found,
  already_exists,
  cycle_detected,
  bad_hierarchy,
  size_mismatch,
  non_finite,
  parse_error,
  io_error,
  unsupported,
};

std::string_view to_string(Errc code);

class [[nodiscard]] Status {
 public:
  Status() = default;
  Status(Errc code, std::string message) : code_(code), message_(std::move(message)) {}
  static Status ok() { return {}; }

  bool is_ok() const { return code_ == Errc::ok; }
  explicit operator bool() const { return is_ok(); }
  Errc code() const { return code_; }
  const std::string& message() const { return message_; }
  /// "code: message", for logs and test failure output.
  std::string to_string() const;

 private:
  Errc code_ = Errc::ok;
  std::string message_;
};

/// A value or an error Status. Small replacement for std::expected (C++23).
template <class T>
class [[nodiscard]] Result {
 public:
  Result(T value) : storage_(std::move(value)) {}  // NOLINT(google-explicit-constructor)
  Result(Status error) : storage_(std::move(error)) {}  // NOLINT(google-explicit-constructor)
  Result(Errc code, std::string message) : storage_(Status(code, std::move(message))) {}

  bool has_value() const { return std::holds_alternative<T>(storage_); }
  explicit operator bool() const { return has_value(); }
  T& value() & { return std::get<T>(storage_); }
  const T& value() const& { return std::get<T>(storage_); }
  T&& value() && { return std::get<T>(std::move(storage_)); }
  T* operator->() { return &value(); }
  const T* operator->() const { return &value(); }
  T& operator*() & { return value(); }
  const T& operator*() const& { return value(); }
  /// The error; Status::ok() when a value is held.
  Status status() const { return has_value() ? Status::ok() : std::get<Status>(storage_); }

 private:
  std::variant<T, Status> storage_;
};

}  // namespace fd
