#pragma once
// Small allocation-free helpers for per-frame code.

#include <iterator>
#include <utility>

namespace fd {

/// Stable in-place insertion sort. For the handful of items sorted per frame (modifiers, IK
/// goals) it beats std::stable_sort, which may allocate a temporary buffer on every call.
template <class It, class Less>
void insertion_sort(It first, It last, Less less) {
  if (first == last) return;
  for (It i = std::next(first); i != last; ++i) {
    auto value = std::move(*i);
    It j = i;
    while (j != first) {
      It prev = std::prev(j);
      if (!less(value, *prev)) break;
      *j = std::move(*prev);
      j = prev;
    }
    *j = std::move(value);
  }
}

}  // namespace fd
