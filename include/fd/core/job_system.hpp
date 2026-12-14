#pragma once
// A small fork-join thread pool for evaluating many independent characters per frame.
//
// Determinism: work items are split into fixed, index-ordered ranges and every item writes only
// its own output, so results do not depend on thread count or scheduling. Callers must not
// share mutable state between items.

#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace fd {

class JobSystem {
 public:
  /// worker_count = 0 picks hardware_concurrency() - 1 (the calling thread also works).
  explicit JobSystem(unsigned worker_count = 0);
  ~JobSystem();
  JobSystem(const JobSystem&) = delete;
  JobSystem& operator=(const JobSystem&) = delete;

  unsigned worker_count() const { return static_cast<unsigned>(workers_.size()); }

  /// Calls fn(begin, end) over [0, count) in chunks of at most `grain` items and waits for all.
  /// Not re-entrant: do not call parallel_for from inside fn.
  void parallel_for(std::size_t count, std::size_t grain,
                    const std::function<void(std::size_t begin, std::size_t end)>& fn);

 private:
  void worker_loop();
  bool run_one_chunk();

  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable work_cv_;
  std::condition_variable done_cv_;
  const std::function<void(std::size_t, std::size_t)>* job_ = nullptr;
  std::size_t count_ = 0;
  std::size_t grain_ = 1;
  std::size_t next_ = 0;
  std::size_t chunks_left_ = 0;
  std::size_t generation_ = 0;
  bool stopping_ = false;
};

}  // namespace fd
