#include "fd/core/job_system.hpp"

#include <algorithm>

namespace fd {

JobSystem::JobSystem(unsigned worker_count) {
  if (worker_count == 0) {
    const unsigned hw = std::thread::hardware_concurrency();
    worker_count = hw > 1 ? hw - 1 : 0;
  }
  workers_.reserve(worker_count);
  for (unsigned i = 0; i < worker_count; ++i) workers_.emplace_back([this] { worker_loop(); });
}

JobSystem::~JobSystem() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  work_cv_.notify_all();
  for (auto& t : workers_) t.join();
}

void JobSystem::parallel_for(std::size_t count, std::size_t grain,
                             const std::function<void(std::size_t, std::size_t)>& fn) {
  if (count == 0) return;
  grain = std::max<std::size_t>(grain, 1);
  if (workers_.empty() || count <= grain) {
    for (std::size_t b = 0; b < count; b += grain) fn(b, std::min(count, b + grain));
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    job_ = &fn;
    count_ = count;
    grain_ = grain;
    next_ = 0;
    chunks_left_ = (count + grain - 1) / grain;
    ++generation_;
  }
  work_cv_.notify_all();
  while (run_one_chunk()) {
  }
  std::unique_lock<std::mutex> lock(mutex_);
  done_cv_.wait(lock, [this] { return chunks_left_ == 0; });
  job_ = nullptr;
}

bool JobSystem::run_one_chunk() {
  const std::function<void(std::size_t, std::size_t)>* fn = nullptr;
  std::size_t begin = 0, end = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (job_ == nullptr || next_ >= count_) return false;
    fn = job_;
    begin = next_;
    end = std::min(count_, begin + grain_);
    next_ = end;
  }
  (*fn)(begin, end);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (--chunks_left_ == 0) done_cv_.notify_all();
  }
  return true;
}

void JobSystem::worker_loop() {
  for (;;) {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      work_cv_.wait(lock, [this] { return stopping_ || (job_ != nullptr && next_ < count_); });
      if (stopping_) return;
    }
    run_one_chunk();
  }
}

}  // namespace fd
