// Copyright 2026 Yusuf Guenena. MIT License.
#ifndef CALIBRATION_TRANSFER__PARALLEL_HPP_
#define CALIBRATION_TRANSFER__PARALLEL_HPP_

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace phm_explore
{

// fn(i) for i < n on up to `threads` threads; the first exception is rethrown.
inline void parallel_for(
  std::size_t n, int threads, const std::function<void(std::size_t)> & fn)
{
  std::atomic<std::size_t> next{0};
  std::exception_ptr error;
  std::mutex mutex;
  std::vector<std::thread> pool;
  for (int w = 0; w < std::max(1, threads); ++w) {
    pool.emplace_back(
      [&]() {
        try {
          for (std::size_t i = next++; i < n; i = next++) {
            fn(i);
          }
        } catch (...) {
          const std::lock_guard<std::mutex> lock(mutex);
          if (!error) {
            error = std::current_exception();
          }
          next = n;
        }
      });
  }
  for (auto & t : pool) {
    t.join();
  }
  if (error) {
    std::rethrow_exception(error);
  }
}

}  // namespace phm_explore

#endif  // CALIBRATION_TRANSFER__PARALLEL_HPP_
