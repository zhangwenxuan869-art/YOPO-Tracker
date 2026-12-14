// Ordered, CPU-migration-aware calibration for PyTorch 2.4's approximate clock.
// Only profiler clock sampling is interposed; inference and CPU affinity are unchanged.
#include <c10/util/ApproximateClock.h>
#include <atomic>
#include <x86intrin.h>

namespace {
std::atomic<unsigned long long> samples{0};
}

extern "C" unsigned long long yopo_clock_sample_count() {
  return samples.load(std::memory_order_relaxed);
}

c10::ApproximateClockToUnixTimeConverter::UnixAndApproximateTimePair
c10::ApproximateClockToUnixTimeConverter::measurePair() {
  for (;;) {
    unsigned int cpu_before, cpu_after;
    _mm_lfence();
    const auto before = __rdtscp(&cpu_before);
    _mm_lfence();
    const auto wall = std::chrono::system_clock::now();
    _mm_lfence();
    const auto after = __rdtscp(&cpu_after);
    _mm_lfence();
    // Discard an invalid timing sample, rather than aborting the Python process.
    if (cpu_before != cpu_after || after < before) {
      continue;
    }
    samples.fetch_add(1, std::memory_order_relaxed);
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        wall.time_since_epoch()).count();
    return {ns, before + (after - before) / 2};
  }
}
