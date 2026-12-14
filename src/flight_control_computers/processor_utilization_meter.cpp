#include "processor_utilization_meter.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <thread>

#if defined(_WIN32)
#include <windows.h>
#elif defined(__unix__) || defined(__APPLE__)
#include <sys/resource.h>
#include <unistd.h>
#endif

#if defined(__linux__)
#include <sched.h>
#endif

namespace {

#if defined(_WIN32)
double fileTimeToSeconds(const FILETIME& value) {
    ULARGE_INTEGER time{};
    time.LowPart = value.dwLowDateTime;
    time.HighPart = value.dwHighDateTime;
    return static_cast<double>(time.QuadPart) / 10000000.0;
}
#endif

}

namespace ap {

std::optional<double> ProcessorUtilizationMeter::readProcessCpuTimeSeconds() {
#if defined(_WIN32)
    FILETIME creation_time{};
    FILETIME exit_time{};
    FILETIME kernel_time{};
    FILETIME user_time{};
    if (GetProcessTimes(GetCurrentProcess(), &creation_time, &exit_time,
                        &kernel_time, &user_time) == 0) {
        return std::nullopt;
    }

    return fileTimeToSeconds(kernel_time) + fileTimeToSeconds(user_time);
#elif defined(__unix__) || defined(__APPLE__)
    struct rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) != 0) {
        return std::nullopt;
    }

    const double user_seconds = static_cast<double>(usage.ru_utime.tv_sec) +
        static_cast<double>(usage.ru_utime.tv_usec) / 1000000.0;
    const double system_seconds = static_cast<double>(usage.ru_stime.tv_sec) +
        static_cast<double>(usage.ru_stime.tv_usec) / 1000000.0;
    const double total_seconds = user_seconds + system_seconds;
    if (!std::isfinite(total_seconds) || total_seconds < 0.0) {
        return std::nullopt;
    }

    return total_seconds;
#else
    const std::clock_t cpu_ticks = std::clock();
    if (cpu_ticks == static_cast<std::clock_t>(-1)) {
        return std::nullopt;
    }

    const double cpu_seconds = static_cast<double>(cpu_ticks) /
        static_cast<double>(CLOCKS_PER_SEC);
    if (!std::isfinite(cpu_seconds) || cpu_seconds < 0.0) {
        return std::nullopt;
    }

    return cpu_seconds;
#endif
}

uint32_t ProcessorUtilizationMeter::getAvailableProcessorCount() {
#if defined(__linux__)
    cpu_set_t process_set;
    CPU_ZERO(&process_set);
    if (sched_getaffinity(0, sizeof(process_set), &process_set) == 0) {
        const int affinity_count = CPU_COUNT(&process_set);
        if (affinity_count > 0) {
            return static_cast<uint32_t>(affinity_count);
        }
    }
#endif

#if defined(_WIN32)
    const DWORD processor_count = GetActiveProcessorCount(ALL_PROCESSOR_GROUPS);
    if (processor_count > 0) {
        return static_cast<uint32_t>(processor_count);
    }
#elif defined(__unix__) || defined(__APPLE__)
    const long processor_count = sysconf(_SC_NPROCESSORS_ONLN);
    if (processor_count > 0) {
        return static_cast<uint32_t>(processor_count);
    }
#endif

    const unsigned int hardware_count = std::thread::hardware_concurrency();
    return hardware_count == 0 ? 1U : hardware_count;
}

void ProcessorUtilizationMeter::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    previous_snapshot_.reset();
}

std::optional<ProcessorUtilizationSample> ProcessorUtilizationMeter::makeSample(
    double process_cpu_time_seconds,
    double wall_time_seconds,
    uint32_t available_processors) {
    if (!std::isfinite(wall_time_seconds) || wall_time_seconds <= 0.0 ||
        !std::isfinite(process_cpu_time_seconds) || process_cpu_time_seconds < 0.0) {
        return std::nullopt;
    }

    const double raw_utilization = process_cpu_time_seconds / wall_time_seconds * 100.0;
    const double utilization_percent = std::clamp(raw_utilization, 0.0, 100.0);

    return ProcessorUtilizationSample{
        utilization_percent,
        process_cpu_time_seconds,
        wall_time_seconds,
        std::max(1U, available_processors)
    };
}

std::optional<ProcessorUtilizationSample> ProcessorUtilizationMeter::sample() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    const auto cpu_time = readProcessCpuTimeSeconds();

    if (!cpu_time.has_value()) {
        previous_snapshot_.reset();
        return std::nullopt;
    }

    const CounterSnapshot current_snapshot{now, cpu_time.value()};
    if (!previous_snapshot_.has_value()) {
        previous_snapshot_ = current_snapshot;
        return std::nullopt;
    }

    const double wall_time_seconds = std::chrono::duration<double>(
        current_snapshot.wall_time - previous_snapshot_->wall_time).count();
    const double cpu_time_seconds = current_snapshot.process_cpu_time_seconds -
        previous_snapshot_->process_cpu_time_seconds;
    previous_snapshot_ = current_snapshot;

    return makeSample(
        cpu_time_seconds,
        wall_time_seconds,
        getAvailableProcessorCount());
}

}
