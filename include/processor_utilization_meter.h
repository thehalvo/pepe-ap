#ifndef PROCESSOR_UTILIZATION_METER_H
#define PROCESSOR_UTILIZATION_METER_H

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>

namespace ap {

struct ProcessorUtilizationSample {
    double utilization_percent = 0.0; // Percent of one execution processor, capped at 100.
    double process_cpu_time_seconds = 0.0;
    double wall_time_seconds = 0.0;
    uint32_t available_processors = 1; // Retained as metadata, not used to divide utilization.
};

class ProcessorUtilizationMeter {
public:
    void reset();

    std::optional<ProcessorUtilizationSample> sample();

    /**
     * @brief Build a sample from CPU and wall time measured over the same interval.
     * @return Empty when either counter interval is invalid. Utilization is relative to one execution processor and capped at 100 percent.
     */
    static std::optional<ProcessorUtilizationSample> makeSample(
        double process_cpu_time_seconds,
        double wall_time_seconds,
        uint32_t available_processors);

    static uint32_t getAvailableProcessorCount();

private:
    struct CounterSnapshot {
        std::chrono::steady_clock::time_point wall_time;
        double process_cpu_time_seconds = 0.0;
    };

    static std::optional<double> readProcessCpuTimeSeconds();

    std::mutex mutex_;
    std::optional<CounterSnapshot> previous_snapshot_;
};

}

#endif
