#ifndef PROCESSOR_UTILIZATION_METER_H
#define PROCESSOR_UTILIZATION_METER_H

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>

namespace ap {

struct ProcessorUtilizationSample {
    double utilization_percent = 0.0;
    double process_cpu_time_seconds = 0.0;
    double wall_time_seconds = 0.0;
    uint32_t available_processors = 1;
};

class ProcessorUtilizationMeter {
public:
    void reset();

    std::optional<ProcessorUtilizationSample> sample();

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
