#include "processor_utilization_meter.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <thread>

namespace ap {
namespace test {

TEST(ProcessorUtilizationMeterTest, EstablishesBaselineBeforeReturningSample) {
    ProcessorUtilizationMeter meter;
    meter.reset();

    EXPECT_FALSE(meter.sample().has_value());

    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const auto sample = meter.sample();

    ASSERT_TRUE(sample.has_value());
    EXPECT_GT(sample->wall_time_seconds, 0.0);
    EXPECT_GE(sample->process_cpu_time_seconds, 0.0);
    EXPECT_GE(sample->available_processors, 1U);
    EXPECT_TRUE(std::isfinite(sample->utilization_percent));
    EXPECT_GE(sample->utilization_percent, 0.0);
    EXPECT_LE(sample->utilization_percent, 100.0);
}

TEST(ProcessorUtilizationMeterTest, ReportsMeasuredProcessCpuTime) {
    ProcessorUtilizationMeter meter;
    meter.reset();
    ASSERT_FALSE(meter.sample().has_value());

    volatile double accumulator = 0.0;
    const auto end_time = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(30);
    while (std::chrono::steady_clock::now() < end_time) {
        accumulator += 1.0;
    }

    const auto sample = meter.sample();
    ASSERT_TRUE(sample.has_value());
    EXPECT_GT(sample->process_cpu_time_seconds, 0.0);
    EXPECT_GT(sample->utilization_percent, 0.0);
    EXPECT_NE(accumulator, 0.0);
}

}
}
