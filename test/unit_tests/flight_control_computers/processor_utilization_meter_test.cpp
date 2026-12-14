#include "processor_utilization_meter.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>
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

    meter.reset();
    EXPECT_FALSE(meter.sample().has_value());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    EXPECT_TRUE(meter.sample().has_value());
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

TEST(ProcessorUtilizationMeterTest, DoesNotDiluteUsageAcrossAvailableProcessors) {
    RecordProperty("requirements", "PR-FCC-05");

    const auto sample = ProcessorUtilizationMeter::makeSample(0.8, 1.0, 8U);

    ASSERT_TRUE(sample.has_value());
    EXPECT_DOUBLE_EQ(sample->utilization_percent, 80.0);
    EXPECT_EQ(sample->available_processors, 8U);
    EXPECT_GT(sample->utilization_percent, 70.0);
}

TEST(ProcessorUtilizationMeterTest, ReportsOneProcessorSaturationRegardlessOfProcessorCount) {
    RecordProperty("requirements", "PR-FCC-05");

    constexpr std::array<uint32_t, 4> processor_counts{1U, 2U, 8U, 32U};
    for (const uint32_t available_processors : processor_counts) {
        const auto sample = ProcessorUtilizationMeter::makeSample(
            1.0, 1.0, available_processors);

        ASSERT_TRUE(sample.has_value());
        EXPECT_DOUBLE_EQ(sample->utilization_percent, 100.0);
        EXPECT_EQ(sample->available_processors, available_processors);
    }
}

TEST(ProcessorUtilizationMeterTest, CapsAggregateUsageAtOneHundredPercent) {
    RecordProperty("requirements", "PR-FCC-05");

    const auto sample = ProcessorUtilizationMeter::makeSample(1.5, 1.0, 8U);

    ASSERT_TRUE(sample.has_value());
    EXPECT_DOUBLE_EQ(sample->utilization_percent, 100.0);
}

TEST(ProcessorUtilizationMeterTest, ReportsZeroUsageForZeroCpuInterval) {
    RecordProperty("requirements", "PR-FCC-05");

    const auto sample = ProcessorUtilizationMeter::makeSample(0.0, 1.0, 4U);

    ASSERT_TRUE(sample.has_value());
    EXPECT_DOUBLE_EQ(sample->utilization_percent, 0.0);
}

TEST(ProcessorUtilizationMeterTest, RejectsInvalidCounterIntervals) {
    RecordProperty("requirements", "PR-FCC-05");

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();

    EXPECT_FALSE(ProcessorUtilizationMeter::makeSample(1.0, 0.0, 4U).has_value());
    EXPECT_FALSE(ProcessorUtilizationMeter::makeSample(1.0, -1.0, 4U).has_value());
    EXPECT_FALSE(ProcessorUtilizationMeter::makeSample(1.0, infinity, 4U).has_value());
    EXPECT_FALSE(ProcessorUtilizationMeter::makeSample(1.0, nan, 4U).has_value());
    EXPECT_FALSE(ProcessorUtilizationMeter::makeSample(-1.0, 1.0, 4U).has_value());
    EXPECT_FALSE(ProcessorUtilizationMeter::makeSample(infinity, 1.0, 4U).has_value());
    EXPECT_FALSE(ProcessorUtilizationMeter::makeSample(nan, 1.0, 4U).has_value());
}

}
}
