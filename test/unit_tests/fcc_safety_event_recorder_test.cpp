#include "fcc_safety_event_recorder.h"

#include <gtest/gtest.h>

#include <array>
#include <thread>
#include <vector>

namespace ap {
namespace {

TEST(FCCSafetyEventRecorderTest, PreservesEventFieldsAndOrder) {
    FCCSafetyEventRecorder recorder;
    const FCCSafetyEvent first{
        FCCSafetyEventCode::CYCLE_TIME_VIOLATION, 12, 21.5, 20.0};
    const FCCSafetyEvent second{
        FCCSafetyEventCode::WATCHDOG_DEADLINE_MISSED, 13, 2.0, 0.0};

    ASSERT_TRUE(recorder.tryRecord(first));
    ASSERT_TRUE(recorder.tryRecord(second));

    FCCSafetyEvent received;
    ASSERT_TRUE(recorder.tryRead(received));
    EXPECT_EQ(received.code, first.code);
    EXPECT_EQ(received.cycle_id, first.cycle_id);
    EXPECT_DOUBLE_EQ(received.value, first.value);
    EXPECT_DOUBLE_EQ(received.auxiliary_value, first.auxiliary_value);

    ASSERT_TRUE(recorder.tryRead(received));
    EXPECT_EQ(received.code, second.code);
    EXPECT_EQ(received.cycle_id, second.cycle_id);
    EXPECT_FALSE(recorder.tryRead(received));
}

TEST(FCCSafetyEventRecorderTest, ReportsOverflowAndReusesSlots) {
    FCCSafetyEventRecorder recorder;

    for (uint32_t index = 0; index < FCCSafetyEventRecorder::CAPACITY; ++index) {
        ASSERT_TRUE(recorder.tryRecord({FCCSafetyEventCode::CYCLE_TIME_VIOLATION,
                                        index, static_cast<double>(index), 0.0}));
    }

    EXPECT_FALSE(recorder.tryRecord({FCCSafetyEventCode::CYCLE_TIME_VIOLATION,
                                     500, 500.0, 0.0}));
    EXPECT_EQ(recorder.droppedEventCount(), 1U);
    EXPECT_EQ(recorder.queuedEventCount(), FCCSafetyEventRecorder::CAPACITY);

    FCCSafetyEvent received;
    for (uint32_t index = 0; index < FCCSafetyEventRecorder::CAPACITY; ++index) {
        ASSERT_TRUE(recorder.tryRead(received));
        EXPECT_EQ(received.cycle_id, index);
    }
    EXPECT_FALSE(recorder.tryRead(received));

    EXPECT_TRUE(recorder.tryRecord({FCCSafetyEventCode::CYCLE_TIME_VIOLATION,
                                    501, 501.0, 0.0}));
    ASSERT_TRUE(recorder.tryRead(received));
    EXPECT_EQ(received.cycle_id, 501U);
}

TEST(FCCSafetyEventRecorderTest, HandlesConcurrentProducersWithoutCorruptingRecords) {
    FCCSafetyEventRecorder recorder;
    constexpr uint32_t producer_count = 4;
    constexpr uint32_t records_per_producer = 5000;
    std::array<uint64_t, producer_count> accepted{};
    std::vector<std::thread> producers;
    producers.reserve(producer_count);

    for (uint32_t producer = 0; producer < producer_count; ++producer) {
        producers.emplace_back([&recorder, &accepted, producer]() {
            for (uint32_t index = 0; index < records_per_producer; ++index) {
                const uint32_t id = producer * records_per_producer + index;
                if (recorder.tryRecord({FCCSafetyEventCode::CYCLE_TIME_VIOLATION,
                                        id, static_cast<double>(id),
                                        static_cast<double>(producer)})) {
                    ++accepted[producer];
                }
            }
        });
    }

    for (auto& producer : producers) {
        producer.join();
    }

    uint64_t received_count = 0;
    FCCSafetyEvent received;
    while (recorder.tryRead(received)) {
        EXPECT_EQ(received.value, static_cast<double>(received.cycle_id));
        EXPECT_GE(received.auxiliary_value, 0.0);
        EXPECT_LT(received.auxiliary_value, static_cast<double>(producer_count));
        ++received_count;
    }

    uint64_t accepted_count = 0;
    for (const uint64_t count : accepted) {
        accepted_count += count;
    }
    EXPECT_EQ(received_count, accepted_count);
    EXPECT_EQ(accepted_count + recorder.droppedEventCount(),
              static_cast<uint64_t>(producer_count) * records_per_producer);
}

} // namespace
} // namespace ap
