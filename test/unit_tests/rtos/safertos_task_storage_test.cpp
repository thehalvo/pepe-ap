#include <gtest/gtest.h>

#include "safertos_task_storage.h"

#include <array>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

namespace ap {
namespace test {

namespace {

struct TestTaskControlBlock {
    std::uint32_t value{0};
};

using TestTaskStoragePool =
    safertos_detail::TaskStoragePool<TestTaskControlBlock, std::uint32_t>;

}

TEST(SafeRTOSTaskStorageTest, AllocatesDistinctAlignedResourcesAndReusesAfterRelease) {
    auto storage = std::make_unique<TestTaskStoragePool>();

    const auto first = storage->allocate(4096, [] {});
    const auto second = storage->allocate(8192, [] {});

    ASSERT_TRUE(first.has_value());
    ASSERT_TRUE(second.has_value());
    EXPECT_NE(*first, *second);
    EXPECT_NE(storage->taskControlBlock(*first), storage->taskControlBlock(*second));
    EXPECT_NE(storage->stackBuffer(*first), storage->stackBuffer(*second));
    EXPECT_EQ(reinterpret_cast<std::uintptr_t>(storage->stackBuffer(*first)) % 4096U, 0U);
    EXPECT_EQ(reinterpret_cast<std::uintptr_t>(storage->stackBuffer(*second)) % 8192U, 0U);

    EXPECT_TRUE(*storage->context(*first));
    EXPECT_TRUE(storage->release(*first));
    EXPECT_FALSE(storage->release(*first));

    const auto replacement = storage->allocate(2048, [] {});
    ASSERT_TRUE(replacement.has_value());
    EXPECT_EQ(*replacement, *first);
    EXPECT_EQ(storage->stackBuffer(*replacement), storage->stackBuffer(*first));
}

TEST(SafeRTOSTaskStorageTest, ContextSurvivesCreationAndOtherTaskDeletion) {
    RecordProperty("requirements", "DR-FCC-04");
    auto storage = std::make_unique<TestTaskStoragePool>();
    int total = 0;
    const auto create = [&](int increment) {
        return storage->allocate(4096, [&, increment] { total += increment; });
    };
    const auto first = create(1);
    const auto second = create(10);
    ASSERT_TRUE(first);
    ASSERT_TRUE(second);
    auto* first_context = storage->context(*first);
    auto* second_context = storage->context(*second);
    ASSERT_NE(first_context, second_context);
    (*first_context)();
    (*second_context)();
    EXPECT_EQ(total, 11);
    EXPECT_TRUE(storage->release(*first));
    ASSERT_TRUE(create(100));
    (*second_context)();
    EXPECT_EQ(total, 21);
}

TEST(SafeRTOSTaskStorageTest, RejectsInvalidStackSizesAndExhaustedCapacity) {
    auto storage = std::make_unique<TestTaskStoragePool>();

    EXPECT_FALSE(storage->allocate(4096, {}).has_value());
    EXPECT_FALSE(storage->allocate(0, [] {}).has_value());
    EXPECT_FALSE(storage->allocate(3, [] {}).has_value());
    EXPECT_FALSE(storage->allocate(513, [] {}).has_value());
    EXPECT_FALSE(storage->allocate(
        safertos_detail::kMaximumTaskStackSizeBytes * 2U, [] {}).has_value());

    std::array<std::size_t, safertos_detail::kMaximumTaskCount> allocated{};
    for (std::size_t index = 0; index < allocated.size(); ++index) {
        const auto slot = storage->allocate(512, [] {});
        ASSERT_TRUE(slot.has_value());
        allocated[index] = *slot;
    }
    EXPECT_FALSE(storage->allocate(512, [] {}).has_value());

    EXPECT_TRUE(storage->release(allocated[7]));
    const auto replacement = storage->allocate(1024, [] {});
    ASSERT_TRUE(replacement.has_value());
    EXPECT_EQ(*replacement, allocated[7]);
}

TEST(SafeRTOSTaskStorageTest, ConcurrentAllocationReturnsUniqueSlots) {
    auto storage = std::make_unique<TestTaskStoragePool>();
    std::array<std::size_t, safertos_detail::kMaximumTaskCount> allocated{};
    std::array<bool, safertos_detail::kMaximumTaskCount> succeeded{};
    std::vector<std::thread> creators;
    creators.reserve(allocated.size());

    for (std::size_t index = 0; index < allocated.size(); ++index) {
        creators.emplace_back([&, index]() {
            const auto slot = storage->allocate(1024, [] {});
            if (slot.has_value()) {
                allocated[index] = *slot;
                succeeded[index] = true;
            }
        });
    }
    for (auto& creator : creators) {
        creator.join();
    }

    for (std::size_t index = 0; index < allocated.size(); ++index) {
        EXPECT_TRUE(succeeded[index]);
        EXPECT_LT(allocated[index], safertos_detail::kMaximumTaskCount);
        for (std::size_t other = index + 1; other < allocated.size(); ++other) {
            EXPECT_NE(allocated[index], allocated[other]);
        }
    }
}

}
}
