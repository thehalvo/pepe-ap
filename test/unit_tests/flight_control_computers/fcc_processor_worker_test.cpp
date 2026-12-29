#include "fcc_processor_worker.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>

namespace ap {
namespace {

using Worker = FCCProcessorWorker<int, int>;
using Clock = std::chrono::steady_clock;

TEST(FCCProcessorWorkerTest, CollectsAnOnTimeReplyAfterItsDeadline) {
    auto callback_returned = std::make_shared<std::promise<void>>();
    auto callback_returned_future = callback_returned->get_future();
    Worker worker([callback_returned](const int& request) {
        callback_returned->set_value();
        return request + 9;
    });

    const auto deadline = Clock::now() + std::chrono::milliseconds(150);
    ASSERT_TRUE(worker.submit(4, deadline));
    ASSERT_EQ(callback_returned_future.wait_for(std::chrono::milliseconds(500)),
              std::future_status::ready);
    while (worker.active() && Clock::now() < deadline) std::this_thread::yield();
    ASSERT_FALSE(worker.active());
    std::this_thread::sleep_until(deadline + std::chrono::milliseconds(5));

    int reply = 0;
    EXPECT_TRUE(worker.collect(reply));
    EXPECT_EQ(reply, 13);
    EXPECT_FALSE(worker.quarantined());
}

TEST(FCCProcessorWorkerTest, TimeoutQuarantinesAndRejectsLaterWork) {
    auto callback_started = std::make_shared<std::promise<void>>();
    auto callback_started_future = callback_started->get_future();
    auto release_callback = std::make_shared<std::promise<void>>();
    const auto release_future = release_callback->get_future().share();
    Worker worker([callback_started, release_future](const int& request) {
        callback_started->set_value();
        release_future.wait();
        return request;
    });

    const auto deadline = Clock::now() + std::chrono::milliseconds(40);
    ASSERT_TRUE(worker.submit(8, deadline));
    ASSERT_EQ(callback_started_future.wait_for(std::chrono::milliseconds(200)),
              std::future_status::ready);

    int reply = 0;
    EXPECT_FALSE(worker.collect(reply));
    EXPECT_TRUE(worker.quarantined());
    EXPECT_FALSE(worker.submit(10, Clock::now() + std::chrono::seconds(1)));

    release_callback->set_value();
}

TEST(FCCProcessorWorkerTest, CallbackExceptionsQuarantineTheWorker) {
    Worker worker([](const int&) -> int {
        throw std::runtime_error("processor failure");
    });

    ASSERT_TRUE(worker.submit(3, Clock::now() + std::chrono::milliseconds(200)));
    int reply = 0;
    EXPECT_FALSE(worker.collect(reply));
    EXPECT_TRUE(worker.quarantined());
}

TEST(FCCProcessorWorkerTest, CallbackRunsWithoutWorkerLockAndOnlyOneRequestIsAccepted) {
    auto worker_pointer = std::make_shared<Worker*>(nullptr);
    auto reentrant_check_passed = std::make_shared<std::atomic<bool>>(false);
    auto callback_reentered = std::make_shared<std::promise<void>>();
    auto callback_reentered_future = callback_reentered->get_future();
    auto release_callback = std::make_shared<std::promise<void>>();
    const auto release_future = release_callback->get_future().share();
    Worker worker([worker_pointer, reentrant_check_passed, callback_reentered,
                   release_future](const int& request) {
        reentrant_check_passed->store(!(*worker_pointer)->quarantined(),
                                      std::memory_order_relaxed);
        callback_reentered->set_value();
        release_future.wait();
        return request * 2;
    });
    *worker_pointer = &worker;

    ASSERT_TRUE(worker.submit(6, Clock::now() + std::chrono::seconds(1)));
    ASSERT_EQ(callback_reentered_future.wait_for(std::chrono::milliseconds(200)),
              std::future_status::ready);
    EXPECT_TRUE(reentrant_check_passed->load(std::memory_order_relaxed));
    EXPECT_TRUE(worker.active());
    EXPECT_FALSE(worker.submit(7, Clock::now() + std::chrono::seconds(1)));
    release_callback->set_value();

    int reply = 0;
    EXPECT_TRUE(worker.collect(reply));
    EXPECT_EQ(reply, 12);
    EXPECT_FALSE(worker.active());
}

TEST(FCCProcessorWorkerTest, DestructionDoesNotWaitForBlockedProcessorAndRequestIsOwned) {
    auto callback_started = std::make_shared<std::promise<void>>();
    auto callback_started_future = callback_started->get_future();
    auto callback_result = std::make_shared<std::promise<std::string>>();
    auto callback_result_future = callback_result->get_future();
    auto release_callback = std::make_shared<std::promise<void>>();
    const auto release_future = release_callback->get_future().share();
    auto worker = std::make_unique<FCCProcessorWorker<std::string, std::string>>(
        [callback_started, callback_result, release_future](const std::string& request) {
            callback_started->set_value();
            release_future.wait();
            callback_result->set_value(request);
            return request;
        });

    ASSERT_TRUE(worker->submit(std::string("owned request"),
                               Clock::now() + std::chrono::seconds(1)));
    ASSERT_EQ(callback_started_future.wait_for(std::chrono::milliseconds(200)),
              std::future_status::ready);

    const auto destruction_start = Clock::now();
    worker.reset();
    EXPECT_LT(Clock::now() - destruction_start, std::chrono::milliseconds(100));

    release_callback->set_value();
    ASSERT_EQ(callback_result_future.wait_for(std::chrono::milliseconds(200)),
              std::future_status::ready);
    EXPECT_EQ(callback_result_future.get(), "owned request");
}

TEST(FCCProcessorWorkerTest, RejectsAnExpiredSubmissionWithoutCallingProcessor) {
    auto calls = std::make_shared<std::atomic<int>>(0);
    Worker worker([calls](const int& request) {
        calls->fetch_add(1, std::memory_order_relaxed);
        return request;
    });

    EXPECT_FALSE(worker.submit(1, Clock::now()));
    EXPECT_EQ(calls->load(std::memory_order_relaxed), 0);
    EXPECT_FALSE(worker.quarantined());
}

}
}
