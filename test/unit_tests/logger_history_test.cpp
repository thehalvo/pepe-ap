#include "logger.h"

#include <gtest/gtest.h>

#include <array>
#include <string>
#include <thread>

namespace ap::test {
namespace {

class LoggerHistoryTest : public ::testing::Test {
protected:
    Logger& logger = Logger::getInstance();

    void SetUp() override {
        ASSERT_EQ(logger.initialize(LogLevel::ERROR), StatusCode::OK);
    }
};

TEST_F(LoggerHistoryTest, RetainsTheLatestThousandEntriesInOrderAcrossWraps) {
    RecordProperty("requirements", "DR-FCC-04");
    for (int i = 0; i < 2301; ++i) {
        logger.log(LogLevel::TRACE, Subsystem::FLIGHT_CONTROL, std::to_string(i),
                   "control", i, "vote");
    }

    EXPECT_TRUE(logger.getRecentLogs(0).empty());
    const auto all = logger.getRecentLogs(3000);
    ASSERT_EQ(all.size(), 1000U);
    for (size_t i = 0; i < all.size(); ++i) {
        EXPECT_EQ(all[i].line, 1301 + static_cast<int>(i));
        EXPECT_EQ(all[i].message, std::to_string(all[i].line));
        EXPECT_EQ(all[i].source, Subsystem::FLIGHT_CONTROL);
        EXPECT_EQ(all[i].function, "vote");
    }
    const auto tail = logger.getRecentLogs(400);
    ASSERT_EQ(tail.size(), 400U);
    EXPECT_EQ(tail.front().line, 1901);
    EXPECT_EQ(tail.back().line, 2300);
}

TEST_F(LoggerHistoryTest, HandlersSeeTheNewEntryAndInitializationClearsHistory) {
    for (int i = 0; i < 1012; ++i) {
        Logger::trace("previous");
    }
    unsigned callbacks = 0;
    const int handler = logger.addLogHandler([&](const LogMessage& event) {
        ++callbacks;
        const auto latest = logger.getRecentLogs(1);
        ASSERT_EQ(latest.size(), 1U);
        EXPECT_EQ(event.message, "current");
        EXPECT_EQ(latest.front().message, event.message);
        EXPECT_EQ(latest.front().context, event.context);
        ASSERT_EQ(event.context.count("channel"), 1U);
        EXPECT_EQ(event.context.at("channel"), "secondary");
    });
    ASSERT_GE(handler, 0);
    {
        LogContext context("channel", "secondary");
        logger.log(LogLevel::INFO, Subsystem::FLIGHT_CONTROL, "current");
    }
    EXPECT_TRUE(logger.removeLogHandler(handler));
    EXPECT_EQ(callbacks, 1U);

    ASSERT_EQ(logger.initialize(LogLevel::ERROR), StatusCode::OK);
    ASSERT_EQ(logger.getRecentLogs().size(), 1U);
    Logger::trace("next");
    Logger::trace("last");
    const auto entries = logger.getRecentLogs(2);
    ASSERT_EQ(entries.size(), 2U);
    EXPECT_EQ(entries[0].message, "next");
    EXPECT_EQ(entries[1].message, "last");
    EXPECT_TRUE(entries[0].context.empty());
}

TEST_F(LoggerHistoryTest, ConcurrentWritesPreserveOrderWithinEachChannel) {
    const auto write = [this](const char* channel) {
        LogContext context("channel", channel);
        for (int i = 0; i < 1200; ++i) {
            logger.log(LogLevel::TRACE, Subsystem::FLIGHT_CONTROL, channel, "control", i);
        }
    };
    std::thread primary(write, "primary");
    std::thread secondary(write, "secondary");
    primary.join();
    secondary.join();

    const auto entries = logger.getRecentLogs(1000);
    ASSERT_EQ(entries.size(), 1000U);
    std::array<int, 2> last{{-1, -1}};
    for (const auto& entry : entries) {
        ASSERT_TRUE(entry.message == "primary" || entry.message == "secondary");
        ASSERT_EQ(entry.context.count("channel"), 1U);
        EXPECT_EQ(entry.context.at("channel"), entry.message);
        const size_t index = entry.message == "primary" ? 0U : 1U;
        EXPECT_GT(entry.line, last[index]);
        last[index] = entry.line;
    }
}

} // namespace
} // namespace ap::test
