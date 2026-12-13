#include "logger.h"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <random>
#include <set>
#include <sstream>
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

TEST_F(LoggerHistoryTest, CapturesEachChannelOnceAcrossConcurrentFlushAndFileChanges) {
    RecordProperty("requirements", "FR-FCC-03 DR-FCC-06 VR-FCC-04");
    namespace fs = std::filesystem;
    const auto folder = fs::temp_directory_path() /
        ("fcc_logger_" + std::to_string(std::random_device{}()));
    ASSERT_TRUE(fs::create_directory(folder));
    const std::array<fs::path, 2> paths{folder / "primary.log", folder / "secondary.log"};
    ASSERT_EQ(logger.setLogFile(paths.front().string()), StatusCode::OK);
    logger.setFileLogging(true);
    logger.setMinLogLevel(LogDestination::CONSOLE, LogLevel::INFO);
    std::ostringstream console;
    auto* original = std::cout.rdbuf(console.rdbuf());
    std::promise<void> start;
    const auto ready = start.get_future().share();
    constexpr int count = 120;
    const auto writer = [&](const std::string& channel) {
        ready.wait();
        for (int i = 0; i < count; ++i) {
            logger.log(LogLevel::INFO, Subsystem::FLIGHT_CONTROL, channel + std::to_string(i));
        }
    };
    std::thread first(writer, "primary");
    std::thread second(writer, "secondary");
    std::atomic<int> flush_count{0};
    const int handler = logger.addLogHandler([&](const LogMessage&) {
        logger.flush();
        ++flush_count;
    });
    start.set_value();
    bool rotated = true;
    for (size_t i = 0; i < 20; ++i) {
        if (logger.setLogFile(paths[i % paths.size()].string()) != StatusCode::OK) rotated = false;
    }
    first.join();
    second.join();
    std::cout.rdbuf(original);
    logger.setMinLogLevel(LogDestination::CONSOLE, LogLevel::ERROR);
    EXPECT_TRUE(logger.removeLogHandler(handler));
    EXPECT_EQ(flush_count.load(), count * 2);
    EXPECT_TRUE(rotated);
    EXPECT_EQ(logger.setLogFile((folder / "missing" / "events.log").string()),
              StatusCode::ERROR_GENERAL);
    logger.log(LogLevel::INFO, Subsystem::FLIGHT_CONTROL, "final");
    logger.setFileLogging(false);
    EXPECT_EQ(logger.setLogFile(""), StatusCode::OK);

    const auto read_lines = [](std::istream& input, std::multiset<std::string>& messages) {
        const std::string prefix = " [INFO] [FLIGHT_CONTROL] ";
        std::string line;
        while (std::getline(input, line)) {
            const auto offset = line.find(prefix);
            EXPECT_EQ(offset, 19U) << line;
            if (offset != std::string::npos) messages.insert(line.substr(offset + prefix.size()));
        }
    };
    std::multiset<std::string> expected;
    for (int i = 0; i < count; ++i) {
        expected.insert("primary" + std::to_string(i));
        expected.insert("secondary" + std::to_string(i));
    }
    std::istringstream captured(console.str());
    std::multiset<std::string> console_events;
    read_lines(captured, console_events);
    EXPECT_EQ(console_events, expected);
    std::multiset<std::string> file_events;
    for (const auto& path : paths) {
        std::ifstream input(path);
        EXPECT_TRUE(input.is_open());
        read_lines(input, file_events);
        input.close();
        EXPECT_TRUE(fs::remove(path));
    }
    EXPECT_TRUE(fs::remove(folder));
    expected.insert("final");
    EXPECT_EQ(file_events, expected);
}

} // namespace
} // namespace ap::test
