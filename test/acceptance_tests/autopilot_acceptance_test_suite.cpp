#include <gtest/gtest.h>

#include "logger.h"

namespace {

class AcceptanceTestEnvironment final : public ::testing::Environment {
public:
    void SetUp() override {
        ASSERT_EQ(ap::Logger::getInstance().initialize(ap::LogLevel::WARNING,
                                                       ap::LogLevel::ERROR),
                  ap::StatusCode::OK);
    }

    void TearDown() override {
        ap::Logger::getInstance().flush();
    }
};

} // namespace

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    ::testing::AddGlobalTestEnvironment(new AcceptanceTestEnvironment());
    return RUN_ALL_TESTS();
}
