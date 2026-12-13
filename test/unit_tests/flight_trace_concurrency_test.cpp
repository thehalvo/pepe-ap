#include "certification.h"

#include <gtest/gtest.h>

#include <future>
#include <string>
#include <thread>

namespace ap::certification {
namespace {

TEST(FlightTraceConcurrencyTest, KeepsIndependentEvidenceWhileFlightTasksInsertAndReport) {
    RecordProperty("requirements", "FR-FCC-03 FR-SIF-08 VR-FCC-05 CR-SW-03 CR-SW-08");
    BasicRequirementsTraceabilityMatrix matrix;
    matrix.setExpectedRequirements({"FR-FCC-03", "FR-SIF-08"});
    std::promise<void> start;
    const auto ready = start.get_future().share();
    constexpr int count = 48;
    const auto update = [&](const std::string& id, const std::string& file) {
        ready.wait();
        for (int line = 1; line <= count; ++line) {
            matrix.updateVerificationStatus(id, file, line, VerificationStatus::UNVERIFIED, "");
            matrix.updateVerificationStatus(id, file, line, VerificationStatus::VERIFIED,
                                            file + std::to_string(line));
        }
    };
    std::thread control(update, "FR-FCC-03", "control.cpp");
    std::thread fusion(update, "FR-SIF-08", "fusion.cpp");
    BasicRequirementsTraceabilityMatrix view;
    start.set_value();
    for (int i = 0; i < 8; ++i) {
        view = matrix;
        const auto size = view.getTracesInFile("control.cpp").size() +
                          view.getTracesInFile("fusion.cpp").size();
        EXPECT_NE(view.generateTraceabilityReport().find(
            "Requirements with Traces: " + std::to_string(size) + "\n"), std::string::npos);
        EXPECT_FALSE(matrix.generateGapAnalysisReport().empty());
        EXPECT_TRUE(matrix.getOrphanedImplementations().empty());
    }
    control.join();
    fusion.join();
    EXPECT_TRUE(matrix.verifyTraceabilityCoverage());
    for (const auto& id : {"FR-FCC-03", "FR-SIF-08"}) {
        const auto entries = matrix.getTracesForRequirement(id);
        ASSERT_EQ(entries.size(), count);
        for (int i = 0; i < count; ++i) {
            EXPECT_EQ(entries[i].source_line, i + 1);
            EXPECT_EQ(entries[i].status, VerificationStatus::VERIFIED);
            EXPECT_EQ(entries[i].test_evidence, entries[i].source_file + std::to_string(i + 1));
        }
    }
}

TEST(FlightTraceConcurrencyTest, ASharedLocationHasOneRecordAndAnIndependentCopy) {
    RecordProperty("requirements", "VR-FCC-05 CR-SW-03 CR-SW-08");
    BasicRequirementsTraceabilityMatrix matrix;
    const auto add = [&](const std::string& owner) {
        const RequirementTrace trace{"FR-FCC-03", "control.cpp", 12, "deliver", owner,
                                     VerificationStatus::UNVERIFIED, owner};
        for (int i = 0; i < 100; ++i) {
            matrix.addTrace(trace);
            matrix.addTraces({trace, trace});
        }
    };
    std::thread primary(add, "primary");
    std::thread secondary(add, "secondary");
    primary.join();
    secondary.join();
    const auto copy = matrix;
    matrix.updateVerificationStatus("FR-FCC-03", "control.cpp", 12,
                                    VerificationStatus::VERIFIED, "delivery");
    const auto snapshot = copy.getTracesInFile("control.cpp");
    ASSERT_EQ(snapshot.size(), 1U);
    EXPECT_EQ(snapshot.front().description, snapshot.front().test_evidence);
    EXPECT_EQ(snapshot.front().status, VerificationStatus::UNVERIFIED);
    const auto live = matrix.getTracesInFile("control.cpp");
    ASSERT_EQ(live.size(), 1U);
    EXPECT_EQ(live.front().test_evidence, "delivery");
    EXPECT_EQ(live.front().status, VerificationStatus::VERIFIED);
}

} // namespace
} // namespace ap::certification
