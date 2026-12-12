#pragma once

#include "certification.h"
#include <chrono>
#include <fstream>
#include <ostream>
#include <string>

namespace ap::fcc_report {

inline std::string generatedAt() {
    using namespace std::chrono;
    const auto now = duration_cast<milliseconds>(system_clock::now().time_since_epoch());
    return std::to_string(now.count()) + " ms since Unix epoch";
}

inline std::string sampleTime(TimePoint time) {
    if (time == TimePoint{}) {
        return "Unavailable";
    }
    const auto ticks = std::chrono::duration_cast<std::chrono::microseconds>(time.time_since_epoch());
    return std::to_string(ticks.count()) + " us on the monotonic clock";
}

inline certification::CertificationEvidence metadata(const std::string& requirements,
                                                      const std::string& description) {
    certification::CertificationEvidence item{};
    item.evidence_type = "FCC observations";
    item.description = description;
    item.referenced_requirement = requirements;
    item.creation_date = std::chrono::steady_clock::now();
    return item;
}

inline void writeMetadata(std::ostream& stream, const certification::CertificationEvidence& item) {
    stream << item.description << "\nRequirements " << item.referenced_requirement
           << "\nReview " << (item.approved ? "Approved" : "Pending") << "\n";
}

inline bool writeUnavailable(std::ofstream& report, const std::string& subject) {
    report << subject << "\nGenerated " << generatedAt()
           << "\nNo observations available. No performance conclusion can be drawn.\n";
    report.close();
    return !report.fail();
}

}
