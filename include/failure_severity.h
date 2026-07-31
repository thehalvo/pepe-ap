#ifndef FAILURE_SEVERITY_H
#define FAILURE_SEVERITY_H

#include <cstdint>

namespace ap {

/**
 * @brief Severity levels for system failures per ARP4754A
 */
enum class FailureSeverity : uint8_t {
    CATASTROPHIC,   // DAL A
    HAZARDOUS,      // DAL B
    MAJOR,          // DAL C
    MINOR,          // DAL D
    NO_EFFECT       // DAL E
};

} // namespace ap

#endif // FAILURE_SEVERITY_H
