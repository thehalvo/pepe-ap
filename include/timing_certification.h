#ifndef AP_TIMING_CERTIFICATION_H
#define AP_TIMING_CERTIFICATION_H

#include "deterministic_scheduler.h"
#include "certification.h"
#include <string>
#include <vector>

namespace ap {
namespace certification {

/**
 * @brief Timing Requirement Type
 * 
 * Defines different types of timing requirements for certification
 */
enum class TimingRequirementType {
    EXECUTION_TIME,      // Execution time requirements
    RESPONSE_TIME,       // Response time requirements
    JITTER,              // Jitter requirements
    DEADLINE,            // Deadline requirements
    SCHEDULABILITY,      // Schedulability requirements
    UTILIZATION,         // CPU utilization requirements
    PRIORITY_INVERSION   // Priority inversion requirements
};

/**
 * @brief Initialize the timing certification
 * @param rtos_interface RTOS system interface
 * @return true if initialization succeeded
 */
bool initializeDO178CTimingCertification(RTOSSystemInterface* rtos_interface);

/**
 * @brief Verify all timing requirements
 * @param scheduler Deterministic scheduler
 * @param tasks Task set
 * @return true if all requirements are verified
 */
bool verifyAllTimingRequirements(DeterministicSchedulerInterface* scheduler, 
                               const std::vector<DeterministicTask>& tasks);

/**
 * @brief Generate timing certification report
 * @param filename Output file name
 * @return true if report was generated successfully
 */
bool generateDO178CTimingCertificationReport(const std::string& filename);

/**
 * @brief Generate requirement traceability matrix
 * @param filename Output file name
 * @return true if matrix was generated successfully
 */
bool generateTimingRequirementTraceabilityMatrix(const std::string& filename);

/**
 * @brief Create test cases for timing requirements
 * @param output_dir Output directory
 * @return true if test cases were created successfully
 */
bool createTimingTestCases(const std::string& output_dir);

} // namespace certification
} // namespace ap

#endif // AP_TIMING_CERTIFICATION_H