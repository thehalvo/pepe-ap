/**
 * @file rtos_kernel_bindings.h
 * @brief RTOS kernel binding factory functions for DO-178C certified RTOSes
 *
 * This header provides factory functions for creating RTOS system instances
 * using platform specific kernel bindings. The implementations support
 * SafeRTOS, VxWorks, and QNX Neutrino RTOSes which are commonly used in
 * DO-178C DAL A certified avionics applications.
 *
 * @section supported_rtos Supported RTOSes
 *
 * SafeRTOS (WITTENSTEIN high integrity systems):
 *   A safety certified derivative of FreeRTOS designed for IEC 61508 SIL 3
 *   and DO-178C DAL A applications. Uses static memory allocation and
 *   provides deterministic behavior required for safety critical systems.
 *
 * VxWorks (Wind River Systems):
 *   An industry standard RTOS for aerospace and defense applications with
 *   DO-178C DAL A certification. Provides priority inheritance, deterministic
 *   scheduling, and memory protection features.
 *
 * QNX Neutrino (BlackBerry QNX):
 *   A microkernel based RTOS with DO-178C DAL A certification used in
 *   avionics, automotive, and medical device applications. Features a
 *   POSIX compliant API and robust fault isolation.
 *
 * @section requirements Requirements Traceability
 *
 * This module satisfies the following requirements:
 *
 *   DR-FCC-04: Deterministic real time scheduling with WCET analysis
 *              (All three RTOSes provide priority based preemptive scheduling
 *               with bounded response times for task activation)
 *
 *   PR-FCC-01: 20ms FCC iteration cycle time
 *              (Tick rate configuration and periodic task support enable
 *               meeting the 50Hz control loop requirement)
 *
 *   PR-FCC-02: 40ms total loop delay from sensor to actuator
 *              (Low latency inter-task communication via queues and
 *               semaphores supports meeting latency requirements)
 *
 *   PR-FCC-05: 70% maximum CPU utilization
 *              (Task statistics and runtime monitoring support
 *               schedulability analysis and utilization tracking)
 *
 *   CR-PT-01: Cycle time constraints for safe flight control
 *              (Deadline monitoring and missed deadline detection
 *               are provided for all periodic tasks)
 *
 *   CR-PT-05: WCET analysis for time critical functions
 *              (Maximum execution time tracking per task supports
 *               WCET verification during certification)
 *
 *   DR-FCC-01: DO-178C DAL A software development
 *              (All supported RTOSes have DO-178C DAL A certification
 *               artifacts available from their vendors)
 *
 *   SR-FCC-05: Control commands from healthy channels without transients
 *              (Priority inheritance mutexes prevent priority inversion
 *               that could cause timing violations during failover)
 *
 * @section dal Development Assurance Level
 *
 * DAL: A (catastrophic failure condition)
 *
 * The RTOS kernel bindings are classified as DAL A because failure of the
 * RTOS to provide correct scheduling, timing, or synchronization could
 * result in loss of flight control leading to a catastrophic failure.
 */

#ifndef AP_RTOS_KERNEL_BINDINGS_H
#define AP_RTOS_KERNEL_BINDINGS_H

#include "rtos_integration_specification.h"

namespace ap {

/**
 * @brief Create a SafeRTOS system instance
 *
 * Creates an RTOS system interface implementation using SafeRTOS APIs.
 * SafeRTOS is a safety certified derivative of FreeRTOS that provides:
 *   Static memory allocation for determinism
 *   Priority inheritance for bounded priority inversion
 *   Task and interrupt safe API
 *   DO-178C DAL A certification artifacts
 *   Fixed storage for up to 24 concurrent tasks with power of two stacks up to 16 KiB
 *
 * The implementation uses simulation mode when SAFERTOS is not defined,
 * allowing the code to be tested on development systems.
 *
 * @param config Autopilot RTOS configuration parameters
 * @return RTOSSystemInterface* Pointer to the created system interface
 */
RTOSSystemInterface* createSafeRTOSSystem(const AutopilotRTOSConfig& config);

/**
 * @brief Create a VxWorks system instance
 *
 * Creates an RTOS system interface implementation using VxWorks APIs.
 * VxWorks provides:
 *   taskSpawn() based task creation with explicit priorities
 *   semMCreate() with SEM_INVERSION_SAFE for priority inheritance
 *   msgQCreate() for message passing
 *   wdCreate() for watchdog timers
 *   DO-178C DAL A certification with FACE conformance
 *
 * The implementation uses simulation mode when VXWORKS is not defined,
 * allowing the code to be tested on development systems.
 *
 * @param config Autopilot RTOS configuration parameters
 * @return RTOSSystemInterface* Pointer to the created system interface
 */
RTOSSystemInterface* createVxWorksSystem(const AutopilotRTOSConfig& config);

/**
 * @brief Create a QNX Neutrino system instance
 *
 * Creates an RTOS system interface implementation using QNX Neutrino APIs.
 * QNX Neutrino provides:
 *   pthread_create() with SCHED_FIFO for real time scheduling
 *   pthread_mutex with PTHREAD_PRIO_INHERIT for priority inheritance
 *   POSIX message queues (mqueue) for inter-task communication
 *   POSIX timers (timer_create) for periodic callbacks
 *   DO-178C DAL A certification for QNX OS for Safety
 *
 * The implementation uses simulation mode when QNX is not defined,
 * allowing the code to be tested on development systems.
 *
 * @param config Autopilot RTOS configuration parameters
 * @return RTOSSystemInterface* Pointer to the created system interface
 */
RTOSSystemInterface* createQNXNeutrinoSystem(const AutopilotRTOSConfig& config);

/**
 * @brief Get the currently detected RTOS platform
 *
 * Detects which RTOS platform the code is compiled for based on
 * preprocessor definitions. Returns:
 *   "SafeRTOS"     if SAFERTOS or __SAFERTOS__ is defined
 *   "VxWorks"      if __VXWORKS__ or VXWORKS is defined
 *   "QNX Neutrino" if __QNX__ or __QNXNTO__ is defined
 *   "Simulation"   if none of the above are defined
 *
 * @return const char* Name of the detected platform
 */
inline const char* getDetectedRTOSPlatform() {
#if defined(SAFERTOS) || defined(__SAFERTOS__)
    return "SafeRTOS";
#elif defined(__VXWORKS__) || defined(VXWORKS)
    return "VxWorks";
#elif defined(__QNX__) || defined(__QNXNTO__)
    return "QNX Neutrino";
#else
    return "Simulation";
#endif
}

/**
 * @brief Check if running in RTOS simulation mode
 *
 * Returns true if the code is compiled without any RTOS platform
 * definitions, meaning it will use simulation implementations that
 * mimic RTOS behavior using standard C++ threading.
 *
 * @return bool True if running in simulation mode
 */
inline bool isRTOSSimulationMode() {
#if defined(SAFERTOS) || defined(__SAFERTOS__) || \
    defined(__VXWORKS__) || defined(VXWORKS) || \
    defined(__QNX__) || defined(__QNXNTO__)
    return false;
#else
    return true;
#endif
}

/**
 * @brief Get the RTOS certification level for the current platform
 *
 * Returns the DO-178C certification level available for the detected
 * RTOS platform. All supported RTOSes (SafeRTOS, VxWorks, QNX Neutrino)
 * have DAL A certification available, while simulation mode has no
 * certification.
 *
 * @return RTOSCertificationLevel Certification level of the platform
 */
inline RTOSCertificationLevel getDetectedRTOSCertificationLevel() {
#if defined(SAFERTOS) || defined(__SAFERTOS__)
    return RTOSCertificationLevel::DO_178C_LEVEL_A;
#elif defined(__VXWORKS__) || defined(VXWORKS)
    return RTOSCertificationLevel::DO_178C_LEVEL_A;
#elif defined(__QNX__) || defined(__QNXNTO__)
    return RTOSCertificationLevel::DO_178C_LEVEL_A;
#else
    return RTOSCertificationLevel::NONE;
#endif
}

} // namespace ap

#endif // AP_RTOS_KERNEL_BINDINGS_H
