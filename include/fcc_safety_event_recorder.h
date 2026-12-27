#ifndef FCC_SAFETY_EVENT_RECORDER_H
#define FCC_SAFETY_EVENT_RECORDER_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace ap {

enum class FCCSafetyEventCode : uint16_t {
    CONTROL_LOOP_STARTED = 1,
    CONTROL_LOOP_STOPPED,
    RTOS_RELEASE_UNAVAILABLE,
    CYCLE_BUDGET_EXCEEDED,
    CYCLE_TIME_VIOLATION,
    LOOP_DELAY_VIOLATION,
    SENSOR_DATA_REJECTED,
    SENSOR_TIMING_NONCOMPLIANT,
    AFDM_COMMAND_REJECTED,
    FMS_NAVIGATION_FAILURE,
    MEMORY_PROTECTION_FAILURE,
    SAFE_STATE_COMMAND_INVALID,
    PILOT_OVERRIDE_DURING_SAFE_STATE,
    PROTECTION_COORDINATION_FAILURE,
    PROTECTION_UPDATE_FAILURE,
    PROTECTION_COMMAND_REJECTED,
    HEALTH_CHECK_FAILED,
    FAULT_DETECTED,
    FAULT_DETECTOR_TIMING_VIOLATION,
    ACTUATOR_COMMAND_FAILURE,
    WATCHDOG_KICK_FAILURE,
    WATCHDOG_DEADLINE_MISSED,
    JITTER_SAMPLE,
    CPU_UTILIZATION_LIMIT_EXCEEDED,
    INPUT_OUTPUT_LATENCY_LIMIT_EXCEEDED,
    ALTITUDE_ACCURACY_LIMIT_EXCEEDED,
    HEADING_ACCURACY_LIMIT_EXCEEDED,
    // Elapsed milliseconds to the deadline claim and to confirmed fallback delivery.
    ACTUATOR_DEADLINE_TRANSFER,
    PROTECTION_UPDATE_RECOVERED
};

// A health failure records this mask in value and the active channel count in auxiliary_value.
struct FCCHealthFailure {
    static constexpr uint32_t SENSOR = 1U << 0U;
    static constexpr uint32_t HARDWARE = 1U << 1U;
    static constexpr uint32_t BIT = 1U << 2U;
    static constexpr uint32_t TIMING = 1U << 3U;
    static constexpr uint32_t JITTER = 1U << 4U;
    static constexpr uint32_t SUBCOMPONENT = 1U << 5U;
    static constexpr uint32_t CPU = 1U << 6U;
    static constexpr uint32_t REDUNDANCY = 1U << 7U;
    static constexpr uint32_t CONTROL_LAW_MISSING = 1U << 8U;
    static constexpr uint32_t REDUNDANCY_MANAGER_UNHEALTHY = 1U << 9U;
    static constexpr uint32_t FAULT_DETECTOR_MISSING = 1U << 10U;
};

struct FCCSafetyEvent {
    FCCSafetyEventCode code = FCCSafetyEventCode::CONTROL_LOOP_STARTED;
    uint32_t cycle_id = 0;
    double value = 0.0;
    double auxiliary_value = 0.0;
};

static_assert(std::is_trivially_copyable<FCCSafetyEvent>::value,
              "Safety events must remain fixed size and trivially copyable");
static_assert(std::atomic<uint32_t>::is_always_lock_free,
              "Safety event queue requires lock free 32 bit atomics");
static_assert(std::atomic<uint64_t>::is_always_lock_free,
              "Safety event queue requires lock free 64 bit counters");

class FCCSafetyEventRecorder {
public:
    static constexpr uint32_t CAPACITY = 256;

    FCCSafetyEventRecorder() noexcept {
        for (uint32_t index = 0; index < CAPACITY; ++index) {
            slots_[index].sequence.store(index, std::memory_order_relaxed);
        }
    }
    FCCSafetyEventRecorder(const FCCSafetyEventRecorder&) = delete;
    FCCSafetyEventRecorder& operator=(const FCCSafetyEventRecorder&) = delete;

    bool tryRecord(const FCCSafetyEvent& event) noexcept {
        const uint32_t write_position = write_position_.load(std::memory_order_relaxed);
        Slot& slot = slots_[write_position & (CAPACITY - 1)];
        const uint32_t sequence = slot.sequence.load(std::memory_order_acquire);
        if (sequence != write_position) {
            dropped_event_count_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }

        uint32_t expected_position = write_position;
        if (!write_position_.compare_exchange_strong(
                expected_position, write_position + 1,
                std::memory_order_relaxed, std::memory_order_relaxed)) {
            dropped_event_count_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }

        slot.event = event;
        slot.sequence.store(write_position + 1, std::memory_order_release);
        return true;
    }

    bool tryRead(FCCSafetyEvent& event) noexcept {
        const uint32_t read_position = read_position_.load(std::memory_order_relaxed);
        Slot& slot = slots_[read_position & (CAPACITY - 1)];
        const uint32_t sequence = slot.sequence.load(std::memory_order_acquire);
        if (sequence != read_position + 1) {
            return false;
        }

        uint32_t expected_position = read_position;
        if (!read_position_.compare_exchange_strong(
                expected_position, read_position + 1,
                std::memory_order_relaxed, std::memory_order_relaxed)) {
            return false;
        }

        event = slot.event;
        slot.sequence.store(read_position + CAPACITY, std::memory_order_release);
        return true;
    }

    uint64_t droppedEventCount() const noexcept {
        return dropped_event_count_.load(std::memory_order_relaxed);
    }

    uint32_t queuedEventCount() const noexcept {
        const uint32_t write_position = write_position_.load(std::memory_order_acquire);
        const uint32_t read_position = read_position_.load(std::memory_order_acquire);
        const uint32_t count = write_position - read_position;
        return count > CAPACITY ? CAPACITY : count;
    }

private:
    struct Slot {
        std::atomic<uint32_t> sequence{0};
        FCCSafetyEvent event{};
    };

    static_assert((CAPACITY & (CAPACITY - 1)) == 0,
                  "Safety event queue capacity must be a power of two");

    Slot slots_[CAPACITY]{};
    std::atomic<uint32_t> write_position_{0};
    std::atomic<uint32_t> read_position_{0};
    std::atomic<uint64_t> dropped_event_count_{0};
};

} // namespace ap

#endif
