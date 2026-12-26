#ifndef SENSOR_SAMPLE_VALIDATION_H
#define SENSOR_SAMPLE_VALIDATION_H

#include "ap_types.h"
#include <chrono>

namespace ap {

inline constexpr std::chrono::milliseconds MAX_SENSOR_SAMPLE_AGE{200};

inline bool isSensorSampleFresh(
    TimePoint timestamp,
    TimePoint now,
    std::chrono::milliseconds maximum_age) noexcept {
    return timestamp != TimePoint{} && now >= timestamp &&
           now - timestamp <= maximum_age;
}

}

#endif
