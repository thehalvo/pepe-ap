#ifndef SENSOR_DISAGREEMENT_LIMITS_H
#define SENSOR_DISAGREEMENT_LIMITS_H

#include "fault_detector.h"
#include "fep_redundant_monitoring_channels.h"
#include "sensor_accuracy_validation.h"

namespace ap {

// Maximum spread between two independent readings, in the units of each field.
struct SensorDisagreementLimits {
    static constexpr double airspeed_knots = FaultDetector::SENSOR_TOLERANCE_AIRSPEED;
    static constexpr double altitude_feet = FaultDetector::SENSOR_TOLERANCE_ALTITUDE;
    static constexpr double attitude_degrees =
        SensorAccuracyValidation::ATTITUDE_ACCURACY_TOLERANCE_DEGREES;
    static constexpr double heading_degrees = FaultDetector::SENSOR_TOLERANCE_ATTITUDE;
    static constexpr double aoa_degrees = RedundantMonitoringConfig{}.aoa_discrepancy_threshold_deg;
    static constexpr double sideslip_degrees = 1.0;
    static constexpr double normal_load_g = 0.1;
    static constexpr double angular_rate_degrees_per_second = 5.0;
};

}

#endif
