#ifndef SENSOR_FUSION_METADATA_H
#define SENSOR_FUSION_METADATA_H

#include "ap_types.h"
#include <algorithm>
#include <cmath>
#include <string>

namespace ap {

inline bool sensorDataIsFusedEstimate(const SensorData& data) {
    return data.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE ||
           data.state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE ||
           data.fusion_metadata.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE;
}

inline double clampSensorQuality(double value) {
    if (!std::isfinite(value)) {
        return 0.0;
    }
    return std::max(0.0, std::min(1.0, value));
}

inline void appendUniqueSensorSource(std::vector<std::string>& sources,
                                     const std::string& source_id) {
    if (source_id.empty()) {
        return;
    }
    if (std::find(sources.begin(), sources.end(), source_id) == sources.end()) {
        sources.push_back(source_id);
    }
}

inline std::string sourceIdFromMeasurementId(const std::string& measurement_id) {
    const std::size_t separator = measurement_id.find('.');
    return separator == std::string::npos
        ? measurement_id
        : measurement_id.substr(0, separator);
}

inline void addSensorSourceQuality(SensorFusionMetadata& metadata,
                                   const std::string& source_id,
                                   double quality_factor,
                                   bool valid) {
    if (source_id.empty()) {
        return;
    }

    const double quality = clampSensorQuality(quality_factor);
    if (valid) {
        appendUniqueSensorSource(metadata.contributing_sources, source_id);
        if (metadata.source_id.empty()) {
            metadata.source_id = source_id;
        }
    }

    auto source = std::find_if(
        metadata.source_quality.begin(), metadata.source_quality.end(),
        [&source_id](const SensorSourceQuality& value) {
            return value.source_id == source_id;
        });
    if (source == metadata.source_quality.end()) {
        metadata.source_quality.push_back(
            SensorSourceQuality{source_id, quality, valid});
        return;
    }

    if (valid) {
        source->quality_factor = source->valid
            ? std::min(source->quality_factor, quality)
            : quality;
    }
    source->valid = source->valid || valid;
}

inline void addRejectedSensorSource(SensorFusionMetadata& metadata,
                                    const std::string& source_id) {
    appendUniqueSensorSource(metadata.rejected_sources, source_id);
}

inline bool sensorDataHasValidFields(const SensorData& data) {
    return data.airspeed_valid || data.altitude_valid || data.attitude_valid ||
           data.aoa_valid || data.sideslip_valid || data.rates_valid ||
           data.gps_valid || data.weather_radar_valid ||
           data.radio_altimeter_valid || data.windshear_detection_valid ||
           data.temperature_valid || data.inertial_velocity_valid;
}

inline void mergeSensorFusionMetadata(SensorFusionMetadata& target,
                                      const SensorFusionMetadata& source) {
    const bool target_was_valid = target.valid;
    const bool source_is_valid = source.valid;

    if (target.source_id.empty() && source.valid) {
        target.source_id = source.source_id;
    }
    for (const auto& source_id : source.contributing_sources) {
        appendUniqueSensorSource(target.contributing_sources, source_id);
    }
    for (const auto& source_id : source.rejected_sources) {
        addRejectedSensorSource(target, source_id);
    }
    for (const auto& source_quality : source.source_quality) {
        addSensorSourceQuality(target, source_quality.source_id,
                               source_quality.quality_factor,
                               source_quality.valid);
    }
    if (source.source_quality.empty()) {
        for (const auto& source_id : source.contributing_sources) {
            addSensorSourceQuality(target, source_id,
                                   source.quality_factor,
                                   source_is_valid);
        }
    }

    if (source_is_valid) {
        if (!target_was_valid) {
            target.quality_factor = clampSensorQuality(source.quality_factor);
            target.confidence = clampSensorQuality(source.confidence);
            target.uncertainty = std::max(0.0, source.uncertainty);
        } else {
            target.quality_factor = std::min(
                clampSensorQuality(target.quality_factor),
                clampSensorQuality(source.quality_factor));
            target.confidence = std::min(
                clampSensorQuality(target.confidence),
                clampSensorQuality(source.confidence));
            if (std::isfinite(source.uncertainty)) {
                target.uncertainty = std::max(target.uncertainty,
                                              std::max(0.0, source.uncertainty));
            }
        }
        target.valid = true;
    }
    target.degraded = target.degraded || source.degraded;
    target.unresolved_disagreement = target.unresolved_disagreement ||
                                     source.unresolved_disagreement;
    if (source.fusion_time > target.fusion_time) {
        target.fusion_time = source.fusion_time;
    }
}

inline void prepareSensorFusionMetadata(SensorData& data,
                                        const std::string& default_source = {}) {
    data.signalQuality = clampSensorQuality(data.signalQuality);
    const bool has_valid_data = sensorDataHasValidFields(data);
    SensorFusionMetadata& metadata = data.fusion_metadata;

    if (metadata.fusion_time == TimePoint()) {
        metadata.fusion_time = data.timestamp;
    }
    if (metadata.source_id.empty() &&
        metadata.contributing_sources.empty() &&
        !default_source.empty()) {
        metadata.source_id = default_source;
    }
    if (!metadata.source_id.empty() && (has_valid_data || metadata.valid)) {
        appendUniqueSensorSource(metadata.contributing_sources,
                                 metadata.source_id);
    }

    if (has_valid_data || metadata.valid) {
        metadata.valid = true;
        if (metadata.quality_factor <= 0.0) {
            if (!metadata.source_quality.empty()) {
                double source_quality = 1.0;
                bool has_valid_source = false;
                for (const auto& source : metadata.source_quality) {
                    if (source.valid) {
                        source_quality = std::min(
                            source_quality,
                            clampSensorQuality(source.quality_factor));
                        has_valid_source = true;
                    }
                }
                if (has_valid_source) {
                    metadata.quality_factor = source_quality;
                }
            } else if (data.signalQuality > 0.0) {
                metadata.quality_factor = data.signalQuality;
            }
        }
        if (metadata.confidence <= 0.0) {
            metadata.confidence = metadata.quality_factor;
        }
        if (metadata.source_quality.empty()) {
            for (const auto& source_id : metadata.contributing_sources) {
                addSensorSourceQuality(metadata, source_id,
                                       metadata.quality_factor,
                                       metadata.valid);
            }
        } else {
            const auto source_quality = metadata.source_quality;
            for (const auto& source : source_quality) {
                addSensorSourceQuality(metadata, source.source_id,
                                       source.quality_factor,
                                       source.valid);
            }
        }
        if (metadata.quality_factor > 0.0) {
            metadata.quality_factor = std::min(metadata.quality_factor,
                                               data.signalQuality);
        }
        metadata.confidence = clampSensorQuality(metadata.confidence);
        metadata.degraded = metadata.degraded ||
                            metadata.quality_factor < 1.0 ||
                            data.state.sensor_degradation > 0.0;
        if (metadata.quality_factor < 1.0) {
            data.state.sensor_degradation = std::max(
                data.state.sensor_degradation,
                1.0 - metadata.quality_factor);
        }
    }
}

}

#endif
