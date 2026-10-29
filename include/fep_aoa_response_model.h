#ifndef FEP_AOA_RESPONSE_MODEL_H
#define FEP_AOA_RESPONSE_MODEL_H

#include "aircraft_configuration.h"

namespace ap {

struct AoAResponsePrediction {
    bool valid = false;
    double minimum_elevator = 0.0;
    double predicted_aoa_deg = 0.0;
};

class FEPAoAResponseModel {
public:
    explicit FEPAoAResponseModel(const AircraftConfiguration& config);

    bool isConfigurationValid() const;
    AoAResponsePrediction predict(
        const AircraftState& state, double target_aoa_deg, double elevator) const;

private:
    AircraftConfiguration config_;
};

} // namespace ap

#endif
