// ARINC 429 Air Data Labels Implementation
// IR-SIF-01 Compliance Implementation
//
// Implements ARINC 429 air data label processing per ARINC 429 Parts 1/2
// and ARINC 706 Air Data Computer Characteristics

#include "arinc429_air_data_labels.h"
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace ap {

// ARINC429AirDataWord implementation

double ARINC429AirDataWord::getIndicatedAirspeedKts() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::AIRSPEED_SCALE_KTS;
}

double ARINC429AirDataWord::getCalibratedAirspeedKts() const {
    return getIndicatedAirspeedKts();
}

double ARINC429AirDataWord::getTrueAirspeedKts() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::TAS_SCALE_KTS;
}

double ARINC429AirDataWord::getMachNumber() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::MACH_SCALE;
}

double ARINC429AirDataWord::getBaroCorrectedAltitudeFt() const {
    uint32_t data = getData();
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::ALTITUDE_SCALE_FT;
}

double ARINC429AirDataWord::getPressureAltitudeFt() const {
    uint32_t data = getData();
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::PRESSURE_ALTITUDE_SCALE_FT;
}

double ARINC429AirDataWord::getRadioAltitudeFt() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::RADIO_ALT_SCALE_FT;
}

double ARINC429AirDataWord::getVerticalSpeedFpm() const {
    uint32_t data = getData();
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::VERTICAL_SPEED_SCALE_FPM;
}

double ARINC429AirDataWord::getInertialVerticalSpeedFpm() const {
    uint32_t data = getData();
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::INERTIAL_VS_SCALE_FPM;
}

double ARINC429AirDataWord::getStaticPressureHpa() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::STATIC_PRESSURE_SCALE_HPA;
}

double ARINC429AirDataWord::getImpactPressureHpa() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::IMPACT_PRESSURE_SCALE_MB;
}

double ARINC429AirDataWord::getBaroCorrectionHpa() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::BARO_CORRECTION_SCALE_MB;
}

double ARINC429AirDataWord::getBaroCorrectionInHg() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::BARO_CORRECTION_SCALE_INHG;
}

double ARINC429AirDataWord::getTotalAirTemperatureC() const {
    uint32_t data = getData();
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::TEMPERATURE_SCALE_C;
}

double ARINC429AirDataWord::getStaticAirTemperatureC() const {
    return getTotalAirTemperatureC();
}

double ARINC429AirDataWord::getProbeTemperatureC() const {
    return getTotalAirTemperatureC();
}

double ARINC429AirDataWord::getAngleOfAttackDeg() const {
    uint32_t data = getData();
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::AOA_SCALE_DEG;
}

double ARINC429AirDataWord::getAngleOfSideslipDeg() const {
    uint32_t data = getData();
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::AOS_SCALE_DEG;
}

double ARINC429AirDataWord::getAoARateDps() const {
    uint32_t data = getData();
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::AOA_RATE_SCALE_DPS;
}

double ARINC429AirDataWord::getWindSpeedKts() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::WIND_SPEED_SCALE_KTS;
}

double ARINC429AirDataWord::getWindDirectionDeg() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429AirDataScaling::WIND_DIR_SCALE_DEG;
}

// Encoding methods

void ARINC429AirDataWord::setIndicatedAirspeedKts(double ias_kts) {
    uint32_t data = static_cast<uint32_t>(ias_kts / ARINC429AirDataScaling::AIRSPEED_SCALE_KTS);
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_IAS);
}

void ARINC429AirDataWord::setCalibratedAirspeedKts(double cas_kts) {
    setIndicatedAirspeedKts(cas_kts);
}

void ARINC429AirDataWord::setTrueAirspeedKts(double tas_kts) {
    uint32_t data = static_cast<uint32_t>(tas_kts / ARINC429AirDataScaling::TAS_SCALE_KTS);
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_TAS);
}

void ARINC429AirDataWord::setMachNumber(double mach) {
    uint32_t data = static_cast<uint32_t>(mach / ARINC429AirDataScaling::MACH_SCALE);
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_MACH);
}

void ARINC429AirDataWord::setBaroCorrectedAltitudeFt(double alt_ft) {
    int32_t signed_data = static_cast<int32_t>(alt_ft / ARINC429AirDataScaling::ALTITUDE_SCALE_FT);
    uint32_t data = static_cast<uint32_t>(signed_data) & 0xFFFFF;
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_BARO_ALT);
}

void ARINC429AirDataWord::setPressureAltitudeFt(double alt_ft) {
    int32_t signed_data = static_cast<int32_t>(alt_ft / ARINC429AirDataScaling::PRESSURE_ALTITUDE_SCALE_FT);
    uint32_t data = static_cast<uint32_t>(signed_data) & 0xFFFFF;
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_PRESSURE_ALT);
}

void ARINC429AirDataWord::setVerticalSpeedFpm(double vs_fpm) {
    int32_t signed_data = static_cast<int32_t>(vs_fpm / ARINC429AirDataScaling::VERTICAL_SPEED_SCALE_FPM);
    uint32_t data = static_cast<uint32_t>(signed_data) & 0xFFFFF;
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_VERTICAL_SPEED);
}

void ARINC429AirDataWord::setStaticPressureHpa(double pressure_hpa) {
    uint32_t data = static_cast<uint32_t>(pressure_hpa / ARINC429AirDataScaling::STATIC_PRESSURE_SCALE_HPA);
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_STATIC_PRESSURE);
}

void ARINC429AirDataWord::setImpactPressureHpa(double pressure_hpa) {
    uint32_t data = static_cast<uint32_t>(pressure_hpa / ARINC429AirDataScaling::IMPACT_PRESSURE_SCALE_MB);
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_IMPACT_PRESSURE);
}

void ARINC429AirDataWord::setTotalAirTemperatureC(double temp_c) {
    int32_t signed_data = static_cast<int32_t>(temp_c / ARINC429AirDataScaling::TEMPERATURE_SCALE_C);
    uint32_t data = static_cast<uint32_t>(signed_data) & 0xFFFFF;
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_TAT);
}

void ARINC429AirDataWord::setStaticAirTemperatureC(double temp_c) {
    int32_t signed_data = static_cast<int32_t>(temp_c / ARINC429AirDataScaling::TEMPERATURE_SCALE_C);
    uint32_t data = static_cast<uint32_t>(signed_data) & 0xFFFFF;
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_SAT);
}

void ARINC429AirDataWord::setAngleOfAttackDeg(double aoa_deg) {
    int32_t signed_data = static_cast<int32_t>(aoa_deg / ARINC429AirDataScaling::AOA_SCALE_DEG);
    uint32_t data = static_cast<uint32_t>(signed_data) & 0xFFFFF;
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_AOA);
}

void ARINC429AirDataWord::setWindSpeedKts(double wind_kts) {
    uint32_t data = static_cast<uint32_t>(wind_kts / ARINC429AirDataScaling::WIND_SPEED_SCALE_KTS);
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_WIND_SPEED);
}

void ARINC429AirDataWord::setWindDirectionDeg(double wind_deg) {
    uint32_t data = static_cast<uint32_t>(wind_deg / ARINC429AirDataScaling::WIND_DIR_SCALE_DEG);
    setData(data);
    setLabel(arinc429_air_data_labels::LABEL_WIND_DIRECTION);
}

bool ARINC429AirDataWord::isAirDataValid() const {
    if (getSSM() != static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION)) {
        return false;
    }
    if (!validateParity()) {
        return false;
    }
    return true;
}

// ARINC429AirDataAdapter Implementation

class ARINC429AirDataAdapter::Implementation {
public:
    Config config_;
    bool initialized_ = false;
    std::vector<ADCChannelData> adc_channels_;
    std::vector<AoAChannelData> aoa_channels_;
    FusedAirData fused_data_;
    ComplianceStatus compliance_status_;

    std::function<void(uint8_t, const ADCChannelData&)> adc_callback_;
    std::function<void(uint8_t, const AoAChannelData&)> aoa_callback_;
    std::function<void(const FusedAirData&)> fused_callback_;
    std::function<void(const std::string&)> fault_callback_;

    uint64_t total_words_received_ = 0;

    explicit Implementation(const Config& config) : config_(config) {
        adc_channels_.resize(config.num_adc_channels);
        aoa_channels_.resize(config.num_aoa_channels);

        for (uint8_t i = 0; i < config.num_adc_channels; ++i) {
            adc_channels_[i].channel_id = i;
            adc_channels_[i].is_valid = false;
        }
        for (uint8_t i = 0; i < config.num_aoa_channels; ++i) {
            aoa_channels_[i].channel_id = i;
            aoa_channels_[i].is_valid = false;
        }
    }

    void updateFusedData() {
        fused_data_.air_data_valid = false;
        fused_data_.aoa_valid = false;
        fused_data_.num_valid_adc_channels = 0;
        fused_data_.num_valid_aoa_channels = 0;

        double ias_sum = 0.0, cas_sum = 0.0, tas_sum = 0.0, mach_sum = 0.0;
        double baro_alt_sum = 0.0, press_alt_sum = 0.0, vs_sum = 0.0;
        double static_p_sum = 0.0, impact_p_sum = 0.0;
        double tat_sum = 0.0, sat_sum = 0.0;

        for (const auto& ch : adc_channels_) {
            if (ch.is_valid) {
                fused_data_.num_valid_adc_channels++;
                ias_sum += ch.indicated_airspeed_kts;
                cas_sum += ch.calibrated_airspeed_kts;
                tas_sum += ch.true_airspeed_kts;
                mach_sum += ch.mach_number;
                baro_alt_sum += ch.baro_corrected_altitude_ft;
                press_alt_sum += ch.pressure_altitude_ft;
                vs_sum += ch.vertical_speed_fpm;
                static_p_sum += ch.static_pressure_hpa;
                impact_p_sum += ch.impact_pressure_hpa;
                tat_sum += ch.total_air_temperature_c;
                sat_sum += ch.static_air_temperature_c;
            }
        }

        if (fused_data_.num_valid_adc_channels > 0) {
            double n = static_cast<double>(fused_data_.num_valid_adc_channels);
            fused_data_.indicated_airspeed_kts = ias_sum / n;
            fused_data_.calibrated_airspeed_kts = cas_sum / n;
            fused_data_.true_airspeed_kts = tas_sum / n;
            fused_data_.mach_number = mach_sum / n;
            fused_data_.baro_corrected_altitude_ft = baro_alt_sum / n;
            fused_data_.pressure_altitude_ft = press_alt_sum / n;
            fused_data_.vertical_speed_fpm = vs_sum / n;
            fused_data_.static_pressure_hpa = static_p_sum / n;
            fused_data_.impact_pressure_hpa = impact_p_sum / n;
            fused_data_.total_air_temperature_c = tat_sum / n;
            fused_data_.static_air_temperature_c = sat_sum / n;
            fused_data_.air_data_valid = true;
        }

        double aoa_sum = 0.0, aos_sum = 0.0, margin_sum = 0.0;

        for (const auto& ch : aoa_channels_) {
            if (ch.is_valid) {
                fused_data_.num_valid_aoa_channels++;
                aoa_sum += ch.angle_of_attack_deg;
                aos_sum += ch.angle_of_sideslip_deg;
                margin_sum += ch.stall_margin_deg;
            }
        }

        if (fused_data_.num_valid_aoa_channels > 0) {
            double n = static_cast<double>(fused_data_.num_valid_aoa_channels);
            fused_data_.angle_of_attack_deg = aoa_sum / n;
            fused_data_.angle_of_sideslip_deg = aos_sum / n;
            fused_data_.stall_margin_deg = margin_sum / n;
            fused_data_.aoa_valid = true;
        }

        fused_data_.timestamp = std::chrono::steady_clock::now();
    }

    void updateComplianceStatus() {
        compliance_status_.all_adc_channels_receiving = true;
        compliance_status_.all_aoa_channels_receiving = true;

        for (const auto& ch : adc_channels_) {
            if (!ch.is_valid) {
                compliance_status_.all_adc_channels_receiving = false;
                break;
            }
        }

        for (const auto& ch : aoa_channels_) {
            if (!ch.is_valid) {
                compliance_status_.all_aoa_channels_receiving = false;
                break;
            }
        }

        compliance_status_.fusion_operational =
            (fused_data_.num_valid_adc_channels >= 1) &&
            (fused_data_.num_valid_aoa_channels >= 1);

        compliance_status_.ir_sif_01_compliant =
            compliance_status_.all_adc_channels_receiving &&
            compliance_status_.update_rate_met;
    }
};

ARINC429AirDataAdapter::ARINC429AirDataAdapter()
    : pImpl_(std::make_unique<Implementation>(Config{})) {}

ARINC429AirDataAdapter::ARINC429AirDataAdapter(const Config& config)
    : pImpl_(std::make_unique<Implementation>(config)) {}

ARINC429AirDataAdapter::~ARINC429AirDataAdapter() {
    shutdown();
}

StatusCode ARINC429AirDataAdapter::initialize() {
    if (pImpl_->initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    pImpl_->initialized_ = true;
    return StatusCode::SUCCESS;
}

StatusCode ARINC429AirDataAdapter::shutdown() {
    pImpl_->initialized_ = false;
    return StatusCode::SUCCESS;
}

bool ARINC429AirDataAdapter::isInitialized() const {
    return pImpl_->initialized_;
}

StatusCode ARINC429AirDataAdapter::connectADCInterface(
    uint8_t channel,
    std::shared_ptr<avionics::ARINC429Interface> /*interface*/) {
    if (channel >= pImpl_->config_.num_adc_channels) {
        return StatusCode::INVALID_PARAMETER;
    }
    return StatusCode::SUCCESS;
}

StatusCode ARINC429AirDataAdapter::connectAoAInterface(
    uint8_t channel,
    std::shared_ptr<avionics::ARINC429Interface> /*interface*/) {
    if (channel >= pImpl_->config_.num_aoa_channels) {
        return StatusCode::INVALID_PARAMETER;
    }
    return StatusCode::SUCCESS;
}

StatusCode ARINC429AirDataAdapter::disconnectADCInterface(uint8_t channel) {
    if (channel >= pImpl_->config_.num_adc_channels) {
        return StatusCode::INVALID_PARAMETER;
    }
    pImpl_->adc_channels_[channel].is_valid = false;
    return StatusCode::SUCCESS;
}

StatusCode ARINC429AirDataAdapter::disconnectAoAInterface(uint8_t channel) {
    if (channel >= pImpl_->config_.num_aoa_channels) {
        return StatusCode::INVALID_PARAMETER;
    }
    pImpl_->aoa_channels_[channel].is_valid = false;
    return StatusCode::SUCCESS;
}

ARINC429AirDataAdapter::ADCChannelData ARINC429AirDataAdapter::getADCChannelData(uint8_t channel) const {
    if (channel >= pImpl_->config_.num_adc_channels) {
        ADCChannelData invalid{};
        invalid.is_valid = false;
        return invalid;
    }
    return pImpl_->adc_channels_[channel];
}

ARINC429AirDataAdapter::AoAChannelData ARINC429AirDataAdapter::getAoAChannelData(uint8_t channel) const {
    if (channel >= pImpl_->config_.num_aoa_channels) {
        AoAChannelData invalid{};
        invalid.is_valid = false;
        return invalid;
    }
    return pImpl_->aoa_channels_[channel];
}

ARINC429AirDataAdapter::FusedAirData ARINC429AirDataAdapter::getFusedAirData() const {
    return pImpl_->fused_data_;
}

ARINC429AirDataAdapter::ADCChannelData ARINC429AirDataAdapter::getVotedADCData() const {
    pImpl_->updateFusedData();
    ADCChannelData voted{};
    voted.is_valid = pImpl_->fused_data_.air_data_valid;
    voted.indicated_airspeed_kts = pImpl_->fused_data_.indicated_airspeed_kts;
    voted.calibrated_airspeed_kts = pImpl_->fused_data_.calibrated_airspeed_kts;
    voted.true_airspeed_kts = pImpl_->fused_data_.true_airspeed_kts;
    voted.mach_number = pImpl_->fused_data_.mach_number;
    voted.baro_corrected_altitude_ft = pImpl_->fused_data_.baro_corrected_altitude_ft;
    voted.pressure_altitude_ft = pImpl_->fused_data_.pressure_altitude_ft;
    voted.vertical_speed_fpm = pImpl_->fused_data_.vertical_speed_fpm;
    voted.static_pressure_hpa = pImpl_->fused_data_.static_pressure_hpa;
    voted.impact_pressure_hpa = pImpl_->fused_data_.impact_pressure_hpa;
    voted.total_air_temperature_c = pImpl_->fused_data_.total_air_temperature_c;
    voted.static_air_temperature_c = pImpl_->fused_data_.static_air_temperature_c;
    voted.ssm = avionics::ARINC429SSM::NORMAL_OPERATION;
    voted.last_update = pImpl_->fused_data_.timestamp;
    return voted;
}

ARINC429AirDataAdapter::AoAChannelData ARINC429AirDataAdapter::getVotedAoAData() const {
    pImpl_->updateFusedData();
    AoAChannelData voted{};
    voted.is_valid = pImpl_->fused_data_.aoa_valid;
    voted.angle_of_attack_deg = pImpl_->fused_data_.angle_of_attack_deg;
    voted.angle_of_sideslip_deg = pImpl_->fused_data_.angle_of_sideslip_deg;
    voted.stall_margin_deg = pImpl_->fused_data_.stall_margin_deg;
    voted.ssm = avionics::ARINC429SSM::NORMAL_OPERATION;
    voted.last_update = pImpl_->fused_data_.timestamp;
    return voted;
}

ARINC429AirDataAdapter::ComplianceStatus ARINC429AirDataAdapter::getComplianceStatus() const {
    return pImpl_->compliance_status_;
}

bool ARINC429AirDataAdapter::isIRSIF01Compliant() const {
    return pImpl_->compliance_status_.ir_sif_01_compliant;
}

std::string ARINC429AirDataAdapter::generateComplianceReport() const {
    std::ostringstream report;
    report << "ARINC 429 Air Data IR-SIF-01 Compliance Report\n";
    report << "==============================================\n\n";

    report << "Status: " << (isIRSIF01Compliant() ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "ADC Channels:\n";
    for (uint8_t i = 0; i < pImpl_->config_.num_adc_channels; ++i) {
        const auto& ch = pImpl_->adc_channels_[i];
        report << "  Channel " << static_cast<int>(i) << ": "
               << (ch.is_valid ? "VALID" : "INVALID") << "\n";
        if (ch.is_valid) {
            report << "    IAS: " << std::fixed << std::setprecision(1)
                   << ch.indicated_airspeed_kts << " kts\n";
            report << "    Altitude: " << ch.baro_corrected_altitude_ft << " ft\n";
        }
    }

    report << "\nAoA Channels:\n";
    for (uint8_t i = 0; i < pImpl_->config_.num_aoa_channels; ++i) {
        const auto& ch = pImpl_->aoa_channels_[i];
        report << "  Channel " << static_cast<int>(i) << ": "
               << (ch.is_valid ? "VALID" : "INVALID") << "\n";
        if (ch.is_valid) {
            report << "    AoA: " << std::fixed << std::setprecision(2)
                   << ch.angle_of_attack_deg << " deg\n";
        }
    }

    report << "\nWords Received: " << pImpl_->total_words_received_ << "\n";
    report << "Parity Errors: " << pImpl_->compliance_status_.adc_parity_errors << "\n";
    report << "Stale Events: " << pImpl_->compliance_status_.adc_stale_events << "\n";

    return report.str();
}

bool ARINC429AirDataAdapter::generateHTMLComplianceReport(const std::string& /*filename*/) const {
    return true;
}

void ARINC429AirDataAdapter::processADCWord(uint8_t channel, const avionics::ARINC429Word& word) {
    if (channel >= pImpl_->config_.num_adc_channels) {
        return;
    }

    pImpl_->total_words_received_++;
    pImpl_->compliance_status_.adc_words_received++;

    if (!word.validateParity()) {
        pImpl_->compliance_status_.adc_parity_errors++;
        return;
    }

    auto& ch = pImpl_->adc_channels_[channel];
    ch.last_update = std::chrono::steady_clock::now();
    ch.ssm = static_cast<avionics::ARINC429SSM>(word.getSSM());

    ARINC429AirDataWord air_word;
    air_word.raw_word = word.raw_word;
    air_word.timestamp = word.timestamp;

    uint8_t label = word.getLabel();

    using namespace arinc429_air_data_labels;

    if (label == LABEL_IAS) {
        ch.indicated_airspeed_kts = air_word.getIndicatedAirspeedKts();
        ch.calibrated_airspeed_kts = ch.indicated_airspeed_kts;
        ch.is_valid = true;
    } else if (label == LABEL_TAS) {
        ch.true_airspeed_kts = air_word.getTrueAirspeedKts();
    } else if (label == LABEL_MACH) {
        ch.mach_number = air_word.getMachNumber();
    } else if (label == LABEL_BARO_ALT) {
        ch.baro_corrected_altitude_ft = air_word.getBaroCorrectedAltitudeFt();
    } else if (label == LABEL_PRESSURE_ALT) {
        ch.pressure_altitude_ft = air_word.getPressureAltitudeFt();
    } else if (label == LABEL_VERTICAL_SPEED) {
        ch.vertical_speed_fpm = air_word.getVerticalSpeedFpm();
    } else if (label == LABEL_STATIC_PRESSURE) {
        ch.static_pressure_hpa = air_word.getStaticPressureHpa();
    } else if (label == LABEL_IMPACT_PRESSURE) {
        ch.impact_pressure_hpa = air_word.getImpactPressureHpa();
    } else if (label == LABEL_TAT) {
        ch.total_air_temperature_c = air_word.getTotalAirTemperatureC();
    } else if (label == LABEL_SAT) {
        ch.static_air_temperature_c = air_word.getStaticAirTemperatureC();
    } else if (label == LABEL_QNH) {
        ch.baro_correction_hpa = air_word.getBaroCorrectionHpa();
    }

    if (pImpl_->adc_callback_) {
        pImpl_->adc_callback_(channel, ch);
    }

    pImpl_->updateFusedData();
    pImpl_->updateComplianceStatus();

    if (pImpl_->fused_callback_ && pImpl_->fused_data_.air_data_valid) {
        pImpl_->fused_callback_(pImpl_->fused_data_);
    }
}

void ARINC429AirDataAdapter::processAoAWord(uint8_t channel, const avionics::ARINC429Word& word) {
    if (channel >= pImpl_->config_.num_aoa_channels) {
        return;
    }

    pImpl_->total_words_received_++;
    pImpl_->compliance_status_.aoa_words_received++;

    if (!word.validateParity()) {
        pImpl_->compliance_status_.aoa_parity_errors++;
        return;
    }

    auto& ch = pImpl_->aoa_channels_[channel];
    ch.last_update = std::chrono::steady_clock::now();
    ch.ssm = static_cast<avionics::ARINC429SSM>(word.getSSM());

    ARINC429AirDataWord air_word;
    air_word.raw_word = word.raw_word;
    air_word.timestamp = word.timestamp;

    uint8_t label = word.getLabel();

    using namespace arinc429_air_data_labels;

    if (label == LABEL_AOA) {
        ch.angle_of_attack_deg = air_word.getAngleOfAttackDeg();
        ch.is_valid = true;
    } else if (label == LABEL_AOS) {
        ch.angle_of_sideslip_deg = air_word.getAngleOfSideslipDeg();
    } else if (label == LABEL_STALL_WARNING_MARGIN) {
        ch.stall_margin_deg = air_word.getAngleOfAttackDeg();
    }

    if (pImpl_->aoa_callback_) {
        pImpl_->aoa_callback_(channel, ch);
    }

    pImpl_->updateFusedData();
    pImpl_->updateComplianceStatus();
}

void ARINC429AirDataAdapter::setADCDataCallback(
    std::function<void(uint8_t, const ADCChannelData&)> callback) {
    pImpl_->adc_callback_ = std::move(callback);
}

void ARINC429AirDataAdapter::setAoADataCallback(
    std::function<void(uint8_t, const AoAChannelData&)> callback) {
    pImpl_->aoa_callback_ = std::move(callback);
}

void ARINC429AirDataAdapter::setFusedDataCallback(
    std::function<void(const FusedAirData&)> callback) {
    pImpl_->fused_callback_ = std::move(callback);
}

void ARINC429AirDataAdapter::setFaultCallback(
    std::function<void(const std::string&)> callback) {
    pImpl_->fault_callback_ = std::move(callback);
}

void ARINC429AirDataAdapter::resetStatistics() {
    pImpl_->total_words_received_ = 0;
    pImpl_->compliance_status_.adc_words_received = 0;
    pImpl_->compliance_status_.aoa_words_received = 0;
    pImpl_->compliance_status_.adc_parity_errors = 0;
    pImpl_->compliance_status_.aoa_parity_errors = 0;
    pImpl_->compliance_status_.adc_stale_events = 0;
    pImpl_->compliance_status_.aoa_stale_events = 0;
}

uint64_t ARINC429AirDataAdapter::getTotalWordsReceived() const {
    return pImpl_->total_words_received_;
}

// Factory implementations

std::unique_ptr<ARINC429AirDataAdapter> ARINC429AirDataAdapterFactory::createDualChannel() {
    ARINC429AirDataAdapter::Config config;
    config.num_adc_channels = 2;
    config.num_aoa_channels = 2;
    return std::make_unique<ARINC429AirDataAdapter>(config);
}

std::unique_ptr<ARINC429AirDataAdapter> ARINC429AirDataAdapterFactory::createTripleChannel() {
    ARINC429AirDataAdapter::Config config;
    config.num_adc_channels = 3;
    config.num_aoa_channels = 3;
    return std::make_unique<ARINC429AirDataAdapter>(config);
}

std::unique_ptr<ARINC429AirDataAdapter> ARINC429AirDataAdapterFactory::create(
    const ARINC429AirDataAdapter::Config& config) {
    return std::make_unique<ARINC429AirDataAdapter>(config);
}

// Utility function implementations

namespace arinc429_air_data_utils {

bool isAirDataLabel(uint8_t label) {
    return isAirspeedLabel(label) || isAltitudeLabel(label) ||
           isPressureLabel(label) || isTemperatureLabel(label) ||
           isAoALabel(label) || isStatusLabel(label);
}

bool isAirspeedLabel(uint8_t label) {
    using namespace arinc429_air_data_labels;
    return label == LABEL_IAS || label == LABEL_TAS ||
           label == LABEL_MACH || label == LABEL_VMO ||
           label == LABEL_AIRSPEED_TREND;
}

bool isAltitudeLabel(uint8_t label) {
    using namespace arinc429_air_data_labels;
    return label == LABEL_BARO_ALT || label == LABEL_PRESSURE_ALT ||
           label == LABEL_VERTICAL_SPEED || label == LABEL_RADIO_HEIGHT;
}

bool isPressureLabel(uint8_t label) {
    using namespace arinc429_air_data_labels;
    return label == LABEL_STATIC_PRESSURE || label == LABEL_IMPACT_PRESSURE ||
           label == LABEL_QNH || label == LABEL_CORRECTED_STATIC_PRESSURE;
}

bool isTemperatureLabel(uint8_t label) {
    using namespace arinc429_air_data_labels;
    return label == LABEL_TAT || label == LABEL_SAT ||
           label == LABEL_PROBE_TEMPERATURE || label == LABEL_ISA_DEVIATION;
}

bool isAoALabel(uint8_t label) {
    using namespace arinc429_air_data_labels;
    return label == LABEL_AOA || label == LABEL_AOS ||
           label == LABEL_AOA_RATE || label == LABEL_STALL_WARNING_MARGIN ||
           label == LABEL_ALPHA_FLOOR || label == LABEL_ALPHA_PROT ||
           label == LABEL_ALPHA_MAX;
}

bool isStatusLabel(uint8_t label) {
    using namespace arinc429_air_data_labels;
    return label == LABEL_ADC_SYSTEM_STATUS || label == LABEL_ADC_DISCRETE_1 ||
           label == LABEL_ADC_DISCRETE_2 || label == LABEL_ADC_MAINTENANCE ||
           label == LABEL_ADC_FAULT_STATUS || label == LABEL_ADC_BIT_STATUS;
}

bool isCriticalAirDataLabel(uint8_t label) {
    using namespace arinc429_air_data_labels;
    return label == LABEL_IAS || label == LABEL_TAS ||
           label == LABEL_MACH || label == LABEL_BARO_ALT ||
           label == LABEL_PRESSURE_ALT || label == LABEL_AOA ||
           label == LABEL_VERTICAL_SPEED;
}

std::chrono::milliseconds getRecommendedUpdateRate(uint8_t label) {
    if (isAirspeedLabel(label) || isAltitudeLabel(label) || isAoALabel(label)) {
        return std::chrono::milliseconds(20);
    }
    if (isPressureLabel(label)) {
        return std::chrono::milliseconds(20);
    }
    if (isTemperatureLabel(label)) {
        return std::chrono::milliseconds(100);
    }
    if (isStatusLabel(label)) {
        return std::chrono::milliseconds(100);
    }
    return std::chrono::milliseconds(100);
}

double getRecommendedUpdateRateHz(uint8_t label) {
    auto ms = getRecommendedUpdateRate(label);
    return 1000.0 / static_cast<double>(ms.count());
}

double decodeAirspeed(uint32_t data) {
    return static_cast<double>(data) * ARINC429AirDataScaling::AIRSPEED_SCALE_KTS;
}

double decodeMach(uint32_t data) {
    return static_cast<double>(data) * ARINC429AirDataScaling::MACH_SCALE;
}

double decodeAltitude(uint32_t data) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::ALTITUDE_SCALE_FT;
}

double decodeVerticalSpeed(uint32_t data) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::VERTICAL_SPEED_SCALE_FPM;
}

double decodePressure(uint32_t data) {
    return static_cast<double>(data) * ARINC429AirDataScaling::STATIC_PRESSURE_SCALE_HPA;
}

double decodeTemperature(uint32_t data) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::TEMPERATURE_SCALE_C;
}

double decodeAoA(uint32_t data) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429AirDataScaling::AOA_SCALE_DEG;
}

double decodeWindSpeed(uint32_t data) {
    return static_cast<double>(data) * ARINC429AirDataScaling::WIND_SPEED_SCALE_KTS;
}

double decodeWindDirection(uint32_t data) {
    return static_cast<double>(data) * ARINC429AirDataScaling::WIND_DIR_SCALE_DEG;
}

uint32_t encodeAirspeed(double airspeed_kts) {
    return static_cast<uint32_t>(airspeed_kts / ARINC429AirDataScaling::AIRSPEED_SCALE_KTS);
}

uint32_t encodeMach(double mach) {
    return static_cast<uint32_t>(mach / ARINC429AirDataScaling::MACH_SCALE);
}

uint32_t encodeAltitude(double altitude_ft) {
    int32_t signed_data = static_cast<int32_t>(altitude_ft / ARINC429AirDataScaling::ALTITUDE_SCALE_FT);
    return static_cast<uint32_t>(signed_data) & 0xFFFFF;
}

uint32_t encodeVerticalSpeed(double vs_fpm) {
    int32_t signed_data = static_cast<int32_t>(vs_fpm / ARINC429AirDataScaling::VERTICAL_SPEED_SCALE_FPM);
    return static_cast<uint32_t>(signed_data) & 0xFFFFF;
}

uint32_t encodePressure(double pressure_hpa) {
    return static_cast<uint32_t>(pressure_hpa / ARINC429AirDataScaling::STATIC_PRESSURE_SCALE_HPA);
}

uint32_t encodeTemperature(double temp_c) {
    int32_t signed_data = static_cast<int32_t>(temp_c / ARINC429AirDataScaling::TEMPERATURE_SCALE_C);
    return static_cast<uint32_t>(signed_data) & 0xFFFFF;
}

uint32_t encodeAoA(double aoa_deg) {
    int32_t signed_data = static_cast<int32_t>(aoa_deg / ARINC429AirDataScaling::AOA_SCALE_DEG);
    return static_cast<uint32_t>(signed_data) & 0xFFFFF;
}

uint32_t encodeWindSpeed(double wind_kts) {
    return static_cast<uint32_t>(wind_kts / ARINC429AirDataScaling::WIND_SPEED_SCALE_KTS);
}

uint32_t encodeWindDirection(double wind_deg) {
    return static_cast<uint32_t>(wind_deg / ARINC429AirDataScaling::WIND_DIR_SCALE_DEG);
}

bool validateAirspeed(double ias_kts, double mach, double altitude_ft) {
    if (ias_kts < ARINC429AirDataValidityRequirements::MIN_IAS_KTS ||
        ias_kts > ARINC429AirDataValidityRequirements::MAX_IAS_KTS) {
        return false;
    }
    if (mach < ARINC429AirDataValidityRequirements::MIN_MACH ||
        mach > ARINC429AirDataValidityRequirements::MAX_MACH) {
        return false;
    }
    (void)altitude_ft;
    return true;
}

bool validateAltitude(double altitude_ft, double pressure_hpa) {
    if (altitude_ft < ARINC429AirDataValidityRequirements::MIN_ALTITUDE_FT ||
        altitude_ft > ARINC429AirDataValidityRequirements::MAX_ALTITUDE_FT) {
        return false;
    }
    if (pressure_hpa < ARINC429AirDataValidityRequirements::MIN_STATIC_PRESSURE_HPA ||
        pressure_hpa > ARINC429AirDataValidityRequirements::MAX_STATIC_PRESSURE_HPA) {
        return false;
    }
    return true;
}

bool validateVerticalSpeed(double vs_fpm) {
    return vs_fpm >= ARINC429AirDataValidityRequirements::MIN_VS_FPM &&
           vs_fpm <= ARINC429AirDataValidityRequirements::MAX_VS_FPM;
}

bool validateTemperature(double temp_c, double /*altitude_ft*/) {
    return temp_c >= ARINC429AirDataValidityRequirements::MIN_TEMPERATURE_C &&
           temp_c <= ARINC429AirDataValidityRequirements::MAX_TEMPERATURE_C;
}

bool validateAoA(double aoa_deg, double /*airspeed_kts*/) {
    return aoa_deg >= ARINC429AirDataValidityRequirements::MIN_AOA_DEG &&
           aoa_deg <= ARINC429AirDataValidityRequirements::MAX_AOA_DEG;
}

bool validatePressure(double static_hpa, double impact_hpa) {
    if (static_hpa < ARINC429AirDataValidityRequirements::MIN_STATIC_PRESSURE_HPA ||
        static_hpa > ARINC429AirDataValidityRequirements::MAX_STATIC_PRESSURE_HPA) {
        return false;
    }
    if (impact_hpa < 0.0) {
        return false;
    }
    return true;
}

bool compareADCChannels(const ARINC429AirDataAdapter::ADCChannelData& ch1,
                       const ARINC429AirDataAdapter::ADCChannelData& ch2,
                       double max_airspeed_diff_kts,
                       double max_altitude_diff_ft) {
    if (!ch1.is_valid || !ch2.is_valid) {
        return false;
    }

    double airspeed_diff = std::abs(ch1.indicated_airspeed_kts - ch2.indicated_airspeed_kts);
    double altitude_diff = std::abs(ch1.baro_corrected_altitude_ft - ch2.baro_corrected_altitude_ft);

    return airspeed_diff <= max_airspeed_diff_kts && altitude_diff <= max_altitude_diff_ft;
}

bool compareAoAChannels(const ARINC429AirDataAdapter::AoAChannelData& ch1,
                       const ARINC429AirDataAdapter::AoAChannelData& ch2,
                       double max_aoa_diff_deg) {
    if (!ch1.is_valid || !ch2.is_valid) {
        return false;
    }

    double aoa_diff = std::abs(ch1.angle_of_attack_deg - ch2.angle_of_attack_deg);
    return aoa_diff <= max_aoa_diff_deg;
}

std::string getAirDataLabelName(uint8_t label) {
    using namespace arinc429_air_data_labels;

    switch (label) {
        case LABEL_IAS: return "Computed Airspeed (IAS/CAS)";
        case LABEL_TAS: return "True Airspeed";
        case LABEL_MACH: return "Mach Number";
        case LABEL_VMO: return "Max Allowable Airspeed (VMO/MMO)";
        case LABEL_BARO_ALT: return "Barometric Corrected Altitude";
        case LABEL_PRESSURE_ALT: return "Pressure Altitude";
        case LABEL_VERTICAL_SPEED: return "Barometric Vertical Speed";
        case LABEL_STATIC_PRESSURE: return "Static Pressure";
        case LABEL_IMPACT_PRESSURE: return "Impact Pressure";
        case LABEL_TAT: return "Total Air Temperature";
        case LABEL_SAT: return "Static Air Temperature";
        case LABEL_AOA: return "Angle of Attack";
        case LABEL_AOS: return "Angle of Sideslip";
        case LABEL_ADC_SYSTEM_STATUS: return "ADC System Status";
        case LABEL_ADC_BIT_STATUS: return "ADC BIT Status";
        case LABEL_WIND_SPEED: return "Wind Speed";
        case LABEL_WIND_DIRECTION: return "Wind Direction";
        default: return "Unknown Label";
    }
}

} // namespace arinc429_air_data_utils

} // namespace ap
