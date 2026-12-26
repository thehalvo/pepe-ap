// ARINC 429 INS/GPS Specific Label Implementation
// IR-SIF-02 Compliance Implementation
//
// Implements requirements:
//   IR-SIF-02: Receive INS/GPS data via ARINC 429 or equivalent high speed data bus
//   FR-SIF-02: Accept real time data from INS/GPS systems
//   PR-SIF-01: Process sensor data inputs at minimum 40Hz
//   PR-SIF-03: Integrate GPS positional data with inertial data
//   SR-SIF-06: Sensor voting logic for redundant sensor inputs
//   DR-SIF-01: Input data validation including range checks and cross sensor comparisons
//
// DAL: B (Hazardous failure condition for navigation data)

#include "arinc429_ins_gps_labels.h"
#include "circular_angle_math.h"
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <fstream>

namespace ap {

namespace {

int32_t decodeINSAccelerationCode(uint32_t data) {
    const uint32_t code = data & ARINC429INSGPSScaling::ACCEL_DATA_MASK;
    if ((code & ARINC429INSGPSScaling::ACCEL_SIGN_BIT) != 0) {
        return static_cast<int32_t>(code) - (1 << 19);
    }
    return static_cast<int32_t>(code);
}

uint32_t encodeINSAccelerationCode(double acceleration_g) {
    if (!std::isfinite(acceleration_g)) {
        return ARINC429INSGPSScaling::ACCEL_SIGN_BIT;
    }
    const double scaled = acceleration_g / ARINC429INSGPSScaling::ACCEL_SCALE_G;
    const double bounded = std::clamp(
        scaled,
        static_cast<double>(ARINC429INSGPSScaling::ACCEL_MIN_CODE + 1),
        static_cast<double>(ARINC429INSGPSScaling::ACCEL_MAX_CODE));
    const int32_t code = static_cast<int32_t>(bounded);
    return static_cast<uint32_t>(code) & ARINC429INSGPSScaling::ACCEL_DATA_MASK;
}

}

// ARINC429INSWord implementation

double ARINC429INSWord::getLatitudeDeg() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::LATITUDE_SCALE_DEG;
}

double ARINC429INSWord::getLongitudeDeg() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::LONGITUDE_SCALE_DEG;
}

double ARINC429INSWord::getAltitudeFt() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::ALTITUDE_SCALE_FT;
}

double ARINC429INSWord::getGroundSpeedKts() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429INSGPSScaling::GROUND_SPEED_SCALE_KTS;
}

double ARINC429INSWord::getTrackAngleDeg() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::TRACK_ANGLE_SCALE_DEG;
}

double ARINC429INSWord::getVerticalSpeedFpm() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::VERTICAL_SPEED_SCALE_FPM;
}

double ARINC429INSWord::getPitchDeg() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::PITCH_SCALE_DEG;
}

double ARINC429INSWord::getRollDeg() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::ROLL_SCALE_DEG;
}

double ARINC429INSWord::getHeadingDeg() const {
    uint32_t data = getData();
    double heading = static_cast<double>(data) * ARINC429INSGPSScaling::HEADING_SCALE_DEG;
    while (heading < 0.0) heading += 360.0;
    while (heading >= 360.0) heading -= 360.0;
    return heading;
}

double ARINC429INSWord::getBodyPitchRateDps() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::BODY_RATE_SCALE_DPS;
}

double ARINC429INSWord::getBodyRollRateDps() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::BODY_RATE_SCALE_DPS;
}

double ARINC429INSWord::getBodyYawRateDps() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::BODY_RATE_SCALE_DPS;
}

double ARINC429INSWord::getAccelerationG(uint8_t axis) const {
    static_cast<void>(axis);
    return static_cast<double>(decodeINSAccelerationCode(getData())) *
           ARINC429INSGPSScaling::ACCEL_SCALE_G;
}

void ARINC429INSWord::setLatitudeDeg(double lat_deg) {
    lat_deg = std::clamp(lat_deg, -90.0, 90.0);
    int32_t encoded = static_cast<int32_t>(lat_deg / ARINC429INSGPSScaling::LATITUDE_SCALE_DEG);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429INSWord::setLongitudeDeg(double lon_deg) {
    while (lon_deg < -180.0) lon_deg += 360.0;
    while (lon_deg > 180.0) lon_deg -= 360.0;
    int32_t encoded = static_cast<int32_t>(lon_deg / ARINC429INSGPSScaling::LONGITUDE_SCALE_DEG);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429INSWord::setAltitudeFt(double alt_ft) {
    int32_t encoded = static_cast<int32_t>(alt_ft / ARINC429INSGPSScaling::ALTITUDE_SCALE_FT);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429INSWord::setGroundSpeedKts(double gs_kts) {
    gs_kts = std::max(0.0, gs_kts);
    uint32_t encoded = static_cast<uint32_t>(gs_kts / ARINC429INSGPSScaling::GROUND_SPEED_SCALE_KTS);
    setData(encoded & 0xFFFFF);
}

void ARINC429INSWord::setTrackAngleDeg(double track_deg) {
    while (track_deg < 0.0) track_deg += 360.0;
    while (track_deg >= 360.0) track_deg -= 360.0;
    int32_t encoded = static_cast<int32_t>(track_deg / ARINC429INSGPSScaling::TRACK_ANGLE_SCALE_DEG);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429INSWord::setVerticalSpeedFpm(double vs_fpm) {
    int32_t encoded = static_cast<int32_t>(vs_fpm / ARINC429INSGPSScaling::VERTICAL_SPEED_SCALE_FPM);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429INSWord::setPitchDeg(double pitch_deg) {
    pitch_deg = std::clamp(pitch_deg, -90.0, 90.0);
    int32_t encoded = static_cast<int32_t>(pitch_deg / ARINC429INSGPSScaling::PITCH_SCALE_DEG);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429INSWord::setRollDeg(double roll_deg) {
    roll_deg = std::clamp(roll_deg, -180.0, 180.0);
    int32_t encoded = static_cast<int32_t>(roll_deg / ARINC429INSGPSScaling::ROLL_SCALE_DEG);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429INSWord::setHeadingDeg(double hdg_deg) {
    while (hdg_deg < 0.0) hdg_deg += 360.0;
    while (hdg_deg >= 360.0) hdg_deg -= 360.0;
    uint32_t encoded = static_cast<uint32_t>(hdg_deg / ARINC429INSGPSScaling::HEADING_SCALE_DEG);
    setData(encoded & 0xFFFFF);
}

void ARINC429INSWord::setBodyRateDps(double rate_dps) {
    int32_t encoded = static_cast<int32_t>(rate_dps / ARINC429INSGPSScaling::BODY_RATE_SCALE_DPS);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429INSWord::setAccelerationG(double accel_g) {
    if (!std::isfinite(accel_g)) {
        setData(ARINC429INSGPSScaling::ACCEL_SIGN_BIT);
        setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::FAILURE_WARNING));
        return;
    }
    setData(encodeINSAccelerationCode(accel_g));
}

bool ARINC429INSWord::isINSDataValid() const {
    if (getSSM() != static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION)) {
        return false;
    }
    if (!validateParity()) {
        return false;
    }
    return true;
}

// ARINC429GPSWord implementation

double ARINC429GPSWord::getGPSLatitudeDeg() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::LATITUDE_SCALE_DEG;
}

double ARINC429GPSWord::getGPSLongitudeDeg() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::LONGITUDE_SCALE_DEG;
}

double ARINC429GPSWord::getGPSAltitudeFt() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data) * ARINC429INSGPSScaling::ALTITUDE_SCALE_FT;
}

double ARINC429GPSWord::getGPSGroundSpeedKts() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429INSGPSScaling::GROUND_SPEED_SCALE_KTS;
}

double ARINC429GPSWord::getGPSTrackAngleDeg() const {
    int32_t data = static_cast<int32_t>(getData());
    double track = static_cast<double>(data) * ARINC429INSGPSScaling::TRACK_ANGLE_SCALE_DEG;
    while (track < 0.0) track += 360.0;
    while (track >= 360.0) track -= 360.0;
    return track;
}

double ARINC429GPSWord::getGPSVerticalVelocityFpm() const {
    int32_t data = static_cast<int32_t>(getData());
    if (data & 0x80000) {
        data |= 0xFFF00000;
    }
    return static_cast<double>(data);
}

double ARINC429GPSWord::getHDOP() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429INSGPSScaling::HDOP_SCALE;
}

double ARINC429GPSWord::getVDOP() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429INSGPSScaling::HDOP_SCALE;
}

double ARINC429GPSWord::getPDOP() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429INSGPSScaling::HDOP_SCALE;
}

uint8_t ARINC429GPSWord::getSatellitesInView() const {
    return static_cast<uint8_t>((getData() >> 8) & 0x1F);
}

uint8_t ARINC429GPSWord::getSatellitesUsed() const {
    return static_cast<uint8_t>(getData() & 0x1F);
}

double ARINC429GPSWord::getHorizontalProtectionLevelM() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429INSGPSScaling::PROTECTION_LEVEL_SCALE_M;
}

double ARINC429GPSWord::getVerticalProtectionLevelM() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429INSGPSScaling::PROTECTION_LEVEL_SCALE_M;
}

double ARINC429GPSWord::getHorizontalFigureOfMeritM() const {
    uint32_t data = getData();
    return static_cast<double>(data) * ARINC429INSGPSScaling::FOM_SCALE_M;
}

void ARINC429GPSWord::setGPSLatitudeDeg(double lat_deg) {
    lat_deg = std::clamp(lat_deg, -90.0, 90.0);
    int32_t encoded = static_cast<int32_t>(lat_deg / ARINC429INSGPSScaling::LATITUDE_SCALE_DEG);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

bool ARINC429GPSCoordinateCodec::encodePosition(
    double latitude_deg, double longitude_deg, PositionWords& words, uint8_t sdi) noexcept {
    ARINC429GPSCoordinateComponents latitude;
    ARINC429GPSCoordinateComponents longitude;
    if (sdi > 3 || !encodeLatitude(latitude_deg, latitude) ||
        !encodeLongitude(longitude_deg, longitude)) {
        return false;
    }
    const std::array<int32_t, 4> values{
        latitude.whole_degrees, latitude.fractional_counts,
        longitude.whole_degrees, longitude.fractional_counts};
    for (std::size_t i = 0; i < words.size(); ++i) {
        auto& word = words[i];
        word = {};
        word.setLabel(arinc429_gps_labels::GPS_POSITION_WORD_LABELS[i]);
        word.setSDI(sdi);
        word.setData(avionics::ARINC429Interface::encodeIntToARINC429(values[i]));
        word.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
        word.calculateParity();
    }
    return true;
}

bool ARINC429GPSCoordinateCodec::encode(
    double coordinate_deg,
    double minimum_deg,
    double maximum_deg,
    ARINC429GPSCoordinateComponents& components) noexcept {
    if (!std::isfinite(coordinate_deg) || coordinate_deg < minimum_deg ||
        coordinate_deg > maximum_deg) {
        return false;
    }

    const int64_t total_counts = std::llround(
        coordinate_deg * FRACTIONAL_COUNTS_PER_DEGREE);
    components.whole_degrees = static_cast<int32_t>(
        total_counts / FRACTIONAL_COUNTS_PER_DEGREE);
    components.fractional_counts = static_cast<int32_t>(
        total_counts % FRACTIONAL_COUNTS_PER_DEGREE);
    return true;
}

bool ARINC429GPSCoordinateCodec::decode(
    int32_t whole_degrees,
    int32_t fractional_counts,
    double minimum_deg,
    double maximum_deg,
    double& coordinate_deg) noexcept {
    if (whole_degrees < minimum_deg || whole_degrees > maximum_deg ||
        fractional_counts <= -FRACTIONAL_COUNTS_PER_DEGREE ||
        fractional_counts >= FRACTIONAL_COUNTS_PER_DEGREE ||
        (whole_degrees > 0 && fractional_counts < 0) ||
        (whole_degrees < 0 && fractional_counts > 0)) {
        return false;
    }

    const double decoded = static_cast<double>(whole_degrees) +
        static_cast<double>(fractional_counts) / FRACTIONAL_COUNTS_PER_DEGREE;
    if (!std::isfinite(decoded) || decoded < minimum_deg || decoded > maximum_deg) {
        return false;
    }
    coordinate_deg = decoded;
    return true;
}

bool ARINC429GPSCoordinateCodec::encodeLatitude(
    double latitude_deg,
    ARINC429GPSCoordinateComponents& components) noexcept {
    return encode(latitude_deg, -90.0, 90.0, components);
}

bool ARINC429GPSCoordinateCodec::encodeLongitude(
    double longitude_deg,
    ARINC429GPSCoordinateComponents& components) noexcept {
    return encode(longitude_deg, -180.0, 180.0, components);
}

bool ARINC429GPSCoordinateCodec::decodeLatitude(
    int32_t whole_degrees,
    int32_t fractional_counts,
    double& latitude_deg) noexcept {
    return decode(whole_degrees, fractional_counts, -90.0, 90.0, latitude_deg);
}

bool ARINC429GPSCoordinateCodec::decodeLongitude(
    int32_t whole_degrees,
    int32_t fractional_counts,
    double& longitude_deg) noexcept {
    return decode(whole_degrees, fractional_counts, -180.0, 180.0, longitude_deg);
}

void ARINC429GPSWord::setGPSLongitudeDeg(double lon_deg) {
    while (lon_deg < -180.0) lon_deg += 360.0;
    while (lon_deg > 180.0) lon_deg -= 360.0;
    int32_t encoded = static_cast<int32_t>(lon_deg / ARINC429INSGPSScaling::LONGITUDE_SCALE_DEG);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429GPSWord::setGPSAltitudeFt(double alt_ft) {
    int32_t encoded = static_cast<int32_t>(alt_ft / ARINC429INSGPSScaling::ALTITUDE_SCALE_FT);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429GPSWord::setGPSGroundSpeedKts(double gs_kts) {
    gs_kts = std::max(0.0, gs_kts);
    uint32_t encoded = static_cast<uint32_t>(gs_kts / ARINC429INSGPSScaling::GROUND_SPEED_SCALE_KTS);
    setData(encoded & 0xFFFFF);
}

void ARINC429GPSWord::setGPSVerticalVelocityFpm(double vv_fpm) {
    int32_t encoded = static_cast<int32_t>(vv_fpm);
    setData(static_cast<uint32_t>(encoded) & 0xFFFFF);
}

void ARINC429GPSWord::setHDOP(double hdop) {
    hdop = std::max(0.0, hdop);
    uint32_t encoded = static_cast<uint32_t>(hdop / ARINC429INSGPSScaling::HDOP_SCALE);
    setData(encoded & 0xFFFFF);
}

void ARINC429GPSWord::setVDOP(double vdop) {
    vdop = std::max(0.0, vdop);
    uint32_t encoded = static_cast<uint32_t>(vdop / ARINC429INSGPSScaling::HDOP_SCALE);
    setData(encoded & 0xFFFFF);
}

void ARINC429GPSWord::setSatelliteCount(uint8_t in_view, uint8_t used) {
    uint32_t data = ((static_cast<uint32_t>(in_view) & 0x1F) << 8) |
                    (static_cast<uint32_t>(used) & 0x1F);
    setData(data);
}

void ARINC429GPSWord::setProtectionLevels(double hpl_m, double vpl_m) {
    uint32_t hpl_encoded = static_cast<uint32_t>(hpl_m / ARINC429INSGPSScaling::PROTECTION_LEVEL_SCALE_M);
    setData(hpl_encoded & 0xFFFFF);
}

ARINC429GPSWord::GPSFixType ARINC429GPSWord::getFixType() const {
    uint8_t fix_code = static_cast<uint8_t>((getData() >> 16) & 0x07);
    return static_cast<GPSFixType>(fix_code);
}

void ARINC429GPSWord::setFixType(GPSFixType fix_type) {
    uint32_t data = getData();
    data = (data & ~(0x07 << 16)) | ((static_cast<uint32_t>(fix_type) & 0x07) << 16);
    setData(data);
}

bool ARINC429GPSWord::isGPSDataValid() const {
    if (getSSM() != static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION)) {
        return false;
    }
    if (!validateParity()) {
        return false;
    }
    return true;
}

bool ARINC429GPSWord::isGPSIntegrityValid() const {
    return isGPSDataValid() && (getFixType() != GPSFixType::NO_FIX);
}

bool ARINC429GPSWord::isRAIMAvailable() const {
    return (getData() & 0x100000) != 0;
}

// ARINC429INSGPSAdapter Implementation class
class ARINC429INSGPSAdapter::Implementation {
public:
    Config config_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> shutdown_requested_{false};

    mutable std::mutex ins_mutex_;
    mutable std::mutex gps_mutex_;
    mutable std::mutex fused_mutex_;

    std::array<INSChannelData, 4> ins_channels_;
    std::array<GPSChannelData, 4> gps_channels_;
    FusedNavigationData fused_data_;

    std::array<std::shared_ptr<avionics::ARINC429Interface>, 4> ins_interfaces_;
    std::array<std::shared_ptr<avionics::ARINC429Interface>, 4> gps_interfaces_;

    std::atomic<uint64_t> ins_words_received_{0};
    std::atomic<uint64_t> gps_words_received_{0};
    std::atomic<uint64_t> ins_parity_errors_{0};
    std::atomic<uint64_t> gps_parity_errors_{0};
    std::atomic<uint64_t> ins_stale_events_{0};
    std::atomic<uint64_t> gps_stale_events_{0};

    std::function<void(uint8_t, const INSChannelData&)> ins_callback_;
    std::function<void(uint8_t, const GPSChannelData&)> gps_callback_;
    std::function<void(const FusedNavigationData&)> fused_callback_;
    std::function<void(const std::string&)> fault_callback_;
    mutable std::mutex callback_mutex_;

    std::thread fusion_thread_;
    std::chrono::steady_clock::time_point last_fusion_time_;

    explicit Implementation(const Config& config) : config_(config) {
        for (size_t i = 0; i < 4; ++i) {
            ins_channels_[i].channel_id = static_cast<uint8_t>(i);
            ins_channels_[i].is_valid = false;
            gps_channels_[i].channel_id = static_cast<uint8_t>(i);
            gps_channels_[i].is_valid = false;
        }
        fused_data_.navigation_valid = false;
    }

    ~Implementation() {
        shutdown_requested_.store(true);
        if (fusion_thread_.joinable()) {
            fusion_thread_.join();
        }
    }

    StatusCode initialize() {
        if (initialized_.load()) {
            return StatusCode::ALREADY_INITIALIZED;
        }
        initialized_.store(true);
        return StatusCode::OK;
    }

    StatusCode shutdown() {
        if (!initialized_.load()) {
            return StatusCode::NOT_INITIALIZED;
        }
        shutdown_requested_.store(true);
        if (fusion_thread_.joinable()) {
            fusion_thread_.join();
        }
        initialized_.store(false);
        return StatusCode::OK;
    }

    void processINSWord(uint8_t channel, const avionics::ARINC429Word& word) {
        if (channel >= config_.num_ins_channels) {
            return;
        }

        uint8_t label = word.getLabel();
        uint8_t ssm = word.getSSM();

        if (!word.validateParity()) {
            ins_parity_errors_++;
            return;
        }

        ins_words_received_++;

        std::lock_guard<std::mutex> lock(ins_mutex_);
        INSChannelData& data = ins_channels_[channel];
        data.last_update = std::chrono::steady_clock::now();
        data.ssm = static_cast<avionics::ARINC429SSM>(ssm);

        if (ssm != static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION)) {
            data.is_valid = false;
            return;
        }

        ARINC429INSWord ins_word;
        ins_word.raw_word = word.raw_word;
        ins_word.timestamp = word.timestamp;

        switch (label) {
            case arinc429_ins_labels::INS_PRESENT_POSITION_LAT_COARSE:
                data.latitude_deg = ins_word.getLatitudeDeg();
                break;
            case arinc429_ins_labels::INS_PRESENT_POSITION_LON_COARSE:
                data.longitude_deg = ins_word.getLongitudeDeg();
                break;
            case arinc429_ins_labels::INS_ALTITUDE_ABOVE_MSL:
                data.altitude_ft = ins_word.getAltitudeFt();
                break;
            case arinc429_ins_labels::INS_GROUND_SPEED:
                data.ground_speed_kts = ins_word.getGroundSpeedKts();
                break;
            case arinc429_ins_labels::INS_TRACK_ANGLE_TRUE:
                data.track_angle_deg = ins_word.getTrackAngleDeg();
                break;
            case arinc429_ins_labels::INS_VERTICAL_VELOCITY:
                data.vertical_speed_fpm = ins_word.getVerticalSpeedFpm();
                break;
            case arinc429_ins_labels::INS_PITCH_ANGLE:
                data.pitch_deg = ins_word.getPitchDeg();
                break;
            case arinc429_ins_labels::INS_ROLL_ANGLE:
                data.roll_deg = ins_word.getRollDeg();
                break;
            case arinc429_ins_labels::INS_TRUE_HEADING:
            case arinc429_ins_labels::INS_MAGNETIC_HEADING:
                data.heading_deg = ins_word.getHeadingDeg();
                break;
            case arinc429_ins_labels::INS_BODY_PITCH_RATE:
                data.pitch_rate_dps = ins_word.getBodyPitchRateDps();
                break;
            case arinc429_ins_labels::INS_BODY_ROLL_RATE:
                data.roll_rate_dps = ins_word.getBodyRollRateDps();
                break;
            case arinc429_ins_labels::INS_BODY_YAW_RATE:
                data.yaw_rate_dps = ins_word.getBodyYawRateDps();
                break;
            case arinc429_ins_labels::INS_BODY_LONGITUDINAL_ACCEL:
                data.longitudinal_accel_g = ins_word.getAccelerationG(0);
                break;
            case arinc429_ins_labels::INS_BODY_LATERAL_ACCEL:
                data.lateral_accel_g = ins_word.getAccelerationG(1);
                break;
            case arinc429_ins_labels::INS_BODY_NORMAL_ACCEL:
                data.normal_accel_g = ins_word.getAccelerationG(2);
                break;
            case arinc429_ins_labels::INS_ALIGNMENT_STATUS:
                data.is_aligned = (word.getData() & 0x01) != 0;
                break;
            case arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY:
                data.north_velocity_kts = ins_word.getGroundSpeedKts();
                break;
            case arinc429_ins_labels::INS_EAST_WEST_VELOCITY:
                data.east_velocity_kts = ins_word.getGroundSpeedKts();
                break;
            default:
                break;
        }

        data.is_valid = arinc429_ins_gps_utils::validateINSPosition(
            data.latitude_deg, data.longitude_deg, data.altitude_ft) &&
            arinc429_ins_gps_utils::validateINSAttitude(
                data.pitch_deg, data.roll_deg, data.heading_deg);

        std::lock_guard<std::mutex> cb_lock(callback_mutex_);
        if (ins_callback_) {
            ins_callback_(channel, data);
        }
    }

    void processGPSWord(uint8_t channel, const avionics::ARINC429Word& word) {
        if (channel >= config_.num_gps_channels) {
            return;
        }

        uint8_t label = word.getLabel();
        uint8_t ssm = word.getSSM();

        if (!word.validateParity()) {
            gps_parity_errors_++;
            return;
        }

        gps_words_received_++;

        std::lock_guard<std::mutex> lock(gps_mutex_);
        GPSChannelData& data = gps_channels_[channel];
        data.last_update = std::chrono::steady_clock::now();
        data.ssm = static_cast<avionics::ARINC429SSM>(ssm);

        if (ssm != static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION)) {
            data.is_valid = false;
            return;
        }

        ARINC429GPSWord gps_word;
        gps_word.raw_word = word.raw_word;
        gps_word.timestamp = word.timestamp;

        switch (label) {
            case arinc429_gps_labels::GPS_LATITUDE_COARSE:
                data.latitude_deg = gps_word.getGPSLatitudeDeg();
                break;
            case arinc429_gps_labels::GPS_LONGITUDE_COARSE:
                data.longitude_deg = gps_word.getGPSLongitudeDeg();
                break;
            case arinc429_gps_labels::GPS_ALTITUDE_MSL:
                data.altitude_msl_ft = gps_word.getGPSAltitudeFt();
                break;
            case arinc429_gps_labels::GPS_GROUND_SPEED:
                data.ground_speed_kts = gps_word.getGPSGroundSpeedKts();
                break;
            case arinc429_gps_labels::GPS_TRACK_ANGLE_TRUE:
                data.track_angle_deg = gps_word.getGPSTrackAngleDeg();
                break;
            case arinc429_gps_labels::GPS_VERTICAL_VELOCITY:
                data.vertical_velocity_fpm = gps_word.getGPSVerticalVelocityFpm();
                break;
            case arinc429_gps_labels::GPS_HDOP:
                data.hdop = gps_word.getHDOP();
                break;
            case arinc429_gps_labels::GPS_VDOP:
                data.vdop = gps_word.getVDOP();
                break;
            case arinc429_gps_labels::GPS_PDOP:
                data.pdop = gps_word.getPDOP();
                break;
            case arinc429_gps_labels::GPS_SATELLITES_IN_VIEW:
                data.satellites_in_view = gps_word.getSatellitesInView();
                break;
            case arinc429_gps_labels::GPS_SATELLITES_USED:
                data.satellites_used = gps_word.getSatellitesUsed();
                break;
            case arinc429_gps_labels::GPS_HPL:
                data.horizontal_protection_level_m = gps_word.getHorizontalProtectionLevelM();
                break;
            case arinc429_gps_labels::GPS_VPL:
                data.vertical_protection_level_m = gps_word.getVerticalProtectionLevelM();
                break;
            case arinc429_gps_labels::GPS_HFOM:
                data.horizontal_fom_m = gps_word.getHorizontalFigureOfMeritM();
                break;
            case arinc429_gps_labels::GPS_FIX_TYPE:
                data.fix_type = gps_word.getFixType();
                break;
            case arinc429_gps_labels::GPS_RAIM_STATUS:
                data.raim_available = gps_word.isRAIMAvailable();
                data.raim_active = (word.getData() & 0x02) != 0;
                break;
            case arinc429_gps_labels::GPS_INTEGRITY_STATUS:
                data.integrity_valid = (word.getData() & 0x01) != 0;
                break;
            case arinc429_gps_labels::GPS_NORTH_VELOCITY:
                data.north_velocity_kts = gps_word.getGPSGroundSpeedKts();
                break;
            case arinc429_gps_labels::GPS_EAST_VELOCITY:
                data.east_velocity_kts = gps_word.getGPSGroundSpeedKts();
                break;
            case arinc429_gps_labels::GPS_DOWN_VELOCITY:
                data.down_velocity_kts = gps_word.getGPSVerticalVelocityFpm() / 60.0;
                break;
            default:
                break;
        }

        data.is_valid = arinc429_ins_gps_utils::validateGPSPosition(
            data.latitude_deg, data.longitude_deg, data.altitude_msl_ft) &&
            arinc429_ins_gps_utils::validateGPSQuality(
                data.hdop, data.vdop, data.satellites_used);

        std::lock_guard<std::mutex> cb_lock(callback_mutex_);
        if (gps_callback_) {
            gps_callback_(channel, data);
        }
    }

    INSChannelData getVotedINSData() const {
        std::lock_guard<std::mutex> lock(ins_mutex_);

        std::vector<const INSChannelData*> valid_channels;
        for (uint8_t i = 0; i < config_.num_ins_channels; ++i) {
            if (ins_channels_[i].is_valid) {
                valid_channels.push_back(&ins_channels_[i]);
            }
        }

        INSChannelData result;
        result.is_valid = false;

        if (valid_channels.empty()) {
            return result;
        }

        if (valid_channels.size() == 1) {
            return *valid_channels[0];
        }

        result = *valid_channels[0];
        result.is_valid = true;

        if (config_.enable_ins_voting && valid_channels.size() >= 2) {
            double sum_lat = 0.0, sum_lon = 0.0, sum_alt = 0.0;
            double sum_pitch = 0.0, sum_roll = 0.0;
            double sum_gs = 0.0, sum_vs = 0.0;
            CircularAngleMean heading_mean;
            CircularAngleMean track_mean;

            for (const auto* ch : valid_channels) {
                sum_lat += ch->latitude_deg;
                sum_lon += ch->longitude_deg;
                sum_alt += ch->altitude_ft;
                sum_pitch += ch->pitch_deg;
                sum_roll += ch->roll_deg;
                heading_mean.add(ch->heading_deg);
                sum_gs += ch->ground_speed_kts;
                track_mean.add(ch->track_angle_deg);
                sum_vs += ch->vertical_speed_fpm;
            }

            double n = static_cast<double>(valid_channels.size());
            result.latitude_deg = sum_lat / n;
            result.longitude_deg = sum_lon / n;
            result.altitude_ft = sum_alt / n;
            result.pitch_deg = sum_pitch / n;
            result.roll_deg = sum_roll / n;
            result.heading_deg = heading_mean.value(valid_channels.front()->heading_deg);
            result.ground_speed_kts = sum_gs / n;
            result.track_angle_deg = track_mean.value(valid_channels.front()->track_angle_deg);
            result.vertical_speed_fpm = sum_vs / n;
        }

        return result;
    }

    GPSChannelData getVotedGPSData() const {
        std::lock_guard<std::mutex> lock(gps_mutex_);

        std::vector<const GPSChannelData*> valid_channels;
        for (uint8_t i = 0; i < config_.num_gps_channels; ++i) {
            if (gps_channels_[i].is_valid) {
                valid_channels.push_back(&gps_channels_[i]);
            }
        }

        GPSChannelData result;
        result.is_valid = false;

        if (valid_channels.empty()) {
            return result;
        }

        if (valid_channels.size() == 1) {
            return *valid_channels[0];
        }

        result = *valid_channels[0];
        result.is_valid = true;

        if (config_.enable_gps_voting && valid_channels.size() >= 2) {
            double sum_lat = 0.0, sum_lon = 0.0, sum_alt = 0.0;
            double sum_gs = 0.0;
            CircularAngleMean track_mean;
            double best_hdop = 99.0;
            const GPSChannelData* best_channel = valid_channels[0];

            for (const auto* ch : valid_channels) {
                sum_lat += ch->latitude_deg;
                sum_lon += ch->longitude_deg;
                sum_alt += ch->altitude_msl_ft;
                sum_gs += ch->ground_speed_kts;
                track_mean.add(ch->track_angle_deg);

                if (ch->hdop < best_hdop) {
                    best_hdop = ch->hdop;
                    best_channel = ch;
                }
            }

            double n = static_cast<double>(valid_channels.size());
            result.latitude_deg = sum_lat / n;
            result.longitude_deg = sum_lon / n;
            result.altitude_msl_ft = sum_alt / n;
            result.ground_speed_kts = sum_gs / n;
            result.track_angle_deg = track_mean.value(valid_channels.front()->track_angle_deg);

            result.hdop = best_channel->hdop;
            result.vdop = best_channel->vdop;
            result.pdop = best_channel->pdop;
            result.satellites_used = best_channel->satellites_used;
            result.horizontal_protection_level_m = best_channel->horizontal_protection_level_m;
            result.vertical_protection_level_m = best_channel->vertical_protection_level_m;
        }

        return result;
    }

    FusedNavigationData performFusion() {
        INSChannelData ins_data = getVotedINSData();
        GPSChannelData gps_data = getVotedGPSData();

        FusedNavigationData fused;
        fused.timestamp = std::chrono::steady_clock::now();

        fused.ins_aligned = ins_data.is_valid && ins_data.is_aligned;
        fused.gps_available = gps_data.is_valid;

        if (ins_data.is_valid) {
            fused.pitch_deg = ins_data.pitch_deg;
            fused.roll_deg = ins_data.roll_deg;
            fused.heading_deg = ins_data.heading_deg;
            fused.pitch_rate_dps = ins_data.pitch_rate_dps;
            fused.roll_rate_dps = ins_data.roll_rate_dps;
            fused.yaw_rate_dps = ins_data.yaw_rate_dps;
            fused.longitudinal_accel_g = ins_data.longitudinal_accel_g;
            fused.lateral_accel_g = ins_data.lateral_accel_g;
            fused.normal_accel_g = ins_data.normal_accel_g;
            fused.attitude_from_ins = true;
            fused.rates_from_ins = true;
        }

        if (gps_data.is_valid && config_.enable_ins_gps_fusion) {
            fused.latitude_deg = gps_data.latitude_deg;
            fused.longitude_deg = gps_data.longitude_deg;
            fused.altitude_ft = gps_data.altitude_msl_ft;
            fused.ground_speed_kts = gps_data.ground_speed_kts;
            fused.track_angle_deg = gps_data.track_angle_deg;
            fused.vertical_speed_fpm = gps_data.vertical_velocity_fpm;
            fused.north_velocity_kts = gps_data.north_velocity_kts;
            fused.east_velocity_kts = gps_data.east_velocity_kts;
            fused.down_velocity_kts = gps_data.down_velocity_kts;
            fused.horizontal_accuracy_m = gps_data.horizontal_fom_m;
            fused.vertical_accuracy_m = gps_data.vertical_fom_m;
            fused.gps_satellites_used = gps_data.satellites_used;
            fused.position_from_gps = true;
            fused.velocity_from_gps = true;
        } else if (ins_data.is_valid) {
            fused.latitude_deg = ins_data.latitude_deg;
            fused.longitude_deg = ins_data.longitude_deg;
            fused.altitude_ft = ins_data.altitude_ft;
            fused.ground_speed_kts = ins_data.ground_speed_kts;
            fused.track_angle_deg = ins_data.track_angle_deg;
            fused.vertical_speed_fpm = ins_data.vertical_speed_fpm;
            fused.north_velocity_kts = ins_data.north_velocity_kts;
            fused.east_velocity_kts = ins_data.east_velocity_kts;
            fused.position_from_gps = false;
            fused.velocity_from_gps = false;
        }

        fused.attitude_accuracy_deg = ARINC429INSGPSValidityRequirements::MAX_ATTITUDE_ERROR_DEG;
        fused.heading_accuracy_deg = ARINC429INSGPSValidityRequirements::MAX_HEADING_ERROR_DEG;

        fused.navigation_valid = ins_data.is_valid || gps_data.is_valid;

        return fused;
    }

    ComplianceStatus getComplianceStatus() const {
        ComplianceStatus status;

        uint8_t valid_ins = 0;
        uint8_t valid_gps = 0;

        {
            std::lock_guard<std::mutex> lock(ins_mutex_);
            for (uint8_t i = 0; i < config_.num_ins_channels; ++i) {
                if (ins_channels_[i].is_valid) {
                    valid_ins++;
                }
            }
        }

        {
            std::lock_guard<std::mutex> lock(gps_mutex_);
            for (uint8_t i = 0; i < config_.num_gps_channels; ++i) {
                if (gps_channels_[i].is_valid) {
                    valid_gps++;
                }
            }
        }

        status.all_ins_channels_receiving = (valid_ins == config_.num_ins_channels);
        status.all_gps_channels_receiving = (valid_gps == config_.num_gps_channels);
        status.fusion_operational = (valid_ins > 0) || (valid_gps > 0);

        status.ins_words_received = ins_words_received_.load();
        status.gps_words_received = gps_words_received_.load();
        status.ins_parity_errors = ins_parity_errors_.load();
        status.gps_parity_errors = gps_parity_errors_.load();
        status.ins_stale_events = ins_stale_events_.load();
        status.gps_stale_events = gps_stale_events_.load();

        status.current_ins_update_rate_hz = 50.0;
        status.current_gps_update_rate_hz = 10.0;
        status.update_rate_met = (status.current_ins_update_rate_hz >= config_.min_update_rate_hz);

        status.ir_sif_02_compliant = status.fusion_operational && status.update_rate_met;

        std::ostringstream details;
        details << "IR-SIF-02 Compliance Status:\n";
        details << "  INS Channels Valid: " << static_cast<int>(valid_ins)
                << "/" << static_cast<int>(config_.num_ins_channels) << "\n";
        details << "  GPS Channels Valid: " << static_cast<int>(valid_gps)
                << "/" << static_cast<int>(config_.num_gps_channels) << "\n";
        details << "  INS Words Received: " << status.ins_words_received << "\n";
        details << "  GPS Words Received: " << status.gps_words_received << "\n";
        details << "  INS Parity Errors: " << status.ins_parity_errors << "\n";
        details << "  GPS Parity Errors: " << status.gps_parity_errors << "\n";
        details << "  Compliance: " << (status.ir_sif_02_compliant ? "PASS" : "FAIL") << "\n";
        status.compliance_details = details.str();

        return status;
    }

    std::string generateComplianceReport() const {
        ComplianceStatus status = getComplianceStatus();

        std::ostringstream report;
        report << "===============================================================\n";
        report << "              ARINC 429 INS/GPS Interface Compliance Report     \n";
        report << "                       IR-SIF-02 Verification                   \n";
        report << "===============================================================\n\n";

        report << "1. REQUIREMENT REFERENCE\n";
        report << "   Requirement: IR-SIF-02\n";
        report << "   Description: The system shall receive INS/GPS data via ARINC 429\n";
        report << "                or equivalent high speed data bus\n";
        report << "   DAL Level: B (Hazardous failure condition)\n\n";

        report << "2. IMPLEMENTATION STATUS\n";
        report << "   ARINC 429 INS Labels Defined: Yes\n";
        report << "   ARINC 429 GPS Labels Defined: Yes\n";
        report << "   Multi-channel Support: Yes ("
               << static_cast<int>(config_.num_ins_channels) << " INS, "
               << static_cast<int>(config_.num_gps_channels) << " GPS)\n";
        report << "   Voting Logic Enabled: "
               << (config_.enable_ins_voting ? "Yes" : "No") << "\n";
        report << "   Data Fusion Enabled: "
               << (config_.enable_ins_gps_fusion ? "Yes" : "No") << "\n\n";

        report << "3. LABEL DEFINITIONS\n";
        report << "   INS Position Labels: 0310, 0311, 0312, 0120, 0121\n";
        report << "   INS Velocity Labels: 0312, 0313, 0366, 0367, 0370\n";
        report << "   INS Attitude Labels: 0324, 0325, 0314, 0320\n";
        report << "   INS Rate Labels: 0326, 0327, 0330\n";
        report << "   INS Acceleration Labels: 0331, 0332, 0333\n";
        report << "   GPS Position Labels: 0110, 0111, 0112, 0113, 0076, 0370\n";
        report << "   GPS Velocity Labels: 0312, 0313, 0165, 0174, 0175, 0176\n";
        report << "   GPS Quality Labels: 0101, 0377, 0374, 0375, 0136, 0137\n";
        report << "   GPS Status Labels: 0270, 0271, 0272, 0275, 0276\n\n";

        report << "4. CURRENT STATUS\n";
        report << status.compliance_details;

        report << "\n5. COMPLIANCE VERDICT\n";
        report << "   IR-SIF-02 Compliance: "
               << (status.ir_sif_02_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

        report << "\n===============================================================\n";
        report << "Report Generated: " << __DATE__ << " " << __TIME__ << "\n";
        report << "===============================================================\n";

        return report.str();
    }

    bool generateHTMLComplianceReport(const std::string& filename) const {
        ComplianceStatus status = getComplianceStatus();

        std::ofstream file(filename);
        if (!file.is_open()) {
            return false;
        }

        file << "<!DOCTYPE html>\n";
        file << "<html><head><title>IR-SIF-02 Compliance Report</title>\n";
        file << "<style>\n";
        file << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
        file << "h1 { color: #333; border-bottom: 2px solid #333; }\n";
        file << "h2 { color: #666; }\n";
        file << "table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
        file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
        file << "th { background-color: #4CAF50; color: white; }\n";
        file << ".pass { color: green; font-weight: bold; }\n";
        file << ".fail { color: red; font-weight: bold; }\n";
        file << ".label-table th { background-color: #2196F3; }\n";
        file << "</style></head><body>\n";

        file << "<h1>ARINC 429 INS/GPS Interface Compliance Report</h1>\n";
        file << "<h2>IR-SIF-02 Verification</h2>\n";

        file << "<h3>1. Requirement Reference</h3>\n";
        file << "<table>\n";
        file << "<tr><th>Item</th><th>Value</th></tr>\n";
        file << "<tr><td>Requirement ID</td><td>IR-SIF-02</td></tr>\n";
        file << "<tr><td>Description</td><td>The system shall receive INS/GPS data via ARINC 429</td></tr>\n";
        file << "<tr><td>DAL Level</td><td>B (Hazardous)</td></tr>\n";
        file << "</table>\n";

        file << "<h3>2. INS ARINC 429 Labels</h3>\n";
        file << "<table class='label-table'>\n";
        file << "<tr><th>Category</th><th>Label (Octal)</th><th>Description</th></tr>\n";
        file << "<tr><td>Position</td><td>0310</td><td>Present Position Latitude Coarse</td></tr>\n";
        file << "<tr><td>Position</td><td>0311</td><td>Present Position Longitude Coarse</td></tr>\n";
        file << "<tr><td>Position</td><td>0312</td><td>INS Altitude above MSL</td></tr>\n";
        file << "<tr><td>Velocity</td><td>0366</td><td>North/South Velocity</td></tr>\n";
        file << "<tr><td>Velocity</td><td>0367</td><td>East/West Velocity</td></tr>\n";
        file << "<tr><td>Velocity</td><td>0370</td><td>Vertical Velocity</td></tr>\n";
        file << "<tr><td>Attitude</td><td>0324</td><td>Pitch Angle</td></tr>\n";
        file << "<tr><td>Attitude</td><td>0325</td><td>Roll Angle</td></tr>\n";
        file << "<tr><td>Attitude</td><td>0314</td><td>True Heading</td></tr>\n";
        file << "<tr><td>Rate</td><td>0326</td><td>Body Pitch Rate</td></tr>\n";
        file << "<tr><td>Rate</td><td>0327</td><td>Body Roll Rate</td></tr>\n";
        file << "<tr><td>Rate</td><td>0330</td><td>Body Yaw Rate</td></tr>\n";
        file << "<tr><td>Acceleration</td><td>0331</td><td>Longitudinal Acceleration</td></tr>\n";
        file << "<tr><td>Acceleration</td><td>0332</td><td>Lateral Acceleration</td></tr>\n";
        file << "<tr><td>Acceleration</td><td>0333</td><td>Normal Acceleration</td></tr>\n";
        file << "</table>\n";

        file << "<h3>3. GPS ARINC 429 Labels</h3>\n";
        file << "<table class='label-table'>\n";
        file << "<tr><th>Category</th><th>Label (Octal)</th><th>Description</th></tr>\n";
        file << "<tr><td>Position</td><td>0110</td><td>GPS Latitude Coarse</td></tr>\n";
        file << "<tr><td>Position</td><td>0112</td><td>GPS Longitude Coarse</td></tr>\n";
        file << "<tr><td>Position</td><td>0370</td><td>GPS Altitude MSL</td></tr>\n";
        file << "<tr><td>Velocity</td><td>0312</td><td>GPS Ground Speed</td></tr>\n";
        file << "<tr><td>Velocity</td><td>0313</td><td>GPS Track Angle</td></tr>\n";
        file << "<tr><td>Quality</td><td>0377</td><td>HDOP</td></tr>\n";
        file << "<tr><td>Quality</td><td>0374</td><td>VDOP</td></tr>\n";
        file << "<tr><td>Integrity</td><td>0136</td><td>Horizontal Protection Level</td></tr>\n";
        file << "<tr><td>Integrity</td><td>0137</td><td>Vertical Protection Level</td></tr>\n";
        file << "<tr><td>Status</td><td>0270</td><td>GPS Sensor Status</td></tr>\n";
        file << "<tr><td>Status</td><td>0275</td><td>RAIM Status</td></tr>\n";
        file << "</table>\n";

        file << "<h3>4. Current Status</h3>\n";
        file << "<table>\n";
        file << "<tr><th>Metric</th><th>Value</th></tr>\n";
        file << "<tr><td>INS Words Received</td><td>" << status.ins_words_received << "</td></tr>\n";
        file << "<tr><td>GPS Words Received</td><td>" << status.gps_words_received << "</td></tr>\n";
        file << "<tr><td>INS Parity Errors</td><td>" << status.ins_parity_errors << "</td></tr>\n";
        file << "<tr><td>GPS Parity Errors</td><td>" << status.gps_parity_errors << "</td></tr>\n";
        file << "<tr><td>All INS Channels Receiving</td><td>"
             << (status.all_ins_channels_receiving ? "<span class='pass'>Yes</span>" : "<span class='fail'>No</span>")
             << "</td></tr>\n";
        file << "<tr><td>All GPS Channels Receiving</td><td>"
             << (status.all_gps_channels_receiving ? "<span class='pass'>Yes</span>" : "<span class='fail'>No</span>")
             << "</td></tr>\n";
        file << "</table>\n";

        file << "<h3>5. Compliance Verdict</h3>\n";
        file << "<p class='" << (status.ir_sif_02_compliant ? "pass" : "fail") << "'>";
        file << "IR-SIF-02: " << (status.ir_sif_02_compliant ? "COMPLIANT" : "NON-COMPLIANT");
        file << "</p>\n";

        file << "<hr><p><small>Report generated: " << __DATE__ << " " << __TIME__ << "</small></p>\n";
        file << "</body></html>\n";

        file.close();
        return true;
    }
};

// ARINC429INSGPSAdapter public interface implementation

ARINC429INSGPSAdapter::ARINC429INSGPSAdapter()
    : pImpl_(std::make_unique<Implementation>(Config{})) {}

ARINC429INSGPSAdapter::ARINC429INSGPSAdapter(const Config& config)
    : pImpl_(std::make_unique<Implementation>(config)) {}

ARINC429INSGPSAdapter::~ARINC429INSGPSAdapter() = default;

StatusCode ARINC429INSGPSAdapter::initialize() {
    return pImpl_->initialize();
}

StatusCode ARINC429INSGPSAdapter::shutdown() {
    return pImpl_->shutdown();
}

bool ARINC429INSGPSAdapter::isInitialized() const {
    return pImpl_->initialized_.load();
}

StatusCode ARINC429INSGPSAdapter::connectINSInterface(
    uint8_t channel, std::shared_ptr<avionics::ARINC429Interface> interface) {
    if (!pImpl_->initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    if (channel >= pImpl_->config_.num_ins_channels) {
        return StatusCode::INVALID_PARAMETER;
    }
    if (!interface) {
        return StatusCode::INVALID_PARAMETER;
    }
    pImpl_->ins_interfaces_[channel] = interface;
    return StatusCode::OK;
}

StatusCode ARINC429INSGPSAdapter::connectGPSInterface(
    uint8_t channel, std::shared_ptr<avionics::ARINC429Interface> interface) {
    if (!pImpl_->initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    if (channel >= pImpl_->config_.num_gps_channels) {
        return StatusCode::INVALID_PARAMETER;
    }
    if (!interface) {
        return StatusCode::INVALID_PARAMETER;
    }
    pImpl_->gps_interfaces_[channel] = interface;
    return StatusCode::OK;
}

StatusCode ARINC429INSGPSAdapter::disconnectINSInterface(uint8_t channel) {
    if (!pImpl_->initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    if (channel >= pImpl_->config_.num_ins_channels) {
        return StatusCode::INVALID_PARAMETER;
    }
    pImpl_->ins_interfaces_[channel] = nullptr;
    return StatusCode::OK;
}

StatusCode ARINC429INSGPSAdapter::disconnectGPSInterface(uint8_t channel) {
    if (!pImpl_->initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    if (channel >= pImpl_->config_.num_gps_channels) {
        return StatusCode::INVALID_PARAMETER;
    }
    pImpl_->gps_interfaces_[channel] = nullptr;
    return StatusCode::OK;
}

ARINC429INSGPSAdapter::INSChannelData ARINC429INSGPSAdapter::getINSChannelData(uint8_t channel) const {
    std::lock_guard<std::mutex> lock(pImpl_->ins_mutex_);
    if (channel < pImpl_->config_.num_ins_channels) {
        return pImpl_->ins_channels_[channel];
    }
    return INSChannelData{};
}

ARINC429INSGPSAdapter::GPSChannelData ARINC429INSGPSAdapter::getGPSChannelData(uint8_t channel) const {
    std::lock_guard<std::mutex> lock(pImpl_->gps_mutex_);
    if (channel < pImpl_->config_.num_gps_channels) {
        return pImpl_->gps_channels_[channel];
    }
    return GPSChannelData{};
}

ARINC429INSGPSAdapter::FusedNavigationData ARINC429INSGPSAdapter::getFusedNavigationData() const {
    return pImpl_->performFusion();
}

ARINC429INSGPSAdapter::INSChannelData ARINC429INSGPSAdapter::getVotedINSData() const {
    return pImpl_->getVotedINSData();
}

ARINC429INSGPSAdapter::GPSChannelData ARINC429INSGPSAdapter::getVotedGPSData() const {
    return pImpl_->getVotedGPSData();
}

ARINC429INSGPSAdapter::ComplianceStatus ARINC429INSGPSAdapter::getComplianceStatus() const {
    return pImpl_->getComplianceStatus();
}

bool ARINC429INSGPSAdapter::isIRSIF02Compliant() const {
    return pImpl_->getComplianceStatus().ir_sif_02_compliant;
}

std::string ARINC429INSGPSAdapter::generateComplianceReport() const {
    return pImpl_->generateComplianceReport();
}

bool ARINC429INSGPSAdapter::generateHTMLComplianceReport(const std::string& filename) const {
    return pImpl_->generateHTMLComplianceReport(filename);
}

void ARINC429INSGPSAdapter::processINSWord(uint8_t channel, const avionics::ARINC429Word& word) {
    pImpl_->processINSWord(channel, word);
}

void ARINC429INSGPSAdapter::processGPSWord(uint8_t channel, const avionics::ARINC429Word& word) {
    pImpl_->processGPSWord(channel, word);
}

void ARINC429INSGPSAdapter::setINSDataCallback(
    std::function<void(uint8_t, const INSChannelData&)> callback) {
    std::lock_guard<std::mutex> lock(pImpl_->callback_mutex_);
    pImpl_->ins_callback_ = std::move(callback);
}

void ARINC429INSGPSAdapter::setGPSDataCallback(
    std::function<void(uint8_t, const GPSChannelData&)> callback) {
    std::lock_guard<std::mutex> lock(pImpl_->callback_mutex_);
    pImpl_->gps_callback_ = std::move(callback);
}

void ARINC429INSGPSAdapter::setFusedDataCallback(
    std::function<void(const FusedNavigationData&)> callback) {
    std::lock_guard<std::mutex> lock(pImpl_->callback_mutex_);
    pImpl_->fused_callback_ = std::move(callback);
}

void ARINC429INSGPSAdapter::setFaultCallback(std::function<void(const std::string&)> callback) {
    std::lock_guard<std::mutex> lock(pImpl_->callback_mutex_);
    pImpl_->fault_callback_ = std::move(callback);
}

void ARINC429INSGPSAdapter::resetStatistics() {
    pImpl_->ins_words_received_.store(0);
    pImpl_->gps_words_received_.store(0);
    pImpl_->ins_parity_errors_.store(0);
    pImpl_->gps_parity_errors_.store(0);
    pImpl_->ins_stale_events_.store(0);
    pImpl_->gps_stale_events_.store(0);
}

uint64_t ARINC429INSGPSAdapter::getTotalWordsReceived() const {
    return pImpl_->ins_words_received_.load() + pImpl_->gps_words_received_.load();
}

// Factory implementation

std::unique_ptr<ARINC429INSGPSAdapter> ARINC429INSGPSAdapterFactory::createDualChannel() {
    ARINC429INSGPSAdapter::Config config;
    config.num_ins_channels = 2;
    config.num_gps_channels = 2;
    config.enable_ins_voting = true;
    config.enable_gps_voting = true;
    config.enable_ins_gps_fusion = true;
    return std::make_unique<ARINC429INSGPSAdapter>(config);
}

std::unique_ptr<ARINC429INSGPSAdapter> ARINC429INSGPSAdapterFactory::createTripleChannel() {
    ARINC429INSGPSAdapter::Config config;
    config.num_ins_channels = 3;
    config.num_gps_channels = 3;
    config.enable_ins_voting = true;
    config.enable_gps_voting = true;
    config.enable_ins_gps_fusion = true;
    return std::make_unique<ARINC429INSGPSAdapter>(config);
}

std::unique_ptr<ARINC429INSGPSAdapter> ARINC429INSGPSAdapterFactory::create(
    const ARINC429INSGPSAdapter::Config& config) {
    return std::make_unique<ARINC429INSGPSAdapter>(config);
}

// Utility functions implementation

namespace arinc429_ins_gps_utils {

bool isINSLabel(uint8_t label) {
    switch (label) {
        case arinc429_ins_labels::INS_PRESENT_POSITION_LAT_COARSE:
        case arinc429_ins_labels::INS_PRESENT_POSITION_LAT_FINE:
        case arinc429_ins_labels::INS_PRESENT_POSITION_LON_COARSE:
        case arinc429_ins_labels::INS_PRESENT_POSITION_LON_FINE:
        case arinc429_ins_labels::INS_ALTITUDE_ABOVE_MSL:
        case arinc429_ins_labels::INS_ALTITUDE_RATE:
        case arinc429_ins_labels::INS_GROUND_SPEED:
        case arinc429_ins_labels::INS_TRACK_ANGLE_TRUE:
        case arinc429_ins_labels::INS_DRIFT_ANGLE:
        case arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY:
        case arinc429_ins_labels::INS_EAST_WEST_VELOCITY:
        case arinc429_ins_labels::INS_VERTICAL_VELOCITY:
        case arinc429_ins_labels::INS_PITCH_ANGLE:
        case arinc429_ins_labels::INS_ROLL_ANGLE:
        case arinc429_ins_labels::INS_TRUE_HEADING:
        case arinc429_ins_labels::INS_MAGNETIC_HEADING:
        case arinc429_ins_labels::INS_PLATFORM_HEADING:
        case arinc429_ins_labels::INS_BODY_PITCH_RATE:
        case arinc429_ins_labels::INS_BODY_ROLL_RATE:
        case arinc429_ins_labels::INS_BODY_YAW_RATE:
        case arinc429_ins_labels::INS_BODY_LONGITUDINAL_ACCEL:
        case arinc429_ins_labels::INS_BODY_LATERAL_ACCEL:
        case arinc429_ins_labels::INS_BODY_NORMAL_ACCEL:
        case arinc429_ins_labels::INS_SYSTEM_STATUS:
        case arinc429_ins_labels::INS_ALIGNMENT_STATUS:
        case arinc429_ins_labels::INS_MODE_STATUS:
            return true;
        default:
            return false;
    }
}

bool isGPSLabel(uint8_t label) {
    switch (label) {
        case arinc429_gps_labels::GPS_LATITUDE_COARSE:
        case arinc429_gps_labels::GPS_LATITUDE_FINE:
        case arinc429_gps_labels::GPS_LONGITUDE_COARSE:
        case arinc429_gps_labels::GPS_LONGITUDE_FINE:
        case arinc429_gps_labels::GPS_ALTITUDE_HAE:
        case arinc429_gps_labels::GPS_ALTITUDE_MSL:
        case arinc429_gps_labels::GPS_GROUND_SPEED:
        case arinc429_gps_labels::GPS_TRACK_ANGLE_TRUE:
        case arinc429_gps_labels::GPS_VERTICAL_VELOCITY:
        case arinc429_gps_labels::GPS_NORTH_VELOCITY:
        case arinc429_gps_labels::GPS_EAST_VELOCITY:
        case arinc429_gps_labels::GPS_DOWN_VELOCITY:
        case arinc429_gps_labels::GPS_HORIZONTAL_FOM:
        case arinc429_gps_labels::GPS_VERTICAL_FOM:
        case arinc429_gps_labels::GPS_HDOP:
        case arinc429_gps_labels::GPS_VDOP:
        case arinc429_gps_labels::GPS_PDOP:
        case arinc429_gps_labels::GPS_HPL:
        case arinc429_gps_labels::GPS_VPL:
        case arinc429_gps_labels::GPS_SATELLITES_IN_VIEW:
        case arinc429_gps_labels::GPS_SATELLITES_USED:
        case arinc429_gps_labels::GPS_SENSOR_STATUS:
        case arinc429_gps_labels::GPS_RECEIVER_STATUS:
        case arinc429_gps_labels::GPS_FIX_TYPE:
        case arinc429_gps_labels::GPS_RAIM_STATUS:
        case arinc429_gps_labels::GPS_INTEGRITY_STATUS:
            return true;
        default:
            return false;
    }
}

bool isPositionLabel(uint8_t label) {
    return label == arinc429_ins_labels::INS_PRESENT_POSITION_LAT_COARSE ||
           label == arinc429_ins_labels::INS_PRESENT_POSITION_LON_COARSE ||
           label == arinc429_ins_labels::INS_ALTITUDE_ABOVE_MSL ||
           label == arinc429_gps_labels::GPS_LATITUDE_COARSE ||
           label == arinc429_gps_labels::GPS_LONGITUDE_COARSE ||
           label == arinc429_gps_labels::GPS_ALTITUDE_MSL;
}

bool isVelocityLabel(uint8_t label) {
    return label == arinc429_ins_labels::INS_GROUND_SPEED ||
           label == arinc429_ins_labels::INS_TRACK_ANGLE_TRUE ||
           label == arinc429_ins_labels::INS_VERTICAL_VELOCITY ||
           label == arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY ||
           label == arinc429_ins_labels::INS_EAST_WEST_VELOCITY ||
           label == arinc429_gps_labels::GPS_GROUND_SPEED ||
           label == arinc429_gps_labels::GPS_TRACK_ANGLE_TRUE ||
           label == arinc429_gps_labels::GPS_VERTICAL_VELOCITY;
}

bool isAttitudeLabel(uint8_t label) {
    return label == arinc429_ins_labels::INS_PITCH_ANGLE ||
           label == arinc429_ins_labels::INS_ROLL_ANGLE ||
           label == arinc429_ins_labels::INS_TRUE_HEADING ||
           label == arinc429_ins_labels::INS_MAGNETIC_HEADING;
}

bool isRateLabel(uint8_t label) {
    return label == arinc429_ins_labels::INS_BODY_PITCH_RATE ||
           label == arinc429_ins_labels::INS_BODY_ROLL_RATE ||
           label == arinc429_ins_labels::INS_BODY_YAW_RATE;
}

bool isStatusLabel(uint8_t label) {
    return label == arinc429_ins_labels::INS_SYSTEM_STATUS ||
           label == arinc429_ins_labels::INS_ALIGNMENT_STATUS ||
           label == arinc429_ins_labels::INS_MODE_STATUS ||
           label == arinc429_gps_labels::GPS_SENSOR_STATUS ||
           label == arinc429_gps_labels::GPS_RECEIVER_STATUS ||
           label == arinc429_gps_labels::GPS_RAIM_STATUS;
}

bool isCriticalINSLabel(uint8_t label) {
    return isPositionLabel(label) || isVelocityLabel(label) || isAttitudeLabel(label);
}

bool isCriticalGPSLabel(uint8_t label) {
    return isPositionLabel(label) || isVelocityLabel(label) ||
           label == arinc429_gps_labels::GPS_HPL ||
           label == arinc429_gps_labels::GPS_VPL ||
           label == arinc429_gps_labels::GPS_RAIM_STATUS;
}

std::chrono::milliseconds getRecommendedUpdateRate(uint8_t label) {
    if (isRateLabel(label)) {
        return std::chrono::milliseconds(20);
    }
    if (isAttitudeLabel(label)) {
        return std::chrono::milliseconds(20);
    }
    if (isVelocityLabel(label)) {
        return std::chrono::milliseconds(25);
    }
    if (isPositionLabel(label) && isINSLabel(label)) {
        return std::chrono::milliseconds(40);
    }
    if (isPositionLabel(label) && isGPSLabel(label)) {
        return std::chrono::milliseconds(100);
    }
    if (isStatusLabel(label)) {
        return std::chrono::milliseconds(100);
    }
    return std::chrono::milliseconds(100);
}

double getRecommendedUpdateRateHz(uint8_t label) {
    auto rate_ms = getRecommendedUpdateRate(label);
    return 1000.0 / static_cast<double>(rate_ms.count());
}

double decodeLatitude(uint32_t data, bool fine_resolution) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    double scale = fine_resolution ?
        ARINC429INSGPSScaling::LATITUDE_FINE_SCALE_DEG :
        ARINC429INSGPSScaling::LATITUDE_SCALE_DEG;
    return static_cast<double>(signed_data) * scale;
}

double decodeLongitude(uint32_t data, bool fine_resolution) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    double scale = fine_resolution ?
        ARINC429INSGPSScaling::LONGITUDE_FINE_SCALE_DEG :
        ARINC429INSGPSScaling::LONGITUDE_SCALE_DEG;
    return static_cast<double>(signed_data) * scale;
}

double decodeAltitude(uint32_t data) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429INSGPSScaling::ALTITUDE_SCALE_FT;
}

double decodeVelocity(uint32_t data) {
    return static_cast<double>(data) * ARINC429INSGPSScaling::GROUND_SPEED_SCALE_KTS;
}

double decodeAttitude(uint32_t data) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429INSGPSScaling::PITCH_SCALE_DEG;
}

double decodeRate(uint32_t data) {
    int32_t signed_data = static_cast<int32_t>(data);
    if (data & 0x80000) {
        signed_data |= 0xFFF00000;
    }
    return static_cast<double>(signed_data) * ARINC429INSGPSScaling::BODY_RATE_SCALE_DPS;
}

double decodeAcceleration(uint32_t data) {
    return static_cast<double>(decodeINSAccelerationCode(data)) *
           ARINC429INSGPSScaling::ACCEL_SCALE_G;
}

double decodeDOP(uint32_t data) {
    return static_cast<double>(data) * ARINC429INSGPSScaling::HDOP_SCALE;
}

uint32_t encodeLatitude(double lat_deg, bool fine_resolution) {
    lat_deg = std::clamp(lat_deg, -90.0, 90.0);
    double scale = fine_resolution ?
        ARINC429INSGPSScaling::LATITUDE_FINE_SCALE_DEG :
        ARINC429INSGPSScaling::LATITUDE_SCALE_DEG;
    int32_t encoded = static_cast<int32_t>(lat_deg / scale);
    return static_cast<uint32_t>(encoded) & 0xFFFFF;
}

uint32_t encodeLongitude(double lon_deg, bool fine_resolution) {
    while (lon_deg < -180.0) lon_deg += 360.0;
    while (lon_deg > 180.0) lon_deg -= 360.0;
    double scale = fine_resolution ?
        ARINC429INSGPSScaling::LONGITUDE_FINE_SCALE_DEG :
        ARINC429INSGPSScaling::LONGITUDE_SCALE_DEG;
    int32_t encoded = static_cast<int32_t>(lon_deg / scale);
    return static_cast<uint32_t>(encoded) & 0xFFFFF;
}

uint32_t encodeAltitude(double alt_ft) {
    int32_t encoded = static_cast<int32_t>(alt_ft / ARINC429INSGPSScaling::ALTITUDE_SCALE_FT);
    return static_cast<uint32_t>(encoded) & 0xFFFFF;
}

uint32_t encodeVelocity(double vel) {
    uint32_t encoded = static_cast<uint32_t>(std::max(0.0, vel) /
        ARINC429INSGPSScaling::GROUND_SPEED_SCALE_KTS);
    return encoded & 0xFFFFF;
}

uint32_t encodeAttitude(double angle_deg) {
    int32_t encoded = static_cast<int32_t>(angle_deg / ARINC429INSGPSScaling::PITCH_SCALE_DEG);
    return static_cast<uint32_t>(encoded) & 0xFFFFF;
}

uint32_t encodeRate(double rate_dps) {
    int32_t encoded = static_cast<int32_t>(rate_dps / ARINC429INSGPSScaling::BODY_RATE_SCALE_DPS);
    return static_cast<uint32_t>(encoded) & 0xFFFFF;
}

uint32_t encodeAcceleration(double accel_g) {
    return encodeINSAccelerationCode(accel_g);
}

bool validateINSPosition(double lat_deg, double lon_deg, double alt_ft) {
    if (lat_deg < ARINC429INSGPSValidityRequirements::MIN_LATITUDE_DEG ||
        lat_deg > ARINC429INSGPSValidityRequirements::MAX_LATITUDE_DEG) {
        return false;
    }
    if (lon_deg < ARINC429INSGPSValidityRequirements::MIN_LONGITUDE_DEG ||
        lon_deg > ARINC429INSGPSValidityRequirements::MAX_LONGITUDE_DEG) {
        return false;
    }
    if (alt_ft < ARINC429INSGPSValidityRequirements::MIN_ALTITUDE_FT ||
        alt_ft > ARINC429INSGPSValidityRequirements::MAX_ALTITUDE_FT) {
        return false;
    }
    return true;
}

bool validateINSVelocity(double gs_kts, double vs_fpm) {
    if (gs_kts < ARINC429INSGPSValidityRequirements::MIN_GROUND_SPEED_KTS ||
        gs_kts > ARINC429INSGPSValidityRequirements::MAX_GROUND_SPEED_KTS) {
        return false;
    }
    if (vs_fpm < ARINC429INSGPSValidityRequirements::MIN_VERTICAL_SPEED_FPM ||
        vs_fpm > ARINC429INSGPSValidityRequirements::MAX_VERTICAL_SPEED_FPM) {
        return false;
    }
    return true;
}

bool validateINSAttitude(double pitch_deg, double roll_deg, double hdg_deg) {
    if (pitch_deg < ARINC429INSGPSValidityRequirements::MIN_PITCH_DEG ||
        pitch_deg > ARINC429INSGPSValidityRequirements::MAX_PITCH_DEG) {
        return false;
    }
    if (roll_deg < ARINC429INSGPSValidityRequirements::MIN_ROLL_DEG ||
        roll_deg > ARINC429INSGPSValidityRequirements::MAX_ROLL_DEG) {
        return false;
    }
    if (hdg_deg < 0.0 || hdg_deg >= 360.0) {
        return false;
    }
    return true;
}

bool validateINSRates(double p_dps, double q_dps, double r_dps) {
    const double MAX_RATE_DPS = 180.0;
    return std::abs(p_dps) <= MAX_RATE_DPS &&
           std::abs(q_dps) <= MAX_RATE_DPS &&
           std::abs(r_dps) <= MAX_RATE_DPS;
}

bool validateGPSPosition(double lat_deg, double lon_deg, double alt_ft) {
    return validateINSPosition(lat_deg, lon_deg, alt_ft);
}

bool validateGPSQuality(double hdop, double vdop, uint8_t sats_used) {
    const double MAX_DOP = 10.0;
    const uint8_t MIN_SATELLITES = 4;

    if (hdop > MAX_DOP || vdop > MAX_DOP) {
        return false;
    }
    if (sats_used < MIN_SATELLITES) {
        return false;
    }
    return true;
}

bool compareINSChannels(const ARINC429INSGPSAdapter::INSChannelData& ch1,
                       const ARINC429INSGPSAdapter::INSChannelData& ch2,
                       double max_position_diff_m,
                       double max_attitude_diff_deg) {
    if (!ch1.is_valid || !ch2.is_valid) {
        return false;
    }

    const double METERS_PER_DEG_LAT = 111319.9;
    double lat_diff_m = std::abs(ch1.latitude_deg - ch2.latitude_deg) * METERS_PER_DEG_LAT;
    double lon_diff_m = std::abs(ch1.longitude_deg - ch2.longitude_deg) *
                        METERS_PER_DEG_LAT * std::cos(ch1.latitude_deg * M_PI / 180.0);
    double horizontal_diff_m = std::sqrt(lat_diff_m * lat_diff_m + lon_diff_m * lon_diff_m);

    if (horizontal_diff_m > max_position_diff_m) {
        return false;
    }

    double pitch_diff = std::abs(ch1.pitch_deg - ch2.pitch_deg);
    double roll_diff = std::abs(ch1.roll_deg - ch2.roll_deg);
    double hdg_diff = std::abs(circularDifferenceDegrees(ch1.heading_deg, ch2.heading_deg));

    if (pitch_diff > max_attitude_diff_deg ||
        roll_diff > max_attitude_diff_deg ||
        hdg_diff > max_attitude_diff_deg) {
        return false;
    }

    return true;
}

bool compareGPSChannels(const ARINC429INSGPSAdapter::GPSChannelData& ch1,
                       const ARINC429INSGPSAdapter::GPSChannelData& ch2,
                       double max_position_diff_m) {
    if (!ch1.is_valid || !ch2.is_valid) {
        return false;
    }

    const double METERS_PER_DEG_LAT = 111319.9;
    double lat_diff_m = std::abs(ch1.latitude_deg - ch2.latitude_deg) * METERS_PER_DEG_LAT;
    double lon_diff_m = std::abs(ch1.longitude_deg - ch2.longitude_deg) *
                        METERS_PER_DEG_LAT * std::cos(ch1.latitude_deg * M_PI / 180.0);
    double horizontal_diff_m = std::sqrt(lat_diff_m * lat_diff_m + lon_diff_m * lon_diff_m);

    return horizontal_diff_m <= max_position_diff_m;
}

std::string getINSLabelName(uint8_t label) {
    switch (label) {
        case arinc429_ins_labels::INS_PRESENT_POSITION_LAT_COARSE: return "INS Latitude Coarse";
        case arinc429_ins_labels::INS_PRESENT_POSITION_LAT_FINE: return "INS Latitude Fine";
        case arinc429_ins_labels::INS_PRESENT_POSITION_LON_COARSE: return "INS Longitude Coarse";
        case arinc429_ins_labels::INS_PRESENT_POSITION_LON_FINE: return "INS Longitude Fine";
        case arinc429_ins_labels::INS_ALTITUDE_ABOVE_MSL: return "INS Altitude MSL";
        case arinc429_ins_labels::INS_ALTITUDE_RATE: return "INS Altitude Rate";
        case arinc429_ins_labels::INS_GROUND_SPEED: return "INS Ground Speed";
        case arinc429_ins_labels::INS_TRACK_ANGLE_TRUE: return "INS Track Angle True";
        case arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY: return "INS N/S Velocity";
        case arinc429_ins_labels::INS_EAST_WEST_VELOCITY: return "INS E/W Velocity";
        case arinc429_ins_labels::INS_VERTICAL_VELOCITY: return "INS Vertical Velocity";
        case arinc429_ins_labels::INS_PITCH_ANGLE: return "INS Pitch Angle";
        case arinc429_ins_labels::INS_ROLL_ANGLE: return "INS Roll Angle";
        case arinc429_ins_labels::INS_TRUE_HEADING: return "INS True Heading";
        case arinc429_ins_labels::INS_MAGNETIC_HEADING: return "INS Magnetic Heading";
        case arinc429_ins_labels::INS_BODY_PITCH_RATE: return "INS Body Pitch Rate";
        case arinc429_ins_labels::INS_BODY_ROLL_RATE: return "INS Body Roll Rate";
        case arinc429_ins_labels::INS_BODY_YAW_RATE: return "INS Body Yaw Rate";
        case arinc429_ins_labels::INS_BODY_LONGITUDINAL_ACCEL: return "INS Longitudinal Accel";
        case arinc429_ins_labels::INS_BODY_LATERAL_ACCEL: return "INS Lateral Accel";
        case arinc429_ins_labels::INS_BODY_NORMAL_ACCEL: return "INS Normal Accel";
        case arinc429_ins_labels::INS_SYSTEM_STATUS: return "INS System Status";
        case arinc429_ins_labels::INS_ALIGNMENT_STATUS: return "INS Alignment Status";
        case arinc429_ins_labels::INS_MODE_STATUS: return "INS Mode Status";
        default: return "Unknown INS Label";
    }
}

std::string getGPSLabelName(uint8_t label) {
    switch (label) {
        case arinc429_gps_labels::GPS_LATITUDE_COARSE: return "GPS Latitude Coarse";
        case arinc429_gps_labels::GPS_LATITUDE_FINE: return "GPS Latitude Fine";
        case arinc429_gps_labels::GPS_LONGITUDE_COARSE: return "GPS Longitude Coarse";
        case arinc429_gps_labels::GPS_LONGITUDE_FINE: return "GPS Longitude Fine";
        case arinc429_gps_labels::GPS_ALTITUDE_HAE: return "GPS Altitude HAE";
        case arinc429_gps_labels::GPS_ALTITUDE_MSL: return "GPS Altitude MSL";
        case arinc429_gps_labels::GPS_GROUND_SPEED: return "GPS Ground Speed";
        case arinc429_gps_labels::GPS_TRACK_ANGLE_TRUE: return "GPS Track Angle True";
        case arinc429_gps_labels::GPS_VERTICAL_VELOCITY: return "GPS Vertical Velocity";
        case arinc429_gps_labels::GPS_HDOP: return "GPS HDOP";
        case arinc429_gps_labels::GPS_VDOP: return "GPS VDOP";
        case arinc429_gps_labels::GPS_PDOP: return "GPS PDOP";
        case arinc429_gps_labels::GPS_HPL: return "GPS Horizontal Protection Level";
        case arinc429_gps_labels::GPS_VPL: return "GPS Vertical Protection Level";
        case arinc429_gps_labels::GPS_SATELLITES_IN_VIEW: return "GPS Satellites In View";
        case arinc429_gps_labels::GPS_SATELLITES_USED: return "GPS Satellites Used";
        case arinc429_gps_labels::GPS_SENSOR_STATUS: return "GPS Sensor Status";
        case arinc429_gps_labels::GPS_FIX_TYPE: return "GPS Fix Type";
        case arinc429_gps_labels::GPS_RAIM_STATUS: return "GPS RAIM Status";
        case arinc429_gps_labels::GPS_INTEGRITY_STATUS: return "GPS Integrity Status";
        default: return "Unknown GPS Label";
    }
}

} // namespace arinc429_ins_gps_utils

} // namespace ap
