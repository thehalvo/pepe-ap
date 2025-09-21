#include "efb_protocol.h"
#include "efb_interface.h"
#include <cstring>

namespace avionics {
namespace efb_protocol {

// Helper templates for serialization
template<typename T>
void DataSerializer::write_value(std::vector<uint8_t>& buffer, T value) {
    size_t offset = buffer.size();
    buffer.resize(offset + sizeof(T));
    memcpy(buffer.data() + offset, &value, sizeof(T));
}

template<typename T>
std::optional<T> DataSerializer::read_value(const std::vector<uint8_t>& buffer, size_t& offset) {
    if (offset + sizeof(T) > buffer.size()) {
        return std::nullopt;
    }
    T value;
    memcpy(&value, buffer.data() + offset, sizeof(T));
    offset += sizeof(T);
    return value;
}

void DataSerializer::write_string(std::vector<uint8_t>& buffer, const std::string& str) {
    write_value<uint32_t>(buffer, static_cast<uint32_t>(str.size()));
    buffer.insert(buffer.end(), str.begin(), str.end());
}

std::optional<std::string> DataSerializer::read_string(const std::vector<uint8_t>& buffer,
                                                       size_t& offset) {
    auto size_opt = read_value<uint32_t>(buffer, offset);
    if (!size_opt) return std::nullopt;

    uint32_t size = *size_opt;
    if (offset + size > buffer.size()) {
        return std::nullopt;
    }

    std::string str(buffer.begin() + offset, buffer.begin() + offset + size);
    offset += size;
    return str;
}

std::vector<uint8_t> DataSerializer::serialize_flight_plan(const FlightPlan& plan) {
    std::vector<uint8_t> buffer;

    // Flight plan ID
    write_string(buffer, plan.flight_plan_id);

    // Aircraft info
    write_string(buffer, plan.aircraft_id);
    write_string(buffer, plan.flight_number);

    // Airports
    write_string(buffer, plan.departure_airport);
    write_string(buffer, plan.destination_airport);

    // Alternates
    write_value<uint32_t>(buffer, static_cast<uint32_t>(plan.alternates.size()));
    for (const auto& alternate : plan.alternates) {
        write_string(buffer, alternate);
    }

    // Waypoints
    write_value<uint32_t>(buffer, static_cast<uint32_t>(plan.waypoints.size()));
    for (const auto& waypoint : plan.waypoints) {
        write_string(buffer, waypoint.id);
        write_string(buffer, waypoint.name);
        write_value<double>(buffer, waypoint.latitude);
        write_value<double>(buffer, waypoint.longitude);
        write_value<double>(buffer, waypoint.altitude_ft);
        write_value<uint8_t>(buffer, static_cast<uint8_t>(waypoint.type));

        // Constraints
        write_value<bool>(buffer, waypoint.altitude_constraint.has_value());
        if (waypoint.altitude_constraint) {
            write_value<double>(buffer, waypoint.altitude_constraint->min_altitude_ft);
            write_value<double>(buffer, waypoint.altitude_constraint->max_altitude_ft);
        }

        write_value<bool>(buffer, waypoint.speed_constraint.has_value());
        if (waypoint.speed_constraint) {
            write_value<double>(buffer, waypoint.speed_constraint->min_speed_kts);
            write_value<double>(buffer, waypoint.speed_constraint->max_speed_kts);
        }
    }

    // Performance data
    write_value<double>(buffer, plan.cruise_altitude_ft);
    write_value<double>(buffer, plan.cruise_speed_kts);
    write_value<double>(buffer, plan.estimated_fuel_kg);

    // Times (as milliseconds since epoch)
    write_value<int64_t>(buffer, plan.departure_time.time_since_epoch().count());
    write_value<int64_t>(buffer, plan.arrival_time.time_since_epoch().count());

    // Route string
    write_string(buffer, plan.route_string);

    return buffer;
}

std::optional<FlightPlan> DataSerializer::deserialize_flight_plan(
    const std::vector<uint8_t>& data) {

    FlightPlan plan;
    size_t offset = 0;

    // Flight plan ID
    auto id_opt = read_string(data, offset);
    if (!id_opt) return std::nullopt;
    plan.flight_plan_id = *id_opt;

    // Aircraft info
    auto aircraft_opt = read_string(data, offset);
    if (!aircraft_opt) return std::nullopt;
    plan.aircraft_id = *aircraft_opt;

    auto flight_num_opt = read_string(data, offset);
    if (!flight_num_opt) return std::nullopt;
    plan.flight_number = *flight_num_opt;

    // Airports
    auto dep_opt = read_string(data, offset);
    if (!dep_opt) return std::nullopt;
    plan.departure_airport = *dep_opt;

    auto dest_opt = read_string(data, offset);
    if (!dest_opt) return std::nullopt;
    plan.destination_airport = *dest_opt;

    // Alternates
    auto alt_count_opt = read_value<uint32_t>(data, offset);
    if (!alt_count_opt) return std::nullopt;

    for (uint32_t i = 0; i < *alt_count_opt; i++) {
        auto alt_opt = read_string(data, offset);
        if (!alt_opt) return std::nullopt;
        plan.alternates.push_back(*alt_opt);
    }

    // Waypoints
    auto wp_count_opt = read_value<uint32_t>(data, offset);
    if (!wp_count_opt) return std::nullopt;

    for (uint32_t i = 0; i < *wp_count_opt; i++) {
        Waypoint waypoint;

        auto wp_id_opt = read_string(data, offset);
        if (!wp_id_opt) return std::nullopt;
        waypoint.id = *wp_id_opt;

        auto wp_name_opt = read_string(data, offset);
        if (!wp_name_opt) return std::nullopt;
        waypoint.name = *wp_name_opt;

        auto lat_opt = read_value<double>(data, offset);
        if (!lat_opt) return std::nullopt;
        waypoint.latitude = *lat_opt;

        auto lon_opt = read_value<double>(data, offset);
        if (!lon_opt) return std::nullopt;
        waypoint.longitude = *lon_opt;

        auto alt_opt = read_value<double>(data, offset);
        if (!alt_opt) return std::nullopt;
        waypoint.altitude_ft = *alt_opt;

        auto type_opt = read_value<uint8_t>(data, offset);
        if (!type_opt) return std::nullopt;
        waypoint.type = static_cast<WaypointType>(*type_opt);

        // Constraints
        auto has_alt_constraint_opt = read_value<bool>(data, offset);
        if (!has_alt_constraint_opt) return std::nullopt;

        if (*has_alt_constraint_opt) {
            AltitudeConstraint constraint;
            auto min_alt_opt = read_value<double>(data, offset);
            if (!min_alt_opt) return std::nullopt;
            constraint.min_altitude_ft = *min_alt_opt;

            auto max_alt_opt = read_value<double>(data, offset);
            if (!max_alt_opt) return std::nullopt;
            constraint.max_altitude_ft = *max_alt_opt;

            waypoint.altitude_constraint = constraint;
        }

        auto has_speed_constraint_opt = read_value<bool>(data, offset);
        if (!has_speed_constraint_opt) return std::nullopt;

        if (*has_speed_constraint_opt) {
            SpeedConstraint constraint;
            auto min_speed_opt = read_value<double>(data, offset);
            if (!min_speed_opt) return std::nullopt;
            constraint.min_speed_kts = *min_speed_opt;

            auto max_speed_opt = read_value<double>(data, offset);
            if (!max_speed_opt) return std::nullopt;
            constraint.max_speed_kts = *max_speed_opt;

            waypoint.speed_constraint = constraint;
        }

        plan.waypoints.push_back(waypoint);
    }

    // Performance data
    auto cruise_alt_opt = read_value<double>(data, offset);
    if (!cruise_alt_opt) return std::nullopt;
    plan.cruise_altitude_ft = *cruise_alt_opt;

    auto cruise_speed_opt = read_value<double>(data, offset);
    if (!cruise_speed_opt) return std::nullopt;
    plan.cruise_speed_kts = *cruise_speed_opt;

    auto fuel_opt = read_value<double>(data, offset);
    if (!fuel_opt) return std::nullopt;
    plan.estimated_fuel_kg = *fuel_opt;

    // Times
    auto dep_time_opt = read_value<int64_t>(data, offset);
    if (!dep_time_opt) return std::nullopt;
    plan.departure_time = std::chrono::system_clock::time_point(
        std::chrono::system_clock::duration(*dep_time_opt));

    auto arr_time_opt = read_value<int64_t>(data, offset);
    if (!arr_time_opt) return std::nullopt;
    plan.arrival_time = std::chrono::system_clock::time_point(
        std::chrono::system_clock::duration(*arr_time_opt));

    // Route string
    auto route_opt = read_string(data, offset);
    if (!route_opt) return std::nullopt;
    plan.route_string = *route_opt;

    return plan;
}

std::vector<uint8_t> DataSerializer::serialize_chart_request(const std::string& icao,
                                                            ChartType type) {
    std::vector<uint8_t> buffer;
    write_string(buffer, icao);
    write_value<uint8_t>(buffer, static_cast<uint8_t>(type));
    return buffer;
}

std::optional<std::pair<std::string, ChartType>> DataSerializer::deserialize_chart_request(
    const std::vector<uint8_t>& data) {

    size_t offset = 0;

    auto icao_opt = read_string(data, offset);
    if (!icao_opt) return std::nullopt;

    auto type_opt = read_value<uint8_t>(data, offset);
    if (!type_opt) return std::nullopt;

    return std::make_pair(*icao_opt, static_cast<ChartType>(*type_opt));
}

std::vector<uint8_t> DataSerializer::serialize_weight_balance(const WeightBalanceData& wb) {
    std::vector<uint8_t> buffer;

    // Weights
    write_value<double>(buffer, wb.basic_empty_weight_kg);
    write_value<double>(buffer, wb.zero_fuel_weight_kg);
    write_value<double>(buffer, wb.max_zero_fuel_weight_kg);
    write_value<double>(buffer, wb.takeoff_weight_kg);
    write_value<double>(buffer, wb.max_takeoff_weight_kg);
    write_value<double>(buffer, wb.landing_weight_kg);
    write_value<double>(buffer, wb.max_landing_weight_kg);
    write_value<double>(buffer, wb.fuel_weight_kg);

    // CG envelope
    write_value<uint32_t>(buffer, static_cast<uint32_t>(wb.cg_envelope.forward_limit.size()));
    for (const auto& [weight, cg] : wb.cg_envelope.forward_limit) {
        write_value<double>(buffer, weight);
        write_value<double>(buffer, cg);
    }

    write_value<uint32_t>(buffer, static_cast<uint32_t>(wb.cg_envelope.aft_limit.size()));
    for (const auto& [weight, cg] : wb.cg_envelope.aft_limit) {
        write_value<double>(buffer, weight);
        write_value<double>(buffer, cg);
    }

    // Current CG
    write_value<double>(buffer, wb.current_cg_percent);

    // Station weights
    write_value<uint32_t>(buffer, static_cast<uint32_t>(wb.station_weights.size()));
    for (const auto& [station, weight] : wb.station_weights) {
        write_string(buffer, station);
        write_value<double>(buffer, weight);
    }

    return buffer;
}

std::optional<WeightBalanceData> DataSerializer::deserialize_weight_balance(
    const std::vector<uint8_t>& data) {

    WeightBalanceData wb;
    size_t offset = 0;

    // Weights
    auto bew_opt = read_value<double>(data, offset);
    if (!bew_opt) return std::nullopt;
    wb.basic_empty_weight_kg = *bew_opt;

    auto zfw_opt = read_value<double>(data, offset);
    if (!zfw_opt) return std::nullopt;
    wb.zero_fuel_weight_kg = *zfw_opt;

    auto max_zfw_opt = read_value<double>(data, offset);
    if (!max_zfw_opt) return std::nullopt;
    wb.max_zero_fuel_weight_kg = *max_zfw_opt;

    auto tow_opt = read_value<double>(data, offset);
    if (!tow_opt) return std::nullopt;
    wb.takeoff_weight_kg = *tow_opt;

    auto max_tow_opt = read_value<double>(data, offset);
    if (!max_tow_opt) return std::nullopt;
    wb.max_takeoff_weight_kg = *max_tow_opt;

    auto lw_opt = read_value<double>(data, offset);
    if (!lw_opt) return std::nullopt;
    wb.landing_weight_kg = *lw_opt;

    auto max_lw_opt = read_value<double>(data, offset);
    if (!max_lw_opt) return std::nullopt;
    wb.max_landing_weight_kg = *max_lw_opt;

    auto fuel_opt = read_value<double>(data, offset);
    if (!fuel_opt) return std::nullopt;
    wb.fuel_weight_kg = *fuel_opt;

    // CG envelope forward limit
    auto fwd_count_opt = read_value<uint32_t>(data, offset);
    if (!fwd_count_opt) return std::nullopt;

    for (uint32_t i = 0; i < *fwd_count_opt; i++) {
        auto weight_opt = read_value<double>(data, offset);
        if (!weight_opt) return std::nullopt;

        auto cg_opt = read_value<double>(data, offset);
        if (!cg_opt) return std::nullopt;

        wb.cg_envelope.forward_limit.push_back({*weight_opt, *cg_opt});
    }

    // CG envelope aft limit
    auto aft_count_opt = read_value<uint32_t>(data, offset);
    if (!aft_count_opt) return std::nullopt;

    for (uint32_t i = 0; i < *aft_count_opt; i++) {
        auto weight_opt = read_value<double>(data, offset);
        if (!weight_opt) return std::nullopt;

        auto cg_opt = read_value<double>(data, offset);
        if (!cg_opt) return std::nullopt;

        wb.cg_envelope.aft_limit.push_back({*weight_opt, *cg_opt});
    }

    // Current CG
    auto cg_opt = read_value<double>(data, offset);
    if (!cg_opt) return std::nullopt;
    wb.current_cg_percent = *cg_opt;

    // Station weights
    auto station_count_opt = read_value<uint32_t>(data, offset);
    if (!station_count_opt) return std::nullopt;

    for (uint32_t i = 0; i < *station_count_opt; i++) {
        auto station_opt = read_string(data, offset);
        if (!station_opt) return std::nullopt;

        auto weight_opt = read_value<double>(data, offset);
        if (!weight_opt) return std::nullopt;

        wb.station_weights[*station_opt] = *weight_opt;
    }

    return wb;
}

std::vector<uint8_t> DataSerializer::serialize_performance_data(const PerformanceData& perf) {
    std::vector<uint8_t> buffer;

    // Takeoff performance
    write_value<double>(buffer, perf.takeoff.v1_speed_kts);
    write_value<double>(buffer, perf.takeoff.vr_speed_kts);
    write_value<double>(buffer, perf.takeoff.v2_speed_kts);
    write_value<double>(buffer, perf.takeoff.takeoff_distance_m);
    write_value<double>(buffer, perf.takeoff.accelerate_stop_distance_m);
    write_value<double>(buffer, perf.takeoff.climb_gradient_percent);
    write_string(buffer, perf.takeoff.runway_condition);
    write_value<double>(buffer, perf.takeoff.temperature_c);
    write_value<double>(buffer, perf.takeoff.pressure_altitude_ft);
    write_value<double>(buffer, perf.takeoff.wind_component_kts);

    // Landing performance
    write_value<double>(buffer, perf.landing.vref_speed_kts);
    write_value<double>(buffer, perf.landing.vapp_speed_kts);
    write_value<double>(buffer, perf.landing.landing_distance_m);
    write_value<double>(buffer, perf.landing.go_around_climb_gradient_percent);
    write_string(buffer, perf.landing.runway_condition);
    write_value<double>(buffer, perf.landing.temperature_c);
    write_value<double>(buffer, perf.landing.pressure_altitude_ft);
    write_value<double>(buffer, perf.landing.wind_component_kts);

    // Cruise performance
    write_value<double>(buffer, perf.cruise.optimal_altitude_ft);
    write_value<double>(buffer, perf.cruise.optimal_mach);
    write_value<double>(buffer, perf.cruise.fuel_burn_kg_per_hr);
    write_value<double>(buffer, perf.cruise.true_airspeed_kts);
    write_value<double>(buffer, perf.cruise.specific_range_nm_per_kg);

    return buffer;
}

std::optional<PerformanceData> DataSerializer::deserialize_performance_data(
    const std::vector<uint8_t>& data) {

    PerformanceData perf;
    size_t offset = 0;

    // Takeoff performance
    auto v1_opt = read_value<double>(data, offset);
    if (!v1_opt) return std::nullopt;
    perf.takeoff.v1_speed_kts = *v1_opt;

    auto vr_opt = read_value<double>(data, offset);
    if (!vr_opt) return std::nullopt;
    perf.takeoff.vr_speed_kts = *vr_opt;

    auto v2_opt = read_value<double>(data, offset);
    if (!v2_opt) return std::nullopt;
    perf.takeoff.v2_speed_kts = *v2_opt;

    auto tod_opt = read_value<double>(data, offset);
    if (!tod_opt) return std::nullopt;
    perf.takeoff.takeoff_distance_m = *tod_opt;

    auto asd_opt = read_value<double>(data, offset);
    if (!asd_opt) return std::nullopt;
    perf.takeoff.accelerate_stop_distance_m = *asd_opt;

    auto to_gradient_opt = read_value<double>(data, offset);
    if (!to_gradient_opt) return std::nullopt;
    perf.takeoff.climb_gradient_percent = *to_gradient_opt;

    auto to_rwy_opt = read_string(data, offset);
    if (!to_rwy_opt) return std::nullopt;
    perf.takeoff.runway_condition = *to_rwy_opt;

    auto to_temp_opt = read_value<double>(data, offset);
    if (!to_temp_opt) return std::nullopt;
    perf.takeoff.temperature_c = *to_temp_opt;

    auto to_alt_opt = read_value<double>(data, offset);
    if (!to_alt_opt) return std::nullopt;
    perf.takeoff.pressure_altitude_ft = *to_alt_opt;

    auto to_wind_opt = read_value<double>(data, offset);
    if (!to_wind_opt) return std::nullopt;
    perf.takeoff.wind_component_kts = *to_wind_opt;

    // Landing performance
    auto vref_opt = read_value<double>(data, offset);
    if (!vref_opt) return std::nullopt;
    perf.landing.vref_speed_kts = *vref_opt;

    auto vapp_opt = read_value<double>(data, offset);
    if (!vapp_opt) return std::nullopt;
    perf.landing.vapp_speed_kts = *vapp_opt;

    auto ld_opt = read_value<double>(data, offset);
    if (!ld_opt) return std::nullopt;
    perf.landing.landing_distance_m = *ld_opt;

    auto ga_gradient_opt = read_value<double>(data, offset);
    if (!ga_gradient_opt) return std::nullopt;
    perf.landing.go_around_climb_gradient_percent = *ga_gradient_opt;

    auto ldg_rwy_opt = read_string(data, offset);
    if (!ldg_rwy_opt) return std::nullopt;
    perf.landing.runway_condition = *ldg_rwy_opt;

    auto ldg_temp_opt = read_value<double>(data, offset);
    if (!ldg_temp_opt) return std::nullopt;
    perf.landing.temperature_c = *ldg_temp_opt;

    auto ldg_alt_opt = read_value<double>(data, offset);
    if (!ldg_alt_opt) return std::nullopt;
    perf.landing.pressure_altitude_ft = *ldg_alt_opt;

    auto ldg_wind_opt = read_value<double>(data, offset);
    if (!ldg_wind_opt) return std::nullopt;
    perf.landing.wind_component_kts = *ldg_wind_opt;

    // Cruise performance
    auto opt_alt_opt = read_value<double>(data, offset);
    if (!opt_alt_opt) return std::nullopt;
    perf.cruise.optimal_altitude_ft = *opt_alt_opt;

    auto opt_mach_opt = read_value<double>(data, offset);
    if (!opt_mach_opt) return std::nullopt;
    perf.cruise.optimal_mach = *opt_mach_opt;

    auto fuel_burn_opt = read_value<double>(data, offset);
    if (!fuel_burn_opt) return std::nullopt;
    perf.cruise.fuel_burn_kg_per_hr = *fuel_burn_opt;

    auto tas_opt = read_value<double>(data, offset);
    if (!tas_opt) return std::nullopt;
    perf.cruise.true_airspeed_kts = *tas_opt;

    auto range_opt = read_value<double>(data, offset);
    if (!range_opt) return std::nullopt;
    perf.cruise.specific_range_nm_per_kg = *range_opt;

    return perf;
}

// Explicit template instantiations
template void DataSerializer::write_value<uint8_t>(std::vector<uint8_t>&, uint8_t);
template void DataSerializer::write_value<uint16_t>(std::vector<uint8_t>&, uint16_t);
template void DataSerializer::write_value<uint32_t>(std::vector<uint8_t>&, uint32_t);
template void DataSerializer::write_value<int32_t>(std::vector<uint8_t>&, int32_t);
template void DataSerializer::write_value<uint64_t>(std::vector<uint8_t>&, uint64_t);
template void DataSerializer::write_value<int64_t>(std::vector<uint8_t>&, int64_t);
template void DataSerializer::write_value<float>(std::vector<uint8_t>&, float);
template void DataSerializer::write_value<double>(std::vector<uint8_t>&, double);
template void DataSerializer::write_value<bool>(std::vector<uint8_t>&, bool);

template std::optional<uint8_t> DataSerializer::read_value<uint8_t>(const std::vector<uint8_t>&, size_t&);
template std::optional<uint16_t> DataSerializer::read_value<uint16_t>(const std::vector<uint8_t>&, size_t&);
template std::optional<uint32_t> DataSerializer::read_value<uint32_t>(const std::vector<uint8_t>&, size_t&);
template std::optional<int32_t> DataSerializer::read_value<int32_t>(const std::vector<uint8_t>&, size_t&);
template std::optional<uint64_t> DataSerializer::read_value<uint64_t>(const std::vector<uint8_t>&, size_t&);
template std::optional<int64_t> DataSerializer::read_value<int64_t>(const std::vector<uint8_t>&, size_t&);
template std::optional<float> DataSerializer::read_value<float>(const std::vector<uint8_t>&, size_t&);
template std::optional<double> DataSerializer::read_value<double>(const std::vector<uint8_t>&, size_t&);
template std::optional<bool> DataSerializer::read_value<bool>(const std::vector<uint8_t>&, size_t&);

}  // namespace efb_protocol
}  // namespace avionics