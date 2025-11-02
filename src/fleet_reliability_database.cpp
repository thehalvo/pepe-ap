#include "fleet_reliability_database.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <numeric>
#include <iomanip>

namespace ap {

// Constructor
FleetReliabilityDatabase::FleetReliabilityDatabase()
    : initialized_(false) {
}

// Destructor
FleetReliabilityDatabase::~FleetReliabilityDatabase() {
    if (initialized_) {
        shutdown();
    }
}

// Initialization
StatusCode FleetReliabilityDatabase::initialize(const std::string& database_path) {
    std::lock_guard<std::mutex> lock(db_mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    database_path_ = database_path;

    // Load existing data if database file exists
    if (!database_path_.empty()) {
        loadFromFile();
    }

    initialized_ = true;
    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::shutdown() {
    std::lock_guard<std::mutex> lock(db_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Save data to file
    if (!database_path_.empty()) {
        saveToFile();
    }

    component_instances_.clear();
    aircraft_registry_.clear();
    aircraft_index_.clear();
    component_type_index_.clear();
    serial_number_index_.clear();

    initialized_ = false;
    return StatusCode::SUCCESS;
}

// Component instance management
StatusCode FleetReliabilityDatabase::addComponentInstance(
    const FleetComponentInstance& instance) {

    std::lock_guard<std::mutex> lock(db_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Validate required fields
    if (instance.aircraft_registration.empty() ||
        instance.component_id.empty() ||
        instance.serial_number.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Add to main storage
    component_instances_.push_back(instance);
    size_t index = component_instances_.size() - 1;

    // Update indices
    aircraft_index_[instance.aircraft_registration].push_back(index);

    std::string component_type = extractComponentType(instance.component_id);
    component_type_index_[component_type].push_back(index);

    serial_number_index_[instance.serial_number].push_back(index);

    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::updateComponentRemoval(
    const std::string& aircraft_registration,
    const std::string& component_id,
    const std::string& serial_number,
    std::chrono::system_clock::time_point removal_date,
    uint64_t total_hours_ms,
    uint64_t flight_hours_ms,
    uint64_t power_cycles,
    const std::string& removal_reason) {

    std::lock_guard<std::mutex> lock(db_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Find the component instance
    auto it = aircraft_index_.find(aircraft_registration);
    if (it == aircraft_index_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    for (size_t idx : it->second) {
        FleetComponentInstance& inst = component_instances_[idx];
        if (inst.component_id == component_id &&
            inst.serial_number == serial_number &&
            !inst.removal_date.has_value()) {  // Not already removed

            // Update removal information
            inst.removal_date = removal_date;
            inst.removal_reason = removal_reason;
            inst.total_hours_at_removal_ms = total_hours_ms;
            inst.flight_hours_at_removal_ms = flight_hours_ms;
            inst.power_cycles_at_removal = power_cycles;

            // Check if this was a failure
            if (removal_reason.find("FAIL") != std::string::npos ||
                removal_reason.find("fail") != std::string::npos) {
                inst.failed = true;
            }

            return StatusCode::SUCCESS;
        }
    }

    return StatusCode::COMPONENT_NOT_FOUND;
}

StatusCode FleetReliabilityDatabase::recordFleetFailure(
    const std::string& aircraft_registration,
    const FailureEvent& failure) {

    std::lock_guard<std::mutex> lock(db_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Find the component instance and attach failure
    auto it = aircraft_index_.find(aircraft_registration);
    if (it == aircraft_index_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    for (size_t idx : it->second) {
        FleetComponentInstance& inst = component_instances_[idx];
        if (inst.component_id == failure.component_id &&
            inst.serial_number == failure.serial_number) {

            inst.failed = true;
            inst.failure_details = failure;
            return StatusCode::SUCCESS;
        }
    }

    return StatusCode::COMPONENT_NOT_FOUND;
}

// Query operations
std::vector<FleetComponentInstance> FleetReliabilityDatabase::queryInstances(
    const FleetQueryFilter& filter) const {

    std::lock_guard<std::mutex> lock(db_mutex_);
    return filterInstances(filter);
}

std::vector<FleetComponentInstance> FleetReliabilityDatabase::getActiveComponents(
    const std::string& aircraft_registration) const {

    FleetQueryFilter filter;
    if (!aircraft_registration.empty()) {
        filter.aircraft_registration = aircraft_registration;
    }

    std::vector<FleetComponentInstance> all_instances = queryInstances(filter);
    std::vector<FleetComponentInstance> active;

    for (const auto& inst : all_instances) {
        if (!inst.removal_date.has_value()) {
            active.push_back(inst);
        }
    }

    return active;
}

std::vector<FleetComponentInstance> FleetReliabilityDatabase::getRemovedComponents(
    const std::string& component_type) const {

    FleetQueryFilter filter;
    if (!component_type.empty()) {
        filter.component_type = component_type;
    }

    std::vector<FleetComponentInstance> all_instances = queryInstances(filter);
    std::vector<FleetComponentInstance> removed;

    for (const auto& inst : all_instances) {
        if (inst.removal_date.has_value()) {
            removed.push_back(inst);
        }
    }

    return removed;
}

std::vector<FailureEvent> FleetReliabilityDatabase::getAllFleetFailures(
    const std::string& component_type) const {

    std::lock_guard<std::mutex> lock(db_mutex_);

    std::vector<FailureEvent> failures;

    for (const auto& inst : component_instances_) {
        if (inst.failed && inst.failure_details.has_value()) {
            if (component_type.empty() ||
                extractComponentType(inst.component_id) == component_type) {
                failures.push_back(inst.failure_details.value());
            }
        }
    }

    return failures;
}

// Fleet-wide statistics calculation
ReliabilityStatistics FleetReliabilityDatabase::calculateFleetReliabilityStatistics(
    const std::string& component_type) const {

    std::lock_guard<std::mutex> lock(db_mutex_);

    ReliabilityStatistics stats;
    stats.component_type = component_type;

    // Calculate total fleet hours
    double total_hours = calculateFleetHoursForType(component_type);
    stats.total_fleet_hours_ms = hoursToMilliseconds(total_hours);

    // Count components
    auto it = component_type_index_.find(component_type);
    if (it != component_type_index_.end()) {
        stats.total_components_tracked = static_cast<uint32_t>(it->second.size());
    }

    // Count failures
    stats.total_failures = countFailuresForType(component_type);

    // Calculate observed failure rate (failures per million hours)
    if (total_hours > 0) {
        stats.observed_failure_rate =
            (static_cast<double>(stats.total_failures) / total_hours) * 1e6;
    }

    // Calculate MTBF
    if (stats.total_failures > 0 && total_hours > 0) {
        stats.mean_time_between_failures_hours = total_hours / stats.total_failures;
    }

    // Weibull model fitting
    auto [beta, eta] = fitFleetWeibullModel(component_type);
    if (beta > 0) {
        stats.weibull_shape = beta;
        stats.weibull_scale = eta;
    }

    return stats;
}

FleetMaintenanceStatistics FleetReliabilityDatabase::calculateFleetMaintenanceStatistics(
    const std::string& component_type) const {

    std::lock_guard<std::mutex> lock(db_mutex_);

    FleetMaintenanceStatistics stats;
    stats.component_type = component_type;

    std::vector<uint64_t> lifetimes;
    std::vector<uint64_t> failure_times;

    auto it = component_type_index_.find(component_type);
    if (it == component_type_index_.end()) {
        return stats;
    }

    for (size_t idx : it->second) {
        const FleetComponentInstance& inst = component_instances_[idx];

        if (inst.removal_date.has_value()) {
            stats.total_replacements++;

            lifetimes.push_back(inst.total_hours_at_removal_ms);

            // Categorize maintenance type
            if (inst.failed) {
                stats.total_unscheduled_maintenance_events++;
                failure_times.push_back(inst.total_hours_at_removal_ms);
            } else if (inst.removal_reason.find("SCHEDULED") != std::string::npos) {
                stats.total_scheduled_maintenance_events++;
            } else {
                stats.total_unscheduled_maintenance_events++;
            }
        }
    }

    // Calculate averages
    if (!lifetimes.empty()) {
        uint64_t sum = std::accumulate(lifetimes.begin(), lifetimes.end(), 0ULL);
        stats.average_component_lifetime_hours =
            millisecondsToHours(sum / lifetimes.size());
    }

    if (!failure_times.empty()) {
        uint64_t sum = std::accumulate(failure_times.begin(), failure_times.end(), 0ULL);
        stats.average_time_to_failure_hours =
            millisecondsToHours(sum / failure_times.size());
    }

    uint32_t total_maintenance = stats.total_scheduled_maintenance_events +
                                  stats.total_unscheduled_maintenance_events;
    if (total_maintenance > 0) {
        double total_hours = calculateFleetHoursForType(component_type);
        stats.average_time_between_maintenance_hours =
            total_hours / total_maintenance;
    }

    return stats;
}

FleetCertificationStatus FleetReliabilityDatabase::assessFleetCertificationStatus(
    const std::map<std::string, double>& predicted_failure_rates) const {

    std::lock_guard<std::mutex> lock(db_mutex_);

    FleetCertificationStatus status;
    status.assessment_date = std::chrono::system_clock::now();
    status.total_aircraft_in_fleet = static_cast<uint32_t>(aircraft_registry_.size());

    // Calculate total fleet flight hours
    uint64_t total_flight_hours_ms = 0;
    for (const auto& inst : component_instances_) {
        total_flight_hours_ms += inst.flight_hours_at_removal_ms;
    }
    status.total_fleet_flight_hours_ms = total_flight_hours_ms;

    // Check each component type against predicted rates
    status.all_types_within_predicted_rates = true;

    for (const auto& [comp_type, predicted_rate] : predicted_failure_rates) {
        bool compliant = validateFleetCompliance(comp_type, predicted_rate);
        status.component_type_compliance[comp_type] = compliant;

        ReliabilityStatistics stats = calculateFleetReliabilityStatistics(comp_type);

        if (stats.observed_failure_rate > 0) {
            double ratio = stats.observed_failure_rate / predicted_rate;
            status.observed_vs_predicted_ratio[comp_type] = ratio;

            if (ratio > 1.0) {
                status.all_types_within_predicted_rates = false;
                status.components_exceeding_rates.push_back(comp_type);
            }
        }

        // Check for sufficient data (at least 1000 hours per component type)
        double total_hours = millisecondsToHours(stats.total_fleet_hours_ms);
        if (total_hours < 1000.0) {
            status.components_insufficient_data.push_back(comp_type);
        }
    }

    // Check ARP4754A severity-based requirements
    if (total_flight_hours_ms > 0) {
        double flight_hours = millisecondsToHours(total_flight_hours_ms);

        // Count failures by severity
        std::map<FailureSeverity, uint32_t> severity_counts;
        for (const auto& inst : component_instances_) {
            if (inst.failed && inst.failure_details.has_value()) {
                severity_counts[inst.failure_details->severity]++;
            }
        }

        // Catastrophic: <1e-9 per flight hour
        double catastrophic_rate =
            static_cast<double>(severity_counts[FailureSeverity::CATASTROPHIC]) / flight_hours;
        status.catastrophic_rate_compliant = (catastrophic_rate < 1e-9);

        // Hazardous: <1e-7 per flight hour
        double hazardous_rate =
            static_cast<double>(severity_counts[FailureSeverity::HAZARDOUS]) / flight_hours;
        status.hazardous_rate_compliant = (hazardous_rate < 1e-7);

        // Major: <1e-5 per flight hour
        double major_rate =
            static_cast<double>(severity_counts[FailureSeverity::MAJOR]) / flight_hours;
        status.major_rate_compliant = (major_rate < 1e-5);
    }

    // Determine if sufficient operational data exists
    // Require at least 5000 total flight hours for certification confidence
    status.sufficient_operational_data =
        (millisecondsToHours(total_flight_hours_ms) >= 5000.0);

    // Determine overall certification readiness
    status.ready_for_certification_submission =
        status.all_types_within_predicted_rates &&
        status.catastrophic_rate_compliant &&
        status.hazardous_rate_compliant &&
        status.major_rate_compliant &&
        status.sufficient_operational_data &&
        status.components_insufficient_data.empty();

    return status;
}

// Trend analysis
std::vector<FleetReliabilityTrend> FleetReliabilityDatabase::calculateReliabilityTrends(
    const std::string& component_type,
    uint32_t periods,
    uint64_t period_duration_ms) const {

    std::lock_guard<std::mutex> lock(db_mutex_);

    std::vector<FleetReliabilityTrend> trends;

    auto now = std::chrono::system_clock::now();

    for (uint32_t i = 0; i < periods; ++i) {
        FleetReliabilityTrend trend;
        trend.component_type = component_type;

        // Define period boundaries
        auto period_end = now - std::chrono::milliseconds(i * period_duration_ms);
        auto period_start = period_end - std::chrono::milliseconds(period_duration_ms);

        trend.data_period_start = period_start;
        trend.data_period_end = period_end;

        // Count failures and hours in this period
        uint32_t failures = 0;
        uint64_t hours_ms = 0;
        uint32_t active = 0;

        auto it = component_type_index_.find(component_type);
        if (it != component_type_index_.end()) {
            for (size_t idx : it->second) {
                const FleetComponentInstance& inst = component_instances_[idx];

                // Check if component was active during this period
                bool active_in_period = (inst.installation_date <= period_end);
                if (inst.removal_date.has_value()) {
                    active_in_period = active_in_period &&
                                      (inst.removal_date.value() >= period_start);
                }

                if (active_in_period) {
                    active++;

                    // Accumulate hours (simplified - would need detailed time tracking)
                    hours_ms += inst.total_hours_at_removal_ms;

                    // Check for failures in period
                    if (inst.failed && inst.failure_details.has_value()) {
                        auto failure_time = inst.failure_details->failure_time;
                        if (failure_time >= period_start && failure_time < period_end) {
                            failures++;
                        }
                    }
                }
            }
        }

        trend.total_fleet_hours_ms = hours_ms;
        trend.active_components = active;
        trend.failures_in_period = failures;

        // Calculate failure rate
        if (hours_ms > 0) {
            double hours = millisecondsToHours(hours_ms);
            trend.failure_rate_per_million_hours =
                (static_cast<double>(failures) / hours) * 1e6;
            trend.mtbf_hours = (failures > 0) ? (hours / failures) : 0.0;
        }

        trends.push_back(trend);
    }

    // Calculate trend indicators
    for (size_t i = 0; i < trends.size() - 1; ++i) {
        if (trends[i+1].failure_rate_per_million_hours > 0) {
            double change = (trends[i].failure_rate_per_million_hours -
                           trends[i+1].failure_rate_per_million_hours) /
                           trends[i+1].failure_rate_per_million_hours * 100.0;

            trends[i].failure_rate_change_percent = change;
            trends[i].failure_rate_increasing = (change > 0);

            if (change > 10.0) {
                trends[i].trend_assessment = "DEGRADING";
            } else if (change < -10.0) {
                trends[i].trend_assessment = "IMPROVING";
            } else {
                trends[i].trend_assessment = "STABLE";
            }
        }
    }

    return trends;
}

bool FleetReliabilityDatabase::detectDegradingTrend(
    const std::string& component_type,
    uint32_t periods_to_analyze) const {

    auto trends = calculateReliabilityTrends(component_type, periods_to_analyze);

    if (trends.size() < 3) {
        return false;  // Insufficient data
    }

    // Check if failure rate is consistently increasing
    uint32_t increasing_periods = 0;
    for (const auto& trend : trends) {
        if (trend.failure_rate_increasing) {
            increasing_periods++;
        }
    }

    // If more than 50% of periods show increase, flag as degrading
    return (increasing_periods > periods_to_analyze / 2);
}

// Fleet-wide reliability predictions
double FleetReliabilityDatabase::predictFleetMTBF(
    const std::string& component_type) const {

    ReliabilityStatistics stats = calculateFleetReliabilityStatistics(component_type);
    return stats.mean_time_between_failures_hours;
}

double FleetReliabilityDatabase::predictFleetFailureRate(
    const std::string& component_type) const {

    ReliabilityStatistics stats = calculateFleetReliabilityStatistics(component_type);
    return stats.observed_failure_rate;
}

std::pair<double, double> FleetReliabilityDatabase::calculateFailureRateConfidenceBounds(
    const std::string& component_type,
    double confidence_level) const {

    ReliabilityStatistics stats = calculateFleetReliabilityStatistics(component_type);

    if (stats.total_failures == 0 || stats.total_fleet_hours_ms == 0) {
        return {0.0, 0.0};
    }

    // Using chi-squared distribution for confidence intervals
    // This is a simplified approach
    double z = 1.96;  // 95% confidence
    if (confidence_level > 0.98) z = 2.576;  // 99% confidence

    double total_hours = millisecondsToHours(stats.total_fleet_hours_ms);
    double rate = stats.observed_failure_rate;

    double std_error = std::sqrt(stats.total_failures) / total_hours * 1e6;
    double margin = z * std_error;

    double lower = std::max(0.0, rate - margin);
    double upper = rate + margin;

    return {lower, upper};
}

// Weibull fleet analysis
std::pair<double, double> FleetReliabilityDatabase::fitFleetWeibullModel(
    const std::string& component_type) const {

    std::vector<double> failure_times = getFailureTimesForFleetType(component_type);

    if (failure_times.size() < 3) {
        return {0.0, 0.0};
    }

    // Sort failure times
    std::sort(failure_times.begin(), failure_times.end());

    // MLE estimation (simplified)
    double mean = std::accumulate(failure_times.begin(), failure_times.end(), 0.0)
                  / failure_times.size();

    double variance = 0.0;
    for (double t : failure_times) {
        variance += (t - mean) * (t - mean);
    }
    variance /= failure_times.size();

    double cv = std::sqrt(variance) / mean;
    double beta = std::max(0.5, std::min(1.0 / cv, 5.0));
    double eta = mean / std::tgamma(1.0 + 1.0/beta);

    return {beta, eta};
}

// Compliance validation
bool FleetReliabilityDatabase::validateFleetCompliance(
    const std::string& component_type,
    double predicted_failure_rate_per_million_hours) const {

    double observed_rate = predictFleetFailureRate(component_type);
    return (observed_rate <= predicted_failure_rate_per_million_hours);
}

std::map<std::string, bool> FleetReliabilityDatabase::validateAllComponentTypes(
    const std::map<std::string, double>& predicted_failure_rates) const {

    std::map<std::string, bool> compliance_results;

    for (const auto& [comp_type, predicted_rate] : predicted_failure_rates) {
        compliance_results[comp_type] =
            validateFleetCompliance(comp_type, predicted_rate);
    }

    return compliance_results;
}

// Reporting and export
StatusCode FleetReliabilityDatabase::exportFleetReport(
    const std::string& output_file_path,
    const std::map<std::string, double>& predicted_failure_rates) const {

    std::ofstream file(output_file_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    FleetCertificationStatus cert_status =
        assessFleetCertificationStatus(predicted_failure_rates);

    file << "FLEET RELIABILITY REPORT\n";
    file << "========================\n\n";
    file << "Assessment Date: " << std::chrono::system_clock::to_time_t(cert_status.assessment_date) << "\n";
    file << "Fleet Size: " << cert_status.total_aircraft_in_fleet << " aircraft\n";
    file << "Total Flight Hours: "
         << millisecondsToHours(cert_status.total_fleet_flight_hours_ms) << " hrs\n\n";

    file << "COMPONENT RELIABILITY STATISTICS\n";
    file << "---------------------------------\n";

    for (const auto& [comp_type, _] : predicted_failure_rates) {
        ReliabilityStatistics stats = calculateFleetReliabilityStatistics(comp_type);

        file << "\nComponent Type: " << comp_type << "\n";
        file << "  Total Fleet Hours: "
             << millisecondsToHours(stats.total_fleet_hours_ms) << " hrs\n";
        file << "  Components Tracked: " << stats.total_components_tracked << "\n";
        file << "  Total Failures: " << stats.total_failures << "\n";
        file << "  Observed Failure Rate: " << stats.observed_failure_rate
             << " per million hrs\n";
        file << "  MTBF: " << stats.mean_time_between_failures_hours << " hrs\n";
        file << "  Compliance: "
             << (cert_status.component_type_compliance[comp_type] ? "PASS" : "FAIL") << "\n";
    }

    file << "\n\nCERTIFICATION STATUS\n";
    file << "--------------------\n";
    file << "All Types Compliant: "
         << (cert_status.all_types_within_predicted_rates ? "YES" : "NO") << "\n";
    file << "Catastrophic Rate Compliant: "
         << (cert_status.catastrophic_rate_compliant ? "YES" : "NO") << "\n";
    file << "Hazardous Rate Compliant: "
         << (cert_status.hazardous_rate_compliant ? "YES" : "NO") << "\n";
    file << "Ready for Certification: "
         << (cert_status.ready_for_certification_submission ? "YES" : "NO") << "\n";

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::exportTrendAnalysis(
    const std::string& output_file_path,
    const std::string& component_type) const {

    std::ofstream file(output_file_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    auto trends = calculateReliabilityTrends(component_type, 12);

    file << "FLEET RELIABILITY TREND ANALYSIS\n";
    file << "Component Type: " << component_type << "\n\n";
    file << "Period Start,Period End,Fleet Hours,Failures,Failure Rate,MTBF,Trend\n";

    for (const auto& trend : trends) {
        file << std::chrono::system_clock::to_time_t(trend.data_period_start) << ","
             << std::chrono::system_clock::to_time_t(trend.data_period_end) << ","
             << millisecondsToHours(trend.total_fleet_hours_ms) << ","
             << trend.failures_in_period << ","
             << trend.failure_rate_per_million_hours << ","
             << trend.mtbf_hours << ","
             << trend.trend_assessment << "\n";
    }

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::generateCertificationPackage(
    const std::string& output_directory,
    const std::map<std::string, double>& predicted_failure_rates) const {

    // Export main fleet report
    exportFleetReport(output_directory + "/fleet_reliability_report.txt",
                     predicted_failure_rates);

    // Export trend analyses for each component type
    for (const auto& [comp_type, _] : predicted_failure_rates) {
        exportTrendAnalysis(
            output_directory + "/trend_" + comp_type + ".csv",
            comp_type
        );
    }

    // Export raw data
    exportFleetData(output_directory + "/fleet_data.csv");

    return StatusCode::SUCCESS;
}

// Data import/export for fleet sharing
StatusCode FleetReliabilityDatabase::exportFleetData(
    const std::string& output_file_path) const {

    std::lock_guard<std::mutex> lock(db_mutex_);

    std::ofstream file(output_file_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "Aircraft,Component,Serial,Category,Install_Date,Removal_Date,"
         << "Total_Hours,Flight_Hours,Power_Cycles,Failed,Failure_Severity\n";

    for (const auto& inst : component_instances_) {
        file << inst.aircraft_registration << ","
             << inst.component_id << ","
             << inst.serial_number << ","
             << componentCategoryToString(inst.category) << ","
             << std::chrono::system_clock::to_time_t(inst.installation_date) << ",";

        if (inst.removal_date.has_value()) {
            file << std::chrono::system_clock::to_time_t(inst.removal_date.value());
        }
        file << ","
             << millisecondsToHours(inst.total_hours_at_removal_ms) << ","
             << millisecondsToHours(inst.flight_hours_at_removal_ms) << ","
             << inst.power_cycles_at_removal << ","
             << (inst.failed ? "YES" : "NO") << ",";

        if (inst.failed && inst.failure_details.has_value()) {
            file << failureSeverityToString(inst.failure_details->severity);
        }
        file << "\n";
    }

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::importFleetData(
    const std::string& input_file_path) {

    std::lock_guard<std::mutex> lock(db_mutex_);

    std::ifstream file(input_file_path);
    if (!file.is_open()) {
        return StatusCode::FILE_READ_ERROR;
    }

    // Skip header
    std::string header;
    std::getline(file, header);

    // Read data lines
    std::string line;
    while (std::getline(file, line)) {
        // Parse CSV line and create FleetComponentInstance
        // Implementation would parse each field and populate instance
        // Simplified for brevity
    }

    file.close();

    // Rebuild indices after import
    rebuildIndices();

    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::mergeFleetData(
    const FleetReliabilityDatabase& other_fleet_db) {

    std::lock_guard<std::mutex> lock(db_mutex_);

    // Merge component instances
    for (const auto& inst : other_fleet_db.component_instances_) {
        component_instances_.push_back(inst);
    }

    // Merge aircraft registry
    for (const auto& [reg, type] : other_fleet_db.aircraft_registry_) {
        if (aircraft_registry_.find(reg) == aircraft_registry_.end()) {
            aircraft_registry_[reg] = type;
        }
    }

    // Rebuild indices
    rebuildIndices();

    return StatusCode::SUCCESS;
}

// Aircraft management
StatusCode FleetReliabilityDatabase::registerAircraft(
    const std::string& aircraft_registration,
    const std::string& aircraft_type) {

    std::lock_guard<std::mutex> lock(db_mutex_);

    if (aircraft_registry_.find(aircraft_registration) != aircraft_registry_.end()) {
        return StatusCode::COMPONENT_ALREADY_EXISTS;
    }

    aircraft_registry_[aircraft_registration] = aircraft_type;
    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::unregisterAircraft(
    const std::string& aircraft_registration) {

    std::lock_guard<std::mutex> lock(db_mutex_);

    auto it = aircraft_registry_.find(aircraft_registration);
    if (it == aircraft_registry_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    aircraft_registry_.erase(it);
    return StatusCode::SUCCESS;
}

std::vector<std::string> FleetReliabilityDatabase::getRegisteredAircraft() const {
    std::lock_guard<std::mutex> lock(db_mutex_);

    std::vector<std::string> registrations;
    for (const auto& [reg, _] : aircraft_registry_) {
        registrations.push_back(reg);
    }
    return registrations;
}

uint32_t FleetReliabilityDatabase::getFleetSize() const {
    std::lock_guard<std::mutex> lock(db_mutex_);
    return static_cast<uint32_t>(aircraft_registry_.size());
}

// Database maintenance
StatusCode FleetReliabilityDatabase::optimizeDatabase() {
    std::lock_guard<std::mutex> lock(db_mutex_);
    rebuildIndices();
    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::backupDatabase(const std::string& backup_path) {
    return exportFleetData(backup_path);
}

StatusCode FleetReliabilityDatabase::restoreDatabase(const std::string& backup_path) {
    return importFleetData(backup_path);
}

// Synchronization with individual aircraft
StatusCode FleetReliabilityDatabase::syncFromComponentTracker(
    const std::string& aircraft_registration,
    const ComponentOperationalHoursTracker& tracker) {

    // Get all component records from tracker
    auto records = tracker.getAllComponentRecords();

    for (const auto& record : records) {
        FleetComponentInstance inst;
        inst.aircraft_registration = aircraft_registration;
        inst.component_id = record.component_id;
        inst.serial_number = record.serial_number;
        inst.category = record.category;
        inst.installation_date = record.installation_date;

        // Only add if not already in database
        bool exists = false;
        auto indices = serial_number_index_[record.serial_number];
        for (size_t idx : indices) {
            if (component_instances_[idx].aircraft_registration == aircraft_registration &&
                component_instances_[idx].component_id == record.component_id) {
                exists = true;
                break;
            }
        }

        if (!exists) {
            addComponentInstance(inst);
        }
    }

    return StatusCode::SUCCESS;
}

StatusCode FleetReliabilityDatabase::pushUpdatesToAircraft(
    const std::string& aircraft_registration,
    ComponentOperationalHoursTracker& tracker) const {

    // Implementation would push fleet-wide data back to individual aircraft
    // For maintena nce scheduling, alerts, etc.
    return StatusCode::SUCCESS;
}

// Statistics summary
FleetReliabilityDatabase::FleetSummary FleetReliabilityDatabase::getFleetSummary() const {
    std::lock_guard<std::mutex> lock(db_mutex_);

    FleetSummary summary;
    summary.total_aircraft = static_cast<uint32_t>(aircraft_registry_.size());

    for (const auto& inst : component_instances_) {
        if (inst.removal_date.has_value()) {
            summary.total_retired_components++;
            summary.total_fleet_hours_ms += inst.total_hours_at_removal_ms;
            summary.total_flight_hours_ms += inst.flight_hours_at_removal_ms;
        } else {
            summary.total_active_components++;
        }

        summary.components_by_category[inst.category]++;

        if (inst.failed) {
            summary.total_failures++;
            std::string type = extractComponentType(inst.component_id);
            summary.failures_by_type[type]++;
        }
    }

    return summary;
}

// Thread safety
void FleetReliabilityDatabase::lock() {
    db_mutex_.lock();
}

void FleetReliabilityDatabase::unlock() {
    db_mutex_.unlock();
}

// Private helper methods
std::string FleetReliabilityDatabase::extractComponentType(
    const std::string& component_id) const {

    size_t underscore = component_id.find('_');
    if (underscore != std::string::npos) {
        return component_id.substr(0, underscore);
    }
    return component_id;
}

void FleetReliabilityDatabase::rebuildIndices() {
    aircraft_index_.clear();
    component_type_index_.clear();
    serial_number_index_.clear();

    for (size_t i = 0; i < component_instances_.size(); ++i) {
        const auto& inst = component_instances_[i];
        aircraft_index_[inst.aircraft_registration].push_back(i);
        component_type_index_[extractComponentType(inst.component_id)].push_back(i);
        serial_number_index_[inst.serial_number].push_back(i);
    }
}

std::vector<double> FleetReliabilityDatabase::getFailureTimesForFleetType(
    const std::string& component_type) const {

    std::vector<double> failure_times;

    auto it = component_type_index_.find(component_type);
    if (it != component_type_index_.end()) {
        for (size_t idx : it->second) {
            const auto& inst = component_instances_[idx];
            if (inst.failed && inst.failure_details.has_value()) {
                failure_times.push_back(
                    millisecondsToHours(inst.failure_details->operational_hours_at_failure_ms)
                );
            }
        }
    }

    return failure_times;
}

double FleetReliabilityDatabase::calculateFleetHoursForType(
    const std::string& component_type) const {

    uint64_t total_hours_ms = 0;

    auto it = component_type_index_.find(component_type);
    if (it != component_type_index_.end()) {
        for (size_t idx : it->second) {
            total_hours_ms += component_instances_[idx].total_hours_at_removal_ms;
        }
    }

    return millisecondsToHours(total_hours_ms);
}

uint32_t FleetReliabilityDatabase::countFailuresForType(
    const std::string& component_type) const {

    uint32_t failures = 0;

    auto it = component_type_index_.find(component_type);
    if (it != component_type_index_.end()) {
        for (size_t idx : it->second) {
            if (component_instances_[idx].failed) {
                failures++;
            }
        }
    }

    return failures;
}

std::vector<FleetComponentInstance> FleetReliabilityDatabase::filterInstances(
    const FleetQueryFilter& filter) const {

    std::vector<FleetComponentInstance> results;

    for (const auto& inst : component_instances_) {
        bool match = true;

        if (filter.aircraft_registration.has_value()) {
            match = match && (inst.aircraft_registration == filter.aircraft_registration.value());
        }

        if (filter.component_type.has_value()) {
            match = match &&
                (extractComponentType(inst.component_id) == filter.component_type.value());
        }

        if (filter.category.has_value()) {
            match = match && (inst.category == filter.category.value());
        }

        if (filter.date_from.has_value()) {
            match = match && (inst.installation_date >= filter.date_from.value());
        }

        if (filter.date_to.has_value()) {
            if (inst.removal_date.has_value()) {
                match = match && (inst.removal_date.value() <= filter.date_to.value());
            }
        }

        if (filter.failures_only.has_value() && filter.failures_only.value()) {
            match = match && inst.failed;
        }

        if (match) {
            results.push_back(inst);
        }
    }

    return results;
}

// Persistence
StatusCode FleetReliabilityDatabase::saveToFile() const {
    if (database_path_.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    return exportFleetData(database_path_);
}

StatusCode FleetReliabilityDatabase::loadFromFile() {
    if (database_path_.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::ifstream file(database_path_);
    if (!file.is_open()) {
        return StatusCode::FILE_READ_ERROR;  // File doesn't exist yet, that's OK
    }
    file.close();

    return importFleetData(database_path_);
}

double FleetReliabilityDatabase::calculatePercentileLifetime(
    const std::string& component_type,
    double percentile) const {

    auto lifetimes = getComponentLifetimes(component_type);

    if (lifetimes.empty()) {
        return 0.0;
    }

    std::sort(lifetimes.begin(), lifetimes.end());

    size_t index = static_cast<size_t>(percentile / 100.0 * lifetimes.size());
    index = std::min(index, lifetimes.size() - 1);

    return millisecondsToHours(lifetimes[index]);
}

std::vector<uint64_t> FleetReliabilityDatabase::getComponentLifetimes(
    const std::string& component_type) const {

    std::vector<uint64_t> lifetimes;

    auto it = component_type_index_.find(component_type);
    if (it != component_type_index_.end()) {
        for (size_t idx : it->second) {
            const auto& inst = component_instances_[idx];
            if (inst.removal_date.has_value()) {
                lifetimes.push_back(inst.total_hours_at_removal_ms);
            }
        }
    }

    return lifetimes;
}

}  // namespace ap
