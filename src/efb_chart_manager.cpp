#include "efb_chart_manager.h"
#include <fstream>
#include <algorithm>
#include <chrono>
#include <openssl/sha.h>

namespace avionics {

EFBChartManager::EFBChartManager(const CacheConfig& config)
    : config_(config) {

    ensure_cache_directory();

    // Start cleanup thread
    cleanup_thread_ = std::thread(&EFBChartManager::cleanup_loop, this);
}

EFBChartManager::~EFBChartManager() {
    should_stop_ = true;
    if (cleanup_thread_.joinable()) {
        cleanup_thread_.join();
    }
}

std::optional<ChartData> EFBChartManager::get_chart(const std::string& chart_id) {
    // Update access statistics
    update_access_stats(chart_id);

    // Check cache first
    {
        std::shared_lock<std::shared_mutex> lock(cache_mutex_);
        if (cached_chart_ids_.find(chart_id) != cached_chart_ids_.end()) {
            ChartData chart;
            if (load_chart_from_cache(chart_id, chart)) {
                std::lock_guard<std::mutex> stats_lock(stats_mutex_);
                statistics_.cache_hits++;
                return chart;
            }
        }
    }

    // Cache miss - request from EFB
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    statistics_.cache_misses++;

    if (efb_interface_) {
        auto chart = efb_interface_->get_chart(chart_id);
        if (chart) {
            // Cache the chart for future use
            cache_chart(chart_id, chart->chart_data);
            return chart;
        }
    }

    return std::nullopt;
}

std::vector<EFBChartManager::ChartMetadata> EFBChartManager::get_charts_for_airport(
    const std::string& airport_icao) {

    std::shared_lock<std::shared_mutex> lock(charts_mutex_);
    std::vector<ChartMetadata> results;

    for (const auto& [id, metadata] : chart_metadata_) {
        if (metadata.airport_icao == airport_icao) {
            results.push_back(metadata);
        }
    }

    // Sort by chart type and procedure name
    std::sort(results.begin(), results.end(),
        [](const ChartMetadata& a, const ChartMetadata& b) {
            if (a.type != b.type) return a.type < b.type;
            return a.procedure_name < b.procedure_name;
        });

    return results;
}

std::vector<EFBChartManager::ChartMetadata> EFBChartManager::get_charts_by_type(ChartType type) {
    std::shared_lock<std::shared_mutex> lock(charts_mutex_);
    std::vector<ChartMetadata> results;

    for (const auto& [id, metadata] : chart_metadata_) {
        if (metadata.type == type) {
            results.push_back(metadata);
        }
    }

    return results;
}

std::vector<EFBChartManager::ChartMetadata> EFBChartManager::search_charts(const std::string& query) {
    std::shared_lock<std::shared_mutex> lock(charts_mutex_);
    std::vector<ChartMetadata> results;

    std::string lower_query = query;
    std::transform(lower_query.begin(), lower_query.end(), lower_query.begin(), ::tolower);

    for (const auto& [id, metadata] : chart_metadata_) {
        std::string searchable = metadata.airport_icao + " " +
                               metadata.procedure_name + " " +
                               metadata.chart_id;
        std::transform(searchable.begin(), searchable.end(), searchable.begin(), ::tolower);

        if (searchable.find(lower_query) != std::string::npos) {
            results.push_back(metadata);
        }
    }

    return results;
}

bool EFBChartManager::add_chart(const ChartData& chart) {
    ChartMetadata metadata;
    metadata.chart_id = chart.chart_id;
    metadata.type = chart.type;
    metadata.airport_icao = chart.airport_icao;
    metadata.procedure_name = chart.procedure_name;
    metadata.effective_date = chart.effective_date;
    metadata.expiration_date = chart.expiration_date;
    metadata.revision = chart.revision;
    metadata.is_georeferenced = chart.georeferenced;
    metadata.file_size = chart.chart_data.size();
    metadata.last_updated = std::chrono::system_clock::now();

    {
        std::unique_lock<std::shared_mutex> lock(charts_mutex_);
        chart_metadata_[chart.chart_id] = metadata;
    }

    // Cache the chart data
    return cache_chart(chart.chart_id, chart.chart_data);
}

bool EFBChartManager::update_chart(const ChartData& chart) {
    // Remove old version if exists
    remove_chart(chart.chart_id);

    // Add new version
    return add_chart(chart);
}

bool EFBChartManager::remove_chart(const std::string& chart_id) {
    // Remove from metadata
    {
        std::unique_lock<std::shared_mutex> lock(charts_mutex_);
        chart_metadata_.erase(chart_id);
    }

    // Remove from cache
    return evict_chart(chart_id);
}

void EFBChartManager::clear_cache() {
    std::unique_lock<std::shared_mutex> cache_lock(cache_mutex_);
    std::unique_lock<std::shared_mutex> charts_lock(charts_mutex_);

    // Remove all cached files
    for (const auto& [chart_id, path] : chart_cache_paths_) {
        try {
            std::filesystem::remove(path);
        } catch (...) {
            // Log error but continue
        }
    }

    cached_chart_ids_.clear();
    chart_cache_paths_.clear();
    current_cache_size_ = 0;

    // Update statistics
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    statistics_.cached_charts = 0;
    statistics_.cache_size_bytes = 0;
}

bool EFBChartManager::cache_chart(const std::string& chart_id,
                                 const std::vector<uint8_t>& data) {
    // Check cache size limits
    if (current_cache_size_ + data.size() > config_.max_cache_size_mb * 1024 * 1024) {
        // Need to evict some charts
        size_t needed_space = data.size();
        auto lru_charts = get_lru_charts(10);  // Get 10 least recently used

        for (const auto& old_chart_id : lru_charts) {
            if (evict_chart(old_chart_id)) {
                if (current_cache_size_ + needed_space <=
                    config_.max_cache_size_mb * 1024 * 1024) {
                    break;
                }
            }
        }
    }

    // Save to cache
    auto cache_path = get_cache_path(chart_id);
    try {
        std::ofstream file(cache_path, std::ios::binary);
        if (!file) return false;

        file.write(reinterpret_cast<const char*>(data.data()), data.size());
        file.close();

        // Update cache tracking
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            cached_chart_ids_.insert(chart_id);
            chart_cache_paths_[chart_id] = cache_path;
            current_cache_size_ += data.size();
        }

        // Update metadata
        {
            std::unique_lock<std::shared_mutex> lock(charts_mutex_);
            if (chart_metadata_.find(chart_id) != chart_metadata_.end()) {
                chart_metadata_[chart_id].is_cached = true;
                chart_metadata_[chart_id].file_path = cache_path.string();
            }
        }

        // Update statistics
        {
            std::lock_guard<std::mutex> stats_lock(stats_mutex_);
            statistics_.cached_charts++;
            statistics_.cache_size_bytes = current_cache_size_;
        }

        return true;

    } catch (const std::exception& e) {
        return false;
    }
}

bool EFBChartManager::evict_chart(const std::string& chart_id) {
    std::unique_lock<std::shared_mutex> lock(cache_mutex_);

    auto it = chart_cache_paths_.find(chart_id);
    if (it == chart_cache_paths_.end()) {
        return false;
    }

    try {
        // Get file size before deletion
        size_t file_size = std::filesystem::file_size(it->second);

        // Delete file
        std::filesystem::remove(it->second);

        // Update tracking
        cached_chart_ids_.erase(chart_id);
        chart_cache_paths_.erase(it);
        current_cache_size_ -= file_size;

        // Update metadata
        {
            std::unique_lock<std::shared_mutex> charts_lock(charts_mutex_);
            if (chart_metadata_.find(chart_id) != chart_metadata_.end()) {
                chart_metadata_[chart_id].is_cached = false;
                chart_metadata_[chart_id].file_path.clear();
            }
        }

        // Update statistics
        {
            std::lock_guard<std::mutex> stats_lock(stats_mutex_);
            statistics_.cached_charts--;
            statistics_.cache_size_bytes = current_cache_size_;
        }

        return true;

    } catch (const std::exception& e) {
        return false;
    }
}

void EFBChartManager::cleanup_expired_charts() {
    auto now = std::chrono::system_clock::now();
    std::vector<std::string> to_remove;

    {
        std::shared_lock<std::shared_mutex> lock(charts_mutex_);
        for (const auto& [id, metadata] : chart_metadata_) {
            if (metadata.expiration_date < now) {
                to_remove.push_back(id);
            }
        }
    }

    // Remove expired charts
    for (const auto& chart_id : to_remove) {
        remove_chart(chart_id);
    }

    // Update statistics
    {
        std::lock_guard<std::mutex> stats_lock(stats_mutex_);
        statistics_.last_cleanup = now;
    }
}

void EFBChartManager::optimize_cache() {
    // Remove least recently used charts if cache is too large
    while (current_cache_size_ > config_.max_cache_size_mb * 1024 * 1024 * 0.9) {
        auto lru_charts = get_lru_charts(1);
        if (lru_charts.empty()) break;
        evict_chart(lru_charts[0]);
    }

    // Clean up expired charts
    cleanup_expired_charts();
}

void EFBChartManager::prefetch_flight_plan_charts(const FlightPlan& plan) {
    if (!efb_interface_) return;

    // Prefetch departure airport charts
    if (config_.preload_departure_arrival) {
        prefetch_airport_charts(plan.departure_airport);
    }

    // Prefetch destination airport charts
    if (config_.preload_departure_arrival) {
        prefetch_airport_charts(plan.destination_airport);
    }

    // Prefetch alternate airport charts
    for (const auto& alternate : plan.alternates) {
        prefetch_airport_charts(alternate);
    }

    // Prefetch enroute charts based on waypoints
    // This would require determining which enroute charts cover the route
}

void EFBChartManager::prefetch_airport_charts(const std::string& airport_icao) {
    if (!efb_interface_) return;

    // Get available charts for this airport
    auto charts = efb_interface_->get_available_charts(airport_icao);

    // Prefetch each chart
    for (const auto& chart : charts) {
        if (!validate_chart_currency(chart.chart_id)) continue;

        // Check if already cached
        {
            std::shared_lock<std::shared_mutex> lock(cache_mutex_);
            if (cached_chart_ids_.find(chart.chart_id) != cached_chart_ids_.end()) {
                continue;
            }
        }

        // Request and cache the chart
        if (auto chart_data = efb_interface_->get_chart(chart.chart_id)) {
            add_chart(*chart_data);
        }
    }
}

void EFBChartManager::prefetch_procedure_charts(const std::string& airport_icao,
                                               const std::string& procedure_name) {
    if (!efb_interface_) return;

    auto charts = get_charts_for_airport(airport_icao);

    for (const auto& metadata : charts) {
        if (metadata.procedure_name == procedure_name) {
            // Get and cache the chart if not already cached
            if (!metadata.is_cached) {
                get_chart(metadata.chart_id);  // This will cache it
            }
        }
    }
}

bool EFBChartManager::validate_chart_currency(const std::string& chart_id) const {
    std::shared_lock<std::shared_mutex> lock(charts_mutex_);

    auto it = chart_metadata_.find(chart_id);
    if (it == chart_metadata_.end()) {
        return false;
    }

    auto now = std::chrono::system_clock::now();
    return it->second.effective_date <= now && it->second.expiration_date >= now;
}

bool EFBChartManager::validate_chart_integrity(const std::string& chart_id) const {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);

    auto it = chart_cache_paths_.find(chart_id);
    if (it == chart_cache_paths_.end()) {
        return false;
    }

    // Verify file exists and is readable
    try {
        return std::filesystem::exists(it->second) &&
               std::filesystem::file_size(it->second) > 0;
    } catch (...) {
        return false;
    }
}

std::vector<std::string> EFBChartManager::get_expired_charts() const {
    std::shared_lock<std::shared_mutex> lock(charts_mutex_);
    std::vector<std::string> expired;

    auto now = std::chrono::system_clock::now();
    for (const auto& [id, metadata] : chart_metadata_) {
        if (metadata.expiration_date < now) {
            expired.push_back(id);
        }
    }

    return expired;
}

std::vector<std::string> EFBChartManager::get_expiring_soon_charts(
    std::chrono::hours window) const {

    std::shared_lock<std::shared_mutex> lock(charts_mutex_);
    std::vector<std::string> expiring;

    auto threshold = std::chrono::system_clock::now() + window;
    for (const auto& [id, metadata] : chart_metadata_) {
        if (metadata.expiration_date < threshold) {
            expiring.push_back(id);
        }
    }

    return expiring;
}

EFBChartManager::CacheStatistics EFBChartManager::get_statistics() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);

    // Calculate hit rate
    if (statistics_.cache_hits + statistics_.cache_misses > 0) {
        statistics_.hit_rate = static_cast<double>(statistics_.cache_hits) /
            (statistics_.cache_hits + statistics_.cache_misses);
    }

    return statistics_;
}

void EFBChartManager::reset_statistics() {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    statistics_ = CacheStatistics{};
    statistics_.total_charts = chart_metadata_.size();
    statistics_.cached_charts = cached_chart_ids_.size();
    statistics_.cache_size_bytes = current_cache_size_;
}

void EFBChartManager::update_config(const CacheConfig& config) {
    config_ = config;
    ensure_cache_directory();
}

void EFBChartManager::set_efb_interface(std::shared_ptr<EFBInterface> efb) {
    efb_interface_ = efb;
}

std::filesystem::path EFBChartManager::get_cache_path(const std::string& chart_id) const {
    // Create a safe filename from chart ID
    std::string safe_filename = chart_id;
    std::replace(safe_filename.begin(), safe_filename.end(), '/', '_');
    std::replace(safe_filename.begin(), safe_filename.end(), '\\', '_');

    return config_.cache_directory / (safe_filename + ".chart");
}

bool EFBChartManager::ensure_cache_directory() {
    try {
        if (!std::filesystem::exists(config_.cache_directory)) {
            std::filesystem::create_directories(config_.cache_directory);
        }
        return true;
    } catch (...) {
        return false;
    }
}

size_t EFBChartManager::calculate_cache_size() const {
    size_t total_size = 0;

    try {
        for (const auto& entry : std::filesystem::directory_iterator(config_.cache_directory)) {
            if (entry.is_regular_file()) {
                total_size += entry.file_size();
            }
        }
    } catch (...) {
        // Return current tracked size on error
        return current_cache_size_;
    }

    return total_size;
}

void EFBChartManager::update_access_stats(const std::string& chart_id) {
    std::unique_lock<std::shared_mutex> lock(charts_mutex_);

    auto it = chart_metadata_.find(chart_id);
    if (it != chart_metadata_.end()) {
        it->second.access_count++;
        it->second.last_accessed = std::chrono::system_clock::now();
    }
}

std::vector<std::string> EFBChartManager::get_lru_charts(size_t count) const {
    std::shared_lock<std::shared_mutex> lock(charts_mutex_);

    // Create vector of chart IDs with their last access time
    std::vector<std::pair<std::string, std::chrono::system_clock::time_point>> chart_access;

    for (const auto& [id, metadata] : chart_metadata_) {
        if (metadata.is_cached) {
            chart_access.emplace_back(id, metadata.last_accessed);
        }
    }

    // Sort by last access time (oldest first)
    std::sort(chart_access.begin(), chart_access.end(),
        [](const auto& a, const auto& b) {
            return a.second < b.second;
        });

    // Return requested count
    std::vector<std::string> result;
    for (size_t i = 0; i < std::min(count, chart_access.size()); i++) {
        result.push_back(chart_access[i].first);
    }

    return result;
}

bool EFBChartManager::load_chart_from_cache(const std::string& chart_id, ChartData& chart) {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);

    auto it = chart_cache_paths_.find(chart_id);
    if (it == chart_cache_paths_.end()) {
        return false;
    }

    try {
        std::ifstream file(it->second, std::ios::binary);
        if (!file) return false;

        // Read file contents
        file.seekg(0, std::ios::end);
        size_t file_size = file.tellg();
        file.seekg(0, std::ios::beg);

        chart.chart_data.resize(file_size);
        file.read(reinterpret_cast<char*>(chart.chart_data.data()), file_size);

        // Fill in metadata
        std::shared_lock<std::shared_mutex> metadata_lock(charts_mutex_);
        auto metadata_it = chart_metadata_.find(chart_id);
        if (metadata_it != chart_metadata_.end()) {
            const auto& metadata = metadata_it->second;
            chart.chart_id = metadata.chart_id;
            chart.type = metadata.type;
            chart.airport_icao = metadata.airport_icao;
            chart.procedure_name = metadata.procedure_name;
            chart.effective_date = metadata.effective_date;
            chart.expiration_date = metadata.expiration_date;
            chart.revision = metadata.revision;
            chart.georeferenced = metadata.is_georeferenced;
        }

        return true;

    } catch (...) {
        return false;
    }
}

bool EFBChartManager::save_chart_to_cache(const std::string& chart_id,
                                         const ChartData& chart) {
    return cache_chart(chart_id, chart.chart_data);
}

void EFBChartManager::cleanup_loop() {
    while (!should_stop_) {
        // Wait for cleanup interval or stop signal
        auto wait_time = std::chrono::hours(1);  // Run cleanup every hour
        std::unique_lock<std::mutex> lock(stats_mutex_);
        std::condition_variable cv;
        cv.wait_for(lock, wait_time, [this] { return should_stop_.load(); });

        if (should_stop_) break;

        // Perform cleanup
        optimize_cache();
    }
}

}  // namespace avionics