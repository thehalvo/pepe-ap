#pragma once

#include "efb_interface.h"
#include <map>
#include <set>
#include <shared_mutex>
#include <filesystem>

namespace avionics {

class EFBChartManager {
public:
    struct ChartMetadata {
        std::string chart_id;
        ChartType type;
        std::string airport_icao;
        std::string procedure_name;
        std::string file_path;
        size_t file_size;
        std::chrono::system_clock::time_point last_updated;
        std::chrono::system_clock::time_point effective_date;
        std::chrono::system_clock::time_point expiration_date;
        std::string revision;
        bool is_georeferenced;
        bool is_cached;
        uint32_t access_count = 0;
        std::chrono::system_clock::time_point last_accessed;
    };

    struct CacheConfig {
        std::filesystem::path cache_directory{"./efb_charts_cache"};
        size_t max_cache_size_mb = 1024;  // 1GB
        size_t max_charts_cached = 1000;
        std::chrono::hours cache_expiry{24 * 7};  // 1 week
        bool auto_update_expired = true;
        bool preload_departure_arrival = true;
    };

    struct CacheStatistics {
        size_t total_charts = 0;
        size_t cached_charts = 0;
        size_t cache_size_bytes = 0;
        size_t cache_hits = 0;
        size_t cache_misses = 0;
        double hit_rate = 0.0;
        std::chrono::system_clock::time_point last_cleanup;
    };

    explicit EFBChartManager(const CacheConfig& config = CacheConfig{});
    ~EFBChartManager();

    // Chart retrieval
    std::optional<ChartData> get_chart(const std::string& chart_id);
    std::vector<ChartMetadata> get_charts_for_airport(const std::string& airport_icao);
    std::vector<ChartMetadata> get_charts_by_type(ChartType type);
    std::vector<ChartMetadata> search_charts(const std::string& query);

    // Chart management
    bool add_chart(const ChartData& chart);
    bool update_chart(const ChartData& chart);
    bool remove_chart(const std::string& chart_id);
    void clear_cache();

    // Cache management
    bool cache_chart(const std::string& chart_id, const std::vector<uint8_t>& data);
    bool evict_chart(const std::string& chart_id);
    void cleanup_expired_charts();
    void optimize_cache();

    // Prefetching
    void prefetch_flight_plan_charts(const FlightPlan& plan);
    void prefetch_airport_charts(const std::string& airport_icao);
    void prefetch_procedure_charts(const std::string& airport_icao,
                                 const std::string& procedure_name);

    // Chart validation
    bool validate_chart_currency(const std::string& chart_id) const;
    bool validate_chart_integrity(const std::string& chart_id) const;
    std::vector<std::string> get_expired_charts() const;
    std::vector<std::string> get_expiring_soon_charts(std::chrono::hours window = std::chrono::hours(24 * 30)) const;

    // Statistics and monitoring
    CacheStatistics get_statistics() const;
    void reset_statistics();

    // Configuration
    CacheConfig get_config() const { return config_; }
    void update_config(const CacheConfig& config);

    // Integration
    void set_efb_interface(std::shared_ptr<EFBInterface> efb);

private:
    CacheConfig config_;
    std::shared_ptr<EFBInterface> efb_interface_;

    // Thread-safe chart storage
    mutable std::shared_mutex charts_mutex_;
    std::map<std::string, ChartMetadata> chart_metadata_;
    std::map<std::string, std::filesystem::path> chart_cache_paths_;

    // Cache management
    mutable std::shared_mutex cache_mutex_;
    std::set<std::string> cached_chart_ids_;
    size_t current_cache_size_ = 0;

    // Statistics
    mutable std::mutex stats_mutex_;
    mutable CacheStatistics statistics_;

    // Background tasks
    std::thread cleanup_thread_;
    std::atomic<bool> should_stop_{false};

    // Helper methods
    std::filesystem::path get_cache_path(const std::string& chart_id) const;
    bool ensure_cache_directory();
    size_t calculate_cache_size() const;
    void update_access_stats(const std::string& chart_id);
    std::vector<std::string> get_lru_charts(size_t count) const;
    bool load_chart_from_cache(const std::string& chart_id, ChartData& chart);
    bool save_chart_to_cache(const std::string& chart_id, const ChartData& chart);
    void cleanup_loop();
};

class ChartDisplay {
public:
    struct DisplayConfig {
        uint32_t max_zoom_level = 10;
        bool enable_rotation = true;
        bool enable_annotations = true;
        bool show_own_ship_position = true;
        bool show_flight_path = true;
        double default_zoom = 1.0;
        std::pair<uint32_t, uint32_t> display_size{1024, 768};
    };

    struct AnnotationData {
        std::string id;
        std::string text;
        std::pair<double, double> position;  // lat/lon or x/y
        std::string color;
        uint32_t font_size;
        bool visible = true;
    };

    explicit ChartDisplay(const DisplayConfig& config = DisplayConfig{});

    // Display operations
    bool load_chart(const ChartData& chart);
    bool render(uint8_t* framebuffer, uint32_t width, uint32_t height);

    // Navigation
    void pan(double dx, double dy);
    void zoom(double factor);
    void rotate(double angle_deg);
    void center_on_position(double lat, double lon);
    void fit_to_screen();

    // Overlays
    void set_own_ship_position(double lat, double lon, double heading_deg);
    void set_flight_path(const std::vector<std::pair<double, double>>& path);
    void add_annotation(const AnnotationData& annotation);
    void remove_annotation(const std::string& annotation_id);
    void clear_annotations();

    // Georeferencing
    std::pair<double, double> screen_to_geo(uint32_t x, uint32_t y) const;
    std::pair<uint32_t, uint32_t> geo_to_screen(double lat, double lon) const;

    // Configuration
    DisplayConfig get_config() const { return config_; }
    void update_config(const DisplayConfig& config) { config_ = config; }

private:
    DisplayConfig config_;
    std::unique_ptr<ChartData> current_chart_;

    // Display state
    double current_zoom_ = 1.0;
    double current_rotation_ = 0.0;
    std::pair<double, double> center_position_{0, 0};

    // Overlays
    std::optional<std::tuple<double, double, double>> own_ship_position_;
    std::vector<std::pair<double, double>> flight_path_;
    std::map<std::string, AnnotationData> annotations_;

    // Rendering
    void render_chart(uint8_t* framebuffer, uint32_t width, uint32_t height);
    void render_overlays(uint8_t* framebuffer, uint32_t width, uint32_t height);
    void render_own_ship(uint8_t* framebuffer, uint32_t width, uint32_t height);
    void render_flight_path(uint8_t* framebuffer, uint32_t width, uint32_t height);
    void render_annotations(uint8_t* framebuffer, uint32_t width, uint32_t height);
};

}  // namespace avionics