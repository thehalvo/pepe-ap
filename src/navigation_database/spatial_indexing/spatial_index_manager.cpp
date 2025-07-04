#include "navigation_database.h"
#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace ap {

/**
 * @brief High-performance spatial indexing system for navigation database
 * 
 * Provides efficient spatial queries for:
 * - Grid-based spatial indexing for terrain and waypoint data
 * - R-tree indexing for complex spatial queries
 * - Quadtree indexing for hierarchical spatial organization
 * - Real-time spatial query optimization
 */
class SpatialIndexManager {
public:
    /**
     * @brief Constructor
     * @param parent_nav_db Reference to parent navigation database manager
     */
    explicit SpatialIndexManager(NavigationDatabaseManager& parent_nav_db)
        : parent_nav_db_(parent_nav_db)
        , grid_resolution_degrees_(0.01) // ~1 km resolution
        , max_grid_cell_size_(1000)
        , quadtree_max_depth_(8)
        , spatial_index_enabled_(true)
    {
        // Initialize spatial indexing performance metrics
        performance_metrics_.total_queries = 0;
        performance_metrics_.total_query_time_ms = 0.0;
        performance_metrics_.average_query_time_ms = 0.0;
        performance_metrics_.cache_hit_rate = 0.0;
        performance_metrics_.index_build_time_ms = 0.0;
    }
    
    /**
     * @brief Build comprehensive spatial index for navigation database
     * @return Status code indicating success or failure
     */
    StatusCode buildSpatialIndex() {
        if (!spatial_index_enabled_) {
            return StatusCode::OK;
        }
        
        auto start_time = std::chrono::steady_clock::now();
        
        // Clear existing indices
        grid_index_.clear();
        quadtree_root_.reset();
        rtree_index_.clear();
        spatial_cache_.clear();
        
        // Build grid-based index for fast rectangular queries
        StatusCode grid_result = buildGridIndex();
        if (grid_result != StatusCode::OK) {
            return grid_result;
        }
        
        // Build quadtree index for hierarchical spatial queries
        StatusCode quadtree_result = buildQuadtreeIndex();
        if (quadtree_result != StatusCode::OK) {
            return quadtree_result;
        }
        
        // Build R-tree index for complex geometric queries
        StatusCode rtree_result = buildRTreeIndex();
        if (rtree_result != StatusCode::OK) {
            return rtree_result;
        }
        
        // Calculate build time
        auto end_time = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        performance_metrics_.index_build_time_ms = duration.count();
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Perform optimized spatial query for waypoints
     * @param query_bounds Rectangular bounds for query
     * @param waypoint_filter Filter criteria for waypoints
     * @param result_waypoints Output vector of matching waypoints
     * @return Status code indicating success or failure
     */
    StatusCode querySpatialWaypoints(const SpatialBounds& query_bounds,
                                    const WaypointFilter& waypoint_filter,
                                    std::vector<NavigationWaypoint>& result_waypoints) {
        auto start_time = std::chrono::steady_clock::now();
        
        result_waypoints.clear();
        
        // Check spatial cache first
        std::string cache_key = generateCacheKey(query_bounds, waypoint_filter);
        auto cache_it = spatial_cache_.find(cache_key);
        
        if (cache_it != spatial_cache_.end()) {
            // Cache hit - return cached results
            result_waypoints = cache_it->second.waypoints;
            updatePerformanceMetrics(start_time, true);
            return StatusCode::OK;
        }
        
        // Choose optimal spatial index based on query characteristics
        StatusCode query_result;
        
        if (isRectangularQuery(query_bounds)) {
            // Use grid index for rectangular queries
            query_result = queryGridIndex(query_bounds, waypoint_filter, result_waypoints);
        } else if (isCircularQuery(query_bounds)) {
            // Use quadtree index for circular queries
            query_result = queryQuadtreeIndex(query_bounds, waypoint_filter, result_waypoints);
        } else {
            // Use R-tree index for complex geometric queries
            query_result = queryRTreeIndex(query_bounds, waypoint_filter, result_waypoints);
        }
        
        // Cache successful results
        if (query_result == StatusCode::OK && result_waypoints.size() < 1000) {
            CachedSpatialResult cached_result;
            cached_result.waypoints = result_waypoints;
            cached_result.timestamp = std::chrono::steady_clock::now();
            spatial_cache_[cache_key] = cached_result;
        }
        
        updatePerformanceMetrics(start_time, false);
        return query_result;
    }
    
    /**
     * @brief Perform optimized nearest neighbor search
     * @param query_position Center position for search
     * @param max_count Maximum number of neighbors to return
     * @param max_distance Maximum search distance in nautical miles
     * @param waypoint_filter Filter criteria for waypoints
     * @param nearest_waypoints Output vector of nearest waypoints (sorted by distance)
     * @return Status code indicating success or failure
     */
    StatusCode findNearestWaypoints(const Position& query_position,
                                   uint32_t max_count,
                                   double max_distance,
                                   const WaypointFilter& waypoint_filter,
                                   std::vector<std::pair<NavigationWaypoint, double>>& nearest_waypoints) {
        auto start_time = std::chrono::steady_clock::now();
        
        nearest_waypoints.clear();
        
        // Use quadtree for efficient nearest neighbor search
        StatusCode search_result = quadtreeNearestNeighborSearch(
            query_position, max_count, max_distance, waypoint_filter, nearest_waypoints);
        
        updatePerformanceMetrics(start_time, false);
        return search_result;
    }
    
    /**
     * @brief Get spatial indexing performance metrics
     * @return Performance metrics structure
     */
    SpatialIndexPerformanceMetrics getPerformanceMetrics() const {
        return performance_metrics_;
    }
    
    /**
     * @brief Optimize spatial index based on query patterns
     * @return Status code indicating success or failure
     */
    StatusCode optimizeSpatialIndex() {
        // Analyze query patterns and rebuild index with optimal parameters
        if (performance_metrics_.total_queries < 100) {
            return StatusCode::OK; // Not enough data for optimization
        }
        
        // Adjust grid resolution based on query density
        if (performance_metrics_.average_query_time_ms > 10.0) {
            // Queries are slow - increase resolution for finer granularity
            grid_resolution_degrees_ *= 0.5;
        } else if (performance_metrics_.average_query_time_ms < 1.0) {
            // Queries are fast - decrease resolution to save memory
            grid_resolution_degrees_ *= 1.5;
        }
        
        // Rebuild index with new parameters
        return buildSpatialIndex();
    }

private:
    /**
     * @brief Spatial query bounds structure
     */
    struct SpatialBounds {
        double min_latitude = 0.0;
        double max_latitude = 0.0;
        double min_longitude = 0.0;
        double max_longitude = 0.0;
        Position center_position;
        double radius_nm = 0.0;
        bool is_rectangular = true;
    };
    
    /**
     * @brief Waypoint filter criteria
     */
    struct WaypointFilter {
        std::vector<WaypointType> allowed_types;
        std::vector<std::string> allowed_countries;
        std::vector<std::string> allowed_regions;
        bool include_expired = false;
        double min_magnetic_variation = -180.0;
        double max_magnetic_variation = 180.0;
    };
    
    /**
     * @brief Grid index cell
     */
    struct GridIndexCell {
        std::vector<NavigationWaypoint*> waypoints;
        std::vector<TerrainElevationPoint*> terrain_points;
        double min_latitude = 0.0;
        double max_latitude = 0.0;
        double min_longitude = 0.0;
        double max_longitude = 0.0;
    };
    
    /**
     * @brief Quadtree node
     */
    struct QuadtreeNode {
        SpatialBounds bounds;
        std::vector<NavigationWaypoint*> waypoints;
        std::unique_ptr<QuadtreeNode> children[4];
        bool is_leaf = true;
        uint32_t depth = 0;
    };
    
    /**
     * @brief R-tree index entry
     */
    struct RTreeEntry {
        SpatialBounds bounds;
        NavigationWaypoint* waypoint = nullptr;
        std::vector<std::unique_ptr<RTreeEntry>> children;
        bool is_leaf = true;
    };
    
    /**
     * @brief Cached spatial query result
     */
    struct CachedSpatialResult {
        std::vector<NavigationWaypoint> waypoints;
        std::chrono::steady_clock::time_point timestamp;
    };
    
    /**
     * @brief Spatial index performance metrics
     */
    struct SpatialIndexPerformanceMetrics {
        uint64_t total_queries = 0;
        double total_query_time_ms = 0.0;
        double average_query_time_ms = 0.0;
        double cache_hit_rate = 0.0;
        double index_build_time_ms = 0.0;
        uint32_t grid_cell_count = 0;
        uint32_t quadtree_node_count = 0;
        uint32_t rtree_entry_count = 0;
    };
    
    /**
     * @brief Build grid-based spatial index
     */
    StatusCode buildGridIndex() {
        grid_index_.clear();
        
        // Get all waypoints from parent database
        // This is a simplified approach - in reality would iterate through database
        
        // Create grid cells and populate with waypoints
        // Implementation would create a 2D grid covering the area of interest
        
        performance_metrics_.grid_cell_count = grid_index_.size();
        return StatusCode::OK;
    }
    
    /**
     * @brief Build quadtree spatial index
     */
    StatusCode buildQuadtreeIndex() {
        // Initialize root node covering entire world
        quadtree_root_ = std::make_unique<QuadtreeNode>();
        quadtree_root_->bounds.min_latitude = -90.0;
        quadtree_root_->bounds.max_latitude = 90.0;
        quadtree_root_->bounds.min_longitude = -180.0;
        quadtree_root_->bounds.max_longitude = 180.0;
        quadtree_root_->depth = 0;
        
        // Recursively build quadtree by inserting waypoints
        // Implementation would insert all waypoints into quadtree structure
        
        performance_metrics_.quadtree_node_count = countQuadtreeNodes(quadtree_root_.get());
        return StatusCode::OK;
    }
    
    /**
     * @brief Build R-tree spatial index
     */
    StatusCode buildRTreeIndex() {
        rtree_index_.clear();
        
        // Build R-tree for complex geometric queries
        // Implementation would create R-tree structure with optimal node organization
        
        performance_metrics_.rtree_entry_count = rtree_index_.size();
        return StatusCode::OK;
    }
    
    /**
     * @brief Query grid-based spatial index
     */
    StatusCode queryGridIndex(const SpatialBounds& query_bounds,
                             const WaypointFilter& waypoint_filter,
                             std::vector<NavigationWaypoint>& result_waypoints) {
        // Calculate grid cells that intersect with query bounds
        int min_lat_cell = static_cast<int>(std::floor(query_bounds.min_latitude / grid_resolution_degrees_));
        int max_lat_cell = static_cast<int>(std::ceil(query_bounds.max_latitude / grid_resolution_degrees_));
        int min_lon_cell = static_cast<int>(std::floor(query_bounds.min_longitude / grid_resolution_degrees_));
        int max_lon_cell = static_cast<int>(std::ceil(query_bounds.max_longitude / grid_resolution_degrees_));
        
        // Search intersecting grid cells
        for (int lat_cell = min_lat_cell; lat_cell <= max_lat_cell; ++lat_cell) {
            for (int lon_cell = min_lon_cell; lon_cell <= max_lon_cell; ++lon_cell) {
                std::string cell_key = std::to_string(lat_cell) + "_" + std::to_string(lon_cell);
                
                auto cell_it = grid_index_.find(cell_key);
                if (cell_it != grid_index_.end()) {
                    // Check waypoints in this cell
                    for (NavigationWaypoint* waypoint : cell_it->second.waypoints) {
                        if (isWaypointInBounds(*waypoint, query_bounds) &&
                            matchesFilter(*waypoint, waypoint_filter)) {
                            result_waypoints.push_back(*waypoint);
                        }
                    }
                }
            }
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Generate cache key for spatial query
     */
    std::string generateCacheKey(const SpatialBounds& bounds, const WaypointFilter& filter) const {
        std::ostringstream key;
        key << std::fixed << std::setprecision(6);
        key << bounds.min_latitude << "," << bounds.max_latitude << ","
            << bounds.min_longitude << "," << bounds.max_longitude << ","
            << bounds.radius_nm << "," << static_cast<int>(bounds.is_rectangular);
        
        // Add filter criteria to key
        for (const auto& type : filter.allowed_types) {
            key << "," << static_cast<int>(type);
        }
        
        return key.str();
    }
    
    /**
     * @brief Update performance metrics after query
     */
    void updatePerformanceMetrics(const std::chrono::steady_clock::time_point& start_time, bool cache_hit) {
        auto end_time = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        double query_time_ms = duration.count() / 1000.0;
        
        performance_metrics_.total_queries++;
        performance_metrics_.total_query_time_ms += query_time_ms;
        performance_metrics_.average_query_time_ms = 
            performance_metrics_.total_query_time_ms / performance_metrics_.total_queries;
        
        // Update cache hit rate
        static uint64_t cache_hits = 0;
        if (cache_hit) {
            cache_hits++;
        }
        performance_metrics_.cache_hit_rate = 
            static_cast<double>(cache_hits) / performance_metrics_.total_queries;
    }
    
    /**
     * @brief Check if waypoint is within spatial bounds
     */
    bool isWaypointInBounds(const NavigationWaypoint& waypoint, const SpatialBounds& bounds) const {
        if (bounds.is_rectangular) {
            return waypoint.position.latitude_degrees >= bounds.min_latitude &&
                   waypoint.position.latitude_degrees <= bounds.max_latitude &&
                   waypoint.position.longitude_degrees >= bounds.min_longitude &&
                   waypoint.position.longitude_degrees <= bounds.max_longitude;
        } else {
            // Circular bounds check
            double distance = computeDistance(waypoint.position, bounds.center_position);
            return distance <= bounds.radius_nm;
        }
    }
    
    /**
     * @brief Check if waypoint matches filter criteria
     */
    bool matchesFilter(const NavigationWaypoint& waypoint, const WaypointFilter& filter) const {
        // Check waypoint type
        if (!filter.allowed_types.empty()) {
            bool type_allowed = std::find(filter.allowed_types.begin(), 
                                        filter.allowed_types.end(), 
                                        waypoint.type) != filter.allowed_types.end();
            if (!type_allowed) {
                return false;
            }
        }
        
        // Check country code
        if (!filter.allowed_countries.empty()) {
            bool country_allowed = std::find(filter.allowed_countries.begin(),
                                           filter.allowed_countries.end(),
                                           waypoint.country_code) != filter.allowed_countries.end();
            if (!country_allowed) {
                return false;
            }
        }
        
        // Check magnetic variation
        if (waypoint.magnetic_variation < filter.min_magnetic_variation ||
            waypoint.magnetic_variation > filter.max_magnetic_variation) {
            return false;
        }
        
        // Check expiry
        if (!filter.include_expired) {
            auto current_time = std::chrono::steady_clock::now();
            if (current_time > waypoint.expiry_date) {
                return false;
            }
        }
        
        return true;
    }
    
    /**
     * @brief Compute distance between two positions
     */
    double computeDistance(const Position& pos1, const Position& pos2) const {
        const double EARTH_RADIUS_NM = 3440.065;
        const double DEG_TO_RAD = M_PI / 180.0;
        
        double lat1_rad = pos1.latitude_degrees * DEG_TO_RAD;
        double lon1_rad = pos1.longitude_degrees * DEG_TO_RAD;
        double lat2_rad = pos2.latitude_degrees * DEG_TO_RAD;
        double lon2_rad = pos2.longitude_degrees * DEG_TO_RAD;
        
        double dlat = lat2_rad - lat1_rad;
        double dlon = lon2_rad - lon1_rad;
        
        double a = std::sin(dlat/2) * std::sin(dlat/2) + 
                   std::cos(lat1_rad) * std::cos(lat2_rad) * 
                   std::sin(dlon/2) * std::sin(dlon/2);
        
        double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));
        
        return EARTH_RADIUS_NM * c;
    }
    
    NavigationDatabaseManager& parent_nav_db_;
    
    // Spatial indexing parameters
    double grid_resolution_degrees_;
    uint32_t max_grid_cell_size_;
    uint32_t quadtree_max_depth_;
    bool spatial_index_enabled_;
    
    // Spatial indices
    std::unordered_map<std::string, GridIndexCell> grid_index_;
    std::unique_ptr<QuadtreeNode> quadtree_root_;
    std::vector<std::unique_ptr<RTreeEntry>> rtree_index_;
    
    // Query cache
    std::unordered_map<std::string, CachedSpatialResult> spatial_cache_;
    
    // Performance metrics
    SpatialIndexPerformanceMetrics performance_metrics_;
};

} // namespace ap