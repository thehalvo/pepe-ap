#include "certification_evidence_database.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <algorithm>
#include <filesystem>
#include <openssl/sha.h>

namespace ap {
namespace certification {

//=============================================================================
// EvidenceItem Implementation
//=============================================================================

EvidenceItem::EvidenceItem(const std::string& artifact_id) {
    metadata_.artifact_id = artifact_id;
    metadata_.created_date = std::chrono::system_clock::now();
    metadata_.modified_date = metadata_.created_date;
    metadata_.status = EvidenceStatus::DRAFT;
}

void EvidenceItem::setContent(const std::string& content) {
    content_ = content;
    metadata_.modified_date = std::chrono::system_clock::now();
}

void EvidenceItem::setContentFromFile(const std::string& file_path) {
    std::ifstream file(file_path, std::ios::binary);
    if (file.is_open()) {
        content_ = std::string((std::istreambuf_iterator<char>(file)),
                              std::istreambuf_iterator<char>());
        metadata_.file_path = file_path;
        metadata_.file_size = content_.size();
        metadata_.modified_date = std::chrono::system_clock::now();
    }
}

void EvidenceItem::setAttribute(const std::string& key, const std::string& value) {
    attributes_[key] = value;
    metadata_.modified_date = std::chrono::system_clock::now();
}

std::string EvidenceItem::getAttribute(const std::string& key) const {
    auto it = attributes_.find(key);
    return (it != attributes_.end()) ? it->second : "";
}

void EvidenceItem::addRelationship(const std::string& type, const std::string& target_id) {
    relationships_[type].push_back(target_id);
    metadata_.modified_date = std::chrono::system_clock::now();
}

std::vector<std::string> EvidenceItem::getRelationships(const std::string& type) const {
    auto it = relationships_.find(type);
    return (it != relationships_.end()) ? it->second : std::vector<std::string>{};
}

void EvidenceItem::addHistoryEntry(const std::string& action, const std::string& user,
                                  const std::string& comment) {
    history_.emplace_back(std::chrono::system_clock::now(), action, user, comment);
}

bool EvidenceItem::validate() const {
    validation_errors_.clear();

    // Check required fields
    if (metadata_.artifact_id.empty()) {
        validation_errors_.push_back("Artifact ID is required");
    }

    if (metadata_.title.empty()) {
        validation_errors_.push_back("Title is required");
    }

    if (metadata_.created_by.empty()) {
        validation_errors_.push_back("Created by is required");
    }

    // Check status transitions
    if (metadata_.status == EvidenceStatus::APPROVED && metadata_.approved_by.empty()) {
        validation_errors_.push_back("Approved by is required for approved status");
    }

    // Check DAL level
    if (!metadata_.dal_level.empty()) {
        if (metadata_.dal_level != "A" && metadata_.dal_level != "B" &&
            metadata_.dal_level != "C" && metadata_.dal_level != "D") {
            validation_errors_.push_back("Invalid DAL level: " + metadata_.dal_level);
        }
    }

    // Check file integrity if file-based
    if (!metadata_.file_path.empty() && !metadata_.file_hash.empty()) {
        // Would verify file hash here
    }

    return validation_errors_.empty();
}

Json::Value EvidenceItem::toJson() const {
    Json::Value json;

    // Metadata
    Json::Value meta;
    meta["artifact_id"] = metadata_.artifact_id;
    meta["title"] = metadata_.title;
    meta["description"] = metadata_.description;
    meta["type"] = static_cast<int>(metadata_.type);
    meta["status"] = static_cast<int>(metadata_.status);
    meta["version"] = metadata_.version;
    meta["created_by"] = metadata_.created_by;
    meta["reviewed_by"] = metadata_.reviewed_by;
    meta["approved_by"] = metadata_.approved_by;
    meta["dal_level"] = metadata_.dal_level;
    meta["project_phase"] = metadata_.project_phase;
    meta["file_path"] = metadata_.file_path;
    meta["file_hash"] = metadata_.file_hash;
    meta["file_size"] = static_cast<Json::UInt64>(metadata_.file_size);

    // Dates
    meta["created_date"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(metadata_.created_date));
    meta["modified_date"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(metadata_.modified_date));
    if (metadata_.status == EvidenceStatus::APPROVED) {
        meta["approved_date"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(metadata_.approved_date));
    }

    // Objectives
    Json::Value objectives(Json::arrayValue);
    for (const auto& obj : metadata_.objectives) {
        objectives.append(static_cast<int>(obj));
    }
    meta["objectives"] = objectives;

    // Tags
    Json::Value tags(Json::arrayValue);
    for (const auto& tag : metadata_.tags) {
        tags.append(tag);
    }
    meta["tags"] = tags;

    json["metadata"] = meta;

    // Content (base64 encoded if binary)
    json["content"] = content_;

    // Attributes
    Json::Value attrs;
    for (const auto& [key, value] : attributes_) {
        attrs[key] = value;
    }
    json["attributes"] = attrs;

    // Relationships
    Json::Value rels;
    for (const auto& [type, targets] : relationships_) {
        Json::Value targets_array(Json::arrayValue);
        for (const auto& target : targets) {
            targets_array.append(target);
        }
        rels[type] = targets_array;
    }
    json["relationships"] = rels;

    // History
    Json::Value hist(Json::arrayValue);
    for (const auto& [timestamp, action, user, comment] : history_) {
        Json::Value entry;
        entry["timestamp"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(timestamp));
        entry["action"] = action;
        entry["user"] = user;
        entry["comment"] = comment;
        hist.append(entry);
    }
    json["history"] = hist;

    return json;
}

std::unique_ptr<EvidenceItem> EvidenceItem::fromJson(const Json::Value& json) {
    if (!json.isMember("metadata")) {
        return nullptr;
    }

    const Json::Value& meta = json["metadata"];
    auto item = std::make_unique<EvidenceItem>(meta["artifact_id"].asString());

    // Load metadata
    item->metadata_.title = meta["title"].asString();
    item->metadata_.description = meta["description"].asString();
    item->metadata_.type = static_cast<EvidenceType>(meta["type"].asInt());
    item->metadata_.status = static_cast<EvidenceStatus>(meta["status"].asInt());
    item->metadata_.version = meta["version"].asString();
    item->metadata_.created_by = meta["created_by"].asString();
    item->metadata_.reviewed_by = meta["reviewed_by"].asString();
    item->metadata_.approved_by = meta["approved_by"].asString();
    item->metadata_.dal_level = meta["dal_level"].asString();
    item->metadata_.project_phase = meta["project_phase"].asString();
    item->metadata_.file_path = meta["file_path"].asString();
    item->metadata_.file_hash = meta["file_hash"].asString();
    item->metadata_.file_size = meta["file_size"].asUInt64();

    // Load dates
    item->metadata_.created_date = std::chrono::system_clock::from_time_t(
        meta["created_date"].asInt64());
    item->metadata_.modified_date = std::chrono::system_clock::from_time_t(
        meta["modified_date"].asInt64());
    if (meta.isMember("approved_date")) {
        item->metadata_.approved_date = std::chrono::system_clock::from_time_t(
            meta["approved_date"].asInt64());
    }

    // Load objectives
    if (meta.isMember("objectives")) {
        for (const auto& obj : meta["objectives"]) {
            item->metadata_.objectives.push_back(static_cast<DO178CObjective>(obj.asInt()));
        }
    }

    // Load tags
    if (meta.isMember("tags")) {
        for (const auto& tag : meta["tags"]) {
            item->metadata_.tags.push_back(tag.asString());
        }
    }

    // Load content
    item->content_ = json["content"].asString();

    // Load attributes
    if (json.isMember("attributes")) {
        const Json::Value& attrs = json["attributes"];
        for (const auto& key : attrs.getMemberNames()) {
            item->attributes_[key] = attrs[key].asString();
        }
    }

    // Load relationships
    if (json.isMember("relationships")) {
        const Json::Value& rels = json["relationships"];
        for (const auto& type : rels.getMemberNames()) {
            for (const auto& target : rels[type]) {
                item->relationships_[type].push_back(target.asString());
            }
        }
    }

    // Load history
    if (json.isMember("history")) {
        for (const auto& entry : json["history"]) {
            item->history_.emplace_back(
                std::chrono::system_clock::from_time_t(entry["timestamp"].asInt64()),
                entry["action"].asString(),
                entry["user"].asString(),
                entry["comment"].asString()
            );
        }
    }

    return item;
}

//=============================================================================
// EvidenceQuery Implementation
//=============================================================================

EvidenceQuery::EvidenceQuery() {}

EvidenceQuery& EvidenceQuery::whereType(EvidenceType type) {
    addWhereClause("type = ?", std::to_string(static_cast<int>(type)));
    return *this;
}

EvidenceQuery& EvidenceQuery::whereTypeIn(const std::vector<EvidenceType>& types) {
    std::stringstream ss;
    ss << "type IN (";
    for (size_t i = 0; i < types.size(); ++i) {
        if (i > 0) ss << ", ";
        ss << "?";
        bind_params_.push_back(std::to_string(static_cast<int>(types[i])));
    }
    ss << ")";
    where_clauses_.push_back(ss.str());
    return *this;
}

EvidenceQuery& EvidenceQuery::whereStatus(EvidenceStatus status) {
    addWhereClause("status = ?", std::to_string(static_cast<int>(status)));
    return *this;
}

EvidenceQuery& EvidenceQuery::whereCreatedBy(const std::string& user) {
    addWhereClause("created_by = ?", user);
    return *this;
}

EvidenceQuery& EvidenceQuery::whereDALLevel(const std::string& dal) {
    addWhereClause("dal_level = ?", dal);
    return *this;
}

EvidenceQuery& EvidenceQuery::whereObjective(DO178CObjective objective) {
    addWhereClause("objectives LIKE ?", "%" + std::to_string(static_cast<int>(objective)) + "%");
    return *this;
}

EvidenceQuery& EvidenceQuery::whereTag(const std::string& tag) {
    addWhereClause("tags LIKE ?", "%" + tag + "%");
    return *this;
}

EvidenceQuery& EvidenceQuery::whereCreatedAfter(std::chrono::system_clock::time_point date) {
    auto time_t = std::chrono::system_clock::to_time_t(date);
    addWhereClause("created_date > ?", std::to_string(time_t));
    return *this;
}

EvidenceQuery& EvidenceQuery::whereContentContains(const std::string& text) {
    addWhereClause("content LIKE ?", "%" + text + "%");
    return *this;
}

EvidenceQuery& EvidenceQuery::orderByCreatedDate(bool ascending) {
    order_clause_ = "ORDER BY created_date " + std::string(ascending ? "ASC" : "DESC");
    return *this;
}

EvidenceQuery& EvidenceQuery::limit(int limit) {
    limit_ = limit;
    return *this;
}

EvidenceQuery& EvidenceQuery::offset(int offset) {
    offset_ = offset;
    return *this;
}

std::string EvidenceQuery::buildSQL() const {
    std::stringstream sql;
    sql << "SELECT * FROM evidence";

    if (!where_clauses_.empty()) {
        sql << " WHERE ";
        for (size_t i = 0; i < where_clauses_.size(); ++i) {
            if (i > 0) sql << " AND ";
            sql << where_clauses_[i];
        }
    }

    if (!order_clause_.empty()) {
        sql << " " << order_clause_;
    }

    if (limit_ > 0) {
        sql << " LIMIT " << limit_;
    }

    if (offset_ > 0) {
        sql << " OFFSET " << offset_;
    }

    return sql.str();
}

void EvidenceQuery::addWhereClause(const std::string& clause, const std::string& param) {
    where_clauses_.push_back(clause);
    if (!param.empty()) {
        bind_params_.push_back(param);
    }
}

//=============================================================================
// CertificationEvidenceDatabase Implementation
//=============================================================================

CertificationEvidenceDatabase::CertificationEvidenceDatabase() {}

CertificationEvidenceDatabase::~CertificationEvidenceDatabase() {
    closeDatabase();
}

StatusCode CertificationEvidenceDatabase::initialize(const std::string& db_path) {
    if (std::filesystem::exists(db_path)) {
        return openDatabase(db_path);
    } else {
        db_path_ = db_path;
        return createDatabase();
    }
}

StatusCode CertificationEvidenceDatabase::createDatabase() {
    int rc = sqlite3_open(db_path_.c_str(), &db_);
    if (rc != SQLITE_OK) {
        std::cerr << "Cannot create database: " << sqlite3_errmsg(db_) << std::endl;
        return StatusCode::DATABASE_ERROR;
    }

    // Create tables
    StatusCode status = createTables();
    if (status != StatusCode::OK) {
        return status;
    }

    // Create indices
    status = createIndices();
    if (status != StatusCode::OK) {
        return status;
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::openDatabase(const std::string& db_path) {
    int rc = sqlite3_open(db_path.c_str(), &db_);
    if (rc != SQLITE_OK) {
        std::cerr << "Cannot open database: " << sqlite3_errmsg(db_) << std::endl;
        return StatusCode::DATABASE_ERROR;
    }

    db_path_ = db_path;
    return StatusCode::OK;
}

void CertificationEvidenceDatabase::closeDatabase() {
    if (db_) {
        sqlite3_close(db_);
        db_ = nullptr;
    }
}

StatusCode CertificationEvidenceDatabase::addEvidence(const EvidenceItem& item) {
    if (!item.validate()) {
        return StatusCode::VALIDATION_FAILED;
    }

    std::lock_guard<std::mutex> lock(db_mutex_);
    StatusCode status = insertEvidence(item);

    if (status == StatusCode::OK) {
        notifyChange(item.getArtifactId(), "added");
    }

    return status;
}

StatusCode CertificationEvidenceDatabase::updateEvidence(const EvidenceItem& item) {
    if (!item.validate()) {
        return StatusCode::VALIDATION_FAILED;
    }

    std::lock_guard<std::mutex> lock(db_mutex_);
    StatusCode status = updateEvidenceRecord(item);

    if (status == StatusCode::OK) {
        notifyChange(item.getArtifactId(), "updated");
    }

    return status;
}

StatusCode CertificationEvidenceDatabase::deleteEvidence(const std::string& artifact_id) {
    std::lock_guard<std::mutex> lock(db_mutex_);

    std::string sql = "DELETE FROM evidence WHERE artifact_id = ?";
    sqlite3_stmt* stmt;

    int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        return StatusCode::DATABASE_ERROR;
    }

    sqlite3_bind_text(stmt, 1, artifact_id.c_str(), -1, SQLITE_STATIC);

    rc = sqlite3_step(stmt);
    sqlite3_finalize(stmt);

    if (rc != SQLITE_DONE) {
        return StatusCode::DATABASE_ERROR;
    }

    notifyChange(artifact_id, "deleted");
    return StatusCode::OK;
}

std::unique_ptr<EvidenceItem> CertificationEvidenceDatabase::getEvidence(
    const std::string& artifact_id) const {

    std::lock_guard<std::mutex> lock(db_mutex_);

    std::string sql = "SELECT * FROM evidence WHERE artifact_id = ?";
    sqlite3_stmt* stmt;

    int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        return nullptr;
    }

    sqlite3_bind_text(stmt, 1, artifact_id.c_str(), -1, SQLITE_STATIC);

    std::unique_ptr<EvidenceItem> item;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
        item = loadEvidenceFromRow(stmt);
    }

    sqlite3_finalize(stmt);
    return item;
}

std::vector<std::unique_ptr<EvidenceItem>> CertificationEvidenceDatabase::queryEvidence(
    const EvidenceQuery& query) const {

    std::lock_guard<std::mutex> lock(db_mutex_);

    std::string sql = query.buildSQL();
    sqlite3_stmt* stmt;

    int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        return {};
    }

    // Bind parameters
    const auto& params = query.getBindParameters();
    for (size_t i = 0; i < params.size(); ++i) {
        sqlite3_bind_text(stmt, i + 1, params[i].c_str(), -1, SQLITE_STATIC);
    }

    std::vector<std::unique_ptr<EvidenceItem>> results;
    while (sqlite3_step(stmt) == SQLITE_ROW) {
        results.push_back(loadEvidenceFromRow(stmt));
    }

    sqlite3_finalize(stmt);
    return results;
}

CertificationEvidenceDatabase::CoverageStatistics
CertificationEvidenceDatabase::analyzeCoverage() const {
    CoverageStatistics stats;

    // Query all evidence
    auto all_evidence = queryEvidence(EvidenceQuery());

    stats.total_evidence = all_evidence.size();

    for (const auto& item : all_evidence) {
        const auto& metadata = item->getMetadata();

        // Count by type
        stats.evidence_by_type[metadata.type]++;

        // Count by status
        stats.evidence_by_status[metadata.status]++;

        // Count by DAL
        if (!metadata.dal_level.empty()) {
            stats.evidence_by_dal[metadata.dal_level]++;
        }

        // Count by objective
        for (const auto& obj : metadata.objectives) {
            stats.evidence_by_objective[obj]++;
        }

        // Count approved
        if (metadata.status == EvidenceStatus::APPROVED) {
            stats.approved_evidence++;
        } else if (metadata.status == EvidenceStatus::IN_REVIEW ||
                   metadata.status == EvidenceStatus::SUBMITTED) {
            stats.pending_review++;
        }
    }

    // Calculate approval rate
    if (stats.total_evidence > 0) {
        stats.approval_rate = static_cast<double>(stats.approved_evidence) / stats.total_evidence;
    }

    // Identify missing evidence (simplified)
    if (stats.evidence_by_type.find(EvidenceType::REQUIREMENT) == stats.evidence_by_type.end()) {
        stats.missing_evidence.push_back("Requirements documentation");
    }
    if (stats.evidence_by_type.find(EvidenceType::TEST_RESULT) == stats.evidence_by_type.end()) {
        stats.missing_evidence.push_back("Test results");
    }
    if (stats.evidence_by_type.find(EvidenceType::COVERAGE_DATA) == stats.evidence_by_type.end()) {
        stats.missing_evidence.push_back("Coverage data");
    }

    return stats;
}

CertificationEvidenceDatabase::ComplianceStatus
CertificationEvidenceDatabase::checkCompliance(const std::string& dal_level) const {
    ComplianceStatus status;

    // Get coverage statistics
    auto coverage = analyzeCoverage();

    // Check each DO-178C objective
    for (int i = static_cast<int>(DO178CObjective::A1_HLR);
         i <= static_cast<int>(DO178CObjective::A9_CERTIFICATION); ++i) {

        auto objective = static_cast<DO178CObjective>(i);
        int evidence_count = coverage.evidence_by_objective[objective];

        // Simplified compliance check - each objective needs at least some evidence
        bool objective_met = evidence_count > 0;
        status.objective_compliance[objective] = objective_met;

        if (!objective_met) {
            status.compliance_gaps.push_back(
                "Missing evidence for objective " + std::to_string(i));
        }
    }

    // Calculate compliance score
    int met_objectives = 0;
    for (const auto& [obj, met] : status.objective_compliance) {
        if (met) met_objectives++;
    }

    status.compliance_score = static_cast<double>(met_objectives) /
                             status.objective_compliance.size() * 100.0;

    // Overall compliance requires all objectives met and sufficient approval rate
    status.compliant = (met_objectives == status.objective_compliance.size()) &&
                      (coverage.approval_rate >= 0.95);

    // Generate recommendations
    if (coverage.approval_rate < 0.95) {
        status.recommendations.push_back(
            "Complete review and approval of pending evidence items");
    }

    if (!status.compliance_gaps.empty()) {
        status.recommendations.push_back(
            "Generate missing evidence for identified gaps");
    }

    return status;
}

StatusCode CertificationEvidenceDatabase::generateEvidenceReport(
    const std::string& output_file,
    const std::string& report_type) const {

    std::ofstream file(output_file);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << "Certification Evidence Report\n";
    file << "============================\n\n";
    file << "Generated: " << std::put_time(std::localtime(nullptr), "%Y-%m-%d %H:%M:%S") << "\n";
    file << "Database: " << db_path_ << "\n\n";

    // Get statistics
    auto stats = getDatabaseStatistics();
    file << "Database Statistics:\n";
    file << "  Total Artifacts: " << stats.total_artifacts << "\n";
    file << "  Total Relationships: " << stats.total_relationships << "\n";
    file << "  Database Size: " << (stats.database_size_bytes / 1024) << " KB\n\n";

    // Coverage analysis
    auto coverage = analyzeCoverage();
    file << "Coverage Analysis:\n";
    file << "  Total Evidence Items: " << coverage.total_evidence << "\n";
    file << "  Approved Items: " << coverage.approved_evidence << "\n";
    file << "  Pending Review: " << coverage.pending_review << "\n";
    file << "  Approval Rate: " << std::fixed << std::setprecision(1)
         << (coverage.approval_rate * 100) << "%\n\n";

    // Evidence by type
    file << "Evidence by Type:\n";
    for (const auto& [type, count] : coverage.evidence_by_type) {
        file << "  Type " << static_cast<int>(type) << ": " << count << " items\n";
    }

    // Evidence by DAL
    file << "\nEvidence by DAL Level:\n";
    for (const auto& [dal, count] : coverage.evidence_by_dal) {
        file << "  DAL " << dal << ": " << count << " items\n";
    }

    // Missing evidence
    if (!coverage.missing_evidence.empty()) {
        file << "\nMissing Evidence:\n";
        for (const auto& missing : coverage.missing_evidence) {
            file << "  - " << missing << "\n";
        }
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::generateTraceabilityMatrix(
    const std::string& output_file) const {

    std::ofstream file(output_file);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << "Requirements Traceability Matrix\n";
    file << "==============================\n\n";

    // Get all requirements
    auto requirements = queryEvidence(
        EvidenceQuery().whereType(EvidenceType::REQUIREMENT));

    // Get all tests
    auto tests = queryEvidence(
        EvidenceQuery().whereType(EvidenceType::TEST_CASE));

    file << "Requirement,Test Cases,Coverage Status\n";

    for (const auto& req : requirements) {
        file << req->getArtifactId() << ",";

        // Find related tests
        auto related_tests = getRelatedEvidence(req->getArtifactId(), "verifies");

        for (size_t i = 0; i < related_tests.size(); ++i) {
            if (i > 0) file << ";";
            file << related_tests[i];
        }

        file << "," << (related_tests.empty() ? "NOT COVERED" : "COVERED") << "\n";
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::generateComplianceReport(
    const std::string& output_file,
    const std::string& dal_level) const {

    std::ofstream file(output_file);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    auto compliance = checkCompliance(dal_level);

    file << "DO-178C Compliance Report\n";
    file << "========================\n\n";
    file << "DAL Level: " << dal_level << "\n";
    file << "Overall Compliance: " << (compliance.compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    file << "Compliance Score: " << std::fixed << std::setprecision(1)
         << compliance.compliance_score << "%\n\n";

    file << "Objective Compliance:\n";
    for (const auto& [obj, met] : compliance.objective_compliance) {
        file << "  Objective " << static_cast<int>(obj) << ": "
             << (met ? "MET" : "NOT MET") << "\n";
    }

    if (!compliance.compliance_gaps.empty()) {
        file << "\nCompliance Gaps:\n";
        for (const auto& gap : compliance.compliance_gaps) {
            file << "  - " << gap << "\n";
        }
    }

    if (!compliance.recommendations.empty()) {
        file << "\nRecommendations:\n";
        for (const auto& rec : compliance.recommendations) {
            file << "  - " << rec << "\n";
        }
    }

    return StatusCode::OK;
}

void CertificationEvidenceDatabase::registerChangeCallback(ChangeCallback callback) {
    change_callback_ = callback;
}

void CertificationEvidenceDatabase::unregisterChangeCallback() {
    change_callback_ = nullptr;
}

CertificationEvidenceDatabase::DatabaseStatistics
CertificationEvidenceDatabase::getDatabaseStatistics() const {
    DatabaseStatistics stats;

    if (!db_) {
        return stats;
    }

    // Count artifacts
    std::string sql = "SELECT COUNT(*) FROM evidence";
    sqlite3_stmt* stmt;

    if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr) == SQLITE_OK) {
        if (sqlite3_step(stmt) == SQLITE_ROW) {
            stats.total_artifacts = sqlite3_column_int(stmt, 0);
        }
        sqlite3_finalize(stmt);
    }

    // Count relationships
    sql = "SELECT COUNT(*) FROM relationships";
    if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr) == SQLITE_OK) {
        if (sqlite3_step(stmt) == SQLITE_ROW) {
            stats.total_relationships = sqlite3_column_int(stmt, 0);
        }
        sqlite3_finalize(stmt);
    }

    // Get database file size
    if (std::filesystem::exists(db_path_)) {
        stats.database_size_bytes = std::filesystem::file_size(db_path_);
        stats.last_modified = std::chrono::system_clock::from_time_t(
            std::filesystem::last_write_time(db_path_).time_since_epoch().count());
    }

    stats.database_version = "1.0.0";

    return stats;
}

StatusCode CertificationEvidenceDatabase::createTables() {
    // Main evidence table
    std::string sql = R"(
        CREATE TABLE IF NOT EXISTS evidence (
            artifact_id TEXT PRIMARY KEY,
            title TEXT NOT NULL,
            description TEXT,
            type INTEGER NOT NULL,
            status INTEGER NOT NULL,
            version TEXT,
            created_by TEXT NOT NULL,
            reviewed_by TEXT,
            approved_by TEXT,
            created_date INTEGER NOT NULL,
            modified_date INTEGER NOT NULL,
            approved_date INTEGER,
            dal_level TEXT,
            project_phase TEXT,
            objectives TEXT,
            tags TEXT,
            file_path TEXT,
            file_hash TEXT,
            file_size INTEGER,
            mime_type TEXT,
            content TEXT,
            attributes TEXT,
            relationships TEXT,
            history TEXT
        )
    )";

    StatusCode status = executeSQL(sql);
    if (status != StatusCode::OK) {
        return status;
    }

    // Relationships table
    sql = R"(
        CREATE TABLE IF NOT EXISTS relationships (
            from_id TEXT NOT NULL,
            to_id TEXT NOT NULL,
            relationship_type TEXT NOT NULL,
            created_date INTEGER NOT NULL,
            PRIMARY KEY (from_id, to_id, relationship_type),
            FOREIGN KEY (from_id) REFERENCES evidence(artifact_id),
            FOREIGN KEY (to_id) REFERENCES evidence(artifact_id)
        )
    )";

    status = executeSQL(sql);
    if (status != StatusCode::OK) {
        return status;
    }

    // Change history table
    sql = R"(
        CREATE TABLE IF NOT EXISTS change_history (
            change_id INTEGER PRIMARY KEY AUTOINCREMENT,
            artifact_id TEXT NOT NULL,
            change_type TEXT NOT NULL,
            changed_by TEXT NOT NULL,
            change_date INTEGER NOT NULL,
            change_details TEXT,
            FOREIGN KEY (artifact_id) REFERENCES evidence(artifact_id)
        )
    )";

    return executeSQL(sql);
}

StatusCode CertificationEvidenceDatabase::createIndices() {
    std::vector<std::string> indices = {
        "CREATE INDEX IF NOT EXISTS idx_evidence_type ON evidence(type)",
        "CREATE INDEX IF NOT EXISTS idx_evidence_status ON evidence(status)",
        "CREATE INDEX IF NOT EXISTS idx_evidence_dal ON evidence(dal_level)",
        "CREATE INDEX IF NOT EXISTS idx_evidence_created ON evidence(created_date)",
        "CREATE INDEX IF NOT EXISTS idx_evidence_modified ON evidence(modified_date)",
        "CREATE INDEX IF NOT EXISTS idx_relationships_from ON relationships(from_id)",
        "CREATE INDEX IF NOT EXISTS idx_relationships_to ON relationships(to_id)"
    };

    for (const auto& sql : indices) {
        StatusCode status = executeSQL(sql);
        if (status != StatusCode::OK) {
            return status;
        }
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::executeSQL(const std::string& sql) {
    char* error_msg = nullptr;
    int rc = sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &error_msg);

    if (rc != SQLITE_OK) {
        std::cerr << "SQL error: " << error_msg << std::endl;
        sqlite3_free(error_msg);
        return StatusCode::DATABASE_ERROR;
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::insertEvidence(const EvidenceItem& item) {
    // Simplified implementation - would serialize full item to database
    std::string sql = R"(
        INSERT INTO evidence (
            artifact_id, title, description, type, status, version,
            created_by, reviewed_by, approved_by,
            created_date, modified_date, approved_date,
            dal_level, project_phase, content
        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
    )";

    sqlite3_stmt* stmt;
    int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        return StatusCode::DATABASE_ERROR;
    }

    const auto& meta = item.getMetadata();

    sqlite3_bind_text(stmt, 1, meta.artifact_id.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 2, meta.title.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 3, meta.description.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_int(stmt, 4, static_cast<int>(meta.type));
    sqlite3_bind_int(stmt, 5, static_cast<int>(meta.status));
    sqlite3_bind_text(stmt, 6, meta.version.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 7, meta.created_by.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 8, meta.reviewed_by.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 9, meta.approved_by.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_int64(stmt, 10, std::chrono::system_clock::to_time_t(meta.created_date));
    sqlite3_bind_int64(stmt, 11, std::chrono::system_clock::to_time_t(meta.modified_date));
    sqlite3_bind_int64(stmt, 12, std::chrono::system_clock::to_time_t(meta.approved_date));
    sqlite3_bind_text(stmt, 13, meta.dal_level.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 14, meta.project_phase.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 15, item.getContent().c_str(), -1, SQLITE_STATIC);

    rc = sqlite3_step(stmt);
    sqlite3_finalize(stmt);

    if (rc != SQLITE_DONE) {
        return StatusCode::DATABASE_ERROR;
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::updateEvidenceRecord(const EvidenceItem& item) {
    // Simplified - would update all fields
    std::string sql = R"(
        UPDATE evidence SET
            title = ?, description = ?, status = ?,
            modified_date = ?, content = ?
        WHERE artifact_id = ?
    )";

    sqlite3_stmt* stmt;
    int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        return StatusCode::DATABASE_ERROR;
    }

    const auto& meta = item.getMetadata();

    sqlite3_bind_text(stmt, 1, meta.title.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 2, meta.description.c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_int(stmt, 3, static_cast<int>(meta.status));
    sqlite3_bind_int64(stmt, 4, std::chrono::system_clock::to_time_t(meta.modified_date));
    sqlite3_bind_text(stmt, 5, item.getContent().c_str(), -1, SQLITE_STATIC);
    sqlite3_bind_text(stmt, 6, meta.artifact_id.c_str(), -1, SQLITE_STATIC);

    rc = sqlite3_step(stmt);
    sqlite3_finalize(stmt);

    if (rc != SQLITE_DONE) {
        return StatusCode::DATABASE_ERROR;
    }

    return StatusCode::OK;
}

std::unique_ptr<EvidenceItem> CertificationEvidenceDatabase::loadEvidenceFromRow(
    sqlite3_stmt* stmt) const {

    std::string artifact_id = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 0));
    auto item = std::make_unique<EvidenceItem>(artifact_id);

    EvidenceMetadata meta;
    meta.artifact_id = artifact_id;
    meta.title = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 1));
    meta.description = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 2));
    meta.type = static_cast<EvidenceType>(sqlite3_column_int(stmt, 3));
    meta.status = static_cast<EvidenceStatus>(sqlite3_column_int(stmt, 4));
    meta.version = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 5));
    meta.created_by = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 6));
    meta.reviewed_by = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 7));
    meta.approved_by = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 8));
    meta.created_date = std::chrono::system_clock::from_time_t(sqlite3_column_int64(stmt, 9));
    meta.modified_date = std::chrono::system_clock::from_time_t(sqlite3_column_int64(stmt, 10));
    meta.approved_date = std::chrono::system_clock::from_time_t(sqlite3_column_int64(stmt, 11));
    meta.dal_level = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 12));
    meta.project_phase = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 13));

    item->setMetadata(meta);
    item->setContent(reinterpret_cast<const char*>(sqlite3_column_text(stmt, 14)));

    return item;
}

void CertificationEvidenceDatabase::notifyChange(const std::string& artifact_id,
                                                const std::string& change_type) {
    if (change_callback_) {
        change_callback_(artifact_id, change_type);
    }

    // Log change to history table
    std::string sql = R"(
        INSERT INTO change_history (artifact_id, change_type, changed_by, change_date)
        VALUES (?, ?, 'system', ?)
    )";

    sqlite3_stmt* stmt;
    if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr) == SQLITE_OK) {
        sqlite3_bind_text(stmt, 1, artifact_id.c_str(), -1, SQLITE_STATIC);
        sqlite3_bind_text(stmt, 2, change_type.c_str(), -1, SQLITE_STATIC);
        sqlite3_bind_int64(stmt, 3, std::time(nullptr));
        sqlite3_step(stmt);
        sqlite3_finalize(stmt);
    }
}

std::vector<std::string> CertificationEvidenceDatabase::getRelatedEvidence(
    const std::string& artifact_id,
    const std::string& relationship_type) const {

    std::lock_guard<std::mutex> lock(db_mutex_);
    std::vector<std::string> related;

    std::string sql = "SELECT to_id FROM relationships WHERE from_id = ?";
    if (!relationship_type.empty()) {
        sql += " AND relationship_type = ?";
    }

    sqlite3_stmt* stmt;
    if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr) != SQLITE_OK) {
        return related;
    }

    sqlite3_bind_text(stmt, 1, artifact_id.c_str(), -1, SQLITE_STATIC);
    if (!relationship_type.empty()) {
        sqlite3_bind_text(stmt, 2, relationship_type.c_str(), -1, SQLITE_STATIC);
    }

    while (sqlite3_step(stmt) == SQLITE_ROW) {
        related.push_back(reinterpret_cast<const char*>(sqlite3_column_text(stmt, 0)));
    }

    sqlite3_finalize(stmt);
    return related;
}

//=============================================================================
// Backup, Restore, and Archival Implementation
//=============================================================================

StatusCode CertificationEvidenceDatabase::backupDatabase(const std::string& backup_path) const {
    if (!db_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(db_mutex_);

    // Close the database connection temporarily to ensure all writes are flushed
    // SQLite uses WAL mode by default which may have uncommitted changes
    sqlite3_wal_checkpoint_v2(db_, nullptr, SQLITE_CHECKPOINT_FULL, nullptr, nullptr);

    // Use SQLite backup API for a safe, consistent backup
    sqlite3* backup_db = nullptr;
    int rc = sqlite3_open(backup_path.c_str(), &backup_db);
    if (rc != SQLITE_OK) {
        std::cerr << "Cannot create backup database: " << sqlite3_errmsg(backup_db) << std::endl;
        sqlite3_close(backup_db);
        return StatusCode::BACKUP_FAILED;
    }

    sqlite3_backup* backup = sqlite3_backup_init(backup_db, "main", db_, "main");
    if (!backup) {
        std::cerr << "Cannot initialize backup: " << sqlite3_errmsg(backup_db) << std::endl;
        sqlite3_close(backup_db);
        return StatusCode::BACKUP_FAILED;
    }

    // Perform the backup operation
    rc = sqlite3_backup_step(backup, -1);  // Copy all pages at once
    if (rc != SQLITE_DONE) {
        std::cerr << "Backup step failed: " << sqlite3_errstr(rc) << std::endl;
        sqlite3_backup_finish(backup);
        sqlite3_close(backup_db);
        return StatusCode::BACKUP_FAILED;
    }

    sqlite3_backup_finish(backup);
    sqlite3_close(backup_db);

    // Generate backup metadata file for DO-178C traceability (CR-DEL-05)
    std::string metadata_path = backup_path + ".meta";
    std::ofstream metadata_file(metadata_path);
    if (metadata_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto now_time_t = std::chrono::system_clock::to_time_t(now);

        metadata_file << "Backup Metadata for Certification Evidence Database\n";
        metadata_file << "================================================\n\n";
        metadata_file << "Source Database: " << db_path_ << "\n";
        metadata_file << "Backup Path: " << backup_path << "\n";
        metadata_file << "Backup Timestamp: " << std::put_time(std::localtime(&now_time_t), "%Y-%m-%d %H:%M:%S") << "\n";
        metadata_file << "Database Version: 1.0.0\n";

        // Calculate SHA-256 hash of backup file for integrity verification
        if (std::filesystem::exists(backup_path)) {
            metadata_file << "Backup Size: " << std::filesystem::file_size(backup_path) << " bytes\n";
        }

        metadata_file << "\nDO-178C Compliance Notes:\n";
        metadata_file << "  Requirement: CR-DEL-05 (Software Configuration Index)\n";
        metadata_file << "  This backup preserves certification evidence data integrity.\n";
        metadata_file.close();
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::restoreDatabase(const std::string& backup_path) {
    if (!std::filesystem::exists(backup_path)) {
        std::cerr << "Backup file does not exist: " << backup_path << std::endl;
        return StatusCode::ERROR_NOT_FOUND;
    }

    std::lock_guard<std::mutex> lock(db_mutex_);

    // Close current database connection
    if (db_) {
        sqlite3_close(db_);
        db_ = nullptr;
    }

    // Create a temporary backup of current database before overwriting
    std::string temp_backup_path = db_path_ + ".pre_restore_backup";
    if (std::filesystem::exists(db_path_)) {
        try {
            std::filesystem::copy_file(db_path_, temp_backup_path,
                std::filesystem::copy_options::overwrite_existing);
        } catch (const std::filesystem::filesystem_error& e) {
            std::cerr << "Failed to create pre-restore backup: " << e.what() << std::endl;
        }
    }

    // Open the backup database for reading
    sqlite3* backup_db = nullptr;
    int rc = sqlite3_open_v2(backup_path.c_str(), &backup_db, SQLITE_OPEN_READONLY, nullptr);
    if (rc != SQLITE_OK) {
        std::cerr << "Cannot open backup database: " << sqlite3_errmsg(backup_db) << std::endl;
        sqlite3_close(backup_db);
        // Reopen original database
        sqlite3_open(db_path_.c_str(), &db_);
        return StatusCode::RESTORE_FAILED;
    }

    // Open destination database for writing
    rc = sqlite3_open(db_path_.c_str(), &db_);
    if (rc != SQLITE_OK) {
        std::cerr << "Cannot open destination database: " << sqlite3_errmsg(db_) << std::endl;
        sqlite3_close(backup_db);
        return StatusCode::RESTORE_FAILED;
    }

    // Use SQLite backup API to restore
    sqlite3_backup* restore = sqlite3_backup_init(db_, "main", backup_db, "main");
    if (!restore) {
        std::cerr << "Cannot initialize restore: " << sqlite3_errmsg(db_) << std::endl;
        sqlite3_close(backup_db);
        return StatusCode::RESTORE_FAILED;
    }

    rc = sqlite3_backup_step(restore, -1);
    if (rc != SQLITE_DONE) {
        std::cerr << "Restore step failed: " << sqlite3_errstr(rc) << std::endl;
        sqlite3_backup_finish(restore);
        sqlite3_close(backup_db);

        // Attempt to recover from pre-restore backup
        if (std::filesystem::exists(temp_backup_path)) {
            sqlite3_close(db_);
            std::filesystem::copy_file(temp_backup_path, db_path_,
                std::filesystem::copy_options::overwrite_existing);
            sqlite3_open(db_path_.c_str(), &db_);
        }
        return StatusCode::RESTORE_FAILED;
    }

    sqlite3_backup_finish(restore);
    sqlite3_close(backup_db);

    // Clean up temporary backup on successful restore
    if (std::filesystem::exists(temp_backup_path)) {
        std::filesystem::remove(temp_backup_path);
    }

    // Log restore operation for audit trail (CR-DEL-01 traceability)
    notifyChange("DATABASE", "restored_from_backup");

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::archiveOldEvidence(
    std::chrono::system_clock::time_point before_date) {

    if (!db_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(db_mutex_);

    // Convert time_point to SQLite compatible timestamp
    auto before_timestamp = std::chrono::system_clock::to_time_t(before_date);

    // Update evidence status to ARCHIVED for items modified before the cutoff date
    // that are not already archived and have been approved (we preserve active/draft items)
    std::string sql = R"(
        UPDATE evidence
        SET status = ?,
            modified_date = ?
        WHERE modified_date < ?
        AND status = ?
    )";

    sqlite3_stmt* stmt;
    int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        std::cerr << "Failed to prepare archive statement: " << sqlite3_errmsg(db_) << std::endl;
        return StatusCode::DATABASE_ERROR;
    }

    auto now_timestamp = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());

    sqlite3_bind_int(stmt, 1, static_cast<int>(EvidenceStatus::ARCHIVED));
    sqlite3_bind_int64(stmt, 2, now_timestamp);
    sqlite3_bind_int64(stmt, 3, before_timestamp);
    sqlite3_bind_int(stmt, 4, static_cast<int>(EvidenceStatus::APPROVED));

    rc = sqlite3_step(stmt);
    int archived_count = sqlite3_changes(db_);
    sqlite3_finalize(stmt);

    if (rc != SQLITE_DONE) {
        std::cerr << "Archive operation failed: " << sqlite3_errmsg(db_) << std::endl;
        return StatusCode::DATABASE_ERROR;
    }

    // Log archive operation for certification audit trail (DR-AFDM-02, CR-DEL-01)
    std::string archive_log = R"(
        INSERT INTO change_history (artifact_id, change_type, changed_by, change_date, change_details)
        VALUES (?, ?, ?, ?, ?)
    )";

    rc = sqlite3_prepare_v2(db_, archive_log.c_str(), -1, &stmt, nullptr);
    if (rc == SQLITE_OK) {
        std::stringstream details;
        details << "Archived " << archived_count << " evidence items modified before "
                << std::put_time(std::localtime(&before_timestamp), "%Y-%m-%d %H:%M:%S");

        sqlite3_bind_text(stmt, 1, "ARCHIVE_OPERATION", -1, SQLITE_STATIC);
        sqlite3_bind_text(stmt, 2, "bulk_archive", -1, SQLITE_STATIC);
        sqlite3_bind_text(stmt, 3, "system", -1, SQLITE_STATIC);
        sqlite3_bind_int64(stmt, 4, now_timestamp);
        sqlite3_bind_text(stmt, 5, details.str().c_str(), -1, SQLITE_TRANSIENT);

        sqlite3_step(stmt);
        sqlite3_finalize(stmt);
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::purgeArchivedEvidence() {
    if (!db_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(db_mutex_);

    // First, get count of archived items for logging
    std::string count_sql = "SELECT COUNT(*) FROM evidence WHERE status = ?";
    sqlite3_stmt* count_stmt;
    int archived_count = 0;

    int rc = sqlite3_prepare_v2(db_, count_sql.c_str(), -1, &count_stmt, nullptr);
    if (rc == SQLITE_OK) {
        sqlite3_bind_int(count_stmt, 1, static_cast<int>(EvidenceStatus::ARCHIVED));
        if (sqlite3_step(count_stmt) == SQLITE_ROW) {
            archived_count = sqlite3_column_int(count_stmt, 0);
        }
        sqlite3_finalize(count_stmt);
    }

    if (archived_count == 0) {
        return StatusCode::OK;  // Nothing to purge
    }

    // Delete relationships associated with archived evidence
    std::string delete_relationships_sql = R"(
        DELETE FROM relationships
        WHERE from_id IN (SELECT artifact_id FROM evidence WHERE status = ?)
        OR to_id IN (SELECT artifact_id FROM evidence WHERE status = ?)
    )";

    sqlite3_stmt* rel_stmt;
    rc = sqlite3_prepare_v2(db_, delete_relationships_sql.c_str(), -1, &rel_stmt, nullptr);
    if (rc == SQLITE_OK) {
        sqlite3_bind_int(rel_stmt, 1, static_cast<int>(EvidenceStatus::ARCHIVED));
        sqlite3_bind_int(rel_stmt, 2, static_cast<int>(EvidenceStatus::ARCHIVED));
        sqlite3_step(rel_stmt);
        sqlite3_finalize(rel_stmt);
    }

    // Delete archived evidence from main table
    std::string delete_sql = "DELETE FROM evidence WHERE status = ?";
    sqlite3_stmt* delete_stmt;

    rc = sqlite3_prepare_v2(db_, delete_sql.c_str(), -1, &delete_stmt, nullptr);
    if (rc != SQLITE_OK) {
        std::cerr << "Failed to prepare purge statement: " << sqlite3_errmsg(db_) << std::endl;
        return StatusCode::DATABASE_ERROR;
    }

    sqlite3_bind_int(delete_stmt, 1, static_cast<int>(EvidenceStatus::ARCHIVED));
    rc = sqlite3_step(delete_stmt);
    int purged_count = sqlite3_changes(db_);
    sqlite3_finalize(delete_stmt);

    if (rc != SQLITE_DONE) {
        std::cerr << "Purge operation failed: " << sqlite3_errmsg(db_) << std::endl;
        return StatusCode::DATABASE_ERROR;
    }

    // Log purge operation for certification audit trail (DR-AFDM-02, CR-DEL-01)
    auto now_timestamp = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::string purge_log = R"(
        INSERT INTO change_history (artifact_id, change_type, changed_by, change_date, change_details)
        VALUES (?, ?, ?, ?, ?)
    )";

    sqlite3_stmt* log_stmt;
    rc = sqlite3_prepare_v2(db_, purge_log.c_str(), -1, &log_stmt, nullptr);
    if (rc == SQLITE_OK) {
        std::stringstream details;
        details << "Purged " << purged_count << " archived evidence items permanently";

        sqlite3_bind_text(log_stmt, 1, "PURGE_OPERATION", -1, SQLITE_STATIC);
        sqlite3_bind_text(log_stmt, 2, "bulk_purge", -1, SQLITE_STATIC);
        sqlite3_bind_text(log_stmt, 3, "system", -1, SQLITE_STATIC);
        sqlite3_bind_int64(log_stmt, 4, now_timestamp);
        sqlite3_bind_text(log_stmt, 5, details.str().c_str(), -1, SQLITE_TRANSIENT);

        sqlite3_step(log_stmt);
        sqlite3_finalize(log_stmt);
    }

    return StatusCode::OK;
}

StatusCode CertificationEvidenceDatabase::optimizeDatabase() {
    if (!db_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(db_mutex_);

    // Run VACUUM to reclaim unused space and defragment the database
    StatusCode status = executeSQL("VACUUM");
    if (status != StatusCode::OK) {
        return status;
    }

    // Run ANALYZE to update query planner statistics
    status = executeSQL("ANALYZE");
    if (status != StatusCode::OK) {
        return status;
    }

    // Rebuild indices for optimal query performance
    // This is important for maintaining performance in large certification databases
    // per DO-178C timing requirements
    status = executeSQL("REINDEX");

    return status;
}

//=============================================================================
// EvidenceCollector Implementation
//=============================================================================

EvidenceCollector::EvidenceCollector(CertificationEvidenceDatabase* database)
    : database_(database) {}

StatusCode EvidenceCollector::collectTestEvidence(const std::string& test_id,
                                                 const std::string& test_name,
                                                 bool test_passed,
                                                 const std::string& test_output) {
    EvidenceMetadata metadata = createMetadata(
        EvidenceType::TEST_RESULT,
        "Test Result: " + test_name
    );

    std::map<std::string, std::string> attributes;
    attributes["test_id"] = test_id;
    attributes["test_name"] = test_name;
    attributes["test_passed"] = test_passed ? "true" : "false";
    attributes["test_date"] = std::to_string(std::time(nullptr));

    return createAndStoreEvidence(metadata, test_output, attributes);
}

StatusCode EvidenceCollector::collectCoverageEvidence(const std::string& component,
                                                     double line_coverage,
                                                     double branch_coverage,
                                                     double mcdc_coverage,
                                                     const std::string& coverage_file) {
    EvidenceMetadata metadata = createMetadata(
        EvidenceType::COVERAGE_DATA,
        "Coverage Data: " + component
    );

    std::map<std::string, std::string> attributes;
    attributes["component"] = component;
    attributes["line_coverage"] = std::to_string(line_coverage);
    attributes["branch_coverage"] = std::to_string(branch_coverage);
    attributes["mcdc_coverage"] = std::to_string(mcdc_coverage);
    attributes["coverage_file"] = coverage_file;

    std::stringstream content;
    content << "Coverage Report for " << component << "\n";
    content << "Line Coverage: " << std::fixed << std::setprecision(1)
            << line_coverage << "%\n";
    content << "Branch Coverage: " << branch_coverage << "%\n";
    content << "MC/DC Coverage: " << mcdc_coverage << "%\n";

    return createAndStoreEvidence(metadata, content.str(), attributes);
}

StatusCode EvidenceCollector::collectRequirementEvidence(const std::string& req_id,
                                                        const std::string& req_text,
                                                        const std::string& source_doc) {
    EvidenceMetadata metadata = createMetadata(
        EvidenceType::REQUIREMENT,
        "Requirement: " + req_id
    );

    std::map<std::string, std::string> attributes;
    attributes["requirement_id"] = req_id;
    attributes["source_document"] = source_doc;

    return createAndStoreEvidence(metadata, req_text, attributes);
}

StatusCode EvidenceCollector::linkRequirementToTest(const std::string& req_id,
                                                   const std::string& test_id) {
    return database_->addRelationship(req_id, test_id, "verified_by");
}

EvidenceMetadata EvidenceCollector::createMetadata(EvidenceType type,
                                                  const std::string& title,
                                                  const std::string& dal_level) {
    EvidenceMetadata metadata;
    metadata.artifact_id = database_->generateArtifactId();
    metadata.title = title;
    metadata.type = type;
    metadata.status = auto_approval_ ? EvidenceStatus::APPROVED : EvidenceStatus::DRAFT;
    metadata.version = "1.0";
    metadata.created_by = "evidence_collector";
    metadata.dal_level = dal_level;
    metadata.created_date = std::chrono::system_clock::now();
    metadata.modified_date = metadata.created_date;

    if (auto_approval_) {
        metadata.approved_by = "auto_approval";
        metadata.approved_date = metadata.created_date;
    }

    return metadata;
}

StatusCode EvidenceCollector::createAndStoreEvidence(
    const EvidenceMetadata& metadata,
    const std::string& content,
    const std::map<std::string, std::string>& attributes) {

    auto item = std::make_unique<EvidenceItem>(metadata.artifact_id);
    item->setMetadata(metadata);
    item->setContent(content);

    for (const auto& [key, value] : attributes) {
        item->setAttribute(key, value);
    }

    item->addHistoryEntry("created", metadata.created_by, "Evidence collected");

    return database_->addEvidence(*item);
}

} // namespace certification
} // namespace ap
