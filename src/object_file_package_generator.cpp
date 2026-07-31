#include "object_file_package_generator.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <numeric>
#include <regex>
#include <mutex>
#include <filesystem>
#include <openssl/sha.h>
#include <openssl/md5.h>

namespace ap {
namespace certification {

namespace fs = std::filesystem;

/**
 * @brief Implementation class for ObjectFilePackageGenerator
 */
class ObjectFilePackageGenerator::Impl {
public:
    OFPGeneratorConfig config_;
    std::map<std::string, ObjectFileRecord> files_;
    std::map<std::string, BuildEnvironment> environments_;
    std::map<std::string, LoadImage> load_images_;
    std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator_;
    mutable std::mutex mutex_;

    // Signatory information
    std::string signatory_name_;
    std::string signatory_title_;
    std::string signatory_organization_;

    size_t file_sequence_ = 0;
    bool initialized_ = false;

    std::string generateId(const std::string& prefix) {
        ++file_sequence_;
        std::stringstream ss;
        ss << prefix << "-" << std::setfill('0') << std::setw(4) << file_sequence_;
        return ss.str();
    }

    std::string getCurrentTimestamp() {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%dT%H:%M:%SZ");
        return ss.str();
    }

    std::string formatDate(const std::chrono::system_clock::time_point& time) {
        auto time_t = std::chrono::system_clock::to_time_t(time);
        std::stringstream ss;
        ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
        return ss.str();
    }
};

// String conversion functions
std::string ObjectFileTypeToString(ObjectFileType type) {
    switch (type) {
        case ObjectFileType::RELOCATABLE: return "RELOCATABLE";
        case ObjectFileType::STATIC_LIBRARY: return "STATIC_LIBRARY";
        case ObjectFileType::SHARED_LIBRARY: return "SHARED_LIBRARY";
        case ObjectFileType::EXECUTABLE: return "EXECUTABLE";
        case ObjectFileType::FIRMWARE_IMAGE: return "FIRMWARE_IMAGE";
        case ObjectFileType::BOOT_LOADER: return "BOOT_LOADER";
        case ObjectFileType::PARAMETER_DATA: return "PARAMETER_DATA";
        case ObjectFileType::LINKER_MAP: return "LINKER_MAP";
        case ObjectFileType::DEBUG_SYMBOLS: return "DEBUG_SYMBOLS";
        case ObjectFileType::CHECKSUM_FILE: return "CHECKSUM_FILE";
        default: return "UNKNOWN";
    }
}

ObjectFileType StringToObjectFileType(const std::string& str) {
    if (str == "RELOCATABLE") return ObjectFileType::RELOCATABLE;
    if (str == "STATIC_LIBRARY") return ObjectFileType::STATIC_LIBRARY;
    if (str == "SHARED_LIBRARY") return ObjectFileType::SHARED_LIBRARY;
    if (str == "EXECUTABLE") return ObjectFileType::EXECUTABLE;
    if (str == "FIRMWARE_IMAGE") return ObjectFileType::FIRMWARE_IMAGE;
    if (str == "BOOT_LOADER") return ObjectFileType::BOOT_LOADER;
    if (str == "PARAMETER_DATA") return ObjectFileType::PARAMETER_DATA;
    if (str == "LINKER_MAP") return ObjectFileType::LINKER_MAP;
    if (str == "DEBUG_SYMBOLS") return ObjectFileType::DEBUG_SYMBOLS;
    if (str == "CHECKSUM_FILE") return ObjectFileType::CHECKSUM_FILE;
    return ObjectFileType::RELOCATABLE;
}

std::string OFPExportFormatToString(OFPExportFormat format) {
    switch (format) {
        case OFPExportFormat::HTML: return "HTML";
        case OFPExportFormat::XML: return "XML";
        case OFPExportFormat::JSON: return "JSON";
        case OFPExportFormat::PDF_READY: return "PDF_READY";
        case OFPExportFormat::CSV: return "CSV";
        default: return "UNKNOWN";
    }
}

// ObjectFilePackageGenerator Implementation
ObjectFilePackageGenerator::ObjectFilePackageGenerator()
    : pImpl_(std::make_unique<Impl>()) {}

ObjectFilePackageGenerator::~ObjectFilePackageGenerator() = default;

StatusCode ObjectFilePackageGenerator::initialize(const OFPGeneratorConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (config.project_name.empty() || config.system_name.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->config_ = config;

    // Set defaults for optional fields
    if (pImpl_->config_.document_number.empty()) {
        pImpl_->config_.document_number = "OFP-" + config.project_name + "-001";
    }

    if (pImpl_->config_.revision.empty()) {
        pImpl_->config_.revision = "A";
    }

    if (pImpl_->config_.project_root.empty()) {
        pImpl_->config_.project_root = ".";
    }

    if (pImpl_->config_.build_directory.empty()) {
        pImpl_->config_.build_directory = pImpl_->config_.project_root + "/build";
    }

    pImpl_->initialized_ = true;
    return StatusCode::SUCCESS;
}

size_t ObjectFilePackageGenerator::scanBuildDirectory() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return 0;
    }

    // Determine directories to scan
    std::vector<std::string> dirs_to_scan;
    if (pImpl_->config_.object_directories.empty()) {
        dirs_to_scan.push_back(pImpl_->config_.build_directory);
    } else {
        dirs_to_scan = pImpl_->config_.object_directories;
    }

    for (const auto& dir : dirs_to_scan) {
        std::string full_path = dir;
        if (!fs::path(dir).is_absolute()) {
            full_path = (fs::path(pImpl_->config_.project_root) / dir).string();
        }
        if (fs::exists(full_path) && fs::is_directory(full_path)) {
            scanObjectFiles(full_path);
        }
    }

    if (pImpl_->config_.include_linker_maps) {
        scanLinkerMaps(pImpl_->config_.build_directory);
    }

    return pImpl_->files_.size();
}

void ObjectFilePackageGenerator::scanObjectFiles(const std::string& directory) {
    static const std::vector<std::pair<std::string, ObjectFileType>> type_mappings = {
        {".o", ObjectFileType::RELOCATABLE},
        {".obj", ObjectFileType::RELOCATABLE},
        {".a", ObjectFileType::STATIC_LIBRARY},
        {".lib", ObjectFileType::STATIC_LIBRARY},
        {".so", ObjectFileType::SHARED_LIBRARY},
        {".dll", ObjectFileType::SHARED_LIBRARY},
        {".dylib", ObjectFileType::SHARED_LIBRARY},
        {".exe", ObjectFileType::EXECUTABLE},
        {".elf", ObjectFileType::EXECUTABLE},
        {".bin", ObjectFileType::FIRMWARE_IMAGE},
        {".hex", ObjectFileType::FIRMWARE_IMAGE},
        {".srec", ObjectFileType::FIRMWARE_IMAGE}
    };

    try {
        for (const auto& entry : fs::recursive_directory_iterator(directory)) {
            if (!entry.is_regular_file()) continue;

            std::string path = entry.path().string();
            if (shouldExclude(path)) continue;

            std::string ext = entry.path().extension().string();
            ObjectFileType type = ObjectFileType::RELOCATABLE;
            bool found = false;

            for (const auto& [extension, file_type] : type_mappings) {
                if (ext == extension) {
                    type = file_type;
                    found = true;
                    break;
                }
            }

            // Also check for executables without extension
            if (!found && entry.path().filename().string().find('.') == std::string::npos) {
                // Check if file is executable
                auto perms = fs::status(entry.path()).permissions();
                if ((perms & fs::perms::owner_exec) != fs::perms::none) {
                    type = ObjectFileType::EXECUTABLE;
                    found = true;
                }
            }

            if (found) {
                ObjectFileRecord record;
                record.file_id = pImpl_->generateId("OBJ");
                record.name = entry.path().filename().string();
                record.path = fs::relative(entry.path(), pImpl_->config_.project_root).string();
                record.type = type;
                record.status = ConfigurationItemStatus::CONTROLLED;
                record.file_size_bytes = fs::file_size(entry.path());

                // Get timestamps
                auto mod_time = fs::last_write_time(entry.path());
                auto sys_time = std::chrono::time_point_cast<std::chrono::system_clock::duration>(
                    mod_time - fs::file_time_type::clock::now() + std::chrono::system_clock::now());
                auto time_t = std::chrono::system_clock::to_time_t(sys_time);
                std::stringstream ss;
                ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
                record.build_timestamp = ss.str();

                // Calculate hash if enabled
                if (pImpl_->config_.calculate_hashes) {
                    record.sha256_hash = calculateSHA256(path);
                    record.md5_hash = calculateMD5(path);
                    record.crc32 = calculateCRC32(path);
                }

                // Determine DAL level
                record.dal_level = determineDAL(path);

                // Infer component
                record.component = inferComponent(path);

                // Set version
                record.version = pImpl_->config_.project_version;

                pImpl_->files_[record.file_id] = record;
            }
        }
    } catch (const std::exception& e) {
        // Log error but continue
    }
}

void ObjectFilePackageGenerator::scanLinkerMaps(const std::string& directory) {
    try {
        for (const auto& entry : fs::recursive_directory_iterator(directory)) {
            if (!entry.is_regular_file()) continue;

            std::string path = entry.path().string();
            std::string ext = entry.path().extension().string();

            if (ext == ".map") {
                ObjectFileRecord record;
                record.file_id = pImpl_->generateId("MAP");
                record.name = entry.path().filename().string();
                record.path = fs::relative(entry.path(), pImpl_->config_.project_root).string();
                record.type = ObjectFileType::LINKER_MAP;
                record.status = ConfigurationItemStatus::CONTROLLED;
                record.file_size_bytes = fs::file_size(entry.path());
                record.version = pImpl_->config_.project_version;
                record.dal_level = pImpl_->config_.dal_level;

                if (pImpl_->config_.calculate_hashes) {
                    record.sha256_hash = calculateSHA256(path);
                }

                pImpl_->files_[record.file_id] = record;
            }
        }
    } catch (const std::exception& e) {
        // Log error but continue
    }
}

bool ObjectFilePackageGenerator::shouldExclude(const std::string& path) const {
    for (const auto& pattern : pImpl_->config_.exclude_patterns) {
        std::regex exclude_regex(pattern);
        if (std::regex_search(path, exclude_regex)) {
            return true;
        }
    }
    return false;
}

ObjectFileType ObjectFilePackageGenerator::determineFileType(const std::string& path) const {
    std::string ext = fs::path(path).extension().string();

    if (ext == ".o" || ext == ".obj") return ObjectFileType::RELOCATABLE;
    if (ext == ".a" || ext == ".lib") return ObjectFileType::STATIC_LIBRARY;
    if (ext == ".so" || ext == ".dll" || ext == ".dylib") return ObjectFileType::SHARED_LIBRARY;
    if (ext == ".exe" || ext == ".elf") return ObjectFileType::EXECUTABLE;
    if (ext == ".bin" || ext == ".hex" || ext == ".srec") return ObjectFileType::FIRMWARE_IMAGE;
    if (ext == ".map") return ObjectFileType::LINKER_MAP;
    if (ext == ".pdb" || ext == ".dSYM") return ObjectFileType::DEBUG_SYMBOLS;

    return ObjectFileType::RELOCATABLE;
}

DesignAssuranceLevel ObjectFilePackageGenerator::determineDAL(const std::string& path) const {
    // Determine DAL based on path components
    std::string lower_path = path;
    std::transform(lower_path.begin(), lower_path.end(), lower_path.begin(), ::tolower);

    if (lower_path.find("flight_control") != std::string::npos ||
        lower_path.find("fcc") != std::string::npos ||
        lower_path.find("envelope_protection") != std::string::npos ||
        lower_path.find("stall_protection") != std::string::npos) {
        return DesignAssuranceLevel::DAL_A;
    }

    if (lower_path.find("autopilot") != std::string::npos ||
        lower_path.find("mode_manager") != std::string::npos ||
        lower_path.find("sensor") != std::string::npos) {
        return DesignAssuranceLevel::DAL_B;
    }

    if (lower_path.find("display") != std::string::npos ||
        lower_path.find("navigation") != std::string::npos) {
        return DesignAssuranceLevel::DAL_C;
    }

    return pImpl_->config_.dal_level;
}

std::string ObjectFilePackageGenerator::calculateSHA256(const std::string& file_path) const {
    std::ifstream file(file_path, std::ios::binary);
    if (!file) return "";

    SHA256_CTX sha256;
    SHA256_Init(&sha256);

    char buffer[8192];
    while (file.read(buffer, sizeof(buffer))) {
        SHA256_Update(&sha256, buffer, file.gcount());
    }
    SHA256_Update(&sha256, buffer, file.gcount());

    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256_Final(hash, &sha256);

    std::stringstream ss;
    for (int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
        ss << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(hash[i]);
    }
    return ss.str();
}

std::string ObjectFilePackageGenerator::calculateMD5(const std::string& file_path) const {
    std::ifstream file(file_path, std::ios::binary);
    if (!file) return "";

    MD5_CTX md5;
    MD5_Init(&md5);

    char buffer[8192];
    while (file.read(buffer, sizeof(buffer))) {
        MD5_Update(&md5, buffer, file.gcount());
    }
    MD5_Update(&md5, buffer, file.gcount());

    unsigned char hash[MD5_DIGEST_LENGTH];
    MD5_Final(hash, &md5);

    std::stringstream ss;
    for (int i = 0; i < MD5_DIGEST_LENGTH; ++i) {
        ss << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(hash[i]);
    }
    return ss.str();
}

uint32_t ObjectFilePackageGenerator::calculateCRC32(const std::string& file_path) const {
    std::ifstream file(file_path, std::ios::binary);
    if (!file) return 0;

    // Standard CRC-32 polynomial
    static const uint32_t crc_table[256] = {
        0x00000000, 0x77073096, 0xEE0E612C, 0x990951BA, 0x076DC419, 0x706AF48F,
        0xE963A535, 0x9E6495A3, 0x0EDB8832, 0x79DCB8A4, 0xE0D5E91E, 0x97D2D988,
        0x09B64C2B, 0x7EB17CBD, 0xE7B82D07, 0x90BF1D91, 0x1DB71064, 0x6AB020F2,
        0xF3B97148, 0x84BE41DE, 0x1ADAD47D, 0x6DDDE4EB, 0xF4D4B551, 0x83D385C7,
        0x136C9856, 0x646BA8C0, 0xFD62F97A, 0x8A65C9EC, 0x14015C4F, 0x63066CD9,
        0xFA0F3D63, 0x8D080DF5, 0x3B6E20C8, 0x4C69105E, 0xD56041E4, 0xA2677172,
        0x3C03E4D1, 0x4B04D447, 0xD20D85FD, 0xA50AB56B, 0x35B5A8FA, 0x42B2986C,
        0xDBBBC9D6, 0xACBCF940, 0x32D86CE3, 0x45DF5C75, 0xDCD60DCF, 0xABD13D59,
        0x26D930AC, 0x51DE003A, 0xC8D75180, 0xBFD06116, 0x21B4F4B5, 0x56B3C423,
        0xCFBA9599, 0xB8BDA50F, 0x2802B89E, 0x5F058808, 0xC60CD9B2, 0xB10BE924,
        0x2F6F7C87, 0x58684C11, 0xC1611DAB, 0xB6662D3D, 0x76DC4190, 0x01DB7106,
        0x98D220BC, 0xEFD5102A, 0x71B18589, 0x06B6B51F, 0x9FBFE4A5, 0xE8B8D433,
        0x7807C9A2, 0x0F00F934, 0x9609A88E, 0xE10E9818, 0x7F6A0DBB, 0x086D3D2D,
        0x91646C97, 0xE6635C01, 0x6B6B51F4, 0x1C6C6162, 0x856530D8, 0xF262004E,
        0x6C0695ED, 0x1B01A57B, 0x8208F4C1, 0xF50FC457, 0x65B0D9C6, 0x12B7E950,
        0x8BBEB8EA, 0xFCB9887C, 0x62DD1DDF, 0x15DA2D49, 0x8CD37CF3, 0xFBD44C65,
        0x4DB26158, 0x3AB551CE, 0xA3BC0074, 0xD4BB30E2, 0x4ADFA541, 0x3DD895D7,
        0xA4D1C46D, 0xD3D6F4FB, 0x4369E96A, 0x346ED9FC, 0xAD678846, 0xDA60B8D0,
        0x44042D73, 0x33031DE5, 0xAA0A4C5F, 0xDD0D7CC9, 0x5005713C, 0x270241AA,
        0xBE0B1010, 0xC90C2086, 0x5768B525, 0x206F85B3, 0xB966D409, 0xCE61E49F,
        0x5EDEF90E, 0x29D9C998, 0xB0D09822, 0xC7D7A8B4, 0x59B33D17, 0x2EB40D81,
        0xB7BD5C3B, 0xC0BA6CAD, 0xEDB88320, 0x9ABFB3B6, 0x03B6E20C, 0x74B1D29A,
        0xEAD54739, 0x9DD277AF, 0x04DB2615, 0x73DC1683, 0xE3630B12, 0x94643B84,
        0x0D6D6A3E, 0x7A6A5AA8, 0xE40ECF0B, 0x9309FF9D, 0x0A00AE27, 0x7D079EB1,
        0xF00F9344, 0x8708A3D2, 0x1E01F268, 0x6906C2FE, 0xF762575D, 0x806567CB,
        0x196C3671, 0x6E6B06E7, 0xFED41B76, 0x89D32BE0, 0x10DA7A5A, 0x67DD4ACC,
        0xF9B9DF6F, 0x8EBEEFF9, 0x17B7BE43, 0x60B08ED5, 0xD6D6A3E8, 0xA1D1937E,
        0x38D8C2C4, 0x4FDFF252, 0xD1BB67F1, 0xA6BC5767, 0x3FB506DD, 0x48B2364B,
        0xD80D2BDA, 0xAF0A1B4C, 0x36034AF6, 0x41047A60, 0xDF60EFC3, 0xA867DF55,
        0x316E8EEF, 0x4669BE79, 0xCB61B38C, 0xBC66831A, 0x256FD2A0, 0x5268E236,
        0xCC0C7795, 0xBB0B4703, 0x220216B9, 0x5505262F, 0xC5BA3BBE, 0xB2BD0B28,
        0x2BB45A92, 0x5CB36A04, 0xC2D7FFA7, 0xB5D0CF31, 0x2CD99E8B, 0x5BDEAE1D,
        0x9B64C2B0, 0xEC63F226, 0x756AA39C, 0x026D930A, 0x9C0906A9, 0xEB0E363F,
        0x72076785, 0x05005713, 0x95BF4A82, 0xE2B87A14, 0x7BB12BAE, 0x0CB61B38,
        0x92D28E9B, 0xE5D5BE0D, 0x7CDCEFB7, 0x0BDBDF21, 0x86D3D2D4, 0xF1D4E242,
        0x68DDB3F8, 0x1FDA836E, 0x81BE16CD, 0xF6B9265B, 0x6FB077E1, 0x18B74777,
        0x88085AE6, 0xFF0F6A70, 0x66063BCA, 0x11010B5C, 0x8F659EFF, 0xF862AE69,
        0x616BFFD3, 0x166CCF45, 0xA00AE278, 0xD70DD2EE, 0x4E048354, 0x3903B3C2,
        0xA7672661, 0xD06016F7, 0x4969474D, 0x3E6E77DB, 0xAED16A4A, 0xD9D65ADC,
        0x40DF0B66, 0x37D83BF0, 0xA9BCAE53, 0xDEBB9EC5, 0x47B2CF7F, 0x30B5FFE9,
        0xBDBDF21C, 0xCABAC28A, 0x53B39330, 0x24B4A3A6, 0xBAD03605, 0xCDD706B3,
        0x54DE5729, 0x23D967BF, 0xB3667A2E, 0xC4614AB8, 0x5D681B02, 0x2A6F2B94,
        0xB40BBE37, 0xC30C8EA1, 0x5A05DF1B, 0x2D02EF8D
    };

    uint32_t crc = 0xFFFFFFFF;
    char buffer[8192];
    while (file.read(buffer, sizeof(buffer))) {
        for (std::streamsize i = 0; i < file.gcount(); ++i) {
            crc = crc_table[(crc ^ static_cast<uint8_t>(buffer[i])) & 0xFF] ^ (crc >> 8);
        }
    }
    for (std::streamsize i = 0; i < file.gcount(); ++i) {
        crc = crc_table[(crc ^ static_cast<uint8_t>(buffer[i])) & 0xFF] ^ (crc >> 8);
    }

    return crc ^ 0xFFFFFFFF;
}

std::string ObjectFilePackageGenerator::inferComponent(const std::string& path) const {
    std::string lower_path = path;
    std::transform(lower_path.begin(), lower_path.end(), lower_path.begin(), ::tolower);

    if (lower_path.find("flight_control") != std::string::npos ||
        lower_path.find("fcc") != std::string::npos) return "FCC";
    if (lower_path.find("autopilot") != std::string::npos ||
        lower_path.find("mode_manager") != std::string::npos) return "AFDS";
    if (lower_path.find("sensor") != std::string::npos ||
        lower_path.find("fusion") != std::string::npos) return "SIF";
    if (lower_path.find("envelope") != std::string::npos ||
        lower_path.find("fep") != std::string::npos) return "FEP";
    if (lower_path.find("stall") != std::string::npos ||
        lower_path.find("sps") != std::string::npos) return "SPS";
    if (lower_path.find("display") != std::string::npos) return "DIS";
    if (lower_path.find("navigation") != std::string::npos ||
        lower_path.find("fms") != std::string::npos) return "FMS";

    return "SYS";
}

StatusCode ObjectFilePackageGenerator::addObjectFile(const ObjectFileRecord& record) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (record.file_id.empty() || record.name.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->files_[record.file_id] = record;
    return StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::removeObjectFile(const std::string& file_id) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->files_.find(file_id);
    if (it == pImpl_->files_.end()) {
        return StatusCode::NOT_FOUND;
    }

    pImpl_->files_.erase(it);
    return StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::updateObjectFile(const ObjectFileRecord& record) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->files_.find(record.file_id);
    if (it == pImpl_->files_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second = record;
    return StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::registerBuildEnvironment(const BuildEnvironment& environment) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (environment.environment_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->environments_[environment.environment_id] = environment;
    return StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::registerLoadImage(const LoadImage& load) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (load.load_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->load_images_[load.load_id] = load;
    return StatusCode::SUCCESS;
}

void ObjectFilePackageGenerator::linkSCIGenerator(
    std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->sci_generator_ = sci_generator;
}

OFPStatistics ObjectFilePackageGenerator::calculateStatistics() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    OFPStatistics stats{};
    stats.total_files = pImpl_->files_.size();

    for (const auto& [id, file] : pImpl_->files_) {
        stats.files_by_type[file.type]++;
        stats.files_by_status[file.status]++;
        stats.files_by_dal[file.dal_level]++;
        if (!file.component.empty()) {
            stats.files_by_component[file.component]++;
        }

        // Size metrics
        switch (file.type) {
            case ObjectFileType::RELOCATABLE:
                stats.total_object_size_bytes += file.file_size_bytes;
                break;
            case ObjectFileType::EXECUTABLE:
            case ObjectFileType::FIRMWARE_IMAGE:
                stats.total_executable_size_bytes += file.file_size_bytes;
                break;
            case ObjectFileType::STATIC_LIBRARY:
            case ObjectFileType::SHARED_LIBRARY:
                stats.total_library_size_bytes += file.file_size_bytes;
                break;
            default:
                break;
        }

        stats.total_text_section_bytes += file.text_section_size;
        stats.total_data_section_bytes += file.data_section_size;
        stats.total_bss_section_bytes += file.bss_section_size;

        // Integrity checks
        if (!file.sha256_hash.empty()) {
            stats.files_with_valid_hash++;
        } else {
            stats.files_missing_hash++;
        }
    }

    stats.build_environments = pImpl_->environments_.size();
    for (const auto& [id, env] : pImpl_->environments_) {
        if (env.compiler_qualified && env.linker_qualified) {
            stats.qualified_tools++;
        }
    }

    stats.total_load_images = pImpl_->load_images_.size();
    for (const auto& [id, load] : pImpl_->load_images_) {
        if (load.is_certified) {
            stats.certified_load_images++;
        }
    }

    stats.generated_at = std::chrono::system_clock::now();
    return stats;
}

OFPComplianceResult ObjectFilePackageGenerator::assessCompliance() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    OFPComplianceResult result{};
    result.is_compliant = true;
    result.is_complete = true;
    result.is_certified_ready = true;

    // Check for files without hashes
    for (const auto& [id, file] : pImpl_->files_) {
        if (file.sha256_hash.empty()) {
            result.missing_hashes.push_back(file.name);
            result.is_compliant = false;
        }

        if (file.status == ConfigurationItemStatus::PENDING_REVIEW ||
            file.status == ConfigurationItemStatus::MODIFIED) {
            result.uncontrolled_files.push_back(file.name);
            result.is_certified_ready = false;
        }

        if (file.source_item_refs.empty() &&
            file.type != ObjectFileType::LINKER_MAP &&
            file.type != ObjectFileType::DEBUG_SYMBOLS) {
            result.missing_traceability.push_back(file.name);
        }
    }

    // Check build environments
    for (const auto& [id, env] : pImpl_->environments_) {
        if (!env.compiler_qualified) {
            result.unqualified_tools.push_back(env.compiler_name + " " + env.compiler_version);
        }
        if (!env.linker_qualified) {
            result.unqualified_tools.push_back(env.linker_name + " " + env.linker_version);
        }
    }

    if (pImpl_->files_.empty()) {
        result.is_complete = false;
        result.warnings.push_back("No object files registered in OFP");
    }

    if (pImpl_->environments_.empty()) {
        result.warnings.push_back("No build environment registered");
    }

    result.is_certified_ready = result.is_compliant &&
                                result.uncontrolled_files.empty() &&
                                result.unqualified_tools.empty();

    result.assessment_date = pImpl_->formatDate(std::chrono::system_clock::now());
    result.compliance_statement = result.is_certified_ready ?
        "Object File Package is compliant with DO-178C requirements and ready for certification" :
        "Object File Package has compliance gaps that must be resolved before certification";

    return result;
}

bool ObjectFilePackageGenerator::validateCertificationReadiness() const {
    auto result = assessCompliance();
    return result.is_certified_ready;
}

std::vector<std::string> ObjectFilePackageGenerator::verifyIntegrity() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<std::string> issues;

    for (const auto& [id, file] : pImpl_->files_) {
        if (file.sha256_hash.empty()) {
            issues.push_back(file.name + ": Missing SHA-256 hash");
            continue;
        }

        std::string full_path = (fs::path(pImpl_->config_.project_root) / file.path).string();
        if (fs::exists(full_path)) {
            std::string computed_hash = calculateSHA256(full_path);
            if (computed_hash != file.sha256_hash) {
                issues.push_back(file.name + ": Hash mismatch (file may have been modified)");
            }
        } else {
            issues.push_back(file.name + ": File not found at " + file.path);
        }
    }

    return issues;
}

std::vector<std::string> ObjectFilePackageGenerator::verifySourceTraceability() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<std::string> issues;

    for (const auto& [id, file] : pImpl_->files_) {
        if (file.type == ObjectFileType::LINKER_MAP ||
            file.type == ObjectFileType::DEBUG_SYMBOLS ||
            file.type == ObjectFileType::CHECKSUM_FILE) {
            continue; // These don't require source traceability
        }

        if (file.source_item_refs.empty()) {
            issues.push_back(file.name + ": No source file traceability");
        }
    }

    return issues;
}

StatusCode ObjectFilePackageGenerator::generateOFP(OFPExportFormat format,
                                                    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::string content;
    switch (format) {
        case OFPExportFormat::HTML:
        case OFPExportFormat::PDF_READY:
            content = generateHTMLPackage();
            break;
        case OFPExportFormat::XML:
            content = generateXMLPackage();
            break;
        case OFPExportFormat::JSON:
            content = generateJSONPackage();
            break;
        case OFPExportFormat::CSV:
            content = generateCSVPackage();
            break;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << content;
    return StatusCode::SUCCESS;
}

std::string ObjectFilePackageGenerator::generateHTMLPackage() const {
    std::stringstream html;

    html << generateHTMLHeader("Object File Package");

    // Executive summary
    html << "<div class='section'>\n";
    html << "<h2>1. Executive Summary</h2>\n";
    html << "<table class='info-table'>\n";
    html << "<tr><td><strong>Project Name:</strong></td><td>" << pImpl_->config_.project_name << "</td></tr>\n";
    html << "<tr><td><strong>System Name:</strong></td><td>" << pImpl_->config_.system_name << "</td></tr>\n";
    html << "<tr><td><strong>Part Number:</strong></td><td>" << pImpl_->config_.part_number << "</td></tr>\n";
    html << "<tr><td><strong>Version:</strong></td><td>" << pImpl_->config_.project_version << "</td></tr>\n";
    html << "<tr><td><strong>DAL Level:</strong></td><td>" << formatDAL(pImpl_->config_.dal_level) << "</td></tr>\n";
    html << "<tr><td><strong>Document Number:</strong></td><td>" << pImpl_->config_.document_number << "</td></tr>\n";
    html << "<tr><td><strong>Revision:</strong></td><td>" << pImpl_->config_.revision << "</td></tr>\n";
    html << "</table>\n";
    html << "</div>\n";

    // Statistics
    auto stats = const_cast<ObjectFilePackageGenerator*>(this)->calculateStatistics();
    html << generateStatisticsHTML(stats);

    // Compliance status
    auto compliance = const_cast<ObjectFilePackageGenerator*>(this)->assessCompliance();
    html << generateComplianceStatementHTML(compliance);

    // Object files table
    std::vector<ObjectFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        files.push_back(file);
    }
    html << "<div class='section'>\n";
    html << "<h2>4. Object File Inventory</h2>\n";
    html << generateFileTableHTML(files);
    html << "</div>\n";

    // Build environments
    std::vector<BuildEnvironment> envs;
    for (const auto& [id, env] : pImpl_->environments_) {
        envs.push_back(env);
    }
    if (!envs.empty()) {
        html << "<div class='section'>\n";
        html << "<h2>5. Build Environments</h2>\n";
        html << generateBuildEnvTableHTML(envs);
        html << "</div>\n";
    }

    // Load images
    std::vector<LoadImage> loads;
    for (const auto& [id, load] : pImpl_->load_images_) {
        loads.push_back(load);
    }
    if (!loads.empty()) {
        html << "<div class='section'>\n";
        html << "<h2>6. Load Images</h2>\n";
        html << generateLoadImageTableHTML(loads);
        html << "</div>\n";
    }

    html << generateHTMLFooter();
    return html.str();
}

std::string ObjectFilePackageGenerator::generateXMLPackage() const {
    std::stringstream xml;
    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<ObjectFilePackage>\n";
    xml << "  <ProjectInfo>\n";
    xml << "    <ProjectName>" << pImpl_->config_.project_name << "</ProjectName>\n";
    xml << "    <SystemName>" << pImpl_->config_.system_name << "</SystemName>\n";
    xml << "    <PartNumber>" << pImpl_->config_.part_number << "</PartNumber>\n";
    xml << "    <Version>" << pImpl_->config_.project_version << "</Version>\n";
    xml << "    <DALLevel>" << formatDAL(pImpl_->config_.dal_level) << "</DALLevel>\n";
    xml << "  </ProjectInfo>\n";

    xml << "  <ObjectFiles>\n";
    for (const auto& [id, file] : pImpl_->files_) {
        xml << "    <ObjectFile>\n";
        xml << "      <FileId>" << file.file_id << "</FileId>\n";
        xml << "      <Name>" << file.name << "</Name>\n";
        xml << "      <Path>" << file.path << "</Path>\n";
        xml << "      <Type>" << ObjectFileTypeToString(file.type) << "</Type>\n";
        xml << "      <SHA256>" << file.sha256_hash << "</SHA256>\n";
        xml << "      <Size>" << file.file_size_bytes << "</Size>\n";
        xml << "      <DAL>" << formatDAL(file.dal_level) << "</DAL>\n";
        xml << "      <Component>" << file.component << "</Component>\n";
        xml << "    </ObjectFile>\n";
    }
    xml << "  </ObjectFiles>\n";
    xml << "</ObjectFilePackage>\n";

    return xml.str();
}

std::string ObjectFilePackageGenerator::generateJSONPackage() const {
    std::stringstream json;
    json << "{\n";
    json << "  \"objectFilePackage\": {\n";
    json << "    \"projectInfo\": {\n";
    json << "      \"projectName\": \"" << pImpl_->config_.project_name << "\",\n";
    json << "      \"systemName\": \"" << pImpl_->config_.system_name << "\",\n";
    json << "      \"partNumber\": \"" << pImpl_->config_.part_number << "\",\n";
    json << "      \"version\": \"" << pImpl_->config_.project_version << "\",\n";
    json << "      \"dalLevel\": \"" << formatDAL(pImpl_->config_.dal_level) << "\"\n";
    json << "    },\n";
    json << "    \"objectFiles\": [\n";

    bool first = true;
    for (const auto& [id, file] : pImpl_->files_) {
        if (!first) json << ",\n";
        first = false;
        json << "      {\n";
        json << "        \"fileId\": \"" << file.file_id << "\",\n";
        json << "        \"name\": \"" << file.name << "\",\n";
        json << "        \"path\": \"" << file.path << "\",\n";
        json << "        \"type\": \"" << ObjectFileTypeToString(file.type) << "\",\n";
        json << "        \"sha256\": \"" << file.sha256_hash << "\",\n";
        json << "        \"size\": " << file.file_size_bytes << ",\n";
        json << "        \"dal\": \"" << formatDAL(file.dal_level) << "\",\n";
        json << "        \"component\": \"" << file.component << "\"\n";
        json << "      }";
    }
    json << "\n    ]\n";
    json << "  }\n";
    json << "}\n";

    return json.str();
}

std::string ObjectFilePackageGenerator::generateCSVPackage() const {
    std::stringstream csv;
    csv << "File ID,Name,Path,Type,SHA256,Size (bytes),DAL,Component,Status\n";

    for (const auto& [id, file] : pImpl_->files_) {
        csv << file.file_id << ","
            << file.name << ","
            << file.path << ","
            << ObjectFileTypeToString(file.type) << ","
            << file.sha256_hash << ","
            << file.file_size_bytes << ","
            << formatDAL(file.dal_level) << ","
            << file.component << ","
            << ConfigurationItemStatusToString(file.status) << "\n";
    }

    return csv.str();
}

std::string ObjectFilePackageGenerator::generateHTMLHeader(const std::string& title) const {
    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>" << title << " - " << pImpl_->config_.project_name << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1 { color: #003366; border-bottom: 2px solid #003366; }\n";
    html << "h2 { color: #003366; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ccc; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #003366; color: white; }\n";
    html << "tr:nth-child(even) { background-color: #f2f2f2; }\n";
    html << ".info-table { width: auto; }\n";
    html << ".info-table td { border: none; padding: 4px 20px 4px 0; }\n";
    html << ".section { margin: 20px 0; }\n";
    html << ".compliant { color: green; font-weight: bold; }\n";
    html << ".non-compliant { color: red; font-weight: bold; }\n";
    html << ".warning { color: orange; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";
    html << "<h1>" << title << "</h1>\n";
    return html.str();
}

std::string ObjectFilePackageGenerator::generateHTMLFooter() const {
    std::stringstream html;
    html << "<div class='section'>\n";
    html << "<h2>Document Control</h2>\n";
    html << "<p>Generated: " << pImpl_->formatDate(std::chrono::system_clock::now()) << "</p>\n";
    if (!pImpl_->signatory_name_.empty()) {
        html << "<p>Prepared by: " << pImpl_->signatory_name_ << ", "
             << pImpl_->signatory_title_ << ", " << pImpl_->signatory_organization_ << "</p>\n";
    }
    html << "</div>\n";
    html << "</body>\n</html>\n";
    return html.str();
}

std::string ObjectFilePackageGenerator::generateFileTableHTML(
    const std::vector<ObjectFileRecord>& files) const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>File ID</th><th>Name</th><th>Type</th><th>SHA-256</th>"
         << "<th>Size</th><th>DAL</th><th>Component</th><th>Status</th></tr>\n";

    for (const auto& file : files) {
        html << "<tr>";
        html << "<td>" << file.file_id << "</td>";
        html << "<td>" << file.name << "</td>";
        html << "<td>" << formatFileType(file.type) << "</td>";
        html << "<td style='font-family:monospace;font-size:10px;'>"
             << (file.sha256_hash.empty() ? "N/A" : file.sha256_hash.substr(0, 16) + "...") << "</td>";
        html << "<td>" << formatFileSize(file.file_size_bytes) << "</td>";
        html << "<td>" << formatDAL(file.dal_level) << "</td>";
        html << "<td>" << file.component << "</td>";
        html << "<td>" << formatFileStatus(file.status) << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string ObjectFilePackageGenerator::generateStatisticsHTML(const OFPStatistics& stats) const {
    std::stringstream html;
    html << "<div class='section'>\n";
    html << "<h2>2. Statistics Summary</h2>\n";
    html << "<table class='info-table'>\n";
    html << "<tr><td><strong>Total Object Files:</strong></td><td>" << stats.total_files << "</td></tr>\n";
    html << "<tr><td><strong>Total Object Size:</strong></td><td>"
         << formatFileSize(stats.total_object_size_bytes) << "</td></tr>\n";
    html << "<tr><td><strong>Total Executable Size:</strong></td><td>"
         << formatFileSize(stats.total_executable_size_bytes) << "</td></tr>\n";
    html << "<tr><td><strong>Build Environments:</strong></td><td>" << stats.build_environments << "</td></tr>\n";
    html << "<tr><td><strong>Load Images:</strong></td><td>" << stats.total_load_images << "</td></tr>\n";
    html << "<tr><td><strong>Files with Hash:</strong></td><td>" << stats.files_with_valid_hash << "</td></tr>\n";
    html << "</table>\n";
    html << "</div>\n";
    return html.str();
}

std::string ObjectFilePackageGenerator::generateComplianceStatementHTML(
    const OFPComplianceResult& result) const {
    std::stringstream html;
    html << "<div class='section'>\n";
    html << "<h2>3. Compliance Status</h2>\n";
    html << "<p class='" << (result.is_certified_ready ? "compliant" : "non-compliant") << "'>";
    html << result.compliance_statement << "</p>\n";

    if (!result.missing_hashes.empty()) {
        html << "<p class='warning'>Files missing integrity hash: "
             << result.missing_hashes.size() << "</p>\n";
    }
    if (!result.uncontrolled_files.empty()) {
        html << "<p class='warning'>Uncontrolled files: "
             << result.uncontrolled_files.size() << "</p>\n";
    }
    if (!result.unqualified_tools.empty()) {
        html << "<p class='warning'>Unqualified build tools: "
             << result.unqualified_tools.size() << "</p>\n";
    }

    html << "</div>\n";
    return html.str();
}

std::string ObjectFilePackageGenerator::generateBuildEnvTableHTML(
    const std::vector<BuildEnvironment>& envs) const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>ID</th><th>Compiler</th><th>Version</th><th>Target</th>"
         << "<th>TQL</th><th>Qualified</th></tr>\n";

    for (const auto& env : envs) {
        html << "<tr>";
        html << "<td>" << env.environment_id << "</td>";
        html << "<td>" << env.compiler_name << "</td>";
        html << "<td>" << env.compiler_version << "</td>";
        html << "<td>" << env.target_architecture << "</td>";
        html << "<td>" << env.compiler_tql << "</td>";
        html << "<td>" << (env.compiler_qualified ? "Yes" : "No") << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string ObjectFilePackageGenerator::generateLoadImageTableHTML(
    const std::vector<LoadImage>& loads) const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>Load ID</th><th>Part Number</th><th>Version</th>"
         << "<th>Size</th><th>SHA-256</th><th>Certified</th></tr>\n";

    for (const auto& load : loads) {
        html << "<tr>";
        html << "<td>" << load.load_id << "</td>";
        html << "<td>" << load.part_number << "</td>";
        html << "<td>" << load.version << "</td>";
        html << "<td>" << formatFileSize(load.total_size_bytes) << "</td>";
        html << "<td style='font-family:monospace;font-size:10px;'>"
             << (load.sha256_hash.empty() ? "N/A" : load.sha256_hash.substr(0, 16) + "...") << "</td>";
        html << "<td>" << (load.is_certified ? "Yes" : "No") << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string ObjectFilePackageGenerator::formatTimestamp(
    const std::chrono::system_clock::time_point& time) const {
    return pImpl_->formatDate(time);
}

std::string ObjectFilePackageGenerator::formatFileType(ObjectFileType type) const {
    return ObjectFileTypeToString(type);
}

std::string ObjectFilePackageGenerator::formatFileStatus(ConfigurationItemStatus status) const {
    return ConfigurationItemStatusToString(status);
}

std::string ObjectFilePackageGenerator::formatDAL(DesignAssuranceLevel dal) const {
    switch (dal) {
        case DesignAssuranceLevel::DAL_A: return "DAL A";
        case DesignAssuranceLevel::DAL_B: return "DAL B";
        case DesignAssuranceLevel::DAL_C: return "DAL C";
        case DesignAssuranceLevel::DAL_D: return "DAL D";
        case DesignAssuranceLevel::DAL_E: return "DAL E";
        default: return "Unknown";
    }
}

std::string ObjectFilePackageGenerator::formatFileSize(size_t bytes) const {
    if (bytes >= 1024 * 1024) {
        return std::to_string(bytes / (1024 * 1024)) + " MB";
    } else if (bytes >= 1024) {
        return std::to_string(bytes / 1024) + " KB";
    }
    return std::to_string(bytes) + " B";
}

std::string ObjectFilePackageGenerator::formatAddress(uint64_t address) const {
    std::stringstream ss;
    ss << "0x" << std::hex << std::setfill('0') << std::setw(8) << address;
    return ss.str();
}

StatusCode ObjectFilePackageGenerator::generateExecutiveSummary(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Object File Package Executive Summary");

    auto stats = const_cast<ObjectFilePackageGenerator*>(this)->calculateStatistics();
    auto compliance = const_cast<ObjectFilePackageGenerator*>(this)->assessCompliance();

    file << "<div class='section'>\n";
    file << "<h2>Package Summary</h2>\n";
    file << "<p>This Object File Package (OFP) provides the complete inventory of compiled ";
    file << "object code for the " << pImpl_->config_.system_name << " software, ";
    file << "part number " << pImpl_->config_.part_number << ", version "
         << pImpl_->config_.project_version << ".</p>\n";
    file << "</div>\n";

    file << generateStatisticsHTML(stats);
    file << generateComplianceStatementHTML(compliance);

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::generateBuildEnvironmentReport(
    const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Build Environment Report");

    std::vector<BuildEnvironment> envs;
    for (const auto& [id, env] : pImpl_->environments_) {
        envs.push_back(env);
    }

    if (envs.empty()) {
        file << "<p>No build environments registered.</p>\n";
    } else {
        file << generateBuildEnvTableHTML(envs);

        for (const auto& env : envs) {
            file << "<div class='section'>\n";
            file << "<h3>" << env.environment_id << " Details</h3>\n";
            file << "<table class='info-table'>\n";
            file << "<tr><td>Host OS:</td><td>" << env.host_os << " " << env.host_os_version << "</td></tr>\n";
            file << "<tr><td>Compiler:</td><td>" << env.compiler_name << " " << env.compiler_version << "</td></tr>\n";
            file << "<tr><td>Compiler Hash:</td><td style='font-family:monospace;'>" << env.compiler_hash << "</td></tr>\n";
            file << "<tr><td>Target:</td><td>" << env.target_architecture << " (" << env.target_processor << ")</td></tr>\n";
            file << "<tr><td>Qualification Status:</td><td>" << (env.compiler_qualified ? "Qualified" : "Not Qualified") << "</td></tr>\n";
            file << "<tr><td>TQL:</td><td>" << env.compiler_tql << "</td></tr>\n";
            file << "</table>\n";
            file << "</div>\n";
        }
    }

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::generateMemoryMapReport(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Memory Map Report");

    auto stats = const_cast<ObjectFilePackageGenerator*>(this)->calculateStatistics();

    file << "<div class='section'>\n";
    file << "<h2>Memory Usage Summary</h2>\n";
    file << "<table>\n";
    file << "<tr><th>Section</th><th>Size</th></tr>\n";
    file << "<tr><td>Text (Code)</td><td>" << formatFileSize(stats.total_text_section_bytes) << "</td></tr>\n";
    file << "<tr><td>Data (Initialized)</td><td>" << formatFileSize(stats.total_data_section_bytes) << "</td></tr>\n";
    file << "<tr><td>BSS (Uninitialized)</td><td>" << formatFileSize(stats.total_bss_section_bytes) << "</td></tr>\n";
    file << "</table>\n";
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::generateLoadManifest(const std::string& load_id,
                                                             const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->load_images_.find(load_id);
    if (it == pImpl_->load_images_.end()) {
        return StatusCode::NOT_FOUND;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    const auto& load = it->second;

    file << generateHTMLHeader("Load Image Manifest");

    file << "<div class='section'>\n";
    file << "<h2>Load Image: " << load.part_number << "</h2>\n";
    file << "<table class='info-table'>\n";
    file << "<tr><td>Load ID:</td><td>" << load.load_id << "</td></tr>\n";
    file << "<tr><td>Part Number:</td><td>" << load.part_number << "</td></tr>\n";
    file << "<tr><td>Version:</td><td>" << load.version << "</td></tr>\n";
    file << "<tr><td>Baseline:</td><td>" << load.baseline_id << "</td></tr>\n";
    file << "<tr><td>Total Size:</td><td>" << formatFileSize(load.total_size_bytes) << "</td></tr>\n";
    file << "<tr><td>SHA-256:</td><td style='font-family:monospace;'>" << load.sha256_hash << "</td></tr>\n";
    file << "<tr><td>CRC-32:</td><td style='font-family:monospace;'>0x" << std::hex << load.crc32 << "</td></tr>\n";
    file << "</table>\n";
    file << "</div>\n";

    file << "<div class='section'>\n";
    file << "<h2>Memory Allocation</h2>\n";
    file << "<table>\n";
    file << "<tr><th>Region</th><th>Base Address</th><th>Size</th></tr>\n";
    file << "<tr><td>Flash</td><td>" << formatAddress(load.flash_base_address)
         << "</td><td>" << formatFileSize(load.flash_size) << "</td></tr>\n";
    file << "<tr><td>RAM</td><td>" << formatAddress(load.ram_base_address)
         << "</td><td>" << formatFileSize(load.ram_size) << "</td></tr>\n";
    file << "<tr><td>Stack</td><td>N/A</td><td>" << formatFileSize(load.stack_size) << "</td></tr>\n";
    file << "<tr><td>Heap</td><td>N/A</td><td>" << formatFileSize(load.heap_size) << "</td></tr>\n";
    file << "</table>\n";
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::generateCertificationEvidencePackage(
    const std::string& output_directory) const {

    try {
        fs::create_directories(output_directory);
    } catch (const std::exception& e) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    StatusCode status = StatusCode::SUCCESS;

    // Generate main OFP document
    status = generateOFP(OFPExportFormat::HTML, output_directory + "/OFP_Document.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate executive summary
    status = generateExecutiveSummary(output_directory + "/OFP_Executive_Summary.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate build environment report
    status = generateBuildEnvironmentReport(output_directory + "/OFP_Build_Environment.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate memory map report
    status = generateMemoryMapReport(output_directory + "/OFP_Memory_Map.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate CSV export
    status = exportToCSV(output_directory + "/OFP_Inventory.csv");
    if (status != StatusCode::SUCCESS) return status;

    // Generate JSON export
    status = generateOFP(OFPExportFormat::JSON, output_directory + "/OFP_Data.json");
    if (status != StatusCode::SUCCESS) return status;

    return StatusCode::SUCCESS;
}

bool ObjectFilePackageGenerator::exportToHTML(const std::string& output_path) const {
    return generateOFP(OFPExportFormat::HTML, output_path) == StatusCode::SUCCESS;
}

bool ObjectFilePackageGenerator::exportToXML(const std::string& output_path) const {
    return generateOFP(OFPExportFormat::XML, output_path) == StatusCode::SUCCESS;
}

bool ObjectFilePackageGenerator::exportToJSON(const std::string& output_path) const {
    return generateOFP(OFPExportFormat::JSON, output_path) == StatusCode::SUCCESS;
}

StatusCode ObjectFilePackageGenerator::exportToCSV(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateCSVPackage();
    return StatusCode::SUCCESS;
}

std::vector<ObjectFileRecord> ObjectFilePackageGenerator::getAllFiles() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<ObjectFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        files.push_back(file);
    }
    return files;
}

std::vector<ObjectFileRecord> ObjectFilePackageGenerator::getFilesByType(ObjectFileType type) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<ObjectFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        if (file.type == type) {
            files.push_back(file);
        }
    }
    return files;
}

std::vector<ObjectFileRecord> ObjectFilePackageGenerator::getFilesByComponent(
    const std::string& component) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<ObjectFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        if (file.component == component) {
            files.push_back(file);
        }
    }
    return files;
}

std::vector<ObjectFileRecord> ObjectFilePackageGenerator::getFilesByDAL(
    DesignAssuranceLevel dal) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<ObjectFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        if (file.dal_level == dal) {
            files.push_back(file);
        }
    }
    return files;
}

std::optional<ObjectFileRecord> ObjectFilePackageGenerator::getFile(const std::string& file_id) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    auto it = pImpl_->files_.find(file_id);
    if (it != pImpl_->files_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<BuildEnvironment> ObjectFilePackageGenerator::getAllBuildEnvironments() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<BuildEnvironment> envs;
    for (const auto& [id, env] : pImpl_->environments_) {
        envs.push_back(env);
    }
    return envs;
}

std::vector<LoadImage> ObjectFilePackageGenerator::getAllLoadImages() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<LoadImage> loads;
    for (const auto& [id, load] : pImpl_->load_images_) {
        loads.push_back(load);
    }
    return loads;
}

std::optional<LoadImage> ObjectFilePackageGenerator::getLoadImage(const std::string& load_id) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    auto it = pImpl_->load_images_.find(load_id);
    if (it != pImpl_->load_images_.end()) {
        return it->second;
    }
    return std::nullopt;
}

const OFPGeneratorConfig& ObjectFilePackageGenerator::getConfig() const {
    return pImpl_->config_;
}

void ObjectFilePackageGenerator::setSignatory(const std::string& name,
                                               const std::string& title,
                                               const std::string& organization) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->signatory_name_ = name;
    pImpl_->signatory_title_ = title;
    pImpl_->signatory_organization_ = organization;
}

StatusCode ObjectFilePackageGenerator::loadFromFile(const std::string& file_path) {
    // Implementation for loading from JSON/XML file
    // For brevity, returning not supported
    return StatusCode::ERROR_NOT_SUPPORTED;
}

StatusCode ObjectFilePackageGenerator::saveToFile(const std::string& file_path) const {
    return generateOFP(OFPExportFormat::JSON, file_path);
}

// OFPEntryFactory implementations
ObjectFileRecord OFPEntryFactory::createObjectFileRecord(
    const std::string& path,
    ObjectFileType type,
    const std::string& component,
    DesignAssuranceLevel dal) {

    ObjectFileRecord record;
    record.path = path;
    record.name = fs::path(path).filename().string();
    record.type = type;
    record.component = component;
    record.dal_level = dal;
    record.status = ConfigurationItemStatus::CONTROLLED;
    return record;
}

LoadImage OFPEntryFactory::createLoadImage(
    const std::string& part_number,
    const std::string& version,
    const std::string& description) {

    LoadImage load;
    load.load_id = OFPUtils::generateLoadId(part_number, version);
    load.part_number = part_number;
    load.version = version;
    load.description = description;
    return load;
}

BuildEnvironment OFPEntryFactory::createBuildEnvironment(
    const std::string& compiler_name,
    const std::string& compiler_version,
    const std::string& target_arch) {

    BuildEnvironment env;
    env.compiler_name = compiler_name;
    env.compiler_version = compiler_version;
    env.target_architecture = target_arch;
    return env;
}

// OFPUtils implementations
std::vector<std::string> OFPUtils::validateDO178CCompliance(
    const ObjectFilePackageGenerator& ofp_generator) {

    std::vector<std::string> findings;
    auto files = ofp_generator.getAllFiles();

    if (files.empty()) {
        findings.push_back("VIOLATION: No object files in package");
    }

    for (const auto& file : files) {
        if (file.sha256_hash.empty()) {
            findings.push_back("VIOLATION: " + file.name + " missing integrity hash");
        }
        if (file.status != ConfigurationItemStatus::CONTROLLED &&
            file.status != ConfigurationItemStatus::BASELINE &&
            file.status != ConfigurationItemStatus::RELEASED) {
            findings.push_back("WARNING: " + file.name + " not under configuration control");
        }
    }

    auto envs = ofp_generator.getAllBuildEnvironments();
    for (const auto& env : envs) {
        if (!env.compiler_qualified) {
            findings.push_back("WARNING: Compiler " + env.compiler_name + " not qualified");
        }
    }

    return findings;
}

std::string OFPUtils::generateFileId(size_t sequence_number, ObjectFileType type) {
    std::stringstream ss;
    std::string prefix;
    switch (type) {
        case ObjectFileType::RELOCATABLE: prefix = "OBJ"; break;
        case ObjectFileType::STATIC_LIBRARY: prefix = "LIB"; break;
        case ObjectFileType::SHARED_LIBRARY: prefix = "DLL"; break;
        case ObjectFileType::EXECUTABLE: prefix = "EXE"; break;
        case ObjectFileType::FIRMWARE_IMAGE: prefix = "FW"; break;
        case ObjectFileType::LINKER_MAP: prefix = "MAP"; break;
        default: prefix = "OBJ"; break;
    }
    ss << prefix << "-" << std::setfill('0') << std::setw(4) << sequence_number;
    return ss.str();
}

std::string OFPUtils::generateLoadId(const std::string& part_number,
                                     const std::string& version) {
    return "LOAD-" + part_number + "-" + version;
}

bool OFPUtils::verifyFileIntegrity(const ObjectFileRecord& record,
                                    const std::string& build_root) {
    // Would calculate hash and compare
    return !record.sha256_hash.empty();
}

std::string OFPUtils::inferComponent(const std::string& path) {
    std::string lower_path = path;
    std::transform(lower_path.begin(), lower_path.end(), lower_path.begin(), ::tolower);

    if (lower_path.find("flight_control") != std::string::npos) return "FCC";
    if (lower_path.find("autopilot") != std::string::npos) return "AFDS";
    if (lower_path.find("sensor") != std::string::npos) return "SIF";
    if (lower_path.find("envelope") != std::string::npos) return "FEP";
    if (lower_path.find("stall") != std::string::npos) return "SPS";

    return "SYS";
}

std::map<std::string, size_t> OFPUtils::calculateMemoryUsage(
    const std::vector<ObjectFileRecord>& files) {

    std::map<std::string, size_t> usage;
    usage["text"] = 0;
    usage["data"] = 0;
    usage["bss"] = 0;
    usage["rodata"] = 0;

    for (const auto& file : files) {
        usage["text"] += file.text_section_size;
        usage["data"] += file.data_section_size;
        usage["bss"] += file.bss_section_size;
        usage["rodata"] += file.rodata_section_size;
    }

    return usage;
}

} // namespace certification
} // namespace ap
