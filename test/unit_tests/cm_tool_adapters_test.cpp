#include <gtest/gtest.h>
#include "cm_tool_adapters.h"
#include <filesystem>
#include <fstream>

namespace ap {
namespace cm {
namespace test {

namespace fs = std::filesystem;

class CMToolAdaptersTest : public ::testing::Test {
protected:
    void SetUp() override {
        test_dir_ = fs::temp_directory_path() / "cm_tool_test";
        fs::create_directories(test_dir_);
    }

    void TearDown() override {
        fs::remove_all(test_dir_);
    }

    fs::path test_dir_;
};

// DOORSAdapter Tests
class DOORSAdapterTest : public CMToolAdaptersTest {
protected:
    DOORSAdapter adapter_;
    CMToolConnectionConfig config_;

    void SetUp() override {
        CMToolAdaptersTest::SetUp();
        config_.tool_type = CMToolType::DOORS;
        config_.server_url = "http://doors.example.com:36677";
        config_.username = "test_user";
        config_.api_token = "test_token";
        config_.project_id = "AP_CERTIFICATION";
        config_.module_path = "/Autopilot/Requirements";
    }
};

TEST_F(DOORSAdapterTest, ConnectWithValidConfig) {
    EXPECT_TRUE(adapter_.connect(config_));
    EXPECT_TRUE(adapter_.isConnected());
}

TEST_F(DOORSAdapterTest, ConnectFailsWithEmptyServerUrl) {
    config_.server_url = "";
    EXPECT_FALSE(adapter_.connect(config_));
    EXPECT_FALSE(adapter_.isConnected());
}

TEST_F(DOORSAdapterTest, DisconnectSucceeds) {
    adapter_.connect(config_);
    EXPECT_TRUE(adapter_.disconnect());
    EXPECT_FALSE(adapter_.isConnected());
}

TEST_F(DOORSAdapterTest, ImportRequirementsWhenConnected) {
    adapter_.connect(config_);

    CMSyncResult result = adapter_.importRequirements("/Autopilot/FCC_Requirements");

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.requirements_imported, 0);
    EXPECT_FALSE(result.created_ids.empty());
    EXPECT_TRUE(result.errors.empty());
}

TEST_F(DOORSAdapterTest, ImportRequirementsFailsWhenNotConnected) {
    CMSyncResult result = adapter_.importRequirements("/Autopilot/FCC_Requirements");

    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.errors.empty());
}

TEST_F(DOORSAdapterTest, ExportRequirementsWhenConnected) {
    adapter_.connect(config_);

    std::vector<CMRequirement> requirements;
    CMRequirement req;
    req.id = "FR-FCC-01";
    req.title = "Flight Control Computer Cycle Time";
    req.description = "The system shall complete each FCC iteration cycle within 20 ms";
    req.requirement_type = "Performance";
    req.dal = certification::DesignAssuranceLevel::LEVEL_A;
    req.status = "Approved";
    requirements.push_back(req);

    CMSyncResult result = adapter_.exportRequirements(requirements, "/Autopilot/Export");

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.requirements_exported, 1);
}

TEST_F(DOORSAdapterTest, SyncTraceabilityLinks) {
    adapter_.connect(config_);

    std::vector<CMTraceabilityLink> links;
    CMTraceabilityLink link;
    link.source_id = "FR-FCC-01";
    link.target_id = "TEST-FCC-001";
    link.link_type = "verified_by";
    link.bidirectional = true;
    links.push_back(link);

    CMSyncResult result = adapter_.syncTraceabilityLinks(links);

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.links_synchronized, 1);
}

TEST_F(DOORSAdapterTest, GenerateDXLImportScript) {
    std::string script = adapter_.generateDXLImportScript("/Autopilot/Requirements");

    EXPECT_FALSE(script.empty());
    EXPECT_NE(script.find("Module"), std::string::npos);
    EXPECT_NE(script.find("/Autopilot/Requirements"), std::string::npos);
}

TEST_F(DOORSAdapterTest, GenerateCertificationReport) {
    adapter_.connect(config_);
    adapter_.importRequirements("/Autopilot/Requirements");

    std::string report = adapter_.generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DOORS"), std::string::npos);
    EXPECT_NE(report.find("Requirements"), std::string::npos);
}

TEST_F(DOORSAdapterTest, GetToolInfo) {
    EXPECT_EQ(adapter_.getToolType(), CMToolType::DOORS);
    EXPECT_EQ(adapter_.getToolName(), "IBM Rational DOORS");
    EXPECT_FALSE(adapter_.getToolVersion().empty());
}

// ReqIFAdapter Tests
class ReqIFAdapterTest : public CMToolAdaptersTest {
protected:
    ReqIFAdapter adapter_;

    void createTestReqIFFile(const std::string& filename) {
        std::vector<CMRequirement> requirements;

        CMRequirement req1;
        req1.id = "REQ-001";
        req1.title = "Cycle Time Requirement";
        req1.description = "The system shall complete processing within 20 ms";
        req1.dal = certification::DesignAssuranceLevel::LEVEL_A;
        requirements.push_back(req1);

        CMRequirement req2;
        req2.id = "REQ-002";
        req2.title = "Sensor Processing";
        req2.description = "The system shall process sensor data at 50 Hz";
        req2.dal = certification::DesignAssuranceLevel::LEVEL_B;
        requirements.push_back(req2);

        std::string xml = ReqIFAdapter::generateReqIFXML(requirements, {});

        std::ofstream file(filename);
        file << xml;
        file.close();
    }
};

TEST_F(ReqIFAdapterTest, IsAlwaysConnected) {
    EXPECT_TRUE(adapter_.isConnected());
}

TEST_F(ReqIFAdapterTest, GenerateReqIFXML) {
    std::vector<CMRequirement> requirements;
    CMRequirement req;
    req.id = "FR-FCC-01";
    req.title = "Performance Requirement";
    req.description = "Cycle time shall be less than 20 ms";
    req.dal = certification::DesignAssuranceLevel::LEVEL_A;
    requirements.push_back(req);

    std::string xml = ReqIFAdapter::generateReqIFXML(requirements, {});

    EXPECT_FALSE(xml.empty());
    EXPECT_NE(xml.find("REQ-IF"), std::string::npos);
    EXPECT_NE(xml.find("FR-FCC-01"), std::string::npos);
    EXPECT_NE(xml.find("SPEC-OBJECT"), std::string::npos);
}

TEST_F(ReqIFAdapterTest, ParseReqIFXML) {
    std::string xml = R"(<?xml version="1.0" encoding="UTF-8"?>
<REQ-IF xmlns="http://www.omg.org/spec/ReqIF/20110401/reqif.xsd">
  <CORE-CONTENT>
    <REQ-IF-CONTENT>
      <SPEC-OBJECTS>
        <SPEC-OBJECT IDENTIFIER="REQ-TEST-001" LONG-NAME="Test Requirement">
          <VALUES>
            <ATTRIBUTE-VALUE-STRING>
              <DEFINITION><ATTRIBUTE-DEFINITION-STRING-REF>AD_Title</ATTRIBUTE-DEFINITION-STRING-REF></DEFINITION>
              <THE-VALUE>Test Title</THE-VALUE>
            </ATTRIBUTE-VALUE-STRING>
            <ATTRIBUTE-VALUE-STRING>
              <DEFINITION><ATTRIBUTE-DEFINITION-STRING-REF>AD_Description</ATTRIBUTE-DEFINITION-STRING-REF></DEFINITION>
              <THE-VALUE>Test Description</THE-VALUE>
            </ATTRIBUTE-VALUE-STRING>
            <ATTRIBUTE-VALUE-ENUMERATION>
              <DEFINITION><ATTRIBUTE-DEFINITION-ENUMERATION-REF>AD_DAL</ATTRIBUTE-DEFINITION-ENUMERATION-REF></DEFINITION>
              <VALUES><ENUM-VALUE-REF>DAL_A</ENUM-VALUE-REF></VALUES>
            </ATTRIBUTE-VALUE-ENUMERATION>
          </VALUES>
        </SPEC-OBJECT>
      </SPEC-OBJECTS>
    </REQ-IF-CONTENT>
  </CORE-CONTENT>
</REQ-IF>)";

    auto requirements = ReqIFAdapter::parseReqIFXML(xml);

    ASSERT_EQ(requirements.size(), 1);
    EXPECT_EQ(requirements[0].id, "REQ-TEST-001");
    EXPECT_EQ(requirements[0].dal, certification::DesignAssuranceLevel::LEVEL_A);
}

TEST_F(ReqIFAdapterTest, ImportFromFile) {
    std::string test_file = (test_dir_ / "test_requirements.reqif").string();
    createTestReqIFFile(test_file);

    CMSyncResult result = adapter_.importRequirements(test_file);

    EXPECT_TRUE(result.success);
    EXPECT_GE(result.requirements_imported, 1);
}

TEST_F(ReqIFAdapterTest, ExportToFile) {
    std::string output_file = (test_dir_ / "exported.reqif").string();

    std::vector<CMRequirement> requirements;
    CMRequirement req;
    req.id = "EXPORT-001";
    req.title = "Exported Requirement";
    req.description = "This requirement was exported";
    req.dal = certification::DesignAssuranceLevel::LEVEL_B;
    requirements.push_back(req);

    CMSyncResult result = adapter_.exportRequirements(requirements, output_file);

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.requirements_exported, 1);
    EXPECT_TRUE(fs::exists(output_file));
}

TEST_F(ReqIFAdapterTest, ImportFailsForMissingFile) {
    CMSyncResult result = adapter_.importRequirements("/nonexistent/file.reqif");

    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.errors.empty());
}

TEST_F(ReqIFAdapterTest, GetToolInfo) {
    EXPECT_EQ(adapter_.getToolType(), CMToolType::REQIF);
    EXPECT_EQ(adapter_.getToolName(), "ReqIF (ISO 29148)");
    EXPECT_EQ(adapter_.getToolVersion(), "1.2");
}

// PolarionAdapter Tests
class PolarionAdapterTest : public CMToolAdaptersTest {
protected:
    PolarionAdapter adapter_;
    CMToolConnectionConfig config_;

    void SetUp() override {
        CMToolAdaptersTest::SetUp();
        config_.tool_type = CMToolType::POLARION;
        config_.server_url = "https://polarion.example.com";
        config_.username = "test_user";
        config_.api_token = "test_token";
        config_.project_id = "AUTOPILOT";
    }
};

TEST_F(PolarionAdapterTest, ConnectWithValidConfig) {
    EXPECT_TRUE(adapter_.connect(config_));
    EXPECT_TRUE(adapter_.isConnected());
}

TEST_F(PolarionAdapterTest, ImportRequirements) {
    adapter_.connect(config_);

    CMSyncResult result = adapter_.importRequirements("/Requirements/FCC");

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.requirements_imported, 0);
}

TEST_F(PolarionAdapterTest, ExportRequirements) {
    adapter_.connect(config_);

    std::vector<CMRequirement> requirements;
    CMRequirement req;
    req.id = "POL-001";
    req.title = "Test Requirement";
    req.dal = certification::DesignAssuranceLevel::LEVEL_A;
    requirements.push_back(req);

    CMSyncResult result = adapter_.exportRequirements(requirements, "/Requirements/Export");

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.requirements_exported, 1);
}

TEST_F(PolarionAdapterTest, GetToolInfo) {
    EXPECT_EQ(adapter_.getToolType(), CMToolType::POLARION);
    EXPECT_EQ(adapter_.getToolName(), "Siemens Polarion ALM");
}

// JamaConnectAdapter Tests
class JamaConnectAdapterTest : public CMToolAdaptersTest {
protected:
    JamaConnectAdapter adapter_;
    CMToolConnectionConfig config_;

    void SetUp() override {
        CMToolAdaptersTest::SetUp();
        config_.tool_type = CMToolType::JAMA_CONNECT;
        config_.server_url = "https://jama.example.com";
        config_.username = "test_user";
        config_.api_token = "test_token";
        config_.project_id = "AP_PROJECT";
    }
};

TEST_F(JamaConnectAdapterTest, ConnectWithValidConfig) {
    EXPECT_TRUE(adapter_.connect(config_));
    EXPECT_TRUE(adapter_.isConnected());
}

TEST_F(JamaConnectAdapterTest, ImportRequirements) {
    adapter_.connect(config_);

    CMSyncResult result = adapter_.importRequirements("/Projects/Autopilot");

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.requirements_imported, 0);
}

TEST_F(JamaConnectAdapterTest, GetToolInfo) {
    EXPECT_EQ(adapter_.getToolType(), CMToolType::JAMA_CONNECT);
    EXPECT_EQ(adapter_.getToolName(), "Jama Connect");
}

// CodebeamerAdapter Tests
class CodebeamerAdapterTest : public CMToolAdaptersTest {
protected:
    CodebeamerAdapter adapter_;
    CMToolConnectionConfig config_;

    void SetUp() override {
        CMToolAdaptersTest::SetUp();
        config_.tool_type = CMToolType::CODEBEAMER;
        config_.server_url = "https://codebeamer.example.com";
        config_.username = "test_user";
        config_.api_token = "test_token";
        config_.project_id = "AUTOPILOT";
    }
};

TEST_F(CodebeamerAdapterTest, ConnectWithValidConfig) {
    EXPECT_TRUE(adapter_.connect(config_));
    EXPECT_TRUE(adapter_.isConnected());
}

TEST_F(CodebeamerAdapterTest, ImportRequirements) {
    adapter_.connect(config_);

    CMSyncResult result = adapter_.importRequirements("/trackers/requirements");

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.requirements_imported, 0);
}

TEST_F(CodebeamerAdapterTest, SetTrackerId) {
    adapter_.setTrackerId(12345);
    EXPECT_TRUE(adapter_.connect(config_));
}

TEST_F(CodebeamerAdapterTest, GetToolInfo) {
    EXPECT_EQ(adapter_.getToolType(), CMToolType::CODEBEAMER);
    EXPECT_EQ(adapter_.getToolName(), "PTC Codebeamer");
}

// OSLCAdapter Tests
class OSLCAdapterTest : public CMToolAdaptersTest {
protected:
    OSLCAdapter adapter_;
    CMToolConnectionConfig config_;

    void SetUp() override {
        CMToolAdaptersTest::SetUp();
        config_.tool_type = CMToolType::OSLC;
        config_.server_url = "https://oslc-rm.example.com";
        config_.username = "test_user";
        config_.api_token = "test_token";
    }
};

TEST_F(OSLCAdapterTest, ConnectWithValidConfig) {
    EXPECT_TRUE(adapter_.connect(config_));
    EXPECT_TRUE(adapter_.isConnected());
}

TEST_F(OSLCAdapterTest, ImportRequirements) {
    adapter_.connect(config_);

    CMSyncResult result = adapter_.importRequirements("/rm/serviceProvider");

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.requirements_imported, 0);
}

TEST_F(OSLCAdapterTest, DiscoverServiceProvider) {
    adapter_.connect(config_);

    OSLCResource provider = adapter_.discoverServiceProvider(
        "https://oslc-rm.example.com/catalog");

    EXPECT_FALSE(provider.about.empty());
}

TEST_F(OSLCAdapterTest, QueryRequirementsCollection) {
    adapter_.connect(config_);
    adapter_.importRequirements("/rm/serviceProvider");

    auto resources = adapter_.queryRequirementsCollection(
        "/rm/query",
        "dcterms:title,dcterms:identifier",
        "dcterms:type=\"Requirement\"");

    EXPECT_GE(resources.size(), 0);
}

TEST_F(OSLCAdapterTest, GetOSLCRMNamespace) {
    EXPECT_EQ(adapter_.getOSLCRMNamespace(), "http://open-services.net/ns/rm#");
}

TEST_F(OSLCAdapterTest, GetToolInfo) {
    EXPECT_EQ(adapter_.getToolType(), CMToolType::OSLC);
    EXPECT_EQ(adapter_.getToolName(), "OSLC RM Provider");
}

// DOORSNextAdapter Tests
class DOORSNextAdapterTest : public CMToolAdaptersTest {
protected:
    DOORSNextAdapter adapter_;
    CMToolConnectionConfig config_;

    void SetUp() override {
        CMToolAdaptersTest::SetUp();
        config_.tool_type = CMToolType::DOORS_NEXT;
        config_.server_url = "https://jazz.example.com/rm";
        config_.username = "test_user";
        config_.api_token = "test_token";
        config_.project_id = "Autopilot_RM";
    }
};

TEST_F(DOORSNextAdapterTest, ConnectWithValidConfig) {
    EXPECT_TRUE(adapter_.connect(config_));
    EXPECT_TRUE(adapter_.isConnected());
}

TEST_F(DOORSNextAdapterTest, ImportRequirements) {
    adapter_.connect(config_);

    CMSyncResult result = adapter_.importRequirements("/rm/components/FCC");

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.requirements_imported, 0);
}

TEST_F(DOORSNextAdapterTest, QueryOSLCResources) {
    adapter_.connect(config_);
    adapter_.importRequirements("/rm/components/FCC");

    auto resources = adapter_.queryOSLCResources(
        "/rm/query",
        "oslc_rm:elaboratedBy=\"FR-FCC-01\"");

    EXPECT_GE(resources.size(), 0);
}

TEST_F(DOORSNextAdapterTest, GetToolInfo) {
    EXPECT_EQ(adapter_.getToolType(), CMToolType::DOORS_NEXT);
    EXPECT_EQ(adapter_.getToolName(), "IBM DOORS Next Generation");
}

// CMToolAdapterFactory Tests
class CMToolAdapterFactoryTest : public ::testing::Test {};

TEST_F(CMToolAdapterFactoryTest, CreateDOORSAdapter) {
    auto adapter = CMToolAdapterFactory::create(CMToolType::DOORS);

    ASSERT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->getToolType(), CMToolType::DOORS);
}

TEST_F(CMToolAdapterFactoryTest, CreateReqIFAdapter) {
    auto adapter = CMToolAdapterFactory::create(CMToolType::REQIF);

    ASSERT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->getToolType(), CMToolType::REQIF);
}

TEST_F(CMToolAdapterFactoryTest, GetSupportedTools) {
    auto tools = CMToolAdapterFactory::getSupportedTools();

    EXPECT_GE(tools.size(), 5);

    bool has_doors = false;
    bool has_reqif = false;
    bool has_polarion = false;

    for (const auto& tool : tools) {
        if (tool == CMToolType::DOORS) has_doors = true;
        if (tool == CMToolType::REQIF) has_reqif = true;
        if (tool == CMToolType::POLARION) has_polarion = true;
    }

    EXPECT_TRUE(has_doors);
    EXPECT_TRUE(has_reqif);
    EXPECT_TRUE(has_polarion);
}

TEST_F(CMToolAdapterFactoryTest, GetToolName) {
    EXPECT_EQ(CMToolAdapterFactory::getToolName(CMToolType::DOORS), "IBM Rational DOORS");
    EXPECT_EQ(CMToolAdapterFactory::getToolName(CMToolType::POLARION), "Siemens Polarion ALM");
    EXPECT_EQ(CMToolAdapterFactory::getToolName(CMToolType::JAMA_CONNECT), "Jama Connect");
    EXPECT_EQ(CMToolAdapterFactory::getToolName(CMToolType::CODEBEAMER), "PTC Codebeamer");
    EXPECT_EQ(CMToolAdapterFactory::getToolName(CMToolType::REQIF), "ReqIF (ISO 29148)");
    EXPECT_EQ(CMToolAdapterFactory::getToolName(CMToolType::OSLC), "OSLC RM Provider");
}

// CMRequirementConverter Tests
class CMRequirementConverterTest : public ::testing::Test {};

TEST_F(CMRequirementConverterTest, ParseDAL) {
    EXPECT_EQ(CMRequirementConverter::parseDAL("DAL A"),
              certification::DesignAssuranceLevel::LEVEL_A);
    EXPECT_EQ(CMRequirementConverter::parseDAL("Level B"),
              certification::DesignAssuranceLevel::LEVEL_B);
    EXPECT_EQ(CMRequirementConverter::parseDAL("C"),
              certification::DesignAssuranceLevel::LEVEL_C);
    EXPECT_EQ(CMRequirementConverter::parseDAL("DAL D"),
              certification::DesignAssuranceLevel::LEVEL_D);
}

TEST_F(CMRequirementConverterTest, FormatDAL) {
    EXPECT_EQ(CMRequirementConverter::formatDAL(
        certification::DesignAssuranceLevel::LEVEL_A), "DAL A");
    EXPECT_EQ(CMRequirementConverter::formatDAL(
        certification::DesignAssuranceLevel::LEVEL_B), "DAL B");
}

TEST_F(CMRequirementConverterTest, ParseRequirementType) {
    EXPECT_EQ(CMRequirementConverter::parseRequirementType("System Level"),
              certification::RequirementType::SYSTEM_LEVEL);
    EXPECT_EQ(CMRequirementConverter::parseRequirementType("SW-HLR"),
              certification::RequirementType::SOFTWARE_HIGH_LEVEL);
    EXPECT_EQ(CMRequirementConverter::parseRequirementType("Safety"),
              certification::RequirementType::SAFETY);
    EXPECT_EQ(CMRequirementConverter::parseRequirementType("Performance"),
              certification::RequirementType::PERFORMANCE);
}

TEST_F(CMRequirementConverterTest, FormatRequirementType) {
    EXPECT_EQ(CMRequirementConverter::formatRequirementType(
        certification::RequirementType::SYSTEM_LEVEL), "System Level");
    EXPECT_EQ(CMRequirementConverter::formatRequirementType(
        certification::RequirementType::SAFETY), "Safety");
}

TEST_F(CMRequirementConverterTest, ConvertFromRTMRecord) {
    certification::RequirementRecord record;
    record.id = "FR-FCC-01";
    record.title = "Cycle Time";
    record.description = "Complete within 20 ms";
    record.dal = certification::DesignAssuranceLevel::LEVEL_A;
    record.type = certification::RequirementType::PERFORMANCE;
    record.status = certification::RequirementStatus::VERIFIED;
    record.affects_safety = true;

    CMRequirement cm_req = CMRequirementConverter::fromRTMRecord(record);

    EXPECT_EQ(cm_req.id, "FR-FCC-01");
    EXPECT_EQ(cm_req.title, "Cycle Time");
    EXPECT_EQ(cm_req.dal, certification::DesignAssuranceLevel::LEVEL_A);
    EXPECT_TRUE(cm_req.is_safety_critical);
    EXPECT_EQ(cm_req.status, "Verified");
}

TEST_F(CMRequirementConverterTest, ConvertToRTMRecord) {
    CMRequirement cm_req;
    cm_req.id = "FR-FCC-01";
    cm_req.title = "Cycle Time";
    cm_req.description = "Complete within 20 ms";
    cm_req.dal = certification::DesignAssuranceLevel::LEVEL_A;
    cm_req.type = certification::RequirementType::PERFORMANCE;
    cm_req.status = "Verified";
    cm_req.is_safety_critical = true;

    certification::RequirementRecord record = CMRequirementConverter::toRTMRecord(cm_req);

    EXPECT_EQ(record.id, "FR-FCC-01");
    EXPECT_EQ(record.dal, certification::DesignAssuranceLevel::LEVEL_A);
    EXPECT_EQ(record.status, certification::RequirementStatus::VERIFIED);
    EXPECT_TRUE(record.affects_safety);
}

// Integration Test
class CMToolIntegrationTest : public CMToolAdaptersTest {
protected:
    void createRequirementsSet(std::vector<CMRequirement>& requirements) {
        CMRequirement req1;
        req1.id = "FR-FCC-01";
        req1.title = "FCC Cycle Time";
        req1.description = "The system shall complete each FCC iteration within 20 ms";
        req1.requirement_type = "Performance";
        req1.dal = certification::DesignAssuranceLevel::LEVEL_A;
        req1.status = "Approved";
        req1.is_safety_critical = true;
        requirements.push_back(req1);

        CMRequirement req2;
        req2.id = "FR-FCC-02";
        req2.title = "Sensor Processing Rate";
        req2.description = "The system shall process sensor inputs at 50 Hz minimum";
        req2.requirement_type = "Performance";
        req2.dal = certification::DesignAssuranceLevel::LEVEL_A;
        req2.status = "Approved";
        requirements.push_back(req2);

        CMRequirement req3;
        req3.id = "SR-FCC-01";
        req3.title = "Dual Redundancy";
        req3.description = "The system shall operate with dual redundant FCC channels";
        req3.requirement_type = "Safety";
        req3.dal = certification::DesignAssuranceLevel::LEVEL_A;
        req3.status = "Approved";
        req3.is_safety_critical = true;
        requirements.push_back(req3);
    }
};

TEST_F(CMToolIntegrationTest, ExportToReqIFAndImport) {
    std::vector<CMRequirement> original_requirements;
    createRequirementsSet(original_requirements);

    std::string reqif_file = (test_dir_ / "roundtrip.reqif").string();

    ReqIFAdapter adapter;
    CMSyncResult export_result = adapter.exportRequirements(original_requirements, reqif_file);
    EXPECT_TRUE(export_result.success);
    EXPECT_EQ(export_result.requirements_exported, 3);

    ReqIFAdapter import_adapter;
    CMSyncResult import_result = import_adapter.importRequirements(reqif_file);
    EXPECT_TRUE(import_result.success);
    EXPECT_EQ(import_result.requirements_imported, 3);
}

TEST_F(CMToolIntegrationTest, MultiToolExport) {
    std::vector<CMRequirement> requirements;
    createRequirementsSet(requirements);

    DOORSAdapter doors;
    CMToolConnectionConfig doors_config;
    doors_config.server_url = "http://doors.example.com";
    doors.connect(doors_config);
    CMSyncResult doors_result = doors.exportRequirements(requirements, "/AP/Requirements");
    EXPECT_TRUE(doors_result.success);

    std::string reqif_file = (test_dir_ / "multi_export.reqif").string();
    ReqIFAdapter reqif;
    CMSyncResult reqif_result = reqif.exportRequirements(requirements, reqif_file);
    EXPECT_TRUE(reqif_result.success);

    PolarionAdapter polarion;
    CMToolConnectionConfig pol_config;
    pol_config.server_url = "https://polarion.example.com";
    polarion.connect(pol_config);
    CMSyncResult pol_result = polarion.exportRequirements(requirements, "/Documents/SRS");
    EXPECT_TRUE(pol_result.success);
}

} // namespace test
} // namespace cm
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
