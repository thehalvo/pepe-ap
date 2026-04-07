#ifndef HARDWARE_DESIGN_ARTIFACTS_GENERATOR_H
#define HARDWARE_DESIGN_ARTIFACTS_GENERATOR_H

/**
 * @file hardware_design_artifacts_generator.h
 * @brief DO-254 Hardware Design Artifacts Generation for Sensor Interface Boards
 *
 * This component implements hardware design artifact generation for DO-254
 * compliance including schematics, HDL code, and PCB layouts per requirements:
 *
 * - CR-HW-01: Custom hardware boards interfacing with safety critical sensors
 *             shall align with DO-254 guidelines for Level A or Level B hardware
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance with
 *             all hardware requirements
 * - SR-SIF-03: Hardware boards interfacing with sensors shall align with DO-254
 *              guidelines for Level A or Level B hardware if custom designed
 *
 * Generated artifacts include:
 * - Schematic designs with component symbols, nets, and connectivity
 * - HDL code templates (VHDL and Verilog) for FPGA based sensor interfaces
 * - PCB layout specifications with component placement and routing rules
 * - Design rule checks and verification reports
 * - Requirements traceability matrices for each artifact
 *
 * Reference Standards:
 * - DO-254 Design Assurance Guidance for Airborne Electronic Hardware
 * - IPC-2581 Generic Requirements for Printed Board Assembly Products
 * - IEEE 1076 VHDL Language Reference Manual
 * - IEEE 1364 Verilog Hardware Description Language
 */

#include "hardware_compliance_tracker.h"
#include "sensor_interface_board_do254_compliance.h"
#include "ap_types.h"
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <chrono>
#include <mutex>
#include <functional>
#include <optional>

namespace ap {
namespace hardware {

/**
 * @brief HDL language type for code generation
 */
enum class HDLLanguage {
    VHDL_2008,          ///< VHDL 2008 standard
    VHDL_1993,          ///< VHDL 1993 standard
    VERILOG_2001,       ///< Verilog 2001 standard
    VERILOG_2005,       ///< Verilog 2005 standard
    SYSTEM_VERILOG      ///< SystemVerilog for verification
};

/**
 * @brief Schematic output format
 */
enum class SchematicFormat {
    KICAD_JSON,         ///< KiCad JSON format
    ALTIUM_SCHLIB,      ///< Altium schematic library format
    ORCAD_DSN,          ///< OrCAD design format
    EAGLE_SCH,          ///< EAGLE schematic format
    JSON_GENERIC        ///< Generic JSON interchange format
};

/**
 * @brief PCB layout output format
 */
enum class PCBLayoutFormat {
    KICAD_PCB,          ///< KiCad PCB format
    GERBER_274X,        ///< Gerber RS-274X extended format
    IPC_2581,           ///< IPC-2581 standard format
    ODB_PLUS_PLUS,      ///< ODB++ format
    JSON_GENERIC        ///< Generic JSON interchange format
};

/**
 * @brief Component package type for PCB
 */
enum class ComponentPackage {
    QFP_44,             ///< 44 pin Quad Flat Package
    QFP_64,             ///< 64 pin Quad Flat Package
    QFP_100,            ///< 100 pin Quad Flat Package
    QFP_144,            ///< 144 pin Quad Flat Package
    BGA_256,            ///< 256 ball Ball Grid Array
    BGA_484,            ///< 484 ball Ball Grid Array
    BGA_676,            ///< 676 ball Ball Grid Array
    SOIC_8,             ///< 8 pin Small Outline IC
    SOIC_16,            ///< 16 pin Small Outline IC
    SOIC_28,            ///< 28 pin Small Outline IC
    TSSOP_20,           ///< 20 pin Thin Shrink SOP
    TSSOP_28,           ///< 28 pin Thin Shrink SOP
    TSSOP_48,           ///< 48 pin Thin Shrink SOP
    DIP_8,              ///< 8 pin Dual Inline Package
    DIP_14,             ///< 14 pin Dual Inline Package
    SMD_0402,           ///< 0402 SMD passive
    SMD_0603,           ///< 0603 SMD passive
    SMD_0805,           ///< 0805 SMD passive
    SMD_1206,           ///< 1206 SMD passive
    CUSTOM              ///< Custom package definition
};

/**
 * @brief Signal integrity class for routing
 */
enum class SignalIntegrityClass {
    STANDARD,           ///< Standard digital signal
    HIGH_SPEED,         ///< High speed signal requiring impedance control
    DIFFERENTIAL,       ///< Differential pair
    ANALOG,             ///< Analog signal requiring isolation
    POWER,              ///< Power distribution
    GROUND,             ///< Ground plane/signal
    CLOCK               ///< Clock signal requiring special handling
};

/**
 * @brief PCB layer type
 */
enum class PCBLayerType {
    SIGNAL_TOP,         ///< Top signal layer
    SIGNAL_INNER,       ///< Inner signal layer
    SIGNAL_BOTTOM,      ///< Bottom signal layer
    GROUND_PLANE,       ///< Ground plane layer
    POWER_PLANE,        ///< Power plane layer
    MIXED,              ///< Mixed signal and plane layer
    SOLDER_MASK_TOP,    ///< Top solder mask
    SOLDER_MASK_BOTTOM, ///< Bottom solder mask
    SILKSCREEN_TOP,     ///< Top silkscreen
    SILKSCREEN_BOTTOM   ///< Bottom silkscreen
};

/**
 * @brief Schematic component definition
 */
struct SchematicComponent {
    std::string component_id;           ///< Unique component identifier
    std::string reference_designator;   ///< Reference designator (U1, R1, C1, etc.)
    std::string part_number;            ///< Manufacturer part number
    std::string description;            ///< Component description
    std::string symbol_name;            ///< Schematic symbol name
    std::string footprint;              ///< PCB footprint reference
    ComponentPackage package;           ///< Physical package type
    std::vector<std::string> pin_names; ///< Pin names in order
    std::vector<std::string> pin_types; ///< Pin types (input, output, power, etc.)
    std::unordered_map<std::string, std::string> attributes; ///< Additional attributes
    double position_x;                  ///< X position in schematic
    double position_y;                  ///< Y position in schematic
    double rotation;                    ///< Rotation in degrees
    std::string linked_requirement_id;  ///< Linked hardware requirement
};

/**
 * @brief Schematic net/wire definition
 */
struct SchematicNet {
    std::string net_id;                 ///< Unique net identifier
    std::string net_name;               ///< Net name
    SignalIntegrityClass signal_class;  ///< Signal integrity classification
    std::vector<std::pair<std::string, std::string>> connections; ///< Component pin connections
    std::string description;            ///< Net description
    std::string linked_requirement_id;  ///< Linked hardware requirement
};

/**
 * @brief Schematic sheet definition
 */
struct SchematicSheet {
    std::string sheet_id;               ///< Unique sheet identifier
    std::string sheet_name;             ///< Sheet name
    std::string sheet_title;            ///< Title block title
    std::string revision;               ///< Revision identifier
    std::string date;                   ///< Date string
    std::string designer;               ///< Designer name
    std::string checker;                ///< Checker name
    std::string approver;               ///< Approver name
    double width_mm;                    ///< Sheet width in mm
    double height_mm;                   ///< Sheet height in mm
    std::vector<SchematicComponent> components;  ///< Components on this sheet
    std::vector<SchematicNet> nets;              ///< Nets on this sheet
    std::vector<std::string> hierarchical_blocks; ///< References to sub sheets
};

/**
 * @brief Complete schematic design
 */
struct SchematicDesign {
    std::string design_id;              ///< Unique design identifier
    std::string design_name;            ///< Design name
    std::string project_name;           ///< Project name
    std::string description;            ///< Design description
    std::string version;                ///< Design version
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point modified_date;
    std::string created_by;             ///< Creator name
    HardwareDAL dal_level;              ///< Design assurance level
    std::vector<SchematicSheet> sheets; ///< Schematic sheets
    std::vector<std::string> linked_requirements; ///< Linked requirements
    std::string board_id;               ///< Associated board ID
};

/**
 * @brief HDL port definition
 */
struct HDLPort {
    std::string port_name;              ///< Port name
    std::string direction;              ///< "in", "out", "inout"
    std::string data_type;              ///< Data type (std_logic, std_logic_vector, etc.)
    int width;                          ///< Bit width (1 for scalar)
    std::string description;            ///< Port description
    std::string linked_requirement_id;  ///< Linked hardware requirement
};

/**
 * @brief HDL signal definition
 */
struct HDLSignal {
    std::string signal_name;            ///< Signal name
    std::string data_type;              ///< Data type
    int width;                          ///< Bit width
    std::string initial_value;          ///< Initial value
    std::string description;            ///< Signal description
};

/**
 * @brief HDL process or always block definition
 */
struct HDLProcess {
    std::string process_name;           ///< Process name or label
    std::vector<std::string> sensitivity_list; ///< Sensitivity list signals
    std::string process_type;           ///< "combinational", "sequential", "fsm"
    std::string clock_signal;           ///< Clock signal if sequential
    std::string reset_signal;           ///< Reset signal if applicable
    bool async_reset;                   ///< True if asynchronous reset
    std::string description;            ///< Process description
    std::vector<std::string> body_statements; ///< Process body statements
    std::string linked_requirement_id;  ///< Linked hardware requirement
};

/**
 * @brief HDL module/entity definition
 */
struct HDLModule {
    std::string module_name;            ///< Module/entity name
    std::string description;            ///< Module description
    HDLLanguage language;               ///< HDL language
    std::vector<HDLPort> ports;         ///< Port definitions
    std::vector<HDLSignal> signals;     ///< Internal signal definitions
    std::vector<HDLProcess> processes;  ///< Process/always block definitions
    std::vector<std::string> component_instances; ///< Sub component instances
    std::vector<std::string> linked_requirements; ///< Linked requirements
    std::string linked_schematic_id;    ///< Link to schematic design
};

/**
 * @brief Complete HDL design package
 */
struct HDLDesign {
    std::string design_id;              ///< Unique design identifier
    std::string design_name;            ///< Design name
    std::string description;            ///< Design description
    std::string version;                ///< Design version
    HDLLanguage primary_language;       ///< Primary HDL language
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point modified_date;
    std::string created_by;             ///< Creator name
    HardwareDAL dal_level;              ///< Design assurance level
    std::vector<HDLModule> modules;     ///< HDL modules
    std::string top_module;             ///< Top level module name
    std::vector<std::string> constraint_files; ///< Timing constraint file references
    std::vector<std::string> linked_requirements; ///< Linked requirements
    std::string board_id;               ///< Associated board ID
};

/**
 * @brief PCB component placement
 */
struct PCBComponentPlacement {
    std::string component_id;           ///< Component identifier
    std::string reference_designator;   ///< Reference designator
    std::string footprint;              ///< Footprint name
    double x_mm;                        ///< X position in mm
    double y_mm;                        ///< Y position in mm
    double rotation_deg;                ///< Rotation in degrees
    std::string layer;                  ///< Placement layer (top, bottom)
    bool locked;                        ///< Placement locked
    std::string linked_requirement_id;  ///< Linked hardware requirement
};

/**
 * @brief PCB trace/track definition
 */
struct PCBTrace {
    std::string trace_id;               ///< Trace identifier
    std::string net_name;               ///< Associated net name
    SignalIntegrityClass signal_class;  ///< Signal class
    PCBLayerType layer;                 ///< Routing layer
    double width_mm;                    ///< Trace width in mm
    double length_mm;                   ///< Trace length in mm
    std::vector<std::pair<double, double>> path_points; ///< Path coordinates
    std::string linked_requirement_id;  ///< Linked hardware requirement
};

/**
 * @brief PCB via definition
 */
struct PCBVia {
    std::string via_id;                 ///< Via identifier
    double x_mm;                        ///< X position
    double y_mm;                        ///< Y position
    double drill_mm;                    ///< Drill diameter
    double pad_mm;                      ///< Pad diameter
    std::string start_layer;            ///< Starting layer
    std::string end_layer;              ///< Ending layer
    std::string net_name;               ///< Associated net
};

/**
 * @brief PCB layer stack definition
 */
struct PCBLayerStack {
    std::string layer_id;               ///< Layer identifier
    std::string layer_name;             ///< Layer name
    PCBLayerType layer_type;            ///< Layer type
    double thickness_mm;                ///< Layer thickness
    std::string material;               ///< Material type (copper, FR4, etc.)
    double copper_weight_oz;            ///< Copper weight in oz
    int layer_order;                    ///< Order in stack (1 = top)
};

/**
 * @brief PCB design rules
 */
struct PCBDesignRules {
    double min_trace_width_mm;          ///< Minimum trace width
    double min_clearance_mm;            ///< Minimum clearance
    double min_via_drill_mm;            ///< Minimum via drill
    double min_via_annular_mm;          ///< Minimum via annular ring
    double min_hole_to_hole_mm;         ///< Minimum hole to hole spacing
    double min_solder_mask_dam_mm;      ///< Minimum solder mask dam
    double silkscreen_min_width_mm;     ///< Minimum silkscreen line width
    double edge_clearance_mm;           ///< Board edge clearance
    std::unordered_map<SignalIntegrityClass, double> class_trace_widths; ///< Per class widths
    std::unordered_map<SignalIntegrityClass, double> class_clearances;   ///< Per class clearances
    double differential_impedance_ohm;  ///< Target differential impedance
    double single_ended_impedance_ohm;  ///< Target single ended impedance
};

/**
 * @brief Complete PCB layout design
 */
struct PCBLayoutDesign {
    std::string design_id;              ///< Unique design identifier
    std::string design_name;            ///< Design name
    std::string description;            ///< Design description
    std::string version;                ///< Design version
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point modified_date;
    std::string created_by;             ///< Creator name
    HardwareDAL dal_level;              ///< Design assurance level
    double board_width_mm;              ///< Board width
    double board_height_mm;             ///< Board height
    double board_thickness_mm;          ///< Total board thickness
    std::vector<PCBLayerStack> layer_stack;        ///< Layer stack definition
    std::vector<PCBComponentPlacement> placements; ///< Component placements
    std::vector<PCBTrace> traces;                  ///< Routing traces
    std::vector<PCBVia> vias;                      ///< Vias
    PCBDesignRules design_rules;                   ///< Design rules
    std::vector<std::string> linked_requirements;  ///< Linked requirements
    std::string schematic_id;           ///< Linked schematic design
    std::string board_id;               ///< Associated board ID
};

/**
 * @brief Design rule check result
 */
struct DRCResult {
    std::string check_id;               ///< Check identifier
    std::string check_name;             ///< Check name
    std::string category;               ///< Check category
    bool passed;                        ///< Check passed
    std::string violation_description;  ///< Description if failed
    double x_location;                  ///< X location of violation
    double y_location;                  ///< Y location of violation
    std::string affected_object;        ///< Affected object ID
    std::chrono::system_clock::time_point check_time;
};

/**
 * @brief Design verification report
 */
struct DesignVerificationReport {
    std::string report_id;              ///< Report identifier
    std::string design_id;              ///< Design being verified
    std::string design_type;            ///< "schematic", "hdl", "pcb"
    std::chrono::system_clock::time_point verification_date;
    std::string verified_by;            ///< Verifier name
    bool overall_pass;                  ///< Overall pass status
    std::vector<DRCResult> drc_results; ///< DRC results
    std::vector<std::string> warnings;  ///< Warning messages
    std::vector<std::string> errors;    ///< Error messages
    std::unordered_map<std::string, bool> requirement_coverage; ///< Requirement coverage
    double coverage_percentage;         ///< Requirements coverage percentage
};

/**
 * @brief Hardware Design Artifacts Generator Configuration
 */
struct ArtifactGeneratorConfig {
    // Output formats
    SchematicFormat schematic_format = SchematicFormat::JSON_GENERIC;
    HDLLanguage hdl_language = HDLLanguage::VHDL_2008;
    PCBLayoutFormat pcb_format = PCBLayoutFormat::JSON_GENERIC;

    // DAL requirements
    HardwareDAL minimum_dal = HardwareDAL::LEVEL_B;
    bool enforce_dal_compliance = true;

    // Generation options
    bool generate_testbenches = true;
    bool generate_constraints = true;
    bool generate_documentation = true;
    bool include_traceability = true;

    // Output paths
    std::string output_directory;
    std::string schematic_subdirectory = "schematics";
    std::string hdl_subdirectory = "hdl";
    std::string pcb_subdirectory = "pcb";

    // Design rules
    PCBDesignRules default_pcb_rules;
};

/**
 * @brief Hardware Design Artifacts Generator
 *
 * This class generates hardware design artifacts (schematics, HDL code, PCB layouts)
 * for DO-254 compliance. It integrates with the existing DO-254 compliance tracking
 * framework and ensures traceability to hardware requirements.
 *
 * Implements requirements:
 * - CR-HW-01: Custom hardware boards interfacing with safety critical sensors
 *             shall align with DO-254 guidelines for Level A or Level B hardware
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance with
 *             all hardware requirements
 */
class HardwareDesignArtifactsGenerator {
public:
    HardwareDesignArtifactsGenerator();
    ~HardwareDesignArtifactsGenerator();

    /**
     * @brief Initialize the artifact generator
     * @param config Generator configuration
     * @param compliance Optional compliance manager for integration
     * @return Status code
     */
    StatusCode initialize(
        const ArtifactGeneratorConfig& config,
        std::shared_ptr<SensorInterfaceBoardDO254Compliance> compliance = nullptr);

    /**
     * @brief Shutdown the generator
     * @return Status code
     */
    StatusCode shutdown();

    // =========================================================================
    // Schematic Generation
    // =========================================================================

    /**
     * @brief Generate schematic design for a sensor interface board type
     * @param board_type Type of sensor interface board
     * @param board_id Board identifier
     * @param dal Design assurance level
     * @return Generated schematic design
     */
    SchematicDesign generateSchematic(
        SensorInterfaceBoardType board_type,
        const std::string& board_id,
        HardwareDAL dal);

    /**
     * @brief Generate schematic for air data interface board
     * @param board_id Board identifier
     * @param dal Design assurance level
     * @return Generated schematic design
     */
    SchematicDesign generateAirDataInterfaceSchematic(
        const std::string& board_id,
        HardwareDAL dal);

    /**
     * @brief Generate schematic for inertial interface board
     * @param board_id Board identifier
     * @param dal Design assurance level
     * @return Generated schematic design
     */
    SchematicDesign generateInertialInterfaceSchematic(
        const std::string& board_id,
        HardwareDAL dal);

    /**
     * @brief Generate schematic for ARINC 429 interface board
     * @param board_id Board identifier
     * @param dal Design assurance level
     * @param channel_count Number of ARINC 429 channels
     * @return Generated schematic design
     */
    SchematicDesign generateARINC429InterfaceSchematic(
        const std::string& board_id,
        HardwareDAL dal,
        int channel_count = 4);

    /**
     * @brief Export schematic to file
     * @param design Schematic design to export
     * @param output_path Output file path
     * @param format Output format
     * @return Status code
     */
    StatusCode exportSchematic(
        const SchematicDesign& design,
        const std::string& output_path,
        SchematicFormat format);

    // =========================================================================
    // HDL Generation
    // =========================================================================

    /**
     * @brief Generate HDL design for a sensor interface board type
     * @param board_type Type of sensor interface board
     * @param board_id Board identifier
     * @param dal Design assurance level
     * @param language HDL language
     * @return Generated HDL design
     */
    HDLDesign generateHDL(
        SensorInterfaceBoardType board_type,
        const std::string& board_id,
        HardwareDAL dal,
        HDLLanguage language = HDLLanguage::VHDL_2008);

    /**
     * @brief Generate HDL for ARINC 429 receiver
     * @param module_name Module name
     * @param channel_count Number of channels
     * @param language HDL language
     * @return Generated HDL module
     */
    HDLModule generateARINC429ReceiverHDL(
        const std::string& module_name,
        int channel_count,
        HDLLanguage language);

    /**
     * @brief Generate HDL for ARINC 429 transmitter
     * @param module_name Module name
     * @param channel_count Number of channels
     * @param language HDL language
     * @return Generated HDL module
     */
    HDLModule generateARINC429TransmitterHDL(
        const std::string& module_name,
        int channel_count,
        HDLLanguage language);

    /**
     * @brief Generate HDL for ADC interface
     * @param module_name Module name
     * @param channel_count Number of ADC channels
     * @param resolution_bits ADC resolution
     * @param language HDL language
     * @return Generated HDL module
     */
    HDLModule generateADCInterfaceHDL(
        const std::string& module_name,
        int channel_count,
        int resolution_bits,
        HDLLanguage language);

    /**
     * @brief Generate HDL for sensor data voter
     * @param module_name Module name
     * @param sensor_count Number of redundant sensors
     * @param data_width Data width in bits
     * @param language HDL language
     * @return Generated HDL module
     */
    HDLModule generateSensorVoterHDL(
        const std::string& module_name,
        int sensor_count,
        int data_width,
        HDLLanguage language);

    /**
     * @brief Generate HDL testbench for a module
     * @param module Module to generate testbench for
     * @return Generated testbench module
     */
    HDLModule generateTestbench(const HDLModule& module);

    /**
     * @brief Export HDL design to files
     * @param design HDL design to export
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode exportHDL(
        const HDLDesign& design,
        const std::string& output_directory);

    /**
     * @brief Generate HDL source code string for a module
     * @param module HDL module
     * @return HDL source code string
     */
    std::string generateHDLSourceCode(const HDLModule& module);

    // =========================================================================
    // PCB Layout Generation
    // =========================================================================

    /**
     * @brief Generate PCB layout design for a sensor interface board type
     * @param board_type Type of sensor interface board
     * @param board_id Board identifier
     * @param dal Design assurance level
     * @param schematic Source schematic design
     * @return Generated PCB layout design
     */
    PCBLayoutDesign generatePCBLayout(
        SensorInterfaceBoardType board_type,
        const std::string& board_id,
        HardwareDAL dal,
        const SchematicDesign& schematic);

    /**
     * @brief Generate standard layer stack for DAL level
     * @param dal Design assurance level
     * @param layer_count Number of layers (4, 6, or 8)
     * @return Layer stack definition
     */
    std::vector<PCBLayerStack> generateLayerStack(
        HardwareDAL dal,
        int layer_count = 6);

    /**
     * @brief Generate design rules for DAL level
     * @param dal Design assurance level
     * @return Design rules
     */
    PCBDesignRules generateDesignRules(HardwareDAL dal);

    /**
     * @brief Auto place components on PCB
     * @param layout PCB layout to place components in
     * @param schematic Source schematic
     * @return Status code
     */
    StatusCode autoPlaceComponents(
        PCBLayoutDesign& layout,
        const SchematicDesign& schematic);

    /**
     * @brief Auto route PCB traces
     * @param layout PCB layout to route
     * @param schematic Source schematic
     * @return Status code
     */
    StatusCode autoRouteTraces(
        PCBLayoutDesign& layout,
        const SchematicDesign& schematic);

    /**
     * @brief Export PCB layout to file
     * @param design PCB layout design
     * @param output_path Output file path
     * @param format Output format
     * @return Status code
     */
    StatusCode exportPCBLayout(
        const PCBLayoutDesign& design,
        const std::string& output_path,
        PCBLayoutFormat format);

    // =========================================================================
    // Design Verification
    // =========================================================================

    /**
     * @brief Run design rule check on schematic
     * @param design Schematic design
     * @return Verification report
     */
    DesignVerificationReport runSchematicDRC(const SchematicDesign& design);

    /**
     * @brief Run design rule check on HDL
     * @param design HDL design
     * @return Verification report
     */
    DesignVerificationReport runHDLDRC(const HDLDesign& design);

    /**
     * @brief Run design rule check on PCB layout
     * @param design PCB layout design
     * @return Verification report
     */
    DesignVerificationReport runPCBLayoutDRC(const PCBLayoutDesign& design);

    /**
     * @brief Verify requirements traceability for design
     * @param design_id Design identifier
     * @param design_type Design type ("schematic", "hdl", "pcb")
     * @return Traceability issues
     */
    std::vector<std::string> verifyRequirementsTraceability(
        const std::string& design_id,
        const std::string& design_type);

    // =========================================================================
    // Certification Evidence Generation
    // =========================================================================

    /**
     * @brief Generate certification evidence package for all artifacts
     * @param board_id Board identifier
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode generateCertificationEvidence(
        const std::string& board_id,
        const std::string& output_directory);

    /**
     * @brief Generate hardware requirements traceability matrix
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateHardwareRTM(
        const std::string& board_id,
        const std::string& output_path);

    /**
     * @brief Generate design artifact summary report
     * @param board_id Board identifier
     * @return Summary report string
     */
    std::string generateArtifactSummaryReport(const std::string& board_id);

    // =========================================================================
    // Artifact Management
    // =========================================================================

    /**
     * @brief Register generated schematic design
     * @param design Schematic design
     * @return Status code
     */
    StatusCode registerSchematicDesign(const SchematicDesign& design);

    /**
     * @brief Register generated HDL design
     * @param design HDL design
     * @return Status code
     */
    StatusCode registerHDLDesign(const HDLDesign& design);

    /**
     * @brief Register generated PCB layout design
     * @param design PCB layout design
     * @return Status code
     */
    StatusCode registerPCBLayoutDesign(const PCBLayoutDesign& design);

    /**
     * @brief Get schematic design by ID
     * @param design_id Design identifier
     * @return Schematic design if found
     */
    std::optional<SchematicDesign> getSchematicDesign(const std::string& design_id) const;

    /**
     * @brief Get HDL design by ID
     * @param design_id Design identifier
     * @return HDL design if found
     */
    std::optional<HDLDesign> getHDLDesign(const std::string& design_id) const;

    /**
     * @brief Get PCB layout design by ID
     * @param design_id Design identifier
     * @return PCB layout design if found
     */
    std::optional<PCBLayoutDesign> getPCBLayoutDesign(const std::string& design_id) const;

    /**
     * @brief Get all designs for a board
     * @param board_id Board identifier
     * @return Tuple of schematic, HDL, and PCB design IDs
     */
    std::tuple<std::vector<std::string>, std::vector<std::string>, std::vector<std::string>>
    getDesignsForBoard(const std::string& board_id) const;

private:
    // Initialization state
    bool initialized_;
    ArtifactGeneratorConfig config_;
    std::shared_ptr<SensorInterfaceBoardDO254Compliance> compliance_manager_;

    // Design storage
    mutable std::mutex data_mutex_;
    std::unordered_map<std::string, SchematicDesign> schematics_;
    std::unordered_map<std::string, HDLDesign> hdl_designs_;
    std::unordered_map<std::string, PCBLayoutDesign> pcb_layouts_;
    std::unordered_map<std::string, DesignVerificationReport> verification_reports_;

    // Board to design mappings
    std::unordered_map<std::string, std::vector<std::string>> board_to_schematics_;
    std::unordered_map<std::string, std::vector<std::string>> board_to_hdl_;
    std::unordered_map<std::string, std::vector<std::string>> board_to_pcb_;

    // Internal helper methods
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string dalToString(HardwareDAL dal) const;
    std::string boardTypeToString(SensorInterfaceBoardType type) const;
    std::string hdlLanguageToString(HDLLanguage language) const;
    std::string signalClassToString(SignalIntegrityClass signal_class) const;

    // Schematic generation helpers
    void addPowerSupplySection(SchematicSheet& sheet, HardwareDAL dal);
    void addFilteringSection(SchematicSheet& sheet, const std::string& signal_name);
    void addESDProtection(SchematicSheet& sheet);
    void addDecouplingCapacitors(SchematicSheet& sheet, const std::string& component_ref);

    // HDL generation helpers
    std::string generateVHDLEntity(const HDLModule& module);
    std::string generateVHDLArchitecture(const HDLModule& module);
    std::string generateVerilogModule(const HDLModule& module);
    std::string generateVHDLProcess(const HDLProcess& process);
    std::string generateVerilogAlways(const HDLProcess& process);
    std::string generateVHDLTestbench(const HDLModule& module);
    std::string generateVerilogTestbench(const HDLModule& module);

    // PCB generation helpers
    void calculateOptimalPlacement(PCBLayoutDesign& layout, const SchematicDesign& schematic);
    void routeHighSpeedSignals(PCBLayoutDesign& layout, const SchematicDesign& schematic);
    void routePowerDistribution(PCBLayoutDesign& layout);
    void addViaStitching(PCBLayoutDesign& layout);

    // JSON export helpers
    std::string schematicToJson(const SchematicDesign& design) const;
    std::string hdlDesignToJson(const HDLDesign& design) const;
    std::string pcbLayoutToJson(const PCBLayoutDesign& design) const;

    // Verification helpers
    void checkNetConnectivity(std::vector<DRCResult>& results, const SchematicDesign& design);
    void checkPinAssignments(std::vector<DRCResult>& results, const SchematicDesign& design);
    void checkHDLSyntax(std::vector<DRCResult>& results, const HDLModule& module);
    void checkTimingConstraints(std::vector<DRCResult>& results, const HDLDesign& design);
    void checkClearances(std::vector<DRCResult>& results, const PCBLayoutDesign& design);
    void checkAnnularRings(std::vector<DRCResult>& results, const PCBLayoutDesign& design);
};

/**
 * @brief Factory for creating hardware design artifact generators
 */
class HardwareDesignArtifactsFactory {
public:
    /**
     * @brief Create generator for DAL A safety critical designs
     * @param output_directory Output directory for generated artifacts
     * @return Configured generator
     */
    static std::unique_ptr<HardwareDesignArtifactsGenerator> createDALAGenerator(
        const std::string& output_directory);

    /**
     * @brief Create generator for DAL B designs
     * @param output_directory Output directory for generated artifacts
     * @return Configured generator
     */
    static std::unique_ptr<HardwareDesignArtifactsGenerator> createDALBGenerator(
        const std::string& output_directory);

    /**
     * @brief Create default design rules for DAL level
     * @param dal Design assurance level
     * @return PCB design rules
     */
    static PCBDesignRules createDefaultDesignRules(HardwareDAL dal);

    /**
     * @brief Create standard schematic components for sensor interfaces
     * @param board_type Board type
     * @return Vector of standard components
     */
    static std::vector<SchematicComponent> createStandardComponents(
        SensorInterfaceBoardType board_type);
};

} // namespace hardware
} // namespace ap

#endif // HARDWARE_DESIGN_ARTIFACTS_GENERATOR_H
