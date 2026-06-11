# Parameter Data Item (PDI) Verification Methodology

## Document Information
- **Document Number**: AP-SW-PDI-001
- **Revision**: 1.0
- **Date**: 2026-06-10
- **Classification**: DO-178C Configuration Data Verification
- **Requirement Reference**: CR-SW-01
- **Reference Standards**:
  - DO-178C Software Considerations in Airborne Systems
  - DO-200B Standards for Processing Aeronautical Data
  - ARP4754A Guidelines for Development of Civil Aircraft and Systems

## 1. Overview

This document describes the verification methodology for Parameter Data Items (PDIs) used by the autopilot system. PDIs represent safety critical configuration, calibration, and performance data that must be verified, controlled, and traced throughout the aircraft lifecycle per DO-178C Section 11.16 requirements.

### 1.1 PDI Categories

The system supports six categories of parameter data items as defined in `certification_artifacts_complete.h`:

| PDI Type | Description | Typical Content | Verification Level |
|----------|-------------|-----------------|-------------------|
| CONFIGURATION | Aircraft configuration parameters | System modes, feature flags, operational limits | Per aircraft type/MSN |
| CALIBRATION | Sensor calibration data | Bias, scale factor, alignment corrections | Per sensor/LRU |
| PERFORMANCE | Performance tables and curves | Engine tables, aerodynamic coefficients | Per aircraft variant |
| LIMIT_VALUES | Operating limits | Vmo, Mmo, structural limits, envelope boundaries | Per certification basis |
| CONTROL_GAINS | Control law parameters | PID gains, filter coefficients, scheduling tables | Per flight condition |
| DATABASE | Navigation and terrain databases | Waypoints, airways, terrain elevation data | Per database cycle |

### 1.2 Applicable Modules

The PDI verification framework is implemented in the following source files:

- `include/certification_artifacts_complete.h`: ParameterDataItem structure and ParameterDataItemManager class definition
- `src/certification_artifacts_complete.cpp`: Implementation of validation, signing, and management functions

## 2. PDI Structure and Content

### 2.1 ParameterDataItem Structure

Each PDI contains the following verified elements:

```
ParameterDataItem
├── Identification
│   ├── pdi_id          Unique identifier
│   ├── pdi_name        Human readable name
│   ├── type            PDI category (enum)
│   ├── version         Version string
│   └── part_number     Aircraft part number assignment
│
├── Data Definitions
│   ├── parameter_name  Parameter identifier
│   ├── parameter_type  Data type (float, int, bool, enum, table)
│   ├── units           Engineering units
│   ├── description     Parameter purpose
│   ├── default_value   Default/loaded value
│   ├── min_value       Lower bound (if applicable)
│   ├── max_value       Upper bound (if applicable)
│   ├── allowed_values  Enumerated values (if applicable)
│   ├── table_data      Multi dimensional tables (if applicable)
│   └── validation_rules Custom validation expressions
│
├── Aircraft Configuration
│   ├── aircraft_type   Target aircraft type
│   ├── aircraft_model  Specific model variant
│   ├── engine_type     Engine configuration
│   ├── applicable_msns Serial number applicability list
│   └── configuration_notes Additional restrictions
│
├── Loading Constraints
│   ├── prerequisite_software Required software versions
│   ├── incompatible_versions Blocked software combinations
│   ├── loading_sequence Load order dependencies
│   ├── ground_loading_only Runtime loading restriction
│   └── maintenance_mode_required Mode requirement
│
├── Verification Data
│   ├── verification_method Test approach used
│   ├── test_procedures Referenced test procedure IDs
│   ├── verification_date Date verified
│   ├── verified_by Verification engineer
│   ├── verification_passed Pass/fail status
│   └── verification_report Report document reference
│
└── File Information
    ├── file_format    Data encoding (XML, JSON, Binary, S-Record)
    ├── file_path      Source file location
    ├── file_hash      SHA-256 integrity hash
    ├── file_size      Size in bytes
    ├── compression    Compression method (if used)
    ├── encryption     Encryption method (if used)
    └── digital_signature RSA/ECDSA signature bytes
```

## 3. Verification Methods

### 3.1 Parameter Value Validation

The `validatePDI()` and `validateParameter()` methods implement runtime validation of parameter values. Validation checks include:

**Type Validation**
- Float parameters must contain double precision values
- Integer parameters must contain int64 values
- Boolean parameters must contain true/false
- Enum parameters must contain strings matching the allowed_values list

**Range Validation**
- Numeric parameters are checked against min_value and max_value bounds
- Out of range values are rejected with VALIDATION_FAILED status code
- Table breakpoints are validated for monotonicity

**Cross Parameter Validation**
- Custom validation rules expressed as validation_rules strings
- Dependencies between related parameters
- Consistency checks across parameter groups

### 3.2 Aircraft Applicability Checking

The `isApplicableToAircraft()` method verifies PDI applicability:

```
Input: pdi_id, aircraft_type, msn (manufacturer serial number)
Output: true if PDI is valid for the aircraft, false otherwise

Process:
1. Retrieve PDI configuration record
2. Verify aircraft_type matches PDI aircraft_type field
3. If applicable_msns list is non-empty:
   - Verify msn exists in applicable_msns list
   - Return false if MSN not found
4. Return true if all checks pass
```

This ensures that configuration data intended for one aircraft variant cannot be loaded onto an incompatible aircraft.

### 3.3 Digital Signature Verification

The `signPDI()` and `verifyPDISignature()` methods provide cryptographic integrity protection:

**Signing Process**
1. Serialize PDI content to canonical form
2. Compute SHA-256 hash of serialized content
3. Generate RSA or ECDSA signature using private key
4. Store signature bytes in digital_signature field
5. Record file_hash for secondary integrity check

**Verification Process**
1. Load public key from certificate
2. Serialize PDI content to canonical form
3. Compute SHA-256 hash of serialized content
4. Verify signature against computed hash using public key
5. Compare file_hash against current file hash
6. Return SUCCESS if both checks pass

### 3.4 Loading Constraint Verification

The `checkLoadingConstraints()` method validates software compatibility:

```
Input: pdi_id, installed_software (list of software IDs/versions)
Output: true if loading is permitted, false otherwise

Process:
1. Verify all prerequisite_software exists in installed_software list
2. Verify no incompatible_versions exist in installed_software list
3. Check loading_sequence dependencies against already loaded PDIs
4. Verify ground_loading_only constraint if aircraft is airborne
5. Verify maintenance_mode_required if not in maintenance mode
6. Return true only if all constraints satisfied
```

## 4. Configuration Control

### 4.1 Change Control Process

PDIs are managed under formal configuration control per DO-178C Section 7:

1. **Baseline Establishment**: PDIs are assigned to configuration baselines via ConfigurationIndexManager
2. **Change Request**: Modifications require formal change request (CR) documentation
3. **Impact Analysis**: Changes are assessed for safety impact per ARP4761
4. **Verification**: Modified PDIs undergo reverification per test procedures
5. **Approval**: Configuration Control Board (CCB) approval required
6. **Release**: Updated PDI assigned new version and part number

### 4.2 Version Control

Each PDI maintains version history through:

- Unique version string incremented on each change
- Part number assignment linking to aircraft effectivity
- Change history tracking in verification_report references
- SHA-256 file_hash uniquely identifying content

## 5. Traceability

### 5.1 Requirements Traceability

PDI parameters trace to system requirements through:

| Traceability Path | Description |
|------------------|-------------|
| PDI → System Requirement | Parameter values satisfy system level performance requirements |
| PDI → Software Requirement | Parameter definitions implement software design requirements |
| PDI → Test Procedure | Verification test procedures validate parameter correctness |
| PDI → Problem Report | Anomalies in PDI content linked to problem report system |

### 5.2 Aircraft Effectivity Traceability

PDI applicability is traced through:

- aircraft_type: Type certificate reference
- aircraft_model: Model variant designation
- applicable_msns: Specific aircraft serial numbers
- configuration_notes: Additional effectivity notes

## 6. Export Formats

The `exportPDIToFormat()` method supports multiple output formats for certification evidence:

| Format | Use Case | Content |
|--------|----------|---------|
| XML | Certification documentation | Full PDI content in DO-200B compatible format |
| JSON | Runtime loading | Machine readable parameter values |
| Binary | Embedded targets | Compact binary encoding for resource constrained systems |
| S-Record | EEPROM programming | Motorola S-Record for hardware loading |

## 7. Compliance Evidence

### 7.1 DO-178C Objectives

The PDI verification methodology addresses the following DO-178C objectives:

| Objective | Reference | PDI Methodology Compliance |
|-----------|-----------|---------------------------|
| Configuration Items are Controlled | 7.2.2 | PDIs managed under CCB control with version tracking |
| Configuration Items are Traceable | 7.2.3 | PDI applicability traced to aircraft type/MSN |
| Problem Reports are Tracked | 7.2.4 | PDI anomalies linked to ProblemReportTracker |
| Configuration Status is Known | 7.2.5 | Baseline and version tracking provides status visibility |
| Data Loading is Controlled | 11.16 | Loading constraints verify software compatibility |

### 7.2 DO-200B Alignment

For DATABASE type PDIs containing aeronautical data, additional DO-200B requirements apply:

- Data integrity checks via CRC and digital signature
- Data currency verification via cycle/effectivity dates
- Data source identification and quality assessment
- Modification tracking via audit trail

## 8. ParameterDataItemManager API Reference

### 8.1 Management Operations

| Method | Purpose | Returns |
|--------|---------|---------|
| `createPDI(pdi)` | Add new PDI to managed set | SUCCESS, ALREADY_EXISTS |
| `updatePDI(pdi_id, pdi)` | Modify existing PDI | SUCCESS, NOT_FOUND |
| `getPDI(pdi_id)` | Retrieve PDI by identifier | optional<ParameterDataItem> |
| `listPDIs(type)` | List PDI IDs filtered by type | vector<string> |

### 8.2 Parameter Operations

| Method | Purpose | Returns |
|--------|---------|---------|
| `setParameterValue(pdi_id, name, value)` | Update single parameter | SUCCESS, NOT_FOUND, INVALID_PARAMETER |
| `getParameterValue(pdi_id, name)` | Read single parameter value | optional<variant<...>> |

### 8.3 Validation Operations

| Method | Purpose | Returns |
|--------|---------|---------|
| `validatePDI(pdi_id)` | Validate all parameters in PDI | SUCCESS, NOT_FOUND, VALIDATION_FAILED |
| `validateParameter(pdi_id, name)` | Validate single parameter | SUCCESS, NOT_FOUND, VALIDATION_FAILED |
| `getValidationErrors(pdi_id)` | Retrieve validation error details | vector<string> |

### 8.4 Aircraft Applicability Operations

| Method | Purpose | Returns |
|--------|---------|---------|
| `isApplicableToAircraft(pdi_id, type, msn)` | Check aircraft applicability | bool |
| `getApplicablePDIs(aircraft_type)` | List PDIs for aircraft type | vector<string> |

### 8.5 File Operations

| Method | Purpose | Returns |
|--------|---------|---------|
| `loadPDIFromFile(path)` | Import PDI from file | SUCCESS, FILE_ERROR, VALIDATION_FAILED |
| `savePDIToFile(pdi_id, path)` | Export PDI to file | SUCCESS, NOT_FOUND, FILE_ERROR |
| `exportPDIToFormat(pdi_id, path, format)` | Export in specified format | SUCCESS, NOT_FOUND, NOT_IMPLEMENTED |

### 8.6 Security Operations

| Method | Purpose | Returns |
|--------|---------|---------|
| `signPDI(pdi_id, private_key_path)` | Generate digital signature | SUCCESS, NOT_FOUND, CRYPTO_ERROR |
| `verifyPDISignature(pdi_id, public_key_path)` | Verify digital signature | SUCCESS, NOT_FOUND, SIGNATURE_INVALID |

### 8.7 Loading Constraint Operations

| Method | Purpose | Returns |
|--------|---------|---------|
| `checkLoadingConstraints(pdi_id, installed_sw)` | Verify loading permitted | bool |
| `getLoadingSequence(pdi_ids)` | Compute safe loading order | vector<string> |

## 9. Revision History

| Revision | Date | Author | Description |
|----------|------|--------|-------------|
| 1.0 | 2026-06-10 | System | Initial release per CR-SW-01 |
