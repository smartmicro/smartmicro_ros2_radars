# Change Log
All notable changes to this project will be documented in this file. This project adheres to [Semantic Versioning](http://semver.org/).
 
## v1.0.0 - 2021-11-01

### Initial Release
- **smartmicro_ros2_radars**: First official versioned release.
- **ROS 2 Node**: Wrapped around `Smart Access C++ API v3.3.15`.
- **Functionality**: Interfaces with smartmicro automotive radars and publishes incoming data as point cloud.

## v2.0.0 - 2022-05-05

### Major Update
- **Multi-User Interface**: Supports and publishes data from UMRR96 and UMRR11.
- **Testing Enhancements**: Implemented a new test approach simulating sensors and interfacing with the node.
- **New Sensor Firmware Requirement For**: 
  - UMRR11-T132: V5.1.4
  - UMRR96-T153: V5.2.4

# v2.1.0 - 2022-06-02

### Minor Update
- **ROS 2 Services**: Added services to communicate with the sensor.
- **Mode Changes**: Supports mode changes for UMRR96 and UMRR11.
- **IP Configuration**: Allows configuring sensor IP addresses via ROS 2 services.
- **Extended Testing**: Includes ROS 2 services check.
- **New Sensor Firmware Requirement For**: 
  - UMRR11-T132: V5.1.4
  - UMRR96-T153: V5.2.4

## v3.0.0 - 2022-09-23

### Major Update
- **New Sensor Support**: Added support for smartmicro sensor DRVEGRD 169.
- **Functionality**: Mode changes and configuration for DRVEGRD 169, publishes radar targets as point cloud data.
- **Callback Changes**: Data stream callbacks now require a clientID.

## v3.1.0 - 2022-10-19

### Minor Update
- **New Sensor Support**: Added support for smartmicro sensor DRVEGRD 152.
- **Functionality**: Mode changes and configuration for DRVEGRD 152, publishes radar targets as point cloud data.
- **Callback Changes**: Data stream callbacks now require a clientID.

## v3.2.0 - 2022-11-11

### Minor Update
- **Point Cloud Enhancement**: Introduced signal-to-noise field.
- **Bug Fixes**: Fixed the max number of sensors that could be connected simultaneously.

## v3.2.1 - 2022-12-16

### Patch Update
- **Bug Fixes**:
  - Fixed offset causing anomalies in point clouds from DRVEGRD 152 sensor.
  - Fixed timestamp calculation bug causing RViz to crash.
- **Updates**: Updated simulator source files.

## v4.0.0 - 2023-02-06

### Major Update
- **New UI**: Added user-interface for DRVEGRD 169.
- **New Modes**: Introduced new modes for DRVEGRD 169.
- **New Service**: Added ROS 2 service to save configurations.
- **Model Update**: 'UMRR9F' radar parameter model split into 'UMRR9F_V1_1_1' and 'UMRR9F_V2_0_0'.

## v4.1.0 - 2023-08-21

### Minor Update
- **New UI**: Added user-interfaces for DRVEGRD 171 and DRVEGRD 152.
- **Parameter List**: Complete list of all parameters and commands for all sensors accessible via ROS 2 services.

## v5.0.0 - 2023-09-22

### Major Update
- **CAN Communication**: Enabled for all provided sensor types and interfaces.
- **Parameter Expansion**: Extended parameters to include settings for connected adapters along with sensor parameters.

## v6.0.0 - 2023-12-20

### Major Update
- **Firmware Download**: Added features for downloading sensor firmware onto the sensors.
- **RViz Plugins**:
  - Log target list data, record, and save it.
  - Send instructions to the sensors.
- **Python GUI**: Added a GUI to send custom CAN messages.
- **Parameter Templates**: Merged radar parameter templates into one file.
- **Point Cloud Enhancement**: Added polar coordinates.
- **New UI**: Added user-interface for sensor A4 T171.

## v6.1.0 - 2024-01-26

### Minor Update
- **New UIs**: Added user interfaces for DRVEGRD 169 and DRVEGRD 152.
- **Bug Fixes**: 
  - Fixed issues with the smart record plugin.
  - Added azimuth and elevation angles in degrees.

## v7.0.0 - 2024-06-07

### New Features
- **User Interface for DRVEGRD 169**: Introduced a new UI with integrated object tracking capabilities.
- **RViz Plugins**: Added plugins to RViz for decoding targets, objects, and header information.
- **Enhanced Command Configurator**: Improved the command configurator for better usability and functionality.
- **New ROS 2 Parameter - `pub_type`**: Added the `pub_type` parameter to manage the desired publication type.
- **New message definitions**:
  - CanObjectHeader.msg includes object status for sensors connected over CAN.
  - CanTargetHeader.msg includes target status for sensors connected over CAN.
  - PortObjectHeader.msg includes object status for sensors connected over ethernet.
  - PortTargetHeader.msg includes target status for sensors connected over ethernet.

## v7.1.0 - 2025-02-12

### New Features
- **User Interface for DRVEGRD 169 MSE v1.1.0**: Introduced a new UI with integrated object tracking capabilities.
- **User Interface for DRVEGRD 171 MSE v1.0.0**: Introduced a new UI with integrated object tracking capabilities.
- **New User Interfaces**: Added user interfaces for DRVEGRD 152 v1.5.0 and DRVEGRD 171 v1.4.0.
- **RViz Plugins**: Extended service configurator with DRVEGRD 171 MSE instruction set.
- **Adopted Testing**: Includes check for new DRVEGRD 171 v1.5.0.
- **Updated External libraries**: Updated external libraries compatible with the new smart access release.

## v8.0.0 - 2026-03-03

### New Features
- **User Interface for DRVEGRD 166 v1.0.0**: Introduced a new UI.
- **User Interface for DRVEGRD 166 v2.0.0**: Introduced a new UI.
- **New User Interfaces**: Added user interfaces for DRVEGRD 169 v3.0.0, DRVEGRD 169 MSE v1.3.0 and DRVEGRD 171 MSE v2.1.0.
- **Multi-Distro Support**: Added full compatibility for ROS 2 Foxy, Humble, and Jazzy via updated Docker configurations and CI/CD pipelines.
- **Batch Instruction Interface**: Introduced a new extensible service structure allowing multiple parameters of varying types (float, uint8/16/32) to be sent in a single request.
- **Asynchronous Firmware Updates**: Refactored the download protocol to use a thread-safe, non-blocking architecture, preventing RViz UI freezes during sensor updates.
- **Expanded Service Set**: Integrated new GetMode and GetStatus services into the smartmicro node logic.
- **Enhanced RViz Plugins**: Updated the Service Configurator and Download plugins with improved layouts, section-based parameters, and read/write capabilities.

### Breaking Changes
- **Message Structure Refactor**: Replaced single-field param and value fields with array-based params, values, and value_types to support batch processing. Existing integrations must be updated to the new array format.

## v9.0.0 - 2026-08-31

### New Features
- **New User Interfaces**: Added support for:
  - umrr9f_t169_automotive_v3_2_0
  - umrr9d_t152_automotive_v1_7_0
  - umrra4_automotive_v1_6_0
  - umrr9f_t169_mse_v2_0_0
  - umrra4_mse_v3_0_0
  - umrra1_t166_b_automotive_v2_0_1
  - umrra1_t166_b_automotive_v3_0_0
- **Fault Reporting**: Added ROS 2 fault report messages and publishers for supported radar models.
- **RViz Panel**: Introduced the RViz Smart Fault Reports panel.
- **PointCloud2 Updates**: Expanded PointCloud2 fields for newer interface schemas.
- **Firmware Download Improvements**: Improved firmware download status reporting and busy-state handling.
- **RViz Support Extensions**: Extended RViz service and status support.
- **Configuration and Validation**: Updated configuration, integration tests, and documentation.

## v10.0.0 - 2026-12-09

### New Features
- **New User Interfaces**: Added support for:
  - umrr9d_t152_automotive_v2_0_0 (firmware V3.10.1)
  - umrr9f_t169_automotive_v4_0_0 (firmware V3.3.0)
  - umrra4_automotive_v2_0_0 (firmware V2.7.1)
  - umrrc1_t193_automotive_v1_0_0 (firmware V1.0.0), port only
  - umrra1_t166_b_automotive_v4_0_0
- **Instruction Sections**: Services accept `Parameter_Time_Slot_Configuration` (set/get mode) and `sensor_serial_info` (get status).
- **Array Parameters**: `SetMode` and `GetMode` accept an optional `dim_indices` field to address single elements of array parameters (e.g. `configured_slots`).
- **Fault Reporting**: Extended to umrr9d_v2_0_0, umrr9f_v4_0_0 and umrra4_v2_0_0.
- **Firmware Compatibility**: umrr9f_t169_mse_v2_0_0 now also supports firmware V1.8.0 and umrra4_mse_v3_0_0 supports firmware V1.6.0.

### Breaking Changes
- **SetIp Service Removed**: `smart_radar/set_ip_address` is removed. Set `ip_source_address` via `set_radar_mode` and persist it via `send_command` (`comp_eeprom_ctrl_save_param_sec`).