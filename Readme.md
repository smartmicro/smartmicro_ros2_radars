# ROS2 smartmicro radar driver

[![Build and test](https://github.com/smartmicro/smartmicro_ros2_radars/actions/workflows/dockerbuild.yml/badge.svg)](https://github.com/smartmicro/smartmicro_ros2_radars/actions/workflows/dockerbuild.yml)

## Purpose / Use cases
There is a need for a node that will interface with a smartmicro radar driver and publish the data
acquired by the sensor through the ROS2 pipeline. This package implements such a node.

## Get the Smart Access release
```bash
./smart_extract.sh
```

## How to launch this node
```
ros2 launch umrr_ros2_driver radar.launch.py
```

## How to launch the rviz with recorder plugin
From a separate terminal and after sourcing workspace
```
rviz2 -d umrr_ros2_driver/config/rviz/rviz_config.rviz
```

![Recorder](smart_rviz_plugin/config/images/rviz_plugin.png "Rviz Outlook")

## How to start the custom can message sender
From smart_rviz_plugin folder
```
python custom_can_sender.py
```

![Sender](smart_rviz_plugin/config/images/can_sender.png "Custom CAN Sender")

## Prerequisites

### Supported ROS distributions:
- ROS2 foxy *(recommended — full stack: driver + RViz plugins)*
- ROS2 humble *(driver node only)*
- ROS2 jazzy *(driver node only)*

> **Note:** The RViz plugins (`smart_rviz_plugin`) are currently only available for **ROS2 foxy**.
> On humble and jazzy the radar driver node is fully functional but the plugins are not supported.

### UMRR radars and Smart Access API version
A [smartmicro](https://www.smartmicro.com/automotive-radar) UMRR96, UMRR11, DRVEGRD 171, DRVEGRD 152, DRVEGRD 169, DRVEGRD 166, DRVEGRD 193, DRVEGRD 169 MSE or DRVEGRD 171 MSE radar is 
required to run this node. This code is bundled with a version of Smart Access API. Please make
sure the version used to publish the data is compatible with this version:

- Date of release: `December 09, 2026`
- Smart Access Automotive version: `v3.14.0`

For each sensor user interface there is a corressponding sensor firmware. The following list all the possible combinations. 

| **User Interface Version**                       | **Sensor Firmware Version**         |
|--------------------------------------------------|-------------------------------------|
| UMRR96 Type 153 AUTOMOTIVE v1.2.2                | UMRR96 Type 153: V5.2.4             |
| UMRR11 Type 132 AUTOMOTIVE v1.1.2                | UMRR11 Type 132: V5.1.4             |
| UMRR9F Type 169 AUTOMOTIVE v1.1.1                | UMRR9F Type 169: V1.3.0             |
| UMRR9F Type 169 AUTOMOTIVE v2.0.0                | UMRR9F Type 169: V2.0.1             |
| UMRR9F Type 169 AUTOMOTIVE v2.1.1                | UMRR9F Type 169: V2.0.1             |
| UMRR9F Type 169 AUTOMOTIVE v2.2.1                | UMRR9F Type 169: V2.2.0             |
| UMRR9F Type 169 AUTOMOTIVE v2.4.1                | UMRR9F Type 169: V2.4.0             |
| UMRR9F Type 169 AUTOMOTIVE v3.0.0                | UMRR9F Type 169: V3.0.0             |
| UMRR9F Type 169 AUTOMOTIVE v3.2.0                | UMRR9F Type 169: V3.2.0             |
| UMRR9F Type 169 AUTOMOTIVE v4.0.0                | UMRR9F Type 169: V3.3.0             |
| UMRR9D Type 152 AUTOMOTIVE v1.0.3                | UMRR9D Type 152: V2.5.0             |
| UMRR9D Type 152 AUTOMOTIVE v1.2.2                | UMRR9D Type 152: V2.5.0             |
| UMRR9D Type 152 AUTOMOTIVE v1.4.1                | UMRR9D Type 152: V2.7.0             |
| UMRR9D Type 152 AUTOMOTIVE v1.5.0                | UMRR9D Type 152: V3.3.0             |
| UMRR9D Type 152 AUTOMOTIVE v1.5.0                | UMRR9D Type 152: V3.6.0             |
| UMRR9D Type 152 AUTOMOTIVE v1.7.0                | UMRR9D Type 152: V3.9.0             |
| UMRR9D Type 152 AUTOMOTIVE v2.0.0                | UMRR9D Type 152: V3.10.1            |
| UMRRA4 Type 171 AUTOMOTIVE v1.0.1                | UMRRA4 Type 171: V1.0.0             |
| UMRRA4 Type 171 AUTOMOTIVE v1.2.1                | UMRRA4 Type 171: V1.2.1             |
| UMRRA4 Type 171 AUTOMOTIVE v1.4.0                | UMRRA4 Type 171: V2.0.0             |
| UMRRA4 Type 171 AUTOMOTIVE v1.4.0                | UMRRA4 Type 171: V2.3.0             |
| UMRRA4 Type 171 AUTOMOTIVE v1.6.0                | UMRRA4 Type 171: V2.6.0             |
| UMRRA4 Type 171 AUTOMOTIVE v2.0.0                | UMRRA4 Type 171: V2.7.1             |
| UMRR9F Type 169 MSE v1.0.0                       | UMRR9F Type 169-MSE: V1.1.0         |
| UMRR9F Type 169 MSE v1.1.0                       | UMRR9F Type 169-MSE: V1.3.0         |
| UMRR9F Type 169 MSE v1.3.0                       | UMRR9F Type 169-MSE: V1.5.0         |
| UMRR9F Type 169 MSE v2.0.0                       | UMRR9F Type 169-MSE: V1.7.0         |
| UMRR9F Type 169 MSE v2.0.0                       | UMRR9F Type 169-MSE: V1.8.0         |
| UMRRA4 Type 171 MSE v1.0.0                       | UMRRA4 Type 171-MSE: V1.0.0         |
| UMRRA4 Type 171 MSE v2.1.0                       | UMRRA4 Type 171-MSE: V1.3.0         |
| UMRRA4 Type 171 MSE v3.0.0                       | UMRRA4 Type 171-MSE: V1.5.0         |
| UMRRA4 Type 171 MSE v3.0.0                       | UMRRA4 Type 171-MSE: V1.6.0         |
| UMRRA1 Type 166 AUTOMOTIVE v1.0.0                | UMRRA1 Type 166: V1.0.0             |
| UMRRA1 Type 166 AUTOMOTIVE v2.0.0                | UMRRA1 Type 166: V1.0.0             |
| UMRRA1 Type 166 AUTOMOTIVE v2.0.1                | UMRRA1 Type 166: V2.0.1             |
| UMRRA1 Type 166 AUTOMOTIVE v3.0.0                | UMRRA1 Type 166: V3.0.0             |
| UMRRA1 Type 166 AUTOMOTIVE v4.0.0                | UMRRA1 Type 166: V4.0.0                                 |
| UMRRC1 Type 193 AUTOMOTIVE v1.0.0                | UMRRC1 Type 193: V1.0.0             |

### Point cloud message wrapper library
To add targets to the point cloud in a safe and quick fashion a
[`point_cloud_msg_wrapper`](https://gitlab.com/ApexAI/point_cloud_msg_wrapper) library is used within
this project's node. This project can be installed either through `rosdep` or manually by executing:
```
sudo apt install ros-${ROS_DISTRO}-point-cloud-msg-wrapper
```

To use the GUI provided, it is required to install the following package:
```
pip install python-can
```

## Inputs / Outputs / Configuration

### The inputs:
The inputs are coming as network packages generated in either of the following three ways:
- Through directly interfacing with the sensor
- Through a provided pcap file
- Through using the sensor simulators

These inputs are processed through the Smart Access C++ API and trigger a callback. Every time this
callback is triggered a new point cloud message is created and published.

### The outputs:
The driver publishes the following topics per sensor, where `<N>` is the sensor index (0-based, indices `0`–`9`, up to 10 sensors):

| Topic                               | Message Type                         | Description                                 |
| :---------------------------------- | :----------------------------------- | :------------------------------------------ |
| `smart_radar/port_targets_<N>`      | `sensor_msgs/PointCloud2`            | Port-based radar target point cloud         |
| `smart_radar/port_targetheader_<N>` | `umrr_ros2_msgs/PortTargetHeader`    | Port-based target list header               |
| `smart_radar/can_targets_<N>`       | `sensor_msgs/PointCloud2`            | CAN-based radar target point cloud          |
| `smart_radar/can_targetheader_<N>`  | `umrr_ros2_msgs/CanTargetHeader`     | CAN-based target list header                |
| `smart_radar/port_objects_<N>`      | `sensor_msgs/PointCloud2`            | Port-based object point cloud (MSE models)  |
| `smart_radar/port_objectheader_<N>` | `umrr_ros2_msgs/PortObjectHeader`    | Port-based object list header               |
| `smart_radar/can_objects_<N>`       | `sensor_msgs/PointCloud2`            | CAN-based object point cloud (MSE models)   |
| `smart_radar/can_objectheader_<N>`  | `umrr_ros2_msgs/CanObjectHeader`     | CAN-based object list header                |
| `smart_radar/port_faultreport_<N>`  | `umrr_ros2_msgs/PortFaultReportsMsg` | Fault reports (supported models only)       |

**Fault reporting** is available for models: `umrra4_mse_v3_0_0`, `umrr9f_mse_v2_0_0`, `umrr9f_v3_2_0`, `umrr9d_v1_7_0`, `umrra4_v1_6_0`, `umrr9f_v4_0_0`, `umrr9d_v2_0_0`, `umrra4_v2_0_0`. Message types used by the driver are defined in `umrr_ros2_msgs/msg/` — see `PortTargetHeader`, `CanTargetHeader`, `PortObjectHeader`, `CanObjectHeader`, and `PortFaultReportsMsg` for full field definitions.

### Interface Configuration:
For setting up a sensor with ethernet or can, the interfaces of the should be set properly prior to configuring the node.
The sensor is equipped with three physical layers (RS485, CAN and ethernet) however the driver uses only ethernet and can:
- ethernet: to set-up an ethernet interface the following command could be used `ifconfig my_interface_name 192.168.11.17 netmask 255.255.255.0`.
The command above uses the default source ip address used by the sensors.
- can: if using LAWICEL to set-up a can interface the following commands could be used `slcand -o -s6 -t hw -S 3000000 /dev/ttyUSBx`and than `ip link set up my_interface_name`.
This uses the default baudrate of _500000_. When using Peak CAN the interfaces are recognized by linux and is only needed to set the baudrate.  

### Node Configuration:
The node is configured through the parameters. Here is a short recap of the most important parts.
For more details, see the [`radar.sensor.example.yaml`](umrr_ros2_driver/param/example/radar.sensor.example.yaml) and 
[`radar.adapter.example.yaml`](umrr_ros2_driver/param/example/radar.adapter.example.yaml) files.

To set up the ***sensors***, configure the following parameters:

- **`link_type`**: Specifies the type of hardware connection.

- **`model`**: Defines the model of the sensor being used.  
  - Supported models are maintained in [`model_uif_catalogue.yaml`](umrr_ros2_driver/param/model_uif_catalogue.yaml).
  - The catalogue distinguishes **CAN models** and **Port models**.
  - Model version is encoded in the name (for example: `umrr96_can_v1_2_2`).

- **`pub_type`**: Required publication type for the sensor (`"target"` or `"mse"`).  
  - Must be consistent with `model`: `model` **must** contain `"mse"` when `pub_type` is `"mse"`, and **must not** contain `"mse"` when `pub_type` is `"target"`.

- **`dev_id`**: Adapter ID to which the sensor is connected.  
  ***Note:*** The adapter and sensor must have the same `dev_id`.

- **`id`**: The client ID of the sensor/source.  
  ***Must be a unique, non-zero integer.***

- **`ip`**: The ***unique*** IP address of the sensor or source acting as a sensor.  
  ***Required only for sensors using Ethernet.***

- **`port`**: Port used to receive packets.  
  ***Required only for sensors using Ethernet and default is:*** `55555`.

- **`frame_id`**: Name of the frame in which messages will be published.

- **`history_size`**: Size of the history buffer for the message publisher.

- **`inst_type`**: Instruction serialization type.  
  ***Relevant for Ethernet sensors.***. 
  ***Should be set to:*** `port_based`.

- **`data_type`**: Data serialization type.  
  ***Relevant for Ethernet sensors.***. 
  ***Should be set to:*** `port_based`.

- **`uifname`**: User interface name of the sensor (refer to location: umrr_ros2_driver/smartmicro/user_interfaces/ after running ./smart_extract.sh).
  - **`uifmajorv`**: Major version of the sensor user interface.
  - **`uifminorv`**: Minor version of the sensor user interface.
  - **`uifpatchv`**: Patch version of the sensor user interface.
  - For model and user interface naming guidance, refer to [`model_uif_catalogue.yaml`](umrr_ros2_driver/param/model_uif_catalogue.yaml).

To set up the ***adapters***, configure the following parameters:

- **`master_inst_serial_type`**: Instruction serilization type of the master.
  ***Note:*** When using a hybrid of `can` and `port` use `can_based`.

- **`master_data_serial_type`**: Data serilization type of the master.
  ***Note:*** When using a hybrid of `can` and `port` use `can_based`.

- **`hw_type`**: Specifies the type of the hardware connection.

- **`hw_dev_id`**: Adapter id of the hardware.
  ***Note:*** The adapter and sensor must have the same `dev_id`.

- **`hw_iface_name`**: Name of the used network interface.

- **`baudrate`**: Baudrate of the sensor connected with CAN.
  ***Required only for sensors using CAN and default is:*** _500000_.

- **`port`**: Port used to receive packets.  
  ***Required only for sensors using Ethernet and default is:*** _55555_.

## Mode of operations of the sensors
The smartmicro radars come equipped with numerous features and modes of operation. Using the ros2 services provided one
may access these modes and send commands to the sensor. A list of available sensor operations is under `umrr_ros2_driver/smartmicro/user_interfaces/` after running `./smart_extract.sh`.

> **Note (Async response behavior):** `SetMode`, `GetMode`, `SendCommand`, and `GetStatus` are asynchronous. Each service call returns immediately once the instruction batch has been dispatched to the sensor; the actual sensor values and response codes are logged in the `smart_radar` node terminal.

A ros2 `SetMode` service should be called to implement these mode changes. These are the inputs to a ros2 `SetMode` service call:
- `params`: name/names of the mode instructions (specific to the sensor).
- `values`: the mode of operation (specific to sensor where the modes are same).
- `sensor_id`: the id of the sensor to which the service call should be sent.
- `value_types`: the data types for the params `0: float32, 1: uint32, 2: uint16, 3: uint8`.
- `section_name`: the name of the section in the instruction file. Allowed values: `auto_interface_0dim`, `auto_interface_rrm`, `Parameter`, `Parameter_Time_Slot_Configuration`.
- `dim_indices` (optional): element index per param for array parameters. Leave empty to address element 0 of every param.

Input constraints for `SetMode`:
- `params`, `values`, and `value_types` must have the same length.
- `dim_indices` must be empty or have the same length as `params`.
- Values for integer types (`1: uint32`, `2: uint16`, `3: uint8`) must not contain decimal points (and `uint16` / `uint8` values must be in `0`–`65535` / `0`–`255`).

For instance, changing the `Index of center frequency (center_frequency_idx)` of a UMRR-A4 sensor to `(1)` mode would require the following call:
```bash
ros2 service call /smart_radar/set_radar_mode umrr_ros2_msgs/srv/SetMode "{section_name: auto_interface_0dim, sensor_id: 100, params: ['center_frequency_idx'], values: ['1'], value_types: [3]}"
```

Array parameters are written element by element. For instance, setting the first two time slots of a UMRRC1 sensor:
```bash
ros2 service call /smart_radar/set_radar_mode umrr_ros2_msgs/srv/SetMode "{section_name: Parameter_Time_Slot_Configuration, sensor_id: 100, params: ['configured_slots', 'configured_slots'], values: ['5', '7'], value_types: [1, 1], dim_indices: [0, 1]}"
```

A ros2 `GetMode` service can be called to get the actual sensor modes. The inputs for this call are:
- `params`: name/names of the mode instructions (specific to the sensor).
- `sensor_id`: the id of the sensor to which the service call should be sent.
- `param_types`: the data types for the params `0: float32, 1: uint32, 2: uint16, 3: uint8`.
- `section_name`: the name of the section in the instruction file. Allowed values: `auto_interface_0dim`, `auto_interface_rrm`, `Parameter`, `Parameter_Time_Slot_Configuration`.
- `dim_indices` (optional): element index per param for array parameters. Leave empty to address element 0 of every param.

Input constraints for `GetMode`:
- `params` and `param_types` must have the same length.
- `dim_indices` must be empty or have the same length as `params`.

For instance, getting the `Index of center frequency (center_frequency_idx)` of a UMRR-A4 sensor would require the following call:
```bash
ros2 service call /smart_radar/get_radar_mode umrr_ros2_msgs/srv/GetMode "{section_name: auto_interface_0dim, sensor_id: 100, params: ['center_frequency_idx'], param_types: [3]}"
```

To read specific elements of a 1D array parameter, pass `dim_indices`. For instance, reading the first two time slots of a UMRRC1 sensor:
```bash
ros2 service call /smart_radar/get_radar_mode umrr_ros2_msgs/srv/GetMode "{section_name: Parameter_Time_Slot_Configuration, sensor_id: 100, params: ['configured_slots', 'configured_slots'], param_types: [1, 1], dim_indices: [0, 1]}"
```

Similarly, a ros2 `SendCommand` service could be used to send commands to the sensors. There are four inputs for sending a command:
- `command`: name of the command (specific to the sensor interface).
- `value`: the value of the command.
- `sensor_id`: the id of the sensor to which the service call should be sent.
- `section_name`: the name of the section in the instruction file. Allowed values: `auto_interface_command`, `auto_interface_rrm_command`, `Command`.

The call for such a service would be as follows:
```bash
ros2 service call /smart_radar/send_command umrr_ros2_msgs/srv/SendCommand "{section_name: auto_interface_command, command: 'comp_eeprom_ctrl_default_param_sec', value: 2, sensor_id: 100}"
```

To persist parameter changes (for example, section `2010` / `auto_interface_0dim`) to EEPROM:
```bash
ros2 service call /smart_radar/send_command umrr_ros2_msgs/srv/SendCommand "{section_name: auto_interface_command, command: 'comp_eeprom_ctrl_save_param_sec', value: 2010, sensor_id: 100}"
```

Apart from commands and modes we can also access the status of the sensor using a ros2 `GetStatus` service. It has four inputs:
- `statuses`: name/names of the status (specific to the sensor).
- `sensor_id`: the id of the sensor to which the service call should be sent.
- `status_types`: the data types for the status `0: uint32, 1: uint16, 2: uint8, 3: int32`.
- `section_name`: the name of the section in the instruction file. Allowed values: `auto_interface`, `auto_interface_rrm`, `Status`, `sensor_serial_info`.

Input constraints for `GetStatus`:
- `statuses` and `status_types` must have the same length.

The call would be as follows:
```bash
ros2 service call /smart_radar/get_radar_status umrr_ros2_msgs/srv/GetStatus "{section_name: auto_interface, sensor_id: 100, statuses: ['sw_version_major', 'sw_version_minor'], status_types: [1, 1]}"
```

To query serial numbers from the `sensor_serial_info` section (supported models):
```bash
ros2 service call /smart_radar/get_radar_status umrr_ros2_msgs/srv/GetStatus "{section_name: sensor_serial_info, sensor_id: 100, statuses: ['product_serial_number', 'dsp_serial_number', 'rf_serial_number'], status_types: [0, 0, 0]}"
```

## Configuration of the sensors
In order to use multiple sensors (maximum of up to 10 sensors, indexed `0`–`9`) with the node the sensors should be configured separately.
The IP addresses of the sensors could be assigned using:
- The smartmicro tool `DriveRecorder`.
- Using the `Smart Access C++ API`
- Using `Sensor Services` provided by the node

Each sensor has to be assigned a unique IP address!

To configure a sensor's IP address using the ROS 2 services (replaces the removed `SetIp` / `/smart_radar/set_ip_address` service):
1. Set `ip_source_address` as a 32-bit unsigned integer (`value_types: [1]`) via `/smart_radar/set_radar_mode` (for example, `192.168.11.11` = `3232238347`):
   ```bash
   ros2 service call /smart_radar/set_radar_mode umrr_ros2_msgs/srv/SetMode "{section_name: auto_interface_0dim, sensor_id: 100, params: ['ip_source_address'], values: ['3232238347'], value_types: [1]}"
   ```
2. Persist the parameter section to EEPROM via `/smart_radar/send_command` (section `2010` for `auto_interface_0dim`):
   ```bash
   ros2 service call /smart_radar/send_command umrr_ros2_msgs/srv/SendCommand "{section_name: auto_interface_command, command: 'comp_eeprom_ctrl_save_param_sec', value: 2010, sensor_id: 100}"
   ```

## Firmware download
All the smartmicro radar sensors have independent firmware which are updated every now and then. To keep the sensor updated a firmware download
needs to be performed.

A ros2 `FirmwareDownload` service should be called to perform a firmware update on a sensor. Unlike the other sensor services, `FirmwareDownload` is synchronous and blocks until the update completes, fails, or times out (up to 5 minutes). There are two inputs to a ros2 service call:
- `file_path`: the path where the firmware is located
- `sensor_id`: the id of the sensor to which the service call should be sent.

The call for such a service would be as follows:
```bash
ros2 service call /smart_radar/firmware_download umrr_ros2_msgs/srv/FirmwareDownload "{sensor_id: 100, file_path: '/path/to/firmware/file'}"
```

Note: The download could be performed only for one sensor at a time!
Important: The download requires that the transfer length of the interface is set to minimum 4k!

## Sensor Service Responses
The sensor services respond with certain value codes. The following is a lookup table for the possible responses:

| Value | Description |
| :---- | :---------- |
| 0     | No instruction Response |
| 1     | Instruction Response was processed successfully |
| 2     | General error |
| 6     | Invalid protection |
| 7     | Value out of minimal bounds |
| 8     | Value out of maximal bounds |
| 11    | Dimension of instruction is not valid |
| 12    | Element of instruction is not valid (e.g. index out of range) |

## RVIZ plugins and custom CAN sender
The following RViz plugins are provided (foxy only):

- **Smart Recorder** — view and record target/object point cloud data per topic; export to CSV.
- **Smart Command Configurator** — send parameter writes/reads, commands, and status queries to sensors via the ROS2 service interface.
- **Smart Status** — display target and object list header fields (port metadata, timestamps, counts) for any active header topic.
- **Smart Firmware Download** — trigger firmware download to a sensor from within RViz.
- **Smart Fault Reports** — monitor fault reports per sensor. Only models that support fault reporting will appear in the list.

A config file is available to load all plugins in one go:
```
rviz2 -d umrr_ros2_driver/config/rviz/rviz_config.rviz
```

Separately, a python GUI is also provided with which it is possible to send custom CAN messages. 

## Development
The dockerfile can be used to build and test the ros driver.

### Prerequisites

- Docker version >= 20.10.14
- Docker compose version >= 1.29.2

## Building and Testing
Accept the agreement and get the smartaccess release
```bash
./smart_extract.sh
```

Building docker container (`docker-compose.yml` uses `umrr-ros:${ROS_DISTRO:-foxy}`, defaulting to `umrr-ros:foxy`)
```bash
docker build . -t umrr-ros:${ROS_DISTRO:-foxy}
```

Building the driver with the docker container
```bash
docker run --rm -v`pwd`:/code umrr-ros:${ROS_DISTRO:-foxy} colcon build --packages-skip smart_rviz_plugin
```

Running the unit and integration tests via the docker compose
```bash
docker-compose up
```

> **Note:** Integration tests use `umrr_ros2_driver/param/radar.params.integration_test.yaml`, which is pre-configured to match the four simulator instances started by docker-compose. Do not use `radar.params.template.yaml` for integration tests.

Getting the test coverage via the docker container
```bash
docker run --rm -v`pwd`:/code umrr-ros:${ROS_DISTRO:-foxy} colcon test-result --all --verbose
```

Stop and remove docker containers and networks
```bash
docker-compose down
```
## ARMv8 Support
The Smart Access release which will be downloaded using the script also offers platform support for armv8. In order to build the driver on an armv8 machine, the [`CMakeLists.txt`](umrr_ros2_driver/CMakeLists.txt) should be adopted.
Instead of using the default `lib-linux-x86_64-gcc_9` the user should plugin the `lib-linux-armv8-gcc_9` for armv8.
 
## Contribution
This project is a joint effort between [smartmicro](https://www.smartmicro.com/) and [Apex.AI](https://www.apex.ai/). The initial version of the code was developed by Igor Bogoslavskyi of Apex.AI (@niosus) and was thereafter adapted and extended by smartmicro.

## License
Licensed under the [Apache 2.0 License](LICENSE).
