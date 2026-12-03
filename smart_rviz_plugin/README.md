# smart_rviz_plugin

ROS2 RViz panel plugin suite for Smartmicro radar operations.

## What this package provides

This package provides RViz panels to support day-to-day radar workflows:
1. Smart Recorder (CSV target/object recording)
2. Smart Command Configurator (services: command/param/status operations)
3. Smart Firmware Download (firmware transfer workflow)
4. Smart Status (target/object header monitoring)
5. Smart Fault Reports (fault report monitoring)

## Build

From workspace root:

```bash
colcon build --packages-select smart_rviz_plugin
source install/setup.bash
```

## Load plugins in RViz2

1. Start RViz2.
2. Open Panels menu.
3. Add the desired Smart plugins from the smart_rviz_plugin library.

## Plugin summary

### Smart Recorder
- Captures target/object data and exports CSV.

### Smart Command Configurator
- Sends commands and mode/config related service calls.
- In the **Parameter** tab, **Element index** is optional for both **Read Parameter**
  and **Write Parameter**. Leave it blank to omit the index (the driver defaults to
  element 0), or enter a zero-based integer from `0` to `65535`. An explicit `0`
  is sent as an index, not omitted. Invalid input is reported without sending a
  request.
- The panel shows the requested index and the service reply for submission only.
  This does not confirm the sensor applied a write or display the value from a
  read. Check the driver terminal for the sensor response.
- To batch parameter reads or writes, choose the action, fill in the form, and
  click **Add Read to Batch** or **Add Write to Batch** for each instruction.
  Click **Send Read Batch** or **Send Write Batch** once. Use the same action,
  sensor ID, and section for every row. Reads do not need a value. You can queue
  different parameters or repeat a name with a different element index. Blank
  indices use the driver default. **Remove Selected** discards a queued row.
  The queue stays visible after sending; **Send Parameter** still sends only
  the form.
- In the **Status** tab, fill in or select a status, enter the sensor ID, and
  click **Add to Read Batch** for each read. Rows in one batch must use the same
  sensor ID and exact section; `u32`, `u16`, `u8`, and `i32` can be mixed. No
  write value or element index is needed. Use **Remove Selected** to discard
  a row and **Send Read Batch** to submit the queue in one `GetStatus` call.

### Smart Firmware Download
- Sends firmware download request to selected sensor.

### Smart Status
- Displays live target/object header status topics.

### Smart Fault Reports
- Displays live fault report topics per sensor.

## Troubleshooting

1. If plugin is not visible in RViz, verify package is built and sourced.
2. If service-based panels do not respond, verify corresponding service servers are running.
