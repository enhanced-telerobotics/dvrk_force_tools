# dvrk_force_tools

ROS 2 tools for the ForceN ASY-00032/3-001 calibrated force sensor
(MAN-00017-001). Includes a serial driver, a Qt GUI, automatic matching to dVRK
PSM tool selections, and model-based force prediction.

## Build

Use system Python with ROS 2 Jazzy, `rclpy`, `python3-serial`, and `python3-pyqt5`.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select dvrk_force_tools --symlink-install
source install/setup.bash
```

If upgrading from `force_n`, rebuild and source the workspace in a fresh
terminal. Update scripts, launch includes, and parameter files to use the new
package, commands, and node names. In split-host setups, upgrade the predictor
first. It recognizes either reader name when the selected tool owns the stream.

## Sensor setup

Install [udev/99-forcen.rules](udev/99-forcen.rules) from this repository's root
on each PC:

```bash
sudo install -m 0644 udev/99-forcen.rules /etc/udev/rules.d/99-forcen.rules
sudo udevadm control --reload-rules
```

Stop sensor readers, unplug and reconnect the sensors, then check
`ls -l /dev/400* /dev/420*`. If serial access is denied, run
`sudo usermod -aG dialout "$USER"`, then log out and back in.

The aliases identify the lab's physical sensors by USB serial number:

| Physical tool | Tool-index device alias | USB serial number |
| --- | --- | --- |
| LND 400006 | `/dev/400906` | `2084358A4242` |
| LND 420006 (non-geared) | `/dev/420906` | `206B35894242` |
| MBF 400172 | `/dev/400972` | `209F35894242` |
| MBF 400172E | `/dev/400872` | `205D358E4242` |

Device aliases use the custom ForceN model numbers defined in dVRK's tool
index, as shown above. Both MBFs are Classic instruments; `400872` identifies
the E-marked tool. Reinstall the rules, reload, and reconnect after alias changes.

## Automatic PSM matching

Start dVRK with the appropriate system configuration, then run:

```bash
ros2 launch dvrk_force_tools force_publisher.launch.py
```

Add `gui:=false` for headless operation. The manager watches
`/PSM1/tool_type`, `/PSM2/tool_type`, and `/PSM3/tool_type`, including retained
selections published before startup. A matching tool starts its sensor under
`/<PSM>/shaft`. Moving the tool to another PSM stops the old reader before
starting the new one. Removal, `ERROR`, an unregistered tool, or disappearance
of the tool publisher from the ROS graph stops that arm's reader.

Supported tool IDs are defined once in `TOOL_MODELS` in
[dvrk_force_tools/tools.py](dvrk_force_tools/tools.py). The default mapping
uses each model number as its device alias. Register each ID in dVRK's custom
index without instance version fields. For example, `MBF_FORCEN:400872[..]`
selects `/dev/400872`. No parameter file is needed.

Each sensor has a distinct custom model. Explicit revision suffixes require an
exact revision mapping; obsolete instance IDs such as `400972[2..2]` are rejected.
Restart dVRK and the manager after migrating the IDs. Run one manager and stop
manual readers first. If two PSMs report the same sensor ID, that reader stops
until the conflict is resolved. Both MBFs can run simultaneously.
Closing the manager stops its readers and GUIs. A closed or exited reader waits
for an assignment change or manager restart; serial errors require a restart
after resolving the problem. There is no automatic reconnect.

## ROS interface and rebias

For a sensor matched to PSM1:

| Topic / service | Type | Meaning |
| --- | --- | --- |
| `/PSM1/shaft/measured_cf` | `geometry_msgs/msg/WrenchStamped` | Calibrated force in N |
| `/PSM1/shaft/status` | `std_msgs/msg/String` | Connection, tare, or error state |
| `/PSM1/shaft/rebias` | `std_srvs/srv/Trigger` | Request hardware tare |

```bash
ros2 topic echo /PSM1/shaft/measured_cf
ros2 service call /PSM1/shaft/rebias std_srvs/srv/Trigger '{}'
```

Force axes follow the sensor frame; no TF rotation is applied. Timestamps are
ROS publication time. Torque fields are zero placeholders, not measurements.

Warm up for at least five minutes and tare unloaded and stationary. Re-tare
after orientation changes or power cycling. GUI Rebias and the ROS service
request the same hardware tare; service success means accepted, not completed.
Monitor `status` for Streaming or Error. Tare is explicit, never automatic, and
force publication pauses during tare or errors. No software bias or EEPROM
save is used. Closing the GUI or pressing Ctrl+C stops streaming and closes serial.

## Corrected shaft and ECM force

Run the sensor launch on the computer connected to ForceN.

```bash
ros2 launch dvrk_force_tools force_publisher.launch.py gui:=false
```

Run the predictor on either computer. One launch watches PSM1, PSM2, and
PSM3, and loads a checkpoint when a tool is selected. Add `arm:=PSM2` to
watch just one arm. When using separate computers, configure them for the
same ROS 2 domain and network discovery, and synchronize their clocks.

```bash
ros2 launch dvrk_force_tools force_predictor.launch.py
```

On the lab PC, the launch defaults to
`~/Documents/envs/torch_stable/bin/python`. On other hosts, it uses the
launch interpreter if that environment is absent. Set `predictor_python`
to override it with a Python interpreter that has PyTorch and ROS 2 access.

On the predictor computer, place portable format-version-1 checkpoints in
`${XDG_CONFIG_HOME:-$HOME/.config}/dvrk_force_tools/models/`. The predictor
searches that directory first, then
`${ROS_HOME:-$HOME/.ros}/dvrk_force_tools/models/`, then the legacy
`force_n/models/` subdirectory under each of those base directories in the same
order. Set `model_directory` to a custom path to search only that directory.
Each predictor watches `/<PSM>/tool_type`. For example, `MBF_FORCEN:400872[..]` selects
`400872.pt`. Exact revisions use filenames such as `400872[2].pt`. The
checkpoint's `tool_type` or `tool_types` metadata must match the selected ID.
FCN, Transformer, and ridge checkpoints with shaft-frame outputs in newtons
are supported. Restart the predictor or reselect the tool to reload a model.

The sensor publishes one raw stream on `/<PSM>/shaft/measured_cf`. The
predictor uses the dVRK tool selection to choose the model and waits for its
reader to own that stream before processing it. The manager supplies the
reader identity automatically. When starting a reader manually for prediction,
pass `--tool-model` and use the same `/<PSM>/shaft` namespace.

| Topic for PSM1 | Type | Meaning |
| --- | --- | --- |
| `/PSM1/shaft/predicted_cf` | `geometry_msgs/msg/WrenchStamped` | Corrected force in N in the `force_n_sensor` shaft frame |
| `/PSM1/measured_cf` | `geometry_msgs/msg/WrenchStamped` | Corrected force in N in the registered `ECM` camera frame |

The predictor uses the checkpoint's sample period and feature order. It reads
the calibrated wrench and the named fields needed from `/<PSM>/measured_js`
and `/<PSM>/jaw/measured_js`. A temporal model waits for a full window and
clears its history across input gaps. Output uses the source wrench timestamp
and the recorded training sign. Torque fields are zero placeholders.

The ECM output uses `/<PSM>/measured_cp` when dVRK registers the PSM to ECM
through the SUJ. The registered pose and `/<PSM>/local/measured_cp` yield the
base registration by cancelling their shared tool-tip rotation. The first
four modified DH links yield the shaft rotation. The default sensor-to-roll
rotation is identity, matching the ForceN training extractor. A checkpoint
can supply a calibrated `roll_R_sensor_xyzw` quaternion.


## Direct commands

| Command | ROS node | Purpose |
| --- | --- | --- |
| `ros2 run dvrk_force_tools dvrk_force_manager` | `/dvrk_force_manager` | Match dVRK tool selections to serial sensors. |
| `ros2 run dvrk_force_tools dvrk_force_sensor --port /dev/400872` | `/dvrk_force_sensor` | Open one serial sensor. A managed sensor uses its shaft namespace and model ID, for example `/PSM1/shaft/dvrk_force_sensor_400872`. |
| `ros2 run dvrk_force_tools dvrk_force_predictor --arm PSM1` | `/PSM1/shaft/dvrk_force_predictor` | Run prediction for one arm. The executable's Python interpreter needs PyTorch. Use the launch file to select a separate PyTorch environment. |

## Code layout

| Module | Responsibility |
| --- | --- |
| [sensor.py](dvrk_force_tools/sensor.py) | Publishes calibrated force and exposes hardware tare. Uses `driver.py`, `protocol.py`, and `gui.py` for serial I/O and the optional UI. |
| [manager.py](dvrk_force_tools/manager.py) | Watches dVRK selections and hands serial process ownership to `readers.py`. |
| [predict.py](dvrk_force_tools/predict.py) | Selects checkpoints and publishes corrected shaft and ECM force. Uses `models.py` for inference and `frames.py` for kinematics. |
| [tools.py](dvrk_force_tools/tools.py), [ros.py](dvrk_force_tools/ros.py) | Shared tool IDs, topic and frame names, wrench message handling, and subscriptions to retained tool selections. |
