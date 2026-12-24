# dvrk_force_tools

ROS 2 drivers and a shared Qt GUI for ForceN and Resense HEX10 sensors, with
automatic dVRK tool matching and force prediction.

## Build on Linux

Use ROS 2 Jazzy and system Python with `rclpy`, `python3-serial`, and `python3-pyqt5`.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select dvrk_force_tools --symlink-install
source install/setup.bash
```

## Build on Windows (PowerShell)

On the lab PC, ROS 2 Jazzy, Python 3.12 and PyQt5 are installed under
`C:\pixi_ws`. Use the ROS environment script and a regular Colcon build.

```powershell
. 'C:\Users\ERIE_Lab\bin\rosenv.ps1'
cd C:\ros2_ws
python -m pip install pyserial
colcon build --packages-select dvrk_force_tools
. 'C:\Users\ERIE_Lab\bin\rosenv.ps1'
ros2 launch dvrk_force_tools force_publisher.launch.py
```

Windows resolves the numeric aliases below to COM ports by USB identity.
The default ForceN port is `/dev/400906`. Run the commands below to list
devices or start a standalone HEX10 reader.

```powershell
python -m serial.tools.list_ports -v
ros2 run dvrk_force_tools dvrk_force_sensor --port /dev/400806
ros2 run dvrk_force_tools dvrk_force_sensor --sensor-type hex10 --port COM3 --no-gui
```

## USB device aliases

On Linux, install the [udev rules](udev/99-forcen.rules) from the repository root.

```bash
sudo install -m 0644 udev/99-forcen.rules /etc/udev/rules.d/99-forcen.rules
sudo udevadm control --reload-rules
```

Reconnect the sensors and check the aliases. If serial access is denied, run
`sudo usermod -aG dialout "$USER"`, then log out and back in.

| Tool | Device | USB serial |
| --- | --- | --- |
| Classic LND 400006 (ForceN) | `/dev/400906` | `2084358A4242` |
| LND 420006 (non-geared) | `/dev/420906` | `206B35894242` |
| MBF 400172 | `/dev/400972` | `209F35894242` |
| MBF 400172E | `/dev/400872` | `205D358E4242` |
| Cadiere Forceps HEX10 | `/dev/420949` | `E6632891E3643425` |
| Classic LND 400006 (HEX10) | `/dev/400806` | `E6632891E3474727` |

## Run the sensors

### Automatic dVRK matching

Start dVRK, then launch the manager. Add `gui:=false` for headless operation.

```bash
ros2 launch dvrk_force_tools force_publisher.launch.py
```

The manager watches `/<PSM>/tool_type` and runs the matching reader under
`/<PSM>/shaft`. It supports the tool IDs in the USB alias table by default.
Register these IDs in dVRK's custom index and check that each arm reports
the installed tool. For example, `LND_HEX10:400806[..]` selects the HEX10
reader on `/dev/400806`. Run one manager and stop any manual readers for
those sensors.

For HEX10, enable calibrated force/torque mode in the box. The **Matrix** LED
should be on. The reader uses the legacy 28-byte USB stream.

### One sensor directly

Use the tool's device path and arm namespace. For example, to read MBF 400172E
on PSM1, run:

```bash
ros2 run dvrk_force_tools dvrk_force_sensor --port /dev/400872 --ros-args -r __ns:=/PSM1/shaft
```

For HEX10, use `/dev/420949` for Cadiere Forceps or `/dev/400806` for the Classic
LND. Add `--no-gui` before `--ros-args` for headless operation. Both sensor
types publish their wrench on `/<PSM>/shaft/measured_cf`.

### Outputs and tare

| Relative name | Meaning |
| --- | --- |
| `measured_cf` | `WrenchStamped` with force in N. HEX10 torque is in N·m. ForceN torque fields are zero placeholders. |
| `status` | Connection, streaming, and error status. |
| `rebias` | ForceN hardware tare service (`std_srvs/srv/Trigger`). |

Tare with the tool unloaded and stationary. For HEX10, use the physical **Tara**
button. For ForceN, allow at least five minutes of warm-up, then use the GUI
button or the service below. Watch `status` for completion.

```bash
ros2 service call /PSM1/shaft/rebias std_srvs/srv/Trigger '{}'
```

## Force prediction

With a ForceN or HEX10 reader running, launch the predictor on the same ROS
domain.

```bash
ros2 launch dvrk_force_tools force_predictor.launch.py
```

Add `arm:=PSM1` to select one arm or `predictor_python:=/path/to/python` to
select an interpreter with ROS 2 and PyTorch. If running the sensor manually,
pass `--tool-model` and use the matching `/<PSM>/shaft` namespace.

Store format-version-1 checkpoints by tool ID, such as `400872.pt` for ForceN
or `420949.pt` for HEX10 under `~/.config/dvrk_force_tools/models/`. The predictor
expects `force_n_sensor` for ForceN and `HEX10` for HEX10 by default. A HEX10
checkpoint can use the calibrated torque inputs `tx`, `ty`, and `tz` in N·m.
The predictor also searches `dvrk_force_tools/models/` under `ROS_HOME` and
the legacy `force_n/models/` directories. Set
`model_directory:=/path/to/models` to use a custom directory. Restart the
predictor if you add a checkpoint while its tool is already selected.

- `/<PSM>/shaft/predicted_cf` publishes corrected force in the sensor shaft frame.
- `/<PSM>/measured_cf` publishes corrected force in the ECM frame when dVRK
  provides the registered pose.

## Code

The shared ROS node is in [sensor.py](dvrk_force_tools/sensor.py), the shared
serial worker is in [serial_reader.py](dvrk_force_tools/serial_reader.py), and
the sensor protocols are in [forcen.py](dvrk_force_tools/forcen.py) and
[hex10.py](dvrk_force_tools/hex10.py).
