# adaptive_navigation

ROS 2 packages for mapping a radio-frequency (RF) scalar field with mobile
robots. A stationary XBee radio (the **source**) sends packets several times
a second; XBee radios on each Pioneer robot (the **receivers**) measure the
received signal strength (RSSI). Pairing every RSSI reading with the robot's
position gives a signal-strength map that adaptive navigation controllers
can follow (for example, toward or around the source).

This is a fork of [irahulone/adaptive_navigation](https://github.com/irahulone/adaptive_navigation).

## Packages

| Package | Node | What it does |
|---|---|---|
| `rf_scalar_field` | `rf_source` | Sends a packet to each robot's XBee at `freq` Hz; transmit power settable 0 to 4 at runtime |
| | `rf_receiver` | Publishes the RSSI (dBm) of each received packet on `rssi` |
| | `sim_lat_long` | Fake GPS fixes for simulation |
| `synchronizer` | `collect_gps_rssi` | Combines `pose2D` and `rssi` into `Contour` (x, y, z) messages; publishes update rate and distance per RSSI change |
| `data_insights` | `live_contour_plotter` | Live 3D scatter of RSSI over position |
| | `live_read_to_csv` | Records `Contour` messages to CSV |

Other folders:

- `scripts/`: `build.sh`, `run.sh`, `stop.sh` install and manage the
  systemd services; `offline_statistics.py` analyzes a recorded CSV.
- `exec/`, `services/`: launchers and systemd units that start `rf_source`
  at boot on the Raspberry Pi.
- `tests/`: rosbag recordings at different power levels and heights.

Any node started in a `/sim` namespace runs without hardware.

## Requirements

- ROS 2 Jazzy
- Python packages: `digi-xbee`, `numpy`, `pandas`, `matplotlib`
- The `multi_robots` workspace, which provides
  `adaptive_navigation_interfaces` (the `Contour` message),
  `adaptive_navigation_utilities`, `gps_core`, `reference_srv`, and
  `convert_pose`
- Digi XBee radios on USB serial

## Build

```bash
cd ~/ros2_ws/src
git clone git@github.com:pedrigalchristian/adaptive_navigation.git
cd ~/ros2_ws && colcon build && source install/setup.bash
```

To run the source as a service on the Raspberry Pi: `./scripts/build.sh`
from the repository root.

## Running

### On the Raspberry Pi (Source)
1. Run the following command to start the source
```bash
# If connected to real hardware 
ros2 run rf_scalar_field rf_source

# If running on simulation
ros2 run rf_scalar_field rf_source --ros-args -r __ns:=/sim
```
2. To change the power level (between 0 (weakest) to 4 (strongest)) of the antenna source, on a new terminal, run the following to get the current power level
```bash
# If on hardware, get the current power level (default 0)
ros2 param get /rf_source power_level

# If on simulation (default 0)
ros2 param get /sim/rf_source power_level
```
while setting the correct power level
```bash
# If on hardware, get the current power level (default 0)
ros2 param set /rf_source power_level 1 # Between 0 and 4

# If on simulation (default 0)
ros2 param set /sim/rf_source power_level 1 # Between 0 and 4

```

### On the Computer or Pioneer (Receiver)
1. Run the following to receive the GPS and receiver 
- Prerequisities: Must have the `multi_robots` repo. If running on a VIM you may need to run `export BLINKA_FORCECHIP=BCM2XXX`. Then run `python3 -c "import adafruit_gps; print('success')"` 
```bash
# Run the following GPS
ros2 run gps_core run_gps1

# Turn on the receiver
ros2 run rf_scalar_field rf_receiver

```
- If running in simulation, run the following
```bash
ros2 launch rf_scalar_field receiver.launch.py ns:=/sim

```
2. Run the following to subscribe to the data 
```bash

# If on hardware
ros2 run synchronizer collect_gps_rssi --ros-args -p gps_sub_topic:=/None/gps1


# If on simulation
ros2 run synchronizer collect_gps_rssi --ros-args -r __ns:=/sim

```
3. (Archived) Run the following for logging and live plotting
```bash
ros2 launch data_insights launch.py # Append the ns:=/sim if in sim
```

3B. Alternatively, run the following
```bash
ros2 run reference_srv gps_reference_server 

ros2 run convert_pose converter --ros-args -p robot_id:=None -p disable_imu:=True

 ros2 run synchronizer collect_gps_rssi --ros-args -p gps_sub_topic:=/None/gps1

ros2 run data_insights live_contour_plotter 
```

## Known issues

- `rf_source`: publishing uses `String(date=msg)` instead of `data=`, so the
  `message` topic is not published on hardware.
- `collect_gps_rssi`: `last_x` is never updated (typo assigns `last_y`).
- `collect_gps_rssi` subscribes to RSSI as `Float64`, but `rf_receiver`
  publishes `Int16`, so the types don't match.
- `live_read_to_csv`: a missing comma after `(CsvReader.ROBOT_ID, robot_id)`
  raises `TypeError` when the node starts.
- `rf_scalar_field/setup.py`: missing comma in `install_requires`
  (`'setuptools' 'digi-xbee'`).
