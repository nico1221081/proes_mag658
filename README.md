# proes_mag658

ROS 2 workspace for the **MAG658 magnetic sensor** — designed for mobile robot localization and navigation using magnetic field data. The system acquires raw sensor readings over serial, analyzes the signal, makes decisions, and displays results to the user through a ROS 2 node pipeline.

---

## Stack

- **Languages:** C++ (driver node), Python (analysis nodes)
- **Framework / runtime:** ROS 2 (ament_cmake + ament_python build system)
- **Key dependencies:** `rclcpp`, `mag658_msgs` (custom messages), `std_srvs`

---

## Architecture

The project is a ROS 2 workspace organized as four packages:

```
src/
  mag658_driver/       # C++ ROS 2 node — serial communication with the MAG658 sensor
    src/               #   mag658_node.cpp: opens serial port, identifies sensor, streams frames
    config/            #   ROS parameter files (port, baudrate)
    launch/            #   Launch files
  mag658_msgs/         # Custom ROS 2 message & service definitions
    msg/               #   MagData.msg, AnalyzedData.msg
  interfaces/          # Additional ROS 2 interface definitions (msgs)
  mag_analysis_py/     # Python ROS 2 node — signal pre-processing and feature extraction
    mag_analysis_py/   #   mag_analysis.py, mag_analysis2.py, mag_analysis3.py
docs/                  # Architecture diagrams (Mermaid flowcharts & sequence diagrams)
```

**How it fits together:** The `mag658_driver` node reads frames from the MAG658 sensor over a serial port (configured via ROS Parameter Server), validates checksums, and publishes raw data on the `/mag658_msgs/msg/MagData` topic. The `mag_analysis_py` node subscribes to `MagData`, pre-processes the signal, computes residuals/features/scores, and publishes `AnalyzedData`. A decision node (`mag_decision`) consumes `AnalyzedData` to apply threshold logic and publishes `DecisionData`. A view node (`mag_view`) subscribes to both analyzed and decision topics and exposes a user interface that also calls the `/mag658/set_streaming` service to start/stop acquisition.

---

## How to run it

> **Prerequisites:** ROS 2 (Humble or later), `colcon`, serial port access.

```bash
# 1. Clone and build
git clone https://github.com/nico1221081/proes_mag658.git
cd proes_mag658
colcon build
source install/setup.bash

# 2. Configure parameters (port and baudrate)
#    Edit src/mag658_driver/config/ or pass as ROS parameters

# 3. Launch the driver
ros2 launch mag658_driver <launch_file>.launch.py

# 4. Launch the analysis node
ros2 run mag_analysis_py mag_analysis
```

---

## Packages

| Package | Language | Role |
|---|---|---|
| `mag658_driver` | C++ | Serial driver for the MAG658 sensor |
| `mag658_msgs` | — | Custom ROS 2 message definitions (`MagData`, `AnalyzedData`) |
| `interfaces` | — | Additional interface definitions |
| `mag_analysis_py` | Python | Signal pre-processing, feature extraction, score computation |

---

## Documentation

Architecture diagrams are available in [`docs/`](docs/):

- [`flux_geral.md`](docs/flux_geral.md) — General data flow (sensor → robot navigation)
- [`fluxograma.md`](docs/fluxograma.md) — Detailed component flowchart
- [`diagrama_sequen.md`](docs/diagrama_sequen.md) — Full sequence diagram
- [`driver.md`](docs/driver.md) — Driver internal flow
- [`analysis.md`](docs/analysis.md) — Analysis node flow
- [`view.md`](docs/view.md) — View/UI node flow
