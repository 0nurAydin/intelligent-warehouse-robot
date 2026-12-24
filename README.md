# Intelligent Warehouse Robot (AMR)

An ongoing engineering project to develop a differential-drive autonomous mobile robot for indoor material transport. The project combines feedback control, robot kinematics, sensor-based localization and reactive navigation, progressing from Python models to 3D physics simulation in Webots.

The intended use case is transporting materials between warehouse stations selected by an operator, with the ability to react to obstacles without relying on a fixed warehouse map.

**Status:** V1 in development | Python + Webots | Simulation only

## Engineering approach

- **Motion control:** DC motor modeling, PID controller development, speed tracking and load-disturbance analysis.
- **Robot kinematics:** Differential-drive forward and inverse kinematics.
- **Localization:** Wheel encoder odometry, gyroscope modeling, bias calibration and encoder–IMU sensor fusion.
- **Navigation:** Go-to-goal control, waypoint tracking and closed-loop heading correction.
- **Perception:** LiDAR range processing, obstacle detection, controlled braking, geometric clearance checks and direction selection.
- **Simulation:** Reusable Python algorithms connected to Webots through robot-specific controller scripts.

## System architecture

```mermaid
flowchart TD
    A["Encoders and IMU"] --> B["Pose estimation"]
    L["LiDAR"] --> P["Obstacle detection and clearance"]
    G["Goal / waypoints"] --> N["Navigation controller"]
    B --> N
    P --> D["Reactive direction selection"]
    N --> C["Motion commands"]
    D -. "Integration in progress" .-> C
    C --> K["Differential-drive kinematics"]
    K --> M["Wheel velocity commands"]
    M --> W["Webots robot and environment"]
    W --> A
    W --> L
```

The feedback controller and perception experiments currently run as separate test scenarios. Connecting them into a single autonomous navigation loop is a remaining V1 milestone. GPS readings in the Webots feedback tests provide a reference for evaluating position error, rather than the navigation input.

## Robot design

| Parameter | V1 design value |
| --- | --- |
| Drive configuration | Two driven wheels and two passive casters |
| Platform footprint | 550 × 450 mm |
| Updated platform geometry | Rounded corners, R60 mm |
| Drive wheel diameter | 125 mm |
| Track width | 380 mm |
| Nominal mobile speed | Up to 0.5 m/s |
| Target unloaded mass | 15 kg |
| Target payload | 20 kg |
| Perception | 360° planar LiDAR |

These are simulation design parameters and engineering targets. Payload capacity, traction, stopping distances and real-world safety have not been physically validated.

## Simulation results

Selected results from earlier development experiments:

| Experiment | Result |
| --- | --- |
| Motor speed control (Python model) | Approximately 0.004 rpm steady-state error; 11.81% overshoot in the recorded PID test |
| Encoder-only odometry (2D) | 0.9083 m final position error |
| Calibrated encoder–gyroscope fusion (same 2D scenario) | 0.0548 m final position error (~94% reduction) |
| Open-loop 90° turn (Webots) | 81.9° achieved |
| Feedback-controlled 90° turn (Webots) | 89.50° achieved; ~0.50° final angular error |
| Three-waypoint tracking (Webots) | 5.51 cm final goal error |
| Four-waypoint closed route (Webots) | 4.92 cm final goal error |

LiDAR experiments also demonstrated obstacle detection, braking to a stop, left/right clearance evaluation and direction selection under symmetric and asymmetric obstacle layouts. A successful direction decision is not yet evidence of complete obstacle avoidance or goal recovery.

The results above refer to specific simulation scenarios, not general accuracy guarantees. They were obtained before the latest rounded-chassis geometry refactor and should be revalidated after that update.

## Repository structure

```text
controllers/       Feedback and go-to-goal controllers
models/            Motor and differential-drive models
sensors/           Encoder, IMU and LiDAR processing
localization/      Odometry and sensor fusion
navigation/        Obstacle detection and direction selection
simulations/       Standalone Python simulations
tests/             Test cases and validation scripts
webots/
  controllers/     Webots interfaces and experimental control loops
  worlds/          3D robot and warehouse test environments
```

## Getting started

Clone the repository and keep its directory structure intact. Run the following commands from the repository root in Windows PowerShell:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

### Python simulations and tests

```powershell
python -m tests.sensor_fusion_test
python -m simulations.waypoint_simulation
python -m unittest tests.test_webots_feedback
```

The feedback unit tests use a simplified kinematic model and do not require Webots.

### Webots 3D simulations

Install [Webots](https://cyberbotics.com/) and open a world file through **File > Open World**:

| World | Purpose |
| --- | --- |
| `webots/worlds/amr_v1.wbt` | Baseline motion |
| `webots/worlds/amr_turn.wbt` | Closed-loop heading control |
| `webots/worlds/amr_route.wbt` | Waypoint tracking |
| `webots/worlds/amr_lidar.wbt` | LiDAR-based perception and direction selection |
| `webots/worlds/amr_lidar_r60.wbt` | Rounded-chassis perception development (experimental) |

Start or reset the simulation in Webots. Webots launches the associated Python controller; these controller entry points are not intended to be run directly from VS Code. See [WEBOTS-TR.md](WEBOTS-TR.md) for the original feedback experiments (Turkish).

## Development status

- [x] Motor modeling and feedback control
- [x] Differential-drive kinematics and 2D simulation
- [x] Encoder and gyroscope modeling
- [x] Odometry, gyroscope calibration and sensor fusion
- [x] Go-to-goal and waypoint tracking
- [x] 3D Webots integration and feedback-based motion experiments
- [x] LiDAR processing and obstacle detection
- [x] Braking and reactive direction selection experiments
- [ ] Centralize robot geometry parameters and validate the R60 chassis clearance calculations
- [ ] Integrate braking, direction selection, turning, obstacle bypass and goal recovery into one state machine
- [ ] Add operator-selectable station missions and validate multiple warehouse layouts
- [ ] Complete the V1 demonstration and document repeatable performance tests

### Current development checkpoint

**December 2026 — rounded-chassis geometry refactor.**

The last working navigation experiment stopped for obstacles and selected a direction. The rounded-corner chassis update is in progress. Resume by aligning the obstacle detector initialization with the shared robot geometry configuration, checking the R60 controller and world, and rerunning clearance, braking and direction-selection tests. Then continue with the reactive navigation state machine.

V1 focuses on map-independent local navigation in bounded, testable indoor scenarios. It does not yet guarantee a route around arbitrary obstacles. SLAM, global path planning and real hardware integration are possible later extensions, outside the current V1 scope.

## Technologies

Python · NumPy · SciPy · Matplotlib · Webots · Git

## Author

**Onur Aydın**
Control and Automation Engineering, Istanbul Technical University (ITU)
