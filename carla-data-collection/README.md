# CARLA Simulation Telemetry & Dataset Collector

This repository provides an automated data engineering pipeline designed to collect multimodal datasets (camera feeds, weather conditions, actor coordinates, and vehicle telemetry) in the CARLA simulator (specifically tested with CARLA 0.9.13). It is structured to run multi-agent traffic simulations and record synchronized datasets for autonomous driving, object detection, and path planning research.

---

## Data Collection Pipeline Architecture

The pipeline synchronizes the simulator server with dynamic environment actors, sensors, and structured storage writers:

```
               ┌───────────────────────┐
               │      config.yaml      │
               └───────────┬───────────┘
                           │
         ┌─────────────────┼─────────────────┐
         ▼                 ▼                 ▼
  ┌─────────────┐   ┌─────────────┐   ┌─────────────┐
  │Actor Spawner│   │   Weather   │   │Sensor Suite │
  └──────┬──────┘   └──────┬──────┘   └──────┬──────┘
         │                 │                 │
         ▼                 ▼                 │ [Raw Camera /
  ┌───────────────────────────────┐          │  LiDAR Data]
  │        CARLA Simulator        │          │
  └──────────────┬────────────────┘          │
                 │                           │
         [Actor Telemetry]                   ▼
                 │                    ┌─────────────┐
                 └───────────────────►│ Disk Saver  │
                                      └─────────────┘
```

---

## Key Capabilities & Mathematical Telemetry

### 1. Synchronous Simulation Control
To prevent frame drift and mismatched timestamps between sensors, the collector runs CARLA in **synchronous mode**. In this mode, the server waits for the client to trigger steps:

$$\Delta t_{\text{sim}} = t_{k+1} - t_k = \text{const}$$

This guarantees that camera arrays, LiDAR sensors, and vehicle state logs are recorded at the exact same physical simulation instance.

### 2. Multi-Sensor Data Alignment
Sensors are attached to vehicles using spatial rigid-body transformation offsets (translation $\mathbf{t}$ and rotation roll-pitch-yaw represented by Euler angles $[\phi, \theta, \psi]$ or rotation matrix $\mathbf{R}$):

$$\mathbf{X}_{\text{sensor}} = \mathbf{R} \mathbf{X}_{\text{vehicle}} + \mathbf{t}$$

The saving module logs:
*   **Sensor Matrices**: High-dimensional visual data (RGB, depth, semantic segmentation).
*   **State Vectors**: Telemetry features including linear velocity $\mathbf{v} = [v_x, v_y, v_z]^T$, angular acceleration $\mathbf{\omega}$, and location coordinates.

### 3. Dynamic Weather Control
The weather engine controls atmospheric properties dynamically. It updates the sky state vector at each step:

$$\mathbf{w}_{\text{weather}} = \begin{bmatrix} \theta_{\text{sun}} \\ \phi_{\text{sun}} \\ c_{\text{cloud}} \\ c_{\text{rain}} \\ w_{\text{wetness}} \end{bmatrix}$$

This allows training models under highly diverse lighting and environmental conditions.

---

## File Structure

```
carla-data-collection/
├── cameras/             # Sensor definitions (RGB, depth, semantic)
├── agents/              # Autonomous driving agents and autopilot controllers
├── config.yaml          # YAML file for simulation, traffic, and sensor setup
├── environment.py       # Wrapper initializing simulator sessions
├── logger.py            # Event logger module
├── prepare_env.py       # Setup script for checking library versions
├── saver.py             # Disk writer logging frame-synchronized files
├── spawner.py           # Auto-autopilot actor spawner (vehicles & walkers)
├── weather_controller.py# Dynamic weather cycling simulation
├── LICENSE              # MIT License
└── .gitignore           # System file ignore definitions
```

---

## Getting Started

### Prerequisites
*   CARLA Simulator (version 0.9.13)
*   Python 3.7+
*   Dependencies listed in `requirements.txt` (including `pyyaml`, `numpy`, `opencv-python`)

### Data Collection Execution
1.  Launch the CARLA simulator server on port 2000.
2.  Configure your camera parameters, weather preferences, and traffic counts in `config.yaml`.
3.  Run the collection script:

```bash
python prepare_env.py
```
