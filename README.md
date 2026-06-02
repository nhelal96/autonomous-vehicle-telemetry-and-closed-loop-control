# Autonomous Vehicle Telemetry & Closed-Loop Control System

<p align="center">
  <img src="docs/images/banner.png" alt="Autonomous Vehicle Telemetry & Closed-Loop Control System" width="650" />
</p>

This repository implements a complete, closed-loop vehicle guidance and telemetry logging system designed to drive vehicles autonomously in the CARLA simulation environment. By combining a multi-sensor data collection pipeline with classical Proportional-Integral-Derivative (PID) controllers, the system simulates real-world autonomous driving telemetry recording and trajectory tracking.

---

## System Architecture

The repository is structured into two modular subsystems that function together as a single closed feedback loop:

```
                     ┌──────────────────┐
                     │ Waypoint Targets │ (config.yaml Route)
                     └────┬────────┬────┘
                          │        │
            [Target Speed]│        │[Target Waypoint]
                          ▼        ▼
                   ┌──────────┐┌──────────┐
                   │Speed PID ││Steer PID │ (carla-pid-control)
                   └────┬─────┘└────┬─────┘
                        │           │
            [Throttle/  │           │[Steering
             Brake]     ▼           ▼ Angle]
                   ┌──────────────────────┐
                   │   CARLA Simulator    │
                   │   (Vehicle Physics)  │
                   └──────────┬───────────┘
                              │
                    [State Observables]
                    (Velocity Vector / Location)
                              │
                              ▼
                   ┌──────────────────────┐
                   │    State Update      │ (carla-data-collection)
                   └──────────────────────┘
```

1.  **`carla-data-collection/`**: The data engineering and instrumentation subsystem. It configures the CARLA simulation server, spawns active traffic actors, controls weather conditions dynamically, and logs synchronized sensor streams (RGB, depth, and semantics) along with vehicle state vectors.
2.  **`carla-pid-control/`**: The vehicle dynamics feedback controller. It reads target waypoints, calculates steering yaw and velocity errors, and updates speed/steering parameters using dual PID loops.

---

## Control Theory & Mathematical Models

### 1. Discrete PID Controller Action
The speed and steering controllers compute control outputs by evaluating system feedback:

$$u_k = K_p \cdot e_k + \frac{K_i}{\Delta t} \sum_{j=k-N}^{k} e_j \cdot \Delta t + K_d \cdot \frac{e_k - e_{k-1}}{\Delta t} \cdot \Delta t$$

where:
*   $e_k$ is the current error ($e_v = v_{\text{target}} - v_{\text{current}}$ for speed).
*   $\Delta t$ is the control step interval (default $\Delta t = 0.03\text{ s}$).
*   $N$ is a rolling window of length 10 to prevent integral windup.

The output value $u_v$ is clipped to represent vehicle throttle:
$$\text{throttle} = \max\left(0, \min\left(1, u_v\right)\right)$$

---

### 2. Lateral Steering Geometry
The steering error $\theta_e$ represents the angle between the vehicle's forward vector $\mathbf{v}$ and the direction vector to the target waypoint $\mathbf{w}$.

```
                 Target Waypoint (w)
                      ^
                     /
                    / Vector w
                   /
                  /   Angle res (\theta_e)
                 /  )
  Vehicle ------+-------------> Forward Vector v
  Location (loc)
```

1.  **Forward Vector ($\mathbf{v}$)**:
    Let the current vehicle location be $\mathbf{x}_{\text{loc}}$ and orientation yaw angle be $\psi$.
    $$\mathbf{v} = \begin{bmatrix} \cos(\psi) \\ \sin(\psi) \\ 0 \end{bmatrix}$$
2.  **Waypoint Vector ($\mathbf{w}$)**:
    Let the next target waypoint location be $\mathbf{x}_{\text{target}}$.
    $$\mathbf{w} = \begin{bmatrix} x_{\text{target}} - x_{\text{loc}} \\ y_{\text{target}} - y_{\text{loc}} \\ 0 \end{bmatrix}$$
3.  **Angle Magnitude ($\theta_e$)**:
    $$\theta_e = \arccos\left(\text{clip}\left(\frac{\mathbf{w} \cdot \mathbf{v}}{\|\mathbf{w}\| \|\mathbf{v}\|}, -1.0, 1.0\right)\right)$$
4.  **Direction/Sign**:
    To determine if the waypoint lies to the left or right of the vehicle, we compute the z-component of the cross product:
    $$\mathbf{c} = \mathbf{v} \times \mathbf{w}$$
    $$\theta_{\text{error}} = \begin{cases} \theta_e & \text{if } c_z \ge 0 \\ -\theta_e & \text{if } c_z < 0 \end{cases}$$

The steering command is then computed by the lateral PID controller using $\theta_{\text{error}}$ as input, and is clipped to $[-1, 1]$.

---

## Telemetry Collection & Data Pipeline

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

---

## File Structure

```
autonomous-vehicle-telemetry-and-closed-loop-control/
├── README.md               # Main System Documentation
├── LICENSE                 # MIT License
├── .gitignore              # Global git ignore configurations
│
├── carla-data-collection/   # Telemetry & Sensor Capture Subsystem
│   ├── cameras/            # Sensor definitions (RGB, depth, semantic)
│   ├── agents/             # Autonomous driving agents and autopilot controllers
│   ├── config.yaml         # YAML file for simulation, traffic, and sensor setup
│   ├── environment.py      # Wrapper initializing simulator sessions
│   ├── logger.py           # Event logger module
│   ├── prepare_env.py      # Setup script for checking library versions
│   ├── saver.py            # Disk writer logging frame-synchronized files
│   ├── spawner.py          # Auto-autopilot actor spawner (vehicles & walkers)
│   └── weather_controller.py# Dynamic weather cycling simulation
│
└── carla-pid-control/       # Closed-Loop Feedback Control Subsystem
    ├── controller.py       # PID & Steering/Throttle calculation algorithms
    ├── environment.py      # Wrapper for CARLA simulation environment interaction
    └── run.py              # Main execution loop connecting controller to environment
```

---

## Getting Started

### Prerequisites
*   A running instance of [CARLA Simulator (version 0.9.5 or 0.9.13)](https://github.com/carla-simulator/carla)
*   Python 3.7+
*   Dependencies: `numpy`, `opencv-python`, `colorama`, `pyyaml`

### Running the System

1.  **Launch CARLA Simulator** server on port 2000.
2.  **Run the Controller** to drive the vehicle using classical feedback controls:
    ```bash
    cd carla-pid-control
    python run.py
    ```
3.  **Run the Data Collector** to record state telemetry during traffic simulation:
    ```bash
    cd carla-data-collection
    python prepare_env.py
    ```
