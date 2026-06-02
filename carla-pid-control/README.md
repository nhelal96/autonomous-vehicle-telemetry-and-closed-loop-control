# CARLA vehicle PID Controller

This repository implements a classical closed-loop control system using dual **Proportional-Integral-Derivative (PID) controllers** to drive vehicles autonomously in the CARLA simulator. It features decoupled lateral control (steering angle adjustments) and longitudinal control (throttle/brake adjustments) computed directly from simulator state vectors.

---

## Control System Architecture

The control loop is divided into two distinct feedback loops:

```
                     ┌──────────────────┐
                     │ Waypoint Targets │
                     └────┬────────┬────┘
                          │        │
            [Target Speed]│        │[Target Waypoint]
                          ▼        ▼
                   ┌──────────┐┌──────────┐
                   │Speed PID ││Steer PID │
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
                   │    State Update      │
                   └──────────────────────┘
```

---

## Mathematical Formulation

### 1. General Discrete PID Action
For any error term $e(t)$, the continuous controller output $u(t)$ is modeled as:

$$u(t) = K_p e(t) + K_i \int_0^t e(\tau) d\tau + K_d \frac{de(t)}{dt}$$

In our discrete code (`controller.py`), the controller is updated at frequency $f = \frac{1}{\Delta t}$ using backward Euler integration and derivative approximations:

$$u_k = K_p \cdot e_k + \frac{K_i}{\Delta t} \sum_{j=k-N}^{k} e_j \cdot \Delta t + K_d \cdot \frac{e_k - e_{k-1}}{\Delta t} \cdot \Delta t$$

where:
*   $e_k$ is the current error.
*   $\Delta t$ is the control step interval (default $\Delta t = 0.03\text{ s}$).
*   $N$ is the rolling memory window (implemented as a `deque` with `maxlen=10` to avoid integral windup).

---

### 2. Longitudinal Speed Control
The longitudinal controller tracks speed discrepancies. The speed error is calculated in kilometers per hour:

$$e_v = v_{\text{target}} - v_{\text{current}}$$

The output value $u_v$ is clipped to represent vehicle throttle:
$$\text{throttle} = \max\left(0, \min\left(1, u_v\right)\right)$$

---

### 3. Lateral Steering Control (Heading Geometry)
The steering error $\theta_e$ represents the angle between the vehicle's forward heading vector $\mathbf{v}$ and the vector pointing to the next target waypoint $\mathbf{w}$.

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
    $$\cos(\theta_e) = \frac{\mathbf{w} \cdot \mathbf{v}}{\|\mathbf{w}\| \|\mathbf{v}\|}$$
    $$\theta_e = \arccos\left(\text{clip}\left(\frac{\mathbf{w} \cdot \mathbf{v}}{\|\mathbf{w}\| \|\mathbf{v}\|}, -1.0, 1.0\right)\right)$$
4.  **Direction/Sign**:
    To determine if the waypoint lies to the left or right of the vehicle, we compute the z-component of the cross product:
    $$\mathbf{c} = \mathbf{v} \times \mathbf{w}$$
    $$\theta_{\text{error}} = \begin{cases} \theta_e & \text{if } c_z \ge 0 \\ -\theta_e & \text{if } c_z < 0 \end{cases}$$

The steering command is then computed by the lateral PID controller using $\theta_{\text{error}}$ as input, and is clipped to $[-1, 1]$.

---

## File Structure

```
carla-pid-control/
├── controller.py   # PID & Steering/Throttle calculation algorithms
├── environment.py  # Wrapper for CARLA simulation environment interaction
├── run.py          # Main execution loop connecting controller to environment
├── LICENSE         # MIT License
└── .gitignore      # System file patterns ignore list
```

---

## Getting Started

### Prerequisites
*   A running instance of [CARLA Simulator (version 0.9.5)](https://github.com/carla-simulator/carla)
*   Python 3.5+
*   Dependencies: `numpy`, `colorama`

### Execution
Start the CARLA simulator server on port 2000, then run the python client:

```bash
python run.py
```
