# ArcDrone — PPO-Driven Autonomous Drone

A physics-based autonomous drone AI built in **Unreal Engine 5.7**, combining reinforcement learning, continuous thrust-vector control, and behavior-tree-driven decision-making.

The drone learns to navigate three-dimensional environments using **Proximal Policy Optimization (PPO)**, controlling four independently vectored thrusters to maintain stability, reach navigation targets, and recover from external disturbances.

The project features multi-agent training, progressive curriculum learning, autonomous target tracking, and custom flight telemetry.

## Features

### 1. Reinforcement-Learned Flight Control

A PPO-based policy controls the drone's physical movement through a continuous action space.

- Four independently controlled thrusters.
- Individual throttle, yaw-gimbal, and pitch-gimbal control.
- Physics-based thrust application and flight dynamics.
- Continuous 3D navigation and velocity tracking.
- Flight stabilization and disturbance recovery.
- Continued flight after individual thruster failure.

**Control Architecture:**

| Parameter | Configuration |
|---|---|
| Algorithm | Proximal Policy Optimization (PPO) |
| Observation Space | 55 continuous float values |
| Action Space | 12 continuous float values |
| Thruster Count | 4 |
| Actions per Thruster | Throttle, Yaw, Pitch |
| Policy Decision Interval | 0.05 seconds (20 Hz default) |

### 2. Observation & Action Space

The policy receives a 55-dimensional continuous observation vector describing the drone's physical state and navigation objectives.

Observations include:

- **Navigation:** Local target direction, normalized target distance, and vertical position error.
- **Flight Dynamics:** Local gravity, linear velocity, angular velocity, and acceleration.
- **Orientation:** Heading error, desired heading rate, and look-at state.
- **Actuator State:** Current throttle, gimbal positions, and individual thruster operational authority.
- **Target Motion:** Target and look-at velocity estimates.
- **Control Feedback:** Previous action outputs and normalized speed limits.

The observation values use normalized and soft-scaled representations to maintain useful input ranges.

The policy outputs 12 continuous actions:

| Control Output | Dimensions |
|---|---:|
| Four thruster throttle commands | 4 |
| Four yaw-gimbal commands | 4 |
| Four pitch-gimbal commands | 4 |
| **Total** | **12** |

This allows the policy to independently regulate both thrust magnitude and thrust direction.

### 3. Curriculum Learning & Multi-Agent Training

Training uses a progressive curriculum to develop flight control capabilities before introducing more challenging objectives.

- Multiple agents train simultaneously.
- Training episodes introduce progressively harder navigation tasks.
- Performance thresholds govern automatic curriculum advancement.
- Target movement and changing navigation objectives increase difficulty.
- Disturbances and thruster damage test the learned control policy.
- Reward shaping balances navigation performance, stability, and control efficiency.

The reward system considers:

- Target distance and navigation progress.
- Desired velocity tracking and speed control.
- Heading alignment and yaw-rate control.
- Flight stability and angular motion.
- Control effort and action smoothness.
- Recovery following thruster loss.
- Successful navigation and time efficiency.
- Crash and out-of-bounds penalties.

The training system also supports observation noise to improve robustness to variations in simulated sensor inputs.

### 4. Autonomous Behavior & Target Tracking

A separate Unreal Engine Behavior Tree manages the drone's high-level decision-making.

**Behavior States:**

- **Patrol:** Follows predefined spline-based patrol routes.
- **Combat:** Detects and pursues the player.
- **Investigate:** Navigates toward an estimated player position after losing line of sight.

AI Perception handles target detection and tracking. When the player disappears from view, the system uses position estimates to direct the drone toward the expected location rather than immediately abandoning pursuit.

The Behavior Tree determines navigation objectives, while the PPO policy handles the low-level physics-based flight control.

### 5. Custom Flight Telemetry & Visualization

A custom C++ telemetry and HUD system visualizes the drone's physical state and control behavior in real time.

Features include:

- Individual throttle and gimbal readouts.
- Thrust-vector visualization.
- Flight attitude and orientation indicators.
- Speed, altitude, and target distance.
- Hull health and operational thruster count.
- Flight stability and recovery status.
- Live telemetry graphs and event notifications.

TensorBoard is integrated into the training workflow to monitor learning progress, reward trends, and curriculum advancement.

## Technology Stack

| Category | Technologies |
|---|---|
| Engine | Unreal Engine 5.7 |
| Programming | C++, Blueprints |
| Reinforcement Learning | PPO, Unreal Learning Agents |
| Training | Curriculum Learning, Multi-Agent Training |
| AI | Behavior Trees, AI Perception |
| Physics | Physics-Based Simulation, Thrust Vectoring |
| UI & Telemetry | Slate, UMG, TensorBoard |

## Project Structure

The project is organized around several major systems:

- `Source/MyProject/` — C++ gameplay, drone control, AI, training, and telemetry systems.
- `Content/` — Unreal Engine assets, Blueprints, environments, and project resources.
- `Config/` — Engine, project, and physics configuration.
- `Plugins/GASPALS/` — Included GASPALS plugin.

## Running the Project

**Requirements**

- Unreal Engine 5.7
- Learning Agents plugin
- TensorBoard plugin
- Git LFS for repository assets

**Setup**

1. Clone the repository and retrieve Git LFS assets.
2. Open `MyProject.uproject` in Unreal Engine 5.7.
3. Allow Unreal Engine to compile the C++ modules.
4. Ensure the required plugins are enabled.
5. Open the configured project level to explore the drone simulation.

Training and inference additionally require the corresponding configured training and policy assets.

## Demonstrations

See the project demonstration and training footage on my portfolio:

[Portfolio Project Page](YOUR_PORTFOLIO_PROJECT_URL)

## Repository

[https://github.com/athkev/ArcDrone](https://github.com/athkev/ArcDrone)