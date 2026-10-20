# Technical Assignment: Robot Simulation & Order Orchestrator

**Summary**: Render a primitive representation of a warehouse, implement a robot simulator with minimal functionality, and build an order orchestrator to control multiple simulated robots simultaneously.

## Technical Requirements & Environment

- **Target OS**: Ubuntu 24.04 (ensure smooth setup and execution on this OS).
- **Docker**: Packaging the solution in Docker is strongly encouraged.
- **Robotics Ecosystem**: The robot simulator must be implemented in the **ROS2 Jazzy** ecosystem using standard ROS2 interfaces. The orchestrator does not have to be a ROS2 node.
- **Simulation Environment & Dimensionality**: **2D simulation is sufficient** (3D is not required; Gazebo is optional). You do not need to write movement physics from scratch—you may use an existing solution (such as `turtlesim` or a basic 2D simulator), provided the robot respects physical walls and does not crash into them.
- **Languages**: 
  - Backend / Simulation: **Python 3**, **C++**
  - GUI / Visualization: **TypeScript / JavaScript** (web stack is welcome)

---

## Core Tasks

### 1. Warehouse Model

Implement physical walls, navigation nodes, and edges in the simulator:
- **Nodes (`O`, `P`)**: Navigation points that the robot drives to (`P` indicates parking/spawn points).
- **Edges (`-`, `|`)**: Permitted trajectories between nodes to travel from node A to node B.
- **Spawning**: Robots spawn at any of the parking points (`P`).

#### Standard Warehouse Layout
```text
_____________________________

|                            |
| O - O - O - O - O          |
| |   |   |   |   |          |
| O   O   O   O   O   O - P  |
| |   |   |   |   |   |      |
| O - O - O - O - O - O - P  |
| |   |   |   |   |   |      |
| O   O   O   O   O   O - P  |
| |   |   |   |   |          |
| O - O - O - O - O          |
|____________________________|
```

#### Hardcore Warehouse Layout (Orchestrator Stress-Test)
```text
_____________________________

|                            |
|                     O - P  |
|                     |      |
| O - O - O - O - O   O - P  |
| |       |       |   |      |
| O - O - O - O - O - O - P  |
|                     |      |
|                     O - P  |
|                     |      |
|                     O - P  |
|____________________________|
```

### 2. Robot Simulator

Implement a simulated robot (minimal model: a 2D agent / flattened box with differential drive or a `turtlesim`-style controller) capable of:
- **Telemetry**: Transmitting real-time position, speed, and current order state.
- **Order Execution**: Receiving and processing commands (autonomous node-to-node movement, stopping, and manual control).
- **Kinematics**: Moving forward and backward (`W`/`S`), and turning/steering (`A`/`D`).
- **Manual Control**: Supporting `WASD` teleoperation (`W`/`S` for linear forward/backward movement, `A`/`D` for angular steering).
- **Collision & Error Reporting**: Detecting and reporting errors:
  - Stuck on an obstacle / wall collision prevention
  - Target point not found
  - Robot is too far from the nearest node or edge

### 3. Order Orchestrator (Dispatcher)

Implement a central orchestrator/dispatcher to manage multiple simulated robots operating in the same environment (referencing the **VDA5050** standard is recommended):
- **Fleet Communication**: Robots must report their state to the orchestrator and receive movement or parking orders from it.
- **Traffic & Collision Management**: Account for node and edge occupancy when issuing orders so robots do not collide, block each other, or take the same route when free alternative paths exist.
- **"Dark Factory" ("Тёмный цех") Scenario**: A toggleable mode where the orchestrator continuously assigns movement orders to random distant nodes so all robots remain in constant motion.

---

## Acceptance Criteria & Review Cases

- **Navigation & Kinematics**: Robots drive accurately across designated nodes and rotate to face the next target node before/during movement.
- **Real-Time Monitoring**: Robot positions and states are always up-to-date and can be monitored live via the UI.
- **Deadlock Prevention & Yielding**: Robots never block each other's movement and properly yield in narrow corridors (especially on the stress-test map).
- **Fault Tolerance (Stuck Robots)**: The orchestrator dynamically blocks graph nodes/edges occupied by a permanently stuck robot and routes other robots around it.
- **Network Resilience**: The orchestrator remains stable under poor network conditions (will be tested against message throttling and connection loss).

## Bonus Deliverables
- Automated tests
- System/fleet metrics
- Dockerized setup (`docker-compose` / `Dockerfile`)
- Launch instructions and brief architecture documentation
