# Automated Robotic Palletizing System | RoboDK

An automated dual-conveyor robotic palletizing system designed and simulated in RoboDK using Python and an ABB IRB 4600-20/2.50 industrial robot.

## Project Overview

This project demonstrates the automation of an end-of-line palletizing process for a food packaging facility handling peanut and cashew cartons.

A single six-axis industrial robot equipped with a four-cup vacuum gripper collects cartons from two independent conveyor belts and places them onto separate pallets using a dynamically calculated stacking pattern.

The system was developed as part of the PDE4431 Robot Manipulation coursework.

## Demonstration

[Watch the Simulation Video](VIDEO_URL)

<img width="1560" height="1296" alt="Screenshot 2026-11-30 172450" src="https://github.com/user-attachments/assets/19162e6a-a734-48f7-8a99-cfa4236d6d59" />


## Key Features

- Automated dual-conveyor pick-and-place operations.
- ABB six-axis industrial robot manipulation.
- Simulated vacuum gripper operation.
- Dynamic pallet position generation using homogeneous transformation matrices.
- Inverse kinematics with joint configuration seeding.
- Synchronized conveyor indexing and robot transfer motion.
- Configurable pallet stacking patterns.
- Automatic carton selection based on proximity to the tool centre point (TCP).
- Automated station reset using RoboDK programs.
- Cycle time measurement and productivity analysis.

## Technologies Used

- Python
- RoboDK
- RoboDK Python API
- Industrial Robotics
- Inverse Kinematics
- Homogeneous Transformation Matrices
- Robot Motion Planning

## System Components

| Component | Specification |
|---|---|
| Industrial Robot | ABB IRB 4600-20/2.50 |
| Degrees of Freedom | 6 |
| Robot Payload | 20 kg |
| Robot Reach | Approximately 2.5 m |
| End Effector | Robotiq EPick four-cup vacuum gripper |
| Conveyors | Two independent belt conveyors |
| Cell Footprint | 5 m × 5 m |
| Pallet Configuration | 3 × 3 cartons per layer |

## Product Specifications

| Parameter | Peanut Cartons | Cashew Cartons |
|---|---:|---:|
| Dimensions | 300 × 200 × 105 mm | 400 × 400 × 400 mm |
| Approximate Weight | 2 kg | 4 kg |
| Production Demand | 2 cartons/min | 1 carton/min |
| Cartons per Layer | 9 | 9 |
| Conveyor Indexing Distance | 400 mm | 500 mm |

## System Workflow

1. Reset the cartons and initialize both conveyors.
2. Move the robot to its home position.
3. Index the conveyors to their respective pick positions.
4. Calculate the next pallet placement position.
5. Solve inverse kinematics for the placement and approach poses.
6. Approach and pick the carton using the simulated vacuum gripper.
7. Transfer the carton while simultaneously indexing the conveyor.
8. Place the carton at the calculated pallet position.
9. Return the robot to its home position.
10. Repeat until both pallets reach their configured capacity.

The production sequence prioritizes peanut and cashew cartons in a 2:1 ratio while both pallets remain available.

## Programming and Control

The Python program communicates with the RoboDK simulation environment through its Python API.

### Motion Control

- `MoveJ()` — Joint-space movement for robot transfer and positioning.
- `MoveL()` — Linear movement for picking, lifting and placing cartons.
- `SolveIK()` — Calculation of joint configurations for dynamically generated pallet positions.
- `setParentStatic()` — Simulation of carton attachment and release.

### Main Functions

| Function | Description |
|---|---|
| `drop_pose()` | Calculates the next carton placement and approach poses. |
| `solve()` | Solves inverse kinematics using the pallet reference frame and tool transformation. |
| `conv_move()` | Simulates smooth conveyor indexing. |
| `pick_and_place()` | Executes the complete pick-and-place cycle. |
| `full()` | Checks whether a pallet has reached its configured capacity. |

### Palletizing Strategy

The pallet placement positions are generated programmatically using row, column and layer indices, allowing the stacking configuration to be modified without manually teaching every placement target.

## Simulation Results

| Performance Metric | Result |
|---|---:|
| Average Peanut Cycle Time | 5.82 s |
| Average Cashew Cycle Time | 6.95 s |
| Required Cycle Time | 20 s |
| Required Production Throughput | 180 cartons/hour |
| Estimated Robot Capacity | 581 cartons/hour |
| Estimated Robot Utilization | 31% |

The measured simulation cycle times satisfy the required production rate of three cartons per minute.

Conveyor indexing is performed in parallel with robot transfer motion to reduce unnecessary waiting time.

## Challenges and Solutions

| Challenge | Solution |
|---|---|
| Unreachable placement poses | Explicitly defined the tool and pallet reference frames during inverse kinematics. |
| Inconsistent robot configurations | Seeded inverse kinematics using taught joint positions. |
| Incorrect carton attachment | Selected the nearest carton to the robot's TCP. |
| Robot waiting for conveyor movement | Implemented non-blocking robot transfer with simultaneous conveyor indexing. |
| Limited reach at certain pallet positions | Adjusted the pallet positioning within the robot workspace. |

## Getting Started

### Prerequisites

- Python 3
- RoboDK
- RoboDK Python API
- The configured RoboDK station containing the robot, conveyors, cartons, pallets and taught targets.

### Installation

Install the RoboDK Python package:

```bash
pip install robodk
```

### Running the Simulation

1. Open the configured station in RoboDK.
2. Ensure all station item names match the Python configuration.
3. Execute the Python script:

```bash
python robodk_cw1_part1.py
```

4. Observe the automated palletizing sequence and cycle time output.

### Configuration

The following parameters can be modified within the Python script:

```python
SEQUENCE = ['peanut', 'cashew', 'peanut']
SLOT = 20.0
HOLD_RHYTHM = False
MAX_MINUTES = None
SPEED_L, SPEED_J = 1000, 120
```

Setting `HOLD_RHYTHM` to `True` introduces waiting time to maintain the intended production pace.

## Limitations

- The current simulation implements one pallet layer per product.
- Carton detection and vacuum gripping are simulated.
- Collision analysis identified a collision during a home-position movement that requires further refinement.
- Industrial safety systems require additional implementation and validation before physical deployment.

## Future Improvements

- Multi-layer pallet stacking.
- Integration of photoelectric sensors and vacuum pressure feedback.
- Improved pallet space utilization.
- Collision avoidance and trajectory optimization.
- PLC integration for industrial automation.
- Expansion to a third product line.
- Implementation and validation of industrial safety systems.

## Author

**Cheryl Harrison**

PDE4431 — Robot Manipulation

Developed as an academic project demonstrating industrial robotics, automated material handling, robotic kinematics and simulation-based performance analysis.# Automated Robotic Palletizing System | RoboDK

An automated dual-conveyor robotic palletizing system designed and simulated in RoboDK using Python and an ABB IRB 4600-20/2.50 industrial robot.

## Project Overview

This project demonstrates the automation of an end-of-line palletizing process for a food packaging facility handling peanut and cashew cartons.

A single six-axis industrial robot equipped with a four-cup vacuum gripper collects cartons from two independent conveyor belts and places them onto separate pallets using a dynamically calculated stacking pattern.

The system was developed as part of the PDE4431 Robot Manipulation coursework.

## Demonstration

[Watch the Simulation Video](YOUR_VIDEO_URL)

<!-- Add a screenshot of your RoboDK station here -->

## Key Features

- Automated dual-conveyor pick-and-place operations.
- ABB six-axis industrial robot manipulation.
- Simulated vacuum gripper operation.
- Dynamic pallet position generation using homogeneous transformation matrices.
- Inverse kinematics with joint configuration seeding.
- Synchronized conveyor indexing and robot transfer motion.
- Configurable pallet stacking patterns.
- Automatic carton selection based on proximity to the tool centre point (TCP).
- Automated station reset using RoboDK programs.
- Cycle time measurement and productivity analysis.

## Technologies Used

- Python
- RoboDK
- RoboDK Python API
- Industrial Robotics
- Inverse Kinematics
- Homogeneous Transformation Matrices
- Robot Motion Planning

## System Components

| Component | Specification |
|---|---|
| Industrial Robot | ABB IRB 4600-20/2.50 |
| Degrees of Freedom | 6 |
| Robot Payload | 20 kg |
| Robot Reach | Approximately 2.5 m |
| End Effector | Robotiq EPick four-cup vacuum gripper |
| Conveyors | Two independent belt conveyors |
| Cell Footprint | 5 m × 5 m |
| Pallet Configuration | 3 × 3 cartons per layer |

## Product Specifications

| Parameter | Peanut Cartons | Cashew Cartons |
|---|---:|---:|
| Dimensions | 300 × 200 × 105 mm | 400 × 400 × 400 mm |
| Approximate Weight | 2 kg | 4 kg |
| Production Demand | 2 cartons/min | 1 carton/min |
| Cartons per Layer | 9 | 9 |
| Conveyor Indexing Distance | 400 mm | 500 mm |

## System Workflow

1. Reset the cartons and initialize both conveyors.
2. Move the robot to its home position.
3. Index the conveyors to their respective pick positions.
4. Calculate the next pallet placement position.
5. Solve inverse kinematics for the placement and approach poses.
6. Approach and pick the carton using the simulated vacuum gripper.
7. Transfer the carton while simultaneously indexing the conveyor.
8. Place the carton at the calculated pallet position.
9. Return the robot to its home position.
10. Repeat until both pallets reach their configured capacity.

The production sequence prioritizes peanut and cashew cartons in a 2:1 ratio while both pallets remain available.

## Programming and Control

The Python program communicates with the RoboDK simulation environment through its Python API.

### Motion Control

- `MoveJ()` — Joint-space movement for robot transfer and positioning.
- `MoveL()` — Linear movement for picking, lifting and placing cartons.
- `SolveIK()` — Calculation of joint configurations for dynamically generated pallet positions.
- `setParentStatic()` — Simulation of carton attachment and release.

### Main Functions

| Function | Description |
|---|---|
| `drop_pose()` | Calculates the next carton placement and approach poses. |
| `solve()` | Solves inverse kinematics using the pallet reference frame and tool transformation. |
| `conv_move()` | Simulates smooth conveyor indexing. |
| `pick_and_place()` | Executes the complete pick-and-place cycle. |
| `full()` | Checks whether a pallet has reached its configured capacity. |

### Palletizing Strategy

The pallet placement positions are generated programmatically using row, column and layer indices, allowing the stacking configuration to be modified without manually teaching every placement target.

## Simulation Results

| Performance Metric | Result |
|---|---:|
| Average Peanut Cycle Time | 5.82 s |
| Average Cashew Cycle Time | 6.95 s |
| Required Cycle Time | 20 s |
| Required Production Throughput | 180 cartons/hour |
| Estimated Robot Capacity | 581 cartons/hour |
| Estimated Robot Utilization | 31% |

The measured simulation cycle times satisfy the required production rate of three cartons per minute.

Conveyor indexing is performed in parallel with robot transfer motion to reduce unnecessary waiting time.

## Challenges and Solutions

| Challenge | Solution |
|---|---|
| Unreachable placement poses | Explicitly defined the tool and pallet reference frames during inverse kinematics. |
| Inconsistent robot configurations | Seeded inverse kinematics using taught joint positions. |
| Incorrect carton attachment | Selected the nearest carton to the robot's TCP. |
| Robot waiting for conveyor movement | Implemented non-blocking robot transfer with simultaneous conveyor indexing. |
| Limited reach at certain pallet positions | Adjusted the pallet positioning within the robot workspace. |

## Getting Started

### Prerequisites

- Python 3
- RoboDK
- RoboDK Python API
- The configured RoboDK station containing the robot, conveyors, cartons, pallets and taught targets.

### Installation

Install the RoboDK Python package:

```bash
pip install robodk
```

### Running the Simulation

1. Open the configured station in RoboDK.
2. Ensure all station item names match the Python configuration.
3. Execute the Python script:

```bash
python robodk_cw1_part1.py
```

4. Observe the automated palletizing sequence and cycle time output.

### Configuration

The following parameters can be modified within the Python script:

```python
SEQUENCE = ['peanut', 'cashew', 'peanut']
SLOT = 20.0
HOLD_RHYTHM = False
MAX_MINUTES = None
SPEED_L, SPEED_J = 1000, 120
```

Setting `HOLD_RHYTHM` to `True` introduces waiting time to maintain the intended production pace.

## Limitations

- The current simulation implements one pallet layer per product.
- Carton detection and vacuum gripping are simulated.
- Collision analysis identified a collision during a home-position movement that requires further refinement.
- Industrial safety systems require additional implementation and validation before physical deployment.

## Future Improvements

- Multi-layer pallet stacking.
- Integration of photoelectric sensors and vacuum pressure feedback.
- Improved pallet space utilization.
- Collision avoidance and trajectory optimization.
- PLC integration for industrial automation.
- Expansion to a third product line.
- Implementation and validation of industrial safety systems.

## Author

**Cheryl Harrison**

PDE4431 — Robot Manipulation

Developed as an academic project demonstrating industrial robotics, automated material handling, robotic kinematics and simulation-based performance analysis.
