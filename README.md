# Unitree H1 Humanoid Control with WBPC-lite

This repository contains a Whole-Body Posture Controller (WBPC-lite) implementation for controlling the Unitree H1 humanoid robot.

## Overview

WBPC-lite is a simplified whole-body control framework that uses hierarchical task-space control with quadratic programming (QP) to generate optimal joint torques for humanoid robots. The controller allows you to specify multiple control objectives (tasks) with different priorities and weights.

### Key Features

- **Hierarchical Task Control**: Multiple control tasks with priority-based execution
- **Quadratic Programming**: Optimal torque computation using QP solver
- **Task Space Control**: Control in Cartesian space with automatic mapping to joint space
- **Unitree H1 Support**: Pre-configured model for the Unitree H1 humanoid robot
- **Modular Design**: Easy to extend with custom tasks and robot models

## Project Structure

```
humonoid_control/
├── src/
│   ├── wbpc_lite/          # WBPC-lite controller implementation
│   │   ├── controller.py    # Main controller class
│   │   ├── tasks.py         # Task definitions
│   │   ├── kinematics.py    # Robot kinematics
│   │   ├── qp_solver.py     # QP solver
│   │   └── __init__.py
│   └── robot_models/        # Robot model definitions
│       ├── unitree_h1.py    # Unitree H1 model
│       └── __init__.py
├── config/                  # Configuration files
│   └── h1_wbpc_config.yaml
├── examples/                # Example scripts
│   ├── standing_control.py  # Basic standing control
│   └── multitask_control.py # Multi-task hierarchical control
├── tests/                   # Unit tests
└── README.md
```

## Installation

### Prerequisites

- Python 3.7 or higher
- NumPy
- (Optional) PyYAML for config loading

### Install Dependencies

```bash
pip install numpy pyyaml
```

### Clone the Repository

```bash
git clone https://github.com/maduwanthasl/humonoid_control.git
cd humonoid_control
```

## Quick Start

### Example 1: Standing Control

Run the basic standing control example:

```bash
python examples/standing_control.py
```

This example demonstrates:
- Initializing the WBPC controller with Unitree H1 model
- Setting up base orientation and joint position tasks
- Running a control loop to maintain standing posture

### Example 2: Multi-Task Control

Run the hierarchical multi-task control example:

```bash
python examples/multitask_control.py
```

This example shows:
- Hierarchical task prioritization
- Base orientation, position, and joint control
- Dynamic task updates during control

## Usage

### Basic Controller Setup

```python
from wbpc_lite import WBPCController, BaseOrientationTask, JointPositionTask
from robot_models.unitree_h1 import get_h1_model, UnitreeH1Model

# Initialize robot model
robot_model = get_h1_model()

# Create controller
controller = WBPCController(robot_model, dt=0.001)

# Set initial state
q = UnitreeH1Model.get_standing_pose()
dq = np.zeros(robot_model['n_dof'])
controller.update_state(q, dq)

# Add tasks
orientation_task = BaseOrientationTask(
    desired_orientation=np.array([1.0, 0.0, 0.0, 0.0]),
    weight=10.0
)
controller.add_task(orientation_task, priority=0)

# Compute torques
tau = controller.compute_torques()
```

### Available Tasks

1. **BaseOrientationTask**: Control base orientation (keeping torso upright)
2. **BasePositionTask**: Control base position in space
3. **JointPositionTask**: Control joint positions directly
4. **ContactForceTask**: Regulate contact forces with environment

### Creating Custom Tasks

Extend the `Task` base class:

```python
from wbpc_lite.tasks import Task

class CustomTask(Task):
    def __init__(self, ...):
        super().__init__("custom_task")
        # Initialize your task
    
    def update(self, kinematics):
        # Update task based on current state
        pass
    
    def get_jacobian(self):
        # Return task Jacobian
        pass
    
    def get_error(self):
        # Return task error
        pass
```

## Unitree H1 Robot Specifications

- **Height**: ~180 cm
- **Weight**: ~47 kg
- **Degrees of Freedom**: 19 actuated joints
  - Left leg: 6 DOF
  - Right leg: 6 DOF
  - Waist: 1 DOF
  - Left arm: 3 DOF
  - Right arm: 3 DOF

### Joint Configuration

```
Left Leg:  hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll
Right Leg: hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll
Waist:     yaw
Left Arm:  shoulder_pitch, shoulder_roll, elbow
Right Arm: shoulder_pitch, shoulder_roll, elbow
```

## Theory: WBPC-lite

The Whole-Body Posture Controller uses a hierarchical task-space control approach:

1. **Task Definition**: Each task defines a desired behavior in task space (e.g., end-effector position, base orientation)

2. **Jacobian Mapping**: Tasks are mapped to joint space using the task Jacobian: `ẋ = J(q)·q̇`

3. **Hierarchical QP**: The controller solves:
   ```
   min Σᵢ wᵢ ||Jᵢ·q̈ - ẍᵢ,des||²
   s.t. joint limits, torque limits, etc.
   ```

4. **Torque Computation**: Desired accelerations are converted to torques using:
   ```
   τ = M(q)·q̈ + C(q,q̇) + g(q)
   ```

### Key Advantages

- **Multi-objective**: Handle multiple tasks simultaneously
- **Priority-based**: Higher priority tasks are satisfied first
- **Optimal**: QP finds the best solution within constraints
- **Flexible**: Easy to add/remove tasks dynamically

## Testing

Run the test suite:

```bash
python -m pytest tests/
```

## Configuration

Edit `config/h1_wbpc_config.yaml` to customize:
- Task weights and priorities
- Control gains (Kp, Kd)
- Safety limits
- Simulation parameters

## Contributing

Contributions are welcome! Please feel free to submit issues or pull requests.

## License

This project is open source and available under the MIT License.

## References

- Unitree H1 Robot: [https://www.unitree.com/](https://www.unitree.com/)
- Whole-Body Control: Sentis, L. (2007). "Synthesis and Control of Whole-Body Behaviors in Humanoid Systems"
- Task Space Control: Khatib, O. (1987). "A unified approach for motion and force control of robot manipulators"

## Contact

For questions or support, please open an issue on GitHub.

## Acknowledgments

This implementation is inspired by modern whole-body control frameworks and is designed for educational and research purposes.