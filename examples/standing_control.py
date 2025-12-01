"""
Example: Basic standing control for Unitree H1 using WBPC-lite.

This example demonstrates how to:
1. Initialize the WBPC controller
2. Set up basic tasks (base orientation, joint position)
3. Run a control loop to maintain standing posture
"""

import numpy as np
import sys
import os

# Add src to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from wbpc_lite import WBPCController, BaseOrientationTask, JointPositionTask
from robot_models.unitree_h1 import get_h1_model, UnitreeH1Model


def main():
    """Main function for standing control example."""
    
    print("=" * 60)
    print("Unitree H1 Standing Control with WBPC-lite")
    print("=" * 60)
    
    # Initialize robot model
    print("\n[1] Initializing Unitree H1 robot model...")
    robot_model = get_h1_model()
    print(f"    Robot: {robot_model['name']}")
    print(f"    DOF: {robot_model['n_dof']}")
    
    # Initialize WBPC controller
    print("\n[2] Initializing WBPC controller...")
    dt = 0.001  # 1 kHz control rate
    controller = WBPCController(robot_model, dt=dt)
    print(f"    Control rate: {1/dt:.0f} Hz")
    
    # Set initial state (standing pose)
    print("\n[3] Setting initial standing pose...")
    q_init = UnitreeH1Model.get_standing_pose()
    dq_init = np.zeros(robot_model['n_dof'])
    controller.update_state(q_init, dq_init)
    print(f"    Initial joint positions: {q_init[:6]}...")
    
    # Add base orientation task (keep torso upright)
    print("\n[4] Adding control tasks...")
    desired_orientation = np.array([1.0, 0.0, 0.0, 0.0])  # Upright (quaternion)
    base_orientation_task = BaseOrientationTask(
        desired_orientation=desired_orientation,
        weight=10.0
    )
    controller.add_task(base_orientation_task, priority=0)
    print("    ✓ Base orientation task (priority 0)")
    
    # Add joint position task (maintain standing pose)
    joint_position_task = JointPositionTask(
        desired_positions=q_init,
        weight=1.0
    )
    controller.add_task(joint_position_task, priority=2)
    print("    ✓ Joint position task (priority 2)")
    
    # Run control loop
    print("\n[5] Running control loop...")
    n_steps = 1000  # 1 second simulation
    
    for step in range(n_steps):
        # Compute control torques
        tau = controller.compute_torques()
        
        # In a real system, you would:
        # 1. Send tau to the robot actuators
        # 2. Read new joint states from sensors
        # 3. Update controller state
        
        # For this example, just simulate staying at initial pose
        controller.update_state(q_init, dq_init)
        
        # Print progress
        if step % 100 == 0:
            max_torque = np.max(np.abs(tau))
            print(f"    Step {step:4d}: max torque = {max_torque:6.2f} N·m")
    
    print("\n[6] Control loop completed successfully!")
    print(f"    Final torques: {tau[:6]}...")
    print(f"    Torque range: [{np.min(tau):.2f}, {np.max(tau):.2f}] N·m")
    
    print("\n" + "=" * 60)
    print("Example completed successfully!")
    print("=" * 60)


if __name__ == "__main__":
    main()
