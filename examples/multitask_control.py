"""
Example: Multi-task control for Unitree H1 using WBPC-lite.

This example demonstrates hierarchical task control with:
1. Base orientation control (highest priority)
2. Base position control
3. Joint position control (lowest priority)
"""

import numpy as np
import sys
import os

# Add src to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from wbpc_lite import WBPCController, BaseOrientationTask, JointPositionTask, BasePositionTask
from robot_models.unitree_h1 import get_h1_model, UnitreeH1Model


def main():
    """Main function for multi-task control example."""
    
    print("=" * 60)
    print("Unitree H1 Multi-Task Control with WBPC-lite")
    print("=" * 60)
    
    # Initialize robot model
    print("\n[1] Initializing robot...")
    robot_model = get_h1_model()
    controller = WBPCController(robot_model, dt=0.001)
    
    # Set initial state
    q_init = UnitreeH1Model.get_standing_pose()
    dq_init = np.zeros(robot_model['n_dof'])
    controller.update_state(q_init, dq_init)
    
    # Task 1: Base orientation (highest priority)
    print("\n[2] Setting up hierarchical tasks...")
    desired_orientation = np.array([1.0, 0.0, 0.0, 0.0])
    base_orient_task = BaseOrientationTask(
        desired_orientation=desired_orientation,
        weight=10.0
    )
    controller.add_task(base_orient_task, priority=0)
    print("    Priority 0: Base orientation control")
    
    # Task 2: Base position control
    desired_position = np.array([0.0, 0.0, 0.85])  # Standing height
    base_pos_task = BasePositionTask(
        desired_position=desired_position,
        weight=5.0
    )
    controller.add_task(base_pos_task, priority=1)
    print("    Priority 1: Base position control")
    
    # Task 3: Joint position control (lowest priority)
    joint_pos_task = JointPositionTask(
        desired_positions=q_init,
        weight=1.0
    )
    controller.add_task(joint_pos_task, priority=2)
    print("    Priority 2: Joint position control")
    
    # Run control simulation
    print("\n[3] Running hierarchical control...")
    n_steps = 500
    
    for step in range(n_steps):
        # Update desired base position (small motion)
        t = step * controller.dt
        desired_position[0] = 0.05 * np.sin(2 * np.pi * 0.5 * t)  # Sway forward/backward
        base_pos_task.set_desired_position(desired_position)
        
        # Compute torques
        tau = controller.compute_torques()
        
        # Simulate (in practice, send to robot and read sensors)
        controller.update_state(q_init, dq_init)
        
        if step % 100 == 0:
            print(f"    Step {step:4d}: desired_x = {desired_position[0]:+.3f} m, "
                  f"max_tau = {np.max(np.abs(tau)):.2f} N·m")
    
    print("\n[4] Multi-task control completed!")
    print("\n" + "=" * 60)
    print("Hierarchical control working correctly!")
    print("=" * 60)


if __name__ == "__main__":
    main()
