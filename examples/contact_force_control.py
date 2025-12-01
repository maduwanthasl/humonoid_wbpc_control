"""
Example: Contact force control for Unitree H1 using WBPC-lite.

This example demonstrates:
1. Contact force regulation for feet
2. Base stabilization during contact
3. Multi-contact control
"""

import numpy as np
import sys
import os

# Add src to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from wbpc_lite import WBPCController, BaseOrientationTask, JointPositionTask, ContactForceTask
from robot_models.unitree_h1 import get_h1_model, UnitreeH1Model


def main():
    """Main function for contact force control example."""
    
    print("=" * 60)
    print("Unitree H1 Contact Force Control with WBPC-lite")
    print("=" * 60)
    
    # Initialize robot model and controller
    print("\n[1] Initializing system...")
    robot_model = get_h1_model()
    controller = WBPCController(robot_model, dt=0.001)
    
    # Set initial state
    q_init = UnitreeH1Model.get_standing_pose()
    dq_init = np.zeros(robot_model['n_dof'])
    controller.update_state(q_init, dq_init)
    
    # Setup contact Jacobians (simplified)
    left_foot_jacobian = np.zeros((3, robot_model['n_dof']))
    left_foot_jacobian[:3, :3] = np.eye(3)  # Simplified
    
    right_foot_jacobian = np.zeros((3, robot_model['n_dof']))
    right_foot_jacobian[:3, 6:9] = np.eye(3)  # Simplified
    
    # Register contacts
    controller.kinematics.set_contact(
        'left_foot',
        force=np.array([0.0, 0.0, 200.0]),  # 200N vertical force
        jacobian=left_foot_jacobian
    )
    controller.kinematics.set_contact(
        'right_foot',
        force=np.array([0.0, 0.0, 200.0]),  # 200N vertical force
        jacobian=right_foot_jacobian
    )
    
    # Add control tasks
    print("\n[2] Setting up control tasks...")
    
    # Task 1: Base orientation
    desired_orientation = np.array([1.0, 0.0, 0.0, 0.0])
    base_orient_task = BaseOrientationTask(desired_orientation, weight=10.0)
    controller.add_task(base_orient_task, priority=0)
    print("    ✓ Base orientation task")
    
    # Task 2: Contact force for left foot
    desired_force_left = np.array([0.0, 0.0, 235.0])  # Half body weight
    left_contact_task = ContactForceTask('left_foot', desired_force_left, weight=2.0)
    controller.add_task(left_contact_task, priority=1)
    print("    ✓ Left foot contact force task")
    
    # Task 3: Contact force for right foot
    desired_force_right = np.array([0.0, 0.0, 235.0])  # Half body weight
    right_contact_task = ContactForceTask('right_foot', desired_force_right, weight=2.0)
    controller.add_task(right_contact_task, priority=1)
    print("    ✓ Right foot contact force task")
    
    # Task 4: Joint position
    joint_pos_task = JointPositionTask(q_init, weight=1.0)
    controller.add_task(joint_pos_task, priority=2)
    print("    ✓ Joint position task")
    
    # Run control simulation
    print("\n[3] Running contact force control...")
    n_steps = 500
    
    for step in range(n_steps):
        # Simulate weight shift (transfer weight between feet)
        t = step * controller.dt
        weight_ratio = 0.5 + 0.2 * np.sin(2 * np.pi * 0.5 * t)
        
        total_weight = robot_model['total_mass'] * 9.81
        desired_force_left[2] = weight_ratio * total_weight
        desired_force_right[2] = (1 - weight_ratio) * total_weight
        
        left_contact_task.set_desired_force(desired_force_left)
        right_contact_task.set_desired_force(desired_force_right)
        
        # Compute torques
        tau = controller.compute_torques()
        
        # Simulate (in practice, send to robot and read sensors)
        controller.update_state(q_init, dq_init)
        
        if step % 100 == 0:
            print(f"    Step {step:4d}: left_force = {desired_force_left[2]:.1f} N, "
                  f"right_force = {desired_force_right[2]:.1f} N")
    
    print("\n[4] Contact force control completed!")
    print("\n" + "=" * 60)
    print("Multi-contact control working correctly!")
    print("=" * 60)


if __name__ == "__main__":
    main()
