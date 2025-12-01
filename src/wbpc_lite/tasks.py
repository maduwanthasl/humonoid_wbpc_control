"""
Task definitions for WBPC-lite controller.

Tasks represent control objectives in the task space with hierarchical priorities.
"""

import numpy as np
from abc import ABC, abstractmethod
from typing import Optional


class Task(ABC):
    """
    Abstract base class for control tasks.
    """
    
    def __init__(self, name: str, weight: float = 1.0):
        """
        Initialize a task.
        
        Args:
            name: Task name
            weight: Task weight in optimization
        """
        self.name = name
        self.weight = weight
        self.priority = 0
        self._active = True
        
    def is_active(self) -> bool:
        """Check if task is active."""
        return self._active
    
    def set_active(self, active: bool):
        """Set task active state."""
        self._active = active
    
    @abstractmethod
    def update(self, kinematics):
        """Update task based on current kinematics."""
        pass
    
    @abstractmethod
    def get_jacobian(self) -> np.ndarray:
        """Get task Jacobian matrix."""
        pass
    
    @abstractmethod
    def get_error(self) -> np.ndarray:
        """Get task error vector."""
        pass


class BaseOrientationTask(Task):
    """
    Task for controlling the base orientation of the robot.
    """
    
    def __init__(self, desired_orientation: np.ndarray, weight: float = 1.0):
        """
        Initialize base orientation task.
        
        Args:
            desired_orientation: Desired orientation as quaternion [w, x, y, z]
            weight: Task weight
        """
        super().__init__("base_orientation", weight)
        self.desired_orientation = desired_orientation
        self.kp = 10.0  # Proportional gain
        self.current_orientation = None
        self.jacobian = None
        self.error = None
        
    def update(self, kinematics):
        """Update task state."""
        self.current_orientation = kinematics.get_base_orientation()
        self.jacobian = kinematics.get_base_orientation_jacobian()
        
        # Compute orientation error (axis-angle representation)
        self.error = self._compute_orientation_error()
        
    def _compute_orientation_error(self) -> np.ndarray:
        """
        Compute orientation error in axis-angle form.
        
        Returns:
            3D error vector
        """
        # Compute quaternion error: q_error = q_desired * q_current^(-1)
        # For quaternions q = [w, x, y, z], the conjugate is q* = [w, -x, -y, -z]
        q_des = self.desired_orientation
        q_curr = self.current_orientation
        
        # Quaternion conjugate (inverse for unit quaternions)
        q_curr_inv = np.array([q_curr[0], -q_curr[1], -q_curr[2], -q_curr[3]])
        
        # Quaternion multiplication: q_error = q_des * q_curr_inv
        w1, x1, y1, z1 = q_des
        w2, x2, y2, z2 = q_curr_inv
        
        q_error = np.array([
            w1*w2 - x1*x2 - y1*y2 - z1*z2,  # w
            w1*x2 + x1*w2 + y1*z2 - z1*y2,  # x
            w1*y2 - x1*z2 + y1*w2 + z1*x2,  # y
            w1*z2 + x1*y2 - y1*x2 + z1*w2   # z
        ])
        
        # Extract axis-angle error (vector part scaled by angle)
        # For small angles, error ≈ 2 * [x, y, z]
        error = 2.0 * self.kp * q_error[1:4]
        
        return error
    
    def get_jacobian(self) -> np.ndarray:
        """Get orientation Jacobian."""
        return self.jacobian
    
    def get_error(self) -> np.ndarray:
        """Get orientation error."""
        return self.error
    
    def set_desired_orientation(self, orientation: np.ndarray):
        """Update desired orientation."""
        self.desired_orientation = orientation


class JointPositionTask(Task):
    """
    Task for controlling joint positions.
    """
    
    def __init__(self, desired_positions: np.ndarray, joint_indices: Optional[np.ndarray] = None, 
                 weight: float = 1.0):
        """
        Initialize joint position task.
        
        Args:
            desired_positions: Desired joint positions
            joint_indices: Indices of joints to control (None = all joints)
            weight: Task weight
        """
        super().__init__("joint_position", weight)
        self.desired_positions = desired_positions
        self.joint_indices = joint_indices
        self.kp = 50.0  # Proportional gain
        self.kd = 5.0   # Derivative gain
        self.current_positions = None
        self.current_velocities = None
        self.jacobian = None
        self.error = None
        
    def update(self, kinematics):
        """Update task state."""
        q = kinematics.q
        dq = kinematics.dq
        
        if self.joint_indices is not None:
            self.current_positions = q[self.joint_indices]
            self.current_velocities = dq[self.joint_indices]
            n_joints = len(self.joint_indices)
        else:
            self.current_positions = q
            self.current_velocities = dq
            n_joints = len(q)
        
        # Identity Jacobian for joint space
        self.jacobian = np.eye(n_joints)
        
        # PD error
        pos_error = self.desired_positions - self.current_positions
        vel_error = -self.current_velocities
        self.error = self.kp * pos_error + self.kd * vel_error
        
    def get_jacobian(self) -> np.ndarray:
        """Get joint space Jacobian (identity)."""
        return self.jacobian
    
    def get_error(self) -> np.ndarray:
        """Get joint position error."""
        return self.error
    
    def set_desired_positions(self, positions: np.ndarray):
        """Update desired joint positions."""
        self.desired_positions = positions


class ContactForceTask(Task):
    """
    Task for regulating contact forces.
    """
    
    def __init__(self, contact_name: str, desired_force: np.ndarray, weight: float = 1.0):
        """
        Initialize contact force task.
        
        Args:
            contact_name: Name of contact point
            desired_force: Desired contact force [fx, fy, fz]
            weight: Task weight
        """
        super().__init__(f"contact_force_{contact_name}", weight)
        self.contact_name = contact_name
        self.desired_force = desired_force
        self.kp = 1.0
        self.current_force = None
        self.jacobian = None
        self.error = None
        
    def update(self, kinematics):
        """Update task state."""
        self.current_force = kinematics.get_contact_force(self.contact_name)
        self.jacobian = kinematics.get_contact_jacobian(self.contact_name)
        
        # Force error
        force_error = self.desired_force - self.current_force
        self.error = self.kp * force_error
        
    def get_jacobian(self) -> np.ndarray:
        """Get contact Jacobian."""
        return self.jacobian
    
    def get_error(self) -> np.ndarray:
        """Get force error."""
        return self.error
    
    def set_desired_force(self, force: np.ndarray):
        """Update desired contact force."""
        self.desired_force = force


class BasePositionTask(Task):
    """
    Task for controlling the base position of the robot.
    """
    
    def __init__(self, desired_position: np.ndarray, weight: float = 1.0):
        """
        Initialize base position task.
        
        Args:
            desired_position: Desired base position [x, y, z]
            weight: Task weight
        """
        super().__init__("base_position", weight)
        self.desired_position = desired_position
        self.kp = 20.0
        self.kd = 4.0
        self.current_position = None
        self.current_velocity = None
        self.jacobian = None
        self.error = None
        
    def update(self, kinematics):
        """Update task state."""
        self.current_position = kinematics.get_base_position()
        self.current_velocity = kinematics.get_base_velocity()
        self.jacobian = kinematics.get_base_position_jacobian()
        
        # PD error
        pos_error = self.desired_position - self.current_position
        vel_error = -self.current_velocity
        self.error = self.kp * pos_error + self.kd * vel_error
        
    def get_jacobian(self) -> np.ndarray:
        """Get position Jacobian."""
        return self.jacobian
    
    def get_error(self) -> np.ndarray:
        """Get position error."""
        return self.error
    
    def set_desired_position(self, position: np.ndarray):
        """Update desired position."""
        self.desired_position = position
