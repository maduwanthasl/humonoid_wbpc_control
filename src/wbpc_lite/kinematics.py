"""
Robot kinematics and dynamics computations for WBPC-lite.
"""

import numpy as np
from typing import Dict


class RobotKinematics:
    """
    Handles robot kinematics and dynamics calculations.
    
    This is a simplified implementation for the WBPC-lite controller.
    In practice, you would use a proper dynamics library like pinocchio or rbdl.
    """
    
    def __init__(self, robot_model: Dict):
        """
        Initialize kinematics module.
        
        Args:
            robot_model: Dictionary containing robot parameters
        """
        self.robot_model = robot_model
        self.n_dof = robot_model['n_dof']
        
        # State
        self.q = np.zeros(self.n_dof)
        self.dq = np.zeros(self.n_dof)
        
        # Cache for computed values
        self._mass_matrix = None
        self._coriolis_gravity = None
        self._base_position = None
        self._base_orientation = None
        self._base_velocity = None
        
        # Contact tracking
        self.contacts = {}
        
    def update(self, q: np.ndarray, dq: np.ndarray):
        """
        Update robot state and recompute kinematics.
        
        Args:
            q: Joint positions
            dq: Joint velocities
        """
        self.q = q.copy()
        self.dq = dq.copy()
        
        # Invalidate cache
        self._mass_matrix = None
        self._coriolis_gravity = None
        
        # Update forward kinematics
        self._compute_forward_kinematics()
        
    def _compute_forward_kinematics(self):
        """Compute forward kinematics for all links."""
        # Simplified: assume base is at origin with identity orientation
        # In practice, extract from q if floating base
        self._base_position = np.array([0.0, 0.0, 0.85])  # Default standing height
        self._base_orientation = np.array([1.0, 0.0, 0.0, 0.0])  # Quaternion [w,x,y,z]
        self._base_velocity = np.zeros(3)
        
    def get_mass_matrix(self) -> np.ndarray:
        """
        Get the mass/inertia matrix.
        
        Returns:
            n_dof x n_dof mass matrix
        """
        if self._mass_matrix is None:
            # Simplified: use constant mass matrix
            # In practice, compute from robot dynamics
            mass = self.robot_model.get('joint_masses', np.ones(self.n_dof))
            self._mass_matrix = np.diag(mass)
        
        return self._mass_matrix
    
    def get_coriolis_gravity(self) -> np.ndarray:
        """
        Get Coriolis and gravity terms.
        
        Returns:
            n_dof vector
        """
        if self._coriolis_gravity is None:
            # Simplified: gravity compensation only
            g = 9.81
            gravity_torques = self.robot_model.get('gravity_torques', np.zeros(self.n_dof))
            self._coriolis_gravity = gravity_torques
        
        return self._coriolis_gravity
    
    def get_base_position(self) -> np.ndarray:
        """Get base position in world frame."""
        return self._base_position
    
    def get_base_orientation(self) -> np.ndarray:
        """Get base orientation as quaternion."""
        return self._base_orientation
    
    def get_base_velocity(self) -> np.ndarray:
        """Get base linear velocity."""
        return self._base_velocity
    
    def get_base_position_jacobian(self) -> np.ndarray:
        """
        Get Jacobian relating joint velocities to base position.
        
        Returns:
            3 x n_dof Jacobian matrix
        """
        # Simplified: identity for first 3 DOF (assuming floating base)
        J = np.zeros((3, self.n_dof))
        if self.n_dof >= 3:
            J[:3, :3] = np.eye(3)
        return J
    
    def get_base_orientation_jacobian(self) -> np.ndarray:
        """
        Get Jacobian relating joint velocities to base orientation.
        
        Returns:
            3 x n_dof Jacobian matrix
        """
        # Simplified: identity for DOF 3-5 (assuming floating base)
        J = np.zeros((3, self.n_dof))
        if self.n_dof >= 6:
            J[:3, 3:6] = np.eye(3)
        return J
    
    def get_contact_force(self, contact_name: str) -> np.ndarray:
        """
        Get estimated contact force.
        
        Args:
            contact_name: Name of contact point
            
        Returns:
            3D force vector
        """
        if contact_name in self.contacts:
            return self.contacts[contact_name]['force']
        return np.zeros(3)
    
    def get_contact_jacobian(self, contact_name: str) -> np.ndarray:
        """
        Get contact Jacobian.
        
        Args:
            contact_name: Name of contact point
            
        Returns:
            3 x n_dof Jacobian matrix
        """
        if contact_name in self.contacts:
            return self.contacts[contact_name]['jacobian']
        return np.zeros((3, self.n_dof))
    
    def set_contact(self, contact_name: str, force: np.ndarray, jacobian: np.ndarray):
        """
        Register a contact point.
        
        Args:
            contact_name: Name of contact point
            force: Contact force vector
            jacobian: Contact Jacobian
        """
        self.contacts[contact_name] = {
            'force': force.copy(),
            'jacobian': jacobian.copy()
        }
    
    def get_end_effector_position(self, link_name: str) -> np.ndarray:
        """
        Get end effector position.
        
        Args:
            link_name: Name of the link
            
        Returns:
            3D position vector
        """
        # Simplified: return default positions
        # In practice, compute from forward kinematics
        positions = {
            'left_foot': np.array([-0.1, 0.15, 0.0]),
            'right_foot': np.array([-0.1, -0.15, 0.0]),
            'left_hand': np.array([0.3, 0.3, 0.8]),
            'right_hand': np.array([0.3, -0.3, 0.8]),
        }
        return positions.get(link_name, np.zeros(3))
    
    def get_end_effector_jacobian(self, link_name: str) -> np.ndarray:
        """
        Get end effector Jacobian.
        
        Args:
            link_name: Name of the link
            
        Returns:
            6 x n_dof Jacobian matrix (position + orientation)
        """
        # Simplified: return identity-based Jacobian
        return np.eye(6, self.n_dof)
