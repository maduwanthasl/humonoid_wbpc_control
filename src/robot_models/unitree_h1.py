"""
Unitree H1 humanoid robot model definition.

The Unitree H1 is a full-size humanoid robot with:
- Height: ~180cm
- Weight: ~47kg
- 19 degrees of freedom (DOF) for movement
"""

import numpy as np
from typing import Dict


class UnitreeH1Model:
    """
    Unitree H1 humanoid robot model.
    
    Joint configuration:
    - 6 DOF floating base (position + orientation)
    - Left leg: 6 DOF (hip pitch, hip roll, hip yaw, knee, ankle pitch, ankle roll)
    - Right leg: 6 DOF (hip pitch, hip roll, hip yaw, knee, ankle pitch, ankle roll)
    - Waist: 1 DOF (yaw)
    - Left arm: 3 DOF (shoulder pitch, shoulder roll, elbow)
    - Right arm: 3 DOF (shoulder pitch, shoulder roll, elbow)
    Total: 19 actuated DOF + 6 floating base = 25 DOF
    """
    
    # Robot parameters
    TOTAL_DOF = 19  # Actuated joints only
    TOTAL_MASS = 47.0  # kg
    HEIGHT = 1.80  # meters
    
    # Joint names
    JOINT_NAMES = [
        # Left leg
        'left_hip_pitch', 'left_hip_roll', 'left_hip_yaw',
        'left_knee', 'left_ankle_pitch', 'left_ankle_roll',
        # Right leg
        'right_hip_pitch', 'right_hip_roll', 'right_hip_yaw',
        'right_knee', 'right_ankle_pitch', 'right_ankle_roll',
        # Waist
        'waist_yaw',
        # Left arm
        'left_shoulder_pitch', 'left_shoulder_roll', 'left_elbow',
        # Right arm
        'right_shoulder_pitch', 'right_shoulder_roll', 'right_elbow',
    ]
    
    # Joint limits (radians)
    JOINT_LIMITS_LOWER = np.array([
        # Left leg
        -1.57, -0.52, -0.52, -2.79, -0.87, -0.52,
        # Right leg
        -1.57, -0.52, -0.52, -2.79, -0.87, -0.52,
        # Waist
        -1.57,
        # Left arm
        -3.14, -1.57, -2.61,
        # Right arm
        -3.14, -1.57, -2.61,
    ])
    
    JOINT_LIMITS_UPPER = np.array([
        # Left leg
        1.57, 0.52, 0.52, 0.0, 0.52, 0.52,
        # Right leg
        1.57, 0.52, 0.52, 0.0, 0.52, 0.52,
        # Waist
        1.57,
        # Left arm
        3.14, 1.57, 0.0,
        # Right arm
        3.14, 1.57, 0.0,
    ])
    
    # Torque limits (N·m)
    TORQUE_LIMITS = np.array([
        # Left leg (hip, hip, hip, knee, ankle, ankle)
        200, 200, 200, 300, 100, 100,
        # Right leg
        200, 200, 200, 300, 100, 100,
        # Waist
        150,
        # Left arm
        100, 100, 50,
        # Right arm
        100, 100, 50,
    ])
    
    # Joint masses (approximate, kg)
    JOINT_MASSES = np.array([
        # Left leg
        2.5, 2.5, 2.0, 3.0, 1.5, 1.0,
        # Right leg
        2.5, 2.5, 2.0, 3.0, 1.5, 1.0,
        # Waist
        3.0,
        # Left arm
        1.5, 1.5, 1.0,
        # Right arm
        1.5, 1.5, 1.0,
    ])
    
    @staticmethod
    def get_model_dict() -> Dict:
        """
        Get robot model as dictionary for WBPC controller.
        
        Returns:
            Dictionary containing robot parameters
        """
        return {
            'name': 'Unitree H1',
            'n_dof': UnitreeH1Model.TOTAL_DOF,
            'joint_names': UnitreeH1Model.JOINT_NAMES,
            'q_min': UnitreeH1Model.JOINT_LIMITS_LOWER,
            'q_max': UnitreeH1Model.JOINT_LIMITS_UPPER,
            'tau_min': -UnitreeH1Model.TORQUE_LIMITS,
            'tau_max': UnitreeH1Model.TORQUE_LIMITS,
            'joint_masses': UnitreeH1Model.JOINT_MASSES,
            'total_mass': UnitreeH1Model.TOTAL_MASS,
            'height': UnitreeH1Model.HEIGHT,
            'kp': 100.0,  # Default proportional gain
            'kd': 10.0,   # Default derivative gain
            'gravity_torques': np.zeros(UnitreeH1Model.TOTAL_DOF),
        }
    
    @staticmethod
    def get_standing_pose() -> np.ndarray:
        """
        Get default standing pose joint positions.
        
        Returns:
            Joint positions for standing pose
        """
        q_stand = np.zeros(UnitreeH1Model.TOTAL_DOF)
        
        # Slight knee bend for stability
        q_stand[3] = -0.3   # left_knee
        q_stand[9] = -0.3   # right_knee
        
        # Arms at sides
        q_stand[13] = 0.2   # left_shoulder_pitch
        q_stand[16] = 0.2   # right_shoulder_pitch
        
        return q_stand
    
    @staticmethod
    def get_joint_index(joint_name: str) -> int:
        """
        Get index of joint by name.
        
        Args:
            joint_name: Name of the joint
            
        Returns:
            Joint index, or -1 if not found
        """
        try:
            return UnitreeH1Model.JOINT_NAMES.index(joint_name)
        except ValueError:
            return -1


def get_h1_model() -> Dict:
    """
    Convenience function to get Unitree H1 model dictionary.
    
    Returns:
        Robot model dictionary
    """
    return UnitreeH1Model.get_model_dict()
