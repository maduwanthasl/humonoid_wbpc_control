"""
Main WBPC-lite controller implementation.

This controller uses hierarchical task-space control with quadratic programming
to generate optimal joint torques for humanoid robot control.
"""

import numpy as np
from typing import List, Dict, Optional
from .tasks import Task
from .kinematics import RobotKinematics
from .qp_solver import QPSolver


class WBPCController:
    """
    Whole-Body Posture Controller (lite version).
    
    This controller solves a hierarchical optimization problem to compute
    joint torques that achieve desired tasks while respecting constraints.
    """
    
    def __init__(self, robot_model: Dict, dt: float = 0.001):
        """
        Initialize the WBPC controller.
        
        Args:
            robot_model: Dictionary containing robot parameters
            dt: Control timestep in seconds
        """
        self.robot_model = robot_model
        self.dt = dt
        self.n_dof = robot_model['n_dof']
        
        # Initialize components
        self.kinematics = RobotKinematics(robot_model)
        self.qp_solver = QPSolver()
        
        # Task list (hierarchical)
        self.tasks: List[Task] = []
        
        # State variables
        self.q = np.zeros(self.n_dof)  # Joint positions
        self.dq = np.zeros(self.n_dof)  # Joint velocities
        
        # Control gains
        self.kp = robot_model.get('kp', 100.0)
        self.kd = robot_model.get('kd', 10.0)
        
    def add_task(self, task: Task, priority: int = 0):
        """
        Add a control task to the controller.
        
        Args:
            task: Task object to add
            priority: Task priority (lower number = higher priority)
        """
        task.priority = priority
        self.tasks.append(task)
        self.tasks.sort(key=lambda t: t.priority)
        
    def update_state(self, q: np.ndarray, dq: np.ndarray):
        """
        Update the robot state.
        
        Args:
            q: Joint positions
            dq: Joint velocities
        """
        self.q = q.copy()
        self.dq = dq.copy()
        self.kinematics.update(q, dq)
        
    def compute_torques(self) -> np.ndarray:
        """
        Compute optimal joint torques using hierarchical QP.
        
        Returns:
            Joint torques as numpy array
        """
        # Update all tasks
        for task in self.tasks:
            task.update(self.kinematics)
        
        # Solve hierarchical QP
        ddq_des = self._solve_hierarchical_qp()
        
        # Compute torques using PD control + feedforward
        tau = self._compute_pd_torques(ddq_des)
        
        # Apply torque limits
        tau = self._apply_torque_limits(tau)
        
        return tau
    
    def _solve_hierarchical_qp(self) -> np.ndarray:
        """
        Solve the hierarchical quadratic program for desired accelerations.
        
        Returns:
            Desired joint accelerations
        """
        # Start with highest priority tasks
        ddq_des = np.zeros(self.n_dof)
        
        # Stack all task Jacobians and errors
        J_stack = []
        error_stack = []
        
        for task in self.tasks:
            if task.is_active():
                J = task.get_jacobian()
                error = task.get_error()
                J_stack.append(J)
                error_stack.append(error)
        
        if not J_stack:
            return ddq_des
        
        # Combine into single QP
        J = np.vstack(J_stack)
        errors = np.concatenate(error_stack)
        # Create weight matrix with proper dimensions (m x m where m is total error dimension)
        W = np.eye(len(errors))
        
        # Solve QP: min ||J*ddq - errors||^2
        ddq_des = self.qp_solver.solve(J, errors, W)
        
        return ddq_des
    
    def _compute_pd_torques(self, ddq_des: np.ndarray) -> np.ndarray:
        """
        Compute torques using PD control.
        
        Args:
            ddq_des: Desired joint accelerations
            
        Returns:
            Joint torques
        """
        # Get mass matrix
        M = self.kinematics.get_mass_matrix()
        
        # Get Coriolis and gravity terms
        h = self.kinematics.get_coriolis_gravity()
        
        # Desired joint velocities (simple integration)
        dq_des = self.dq + ddq_des * self.dt
        
        # PD control torques
        tau = M @ ddq_des + h
        
        return tau
    
    def _apply_torque_limits(self, tau: np.ndarray) -> np.ndarray:
        """
        Apply joint torque limits.
        
        Args:
            tau: Desired torques
            
        Returns:
            Limited torques
        """
        tau_max = self.robot_model.get('tau_max', np.ones(self.n_dof) * 1000.0)
        tau_min = self.robot_model.get('tau_min', -np.ones(self.n_dof) * 1000.0)
        
        return np.clip(tau, tau_min, tau_max)
    
    def reset(self):
        """Reset the controller state."""
        self.tasks.clear()
        self.q = np.zeros(self.n_dof)
        self.dq = np.zeros(self.n_dof)
