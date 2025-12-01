"""
Quadratic Programming solver for WBPC-lite.

Uses least-squares optimization for computing desired accelerations.
"""

import numpy as np
from typing import Optional


class QPSolver:
    """
    Quadratic programming solver for hierarchical task control.
    
    Solves: min ||J*ddq - error||^2
    Subject to joint acceleration limits and other constraints.
    """
    
    def __init__(self):
        """Initialize the QP solver."""
        self.regularization = 1e-6
        
    def solve(self, J: np.ndarray, error: np.ndarray, 
              W: Optional[np.ndarray] = None,
              ddq_min: Optional[np.ndarray] = None,
              ddq_max: Optional[np.ndarray] = None) -> np.ndarray:
        """
        Solve the weighted least-squares problem.
        
        Args:
            J: Task Jacobian matrix (m x n)
            error: Task error vector (m,)
            W: Weight matrix (m x m), defaults to identity
            ddq_min: Lower bounds on accelerations
            ddq_max: Upper bounds on accelerations
            
        Returns:
            Optimal joint accelerations (n,)
        """
        m, n = J.shape
        
        if W is None:
            W = np.eye(m)
        
        # Weighted least squares: min ||(L * J) * ddq - (L * error)||^2
        # where W = L @ L.T (Cholesky factorization)
        # For diagonal weight matrices, L = sqrt(W)
        try:
            # Try Cholesky factorization for general positive definite W
            L = np.linalg.cholesky(W)
        except np.linalg.LinAlgError:
            # Fallback to element-wise sqrt for diagonal matrices
            L = np.sqrt(np.diag(np.diag(W)))
        
        J_weighted = L @ J
        error_weighted = L @ error
        
        # Add regularization for numerical stability
        A = J_weighted.T @ J_weighted + self.regularization * np.eye(n)
        b = J_weighted.T @ error_weighted
        
        # Solve using Cholesky decomposition
        try:
            ddq = np.linalg.solve(A, b)
        except np.linalg.LinAlgError:
            # Fallback to pseudoinverse if Cholesky fails
            ddq = np.linalg.lstsq(J_weighted, error_weighted, rcond=None)[0]
        
        # Apply bounds if provided
        if ddq_min is not None and ddq_max is not None:
            ddq = np.clip(ddq, ddq_min, ddq_max)
        
        return ddq
    
    def solve_hierarchical(self, tasks: list) -> np.ndarray:
        """
        Solve hierarchical QP with multiple priority levels.
        
        Args:
            tasks: List of (J, error, weight) tuples ordered by priority
            
        Returns:
            Optimal joint accelerations
        """
        if not tasks:
            return np.array([])
        
        # Start with highest priority task
        J0, error0, weight0 = tasks[0]
        n = J0.shape[1]
        
        # Solve highest priority
        ddq = self.solve(J0, error0, weight0 * np.eye(J0.shape[0]))
        
        # Iteratively add lower priority tasks in null space
        for i in range(1, len(tasks)):
            J_i, error_i, weight_i = tasks[i]
            
            # Compute null space of higher priority tasks
            J_higher = np.vstack([J for J, _, _ in tasks[:i]])
            N = self._compute_null_space(J_higher)
            
            # Project task into null space
            J_proj = J_i @ N
            error_proj = error_i - J_i @ ddq
            
            # Solve in null space
            ddq_null = self.solve(J_proj, error_proj, weight_i * np.eye(J_proj.shape[0]))
            
            # Update solution
            ddq = ddq + N @ ddq_null
        
        return ddq
    
    def _compute_null_space(self, J: np.ndarray) -> np.ndarray:
        """
        Compute null space of Jacobian.
        
        Args:
            J: Jacobian matrix
            
        Returns:
            Null space projection matrix
        """
        m, n = J.shape
        
        if m == 0:
            return np.eye(n)
        
        # Use SVD to compute null space
        _, s, Vt = np.linalg.svd(J, full_matrices=True)
        
        # Determine rank
        tol = max(J.shape) * np.finfo(float).eps * s[0] if len(s) > 0 else 1e-10
        rank = np.sum(s > tol)
        
        # Null space is spanned by right singular vectors corresponding to zero singular values
        if rank < n:
            N = Vt[rank:].T
            return N @ N.T  # Projection matrix
        else:
            return np.zeros((n, n))
