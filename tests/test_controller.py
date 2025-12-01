"""
Unit tests for WBPC-lite controller.
"""

import numpy as np
import sys
import os

# Add src to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from wbpc_lite import WBPCController, JointPositionTask
from robot_models.unitree_h1 import get_h1_model, UnitreeH1Model


def test_controller_initialization():
    """Test controller initialization."""
    robot_model = get_h1_model()
    controller = WBPCController(robot_model, dt=0.001)
    
    assert controller.n_dof == 19
    assert controller.dt == 0.001
    assert len(controller.tasks) == 0


def test_add_task():
    """Test adding tasks to controller."""
    robot_model = get_h1_model()
    controller = WBPCController(robot_model)
    
    q_des = np.zeros(19)
    task = JointPositionTask(q_des, weight=1.0)
    controller.add_task(task, priority=0)
    
    assert len(controller.tasks) == 1
    assert controller.tasks[0].priority == 0


def test_update_state():
    """Test state update."""
    robot_model = get_h1_model()
    controller = WBPCController(robot_model)
    
    q = np.random.randn(19)
    dq = np.random.randn(19)
    
    controller.update_state(q, dq)
    
    assert np.allclose(controller.q, q)
    assert np.allclose(controller.dq, dq)


def test_compute_torques():
    """Test torque computation."""
    robot_model = get_h1_model()
    controller = WBPCController(robot_model)
    
    q = UnitreeH1Model.get_standing_pose()
    dq = np.zeros(19)
    controller.update_state(q, dq)
    
    task = JointPositionTask(q, weight=1.0)
    controller.add_task(task, priority=0)
    
    tau = controller.compute_torques()
    
    assert tau.shape == (19,)
    assert np.all(np.isfinite(tau))


def test_torque_limits():
    """Test torque limiting."""
    robot_model = get_h1_model()
    controller = WBPCController(robot_model)
    
    q = np.zeros(19)
    dq = np.zeros(19)
    controller.update_state(q, dq)
    
    task = JointPositionTask(q + 1.0, weight=100.0)  # Large error
    controller.add_task(task, priority=0)
    
    tau = controller.compute_torques()
    
    # Check torques are within limits
    tau_max = robot_model['tau_max']
    tau_min = robot_model['tau_min']
    
    assert np.all(tau <= tau_max)
    assert np.all(tau >= tau_min)


def test_unitree_h1_model():
    """Test Unitree H1 model configuration."""
    model = get_h1_model()
    
    assert model['name'] == 'Unitree H1'
    assert model['n_dof'] == 19
    assert len(model['joint_names']) == 19
    assert len(model['q_min']) == 19
    assert len(model['q_max']) == 19


def test_standing_pose():
    """Test standing pose generation."""
    q_stand = UnitreeH1Model.get_standing_pose()
    
    assert q_stand.shape == (19,)
    assert q_stand[3] < 0  # Left knee bent
    assert q_stand[9] < 0  # Right knee bent


if __name__ == "__main__":
    print("Running WBPC-lite tests...")
    print("-" * 60)
    
    test_controller_initialization()
    print("✓ test_controller_initialization")
    
    test_add_task()
    print("✓ test_add_task")
    
    test_update_state()
    print("✓ test_update_state")
    
    test_compute_torques()
    print("✓ test_compute_torques")
    
    test_torque_limits()
    print("✓ test_torque_limits")
    
    test_unitree_h1_model()
    print("✓ test_unitree_h1_model")
    
    test_standing_pose()
    print("✓ test_standing_pose")
    
    print("-" * 60)
    print("All tests passed!")
