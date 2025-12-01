#!/usr/bin/env python3
import os
from typing import Dict, List
import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from geometry_msgs.msg import PoseStamped

from urdf_parser_py.urdf import URDF
import PyKDL as kdl


def urdf_to_kdl_tree(robot):
    """Convert URDF robot model to KDL tree."""
    root_link = robot.get_root()
    tree = kdl.Tree(root_link)
    
    def add_children_to_tree(parent_link_name):
        if parent_link_name not in robot.child_map:
            return
            
        for joint_name, child_link_name in robot.child_map[parent_link_name]:
            # Get joint object
            joint = robot.joint_map[joint_name]
            
            # Create KDL frame for joint origin
            pos = joint.origin.xyz if joint.origin and joint.origin.xyz else [0, 0, 0]
            rpy = joint.origin.rpy if joint.origin and joint.origin.rpy else [0, 0, 0]
            origin = kdl.Vector(pos[0], pos[1], pos[2])
            
            # Create KDL joint
            if joint.type == 'fixed':
                kdl_joint = kdl.Joint(joint.name, kdl.Joint.Fixed)
            elif joint.type == 'revolute' or joint.type == 'continuous':
                axis = kdl.Vector(joint.axis[0], joint.axis[1], joint.axis[2])
                kdl_joint = kdl.Joint(joint.name, origin, axis, kdl.Joint.RotAxis)
            elif joint.type == 'prismatic':
                axis = kdl.Vector(joint.axis[0], joint.axis[1], joint.axis[2])
                kdl_joint = kdl.Joint(joint.name, origin, axis, kdl.Joint.TransAxis)
            else:
                continue
            
            # Create KDL frame for the segment (includes rotation and translation)
            frame = kdl.Frame(
                kdl.Rotation.RPY(rpy[0], rpy[1], rpy[2]),
                origin
            )
            
            # Create KDL segment
            segment = kdl.Segment(child_link_name, kdl_joint, frame)
            
            # Add to tree
            tree.addSegment(segment, parent_link_name)
            
            # Recursively add children
            add_children_to_tree(child_link_name)
    
    add_children_to_tree(root_link)
    return tree


class RightArmWBPC(Node):
    """
    WBPC-lite for Unitree H1:

    - Build a KDL chain from base_link -> right hand link
    - Subscribe to /joint_states
    - Subscribe to /h1/right_hand_target (PoseStamped)
    - Solve IK for torso + right arm joints
    - Publish /h1/<joint>_joint/cmd_pos for those joints
    """

    def __init__(self):
        super().__init__('right_arm_wbpc')

        # === Parameters ===
        # Default values for H1 robot
        default_urdf = '/home/shevi/hum_ws/src/ros_gz_h1_description/models/h1_ign/h1_2.urdf'
        self.declare_parameter('urdf_path', default_urdf)
        self.declare_parameter('base_link', 'pelvis')
        self.declare_parameter('tip_link', 'right_wrist_yaw_link')

        urdf_path = self.get_parameter('urdf_path').get_parameter_value().string_value
        base_link = self.get_parameter('base_link').get_parameter_value().string_value
        tip_link = self.get_parameter('tip_link').get_parameter_value().string_value

        if not urdf_path or not os.path.exists(urdf_path):
            self.get_logger().error(f'URDF path invalid: {urdf_path}')
            raise RuntimeError('Set parameter urdf_path to your H1 URDF file path')

        # === Load URDF and build KDL tree/chain ===
        self.get_logger().info(f'Loading URDF from: {urdf_path}')
        
        # Load URDF model
        robot = URDF.from_xml_file(urdf_path)
        tree = urdf_to_kdl_tree(robot)
        
        if not tree:
            self.get_logger().error('Failed to parse URDF into KDL tree')
            raise RuntimeError('KDL tree parse failed')

        self.chain = tree.getChain(base_link, tip_link)
        if not self.chain:
            self.get_logger().error(f'No KDL chain from {base_link} to {tip_link}')
            raise RuntimeError('KDL chain not found')

        self.n_joints = self.chain.getNrOfJoints()
        self.get_logger().info(f'KDL chain from {base_link} to {tip_link} has {self.n_joints} joints')

        # === Joint names in the KDL chain ===
        # IMPORTANT:
        # This must match the *order* of joints in the URDF chain.
        self.chain_joint_names: List[str] = [
            'torso_joint',
            'right_shoulder_pitch_joint',
            'right_shoulder_roll_joint',
            'right_shoulder_yaw_joint',
            'right_elbow_joint',
            'right_wrist_roll_joint',
            'right_wrist_pitch_joint',
            'right_wrist_yaw_joint',
        ]
        #Current hand position: [0.225, -0.209, 0.083]

        if len(self.chain_joint_names) != self.n_joints:
            self.get_logger().warn(
                f'len(chain_joint_names)={len(self.chain_joint_names)} '
                f'!= KDL joints {self.n_joints}. Adjust chain_joint_names list!'
            )

        # === Joint limits from URDF ===
        self.q_min = kdl.JntArray(self.n_joints)
        self.q_max = kdl.JntArray(self.n_joints)

        for i, jname in enumerate(self.chain_joint_names):
            urdf_joint = robot.joint_map.get(jname, None)
            if urdf_joint and urdf_joint.limit:
                self.q_min[i] = urdf_joint.limit.lower
                self.q_max[i] = urdf_joint.limit.upper
            else:
                # fallback if no limits in URDF
                self.q_min[i] = -math.pi
                self.q_max[i] = math.pi

        # FK + IK solvers with joint limits
        self.fk_solver = kdl.ChainFkSolverPos_recursive(self.chain)
        self.ik_vel_solver = kdl.ChainIkSolverVel_pinv(self.chain)
        self.ik_solver = kdl.ChainIkSolverPos_NR_JL(
            self.chain,
            self.q_min,
            self.q_max,
            self.fk_solver,
            self.ik_vel_solver,
            100,        # max iterations
            1e-5        # epsilon (tolerance)
        )

        # Map joint name -> index in KDL joint array
        self.joint_index_map: Dict[str, int] = {
            name: i for i, name in enumerate(self.chain_joint_names)
        }

        # Current full joint state:
        self.current_joint_state = JointState()

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
        )

        # Target pose for right hand (relative to base_link)
        self.target_pose: PoseStamped | None = None
        self.target_pose_sub = self.create_subscription(
            PoseStamped,
            '/h1/right_hand_target',
            self.target_pose_callback,
            10,
        )

        # Publishers: one per joint in the chain
        self.cmd_pubs: Dict[str, rclpy.publisher.Publisher] = {}
        for name in self.chain_joint_names:
            topic = f'/h1/{name}/cmd_pos'
            pub = self.create_publisher(Float64, topic, 10)
            self.cmd_pubs[name] = pub
            self.get_logger().info(f'Publishing commands for {name} on {topic}')

        # Control loop timer (50 Hz)
        self.timer = self.create_timer(0.02, self.control_loop)

        self.get_logger().info('RightArmWBPC node initialized.')

    # === Callbacks ===
    def joint_state_callback(self, msg: JointState):
        self.current_joint_state = msg

    def target_pose_callback(self, msg: PoseStamped):
        # Assume pose is given in base_link frame
        self.target_pose = msg

    def clamp_target_position(self, p: kdl.Vector) -> kdl.Vector:
        """Clamp target position to safe workspace box."""
        # rough safe box in front of the robot (tune numbers for your H1)
        min_x, max_x = 0.15, 0.6   # forward from pelvis
        min_y, max_y = -0.4, 0.0   # right-hand side (negative Y)
        min_z, max_z = 0.7, 1.5    # between waist and head

        x = max(min_x, min(max_x, p[0]))
        y = max(min_y, min(max_y, p[1]))
        z = max(min_z, min(max_z, p[2]))
        return kdl.Vector(x, y, z)

    # === Main control loop ===
    def control_loop(self):
        if self.target_pose is None:
            # No target yet, nothing to do
            return

        # -- 1. Build initial joint array (seed) from current joint_states --
        q_init = kdl.JntArray(self.n_joints)
        for i in range(self.n_joints):
            q_init[i] = 0.0

        # Map JointState -> dict
        name_to_pos = dict(zip(self.current_joint_state.name, self.current_joint_state.position))
        for name, idx in self.joint_index_map.items():
            if name in name_to_pos:
                q_init[idx] = name_to_pos[name]

        # -- 2. Build KDL target frame from PoseStamped --
        p_msg = self.target_pose.pose.position
        o_msg = self.target_pose.pose.orientation

        raw_pos = kdl.Vector(p_msg.x, p_msg.y, p_msg.z)
        clamped_pos = self.clamp_target_position(raw_pos)

        target_frame = kdl.Frame(
            kdl.Rotation.Quaternion(o_msg.x, o_msg.y, o_msg.z, o_msg.w),
            clamped_pos,
        )

        # Debug: compute current FK
        current_frame = kdl.Frame()
        self.fk_solver.JntToCart(q_init, current_frame)
        
        self.get_logger().info(
            f'Current FK: [{current_frame.p[0]:.3f}, {current_frame.p[1]:.3f}, {current_frame.p[2]:.3f}]  '
            f'Target: [{clamped_pos[0]:.3f}, {clamped_pos[1]:.3f}, {clamped_pos[2]:.3f}]  '
            f'q_init: [{", ".join(f"{q_init[i]:.2f}" for i in range(self.n_joints))}]',
            throttle_duration_sec=1.0
        )

        q_out = kdl.JntArray(self.n_joints)

        # -- 3. Solve IK --
        ret = self.ik_solver.CartToJnt(q_init, target_frame, q_out)
        if ret < 0:
            self.get_logger().warn(f'IK failed with error code {ret}', throttle_duration_sec=1.0)
            return

        # -- 4. Publish joint commands --
        for name, idx in self.joint_index_map.items():
            cmd = Float64()
            cmd.data = float(q_out[idx])
            self.cmd_pubs[name].publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = RightArmWBPC()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
