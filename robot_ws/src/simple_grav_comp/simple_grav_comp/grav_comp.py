# 1. 导包
import os

import numpy as np
import pinocchio
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

PATH = "/home/leo/space-arm_ws/robot_ws/openarm_left_control.urdf"

ARM_JOINTS = [f"openarm_left_joint{i}"for i in range (1,8)]

class GvtCompNode(Node):

    def __init__(self):
        super().__init__("GvtCompNode")
        self.get_logger().info("重力补偿节点启动！")

        # 1. 订阅当前关节角度（供pinocchio计算）
        self.latest_joint_state = None
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10)
        
        # 2. load pin from urdf 
        self.declare_parameter(
                    "urdf_filename", os.path.expanduser(PATH)
                )
        urdf_filename = self.get_parameter("urdf_filename").value
        self.model = pinocchio.buildModelFromUrdf(urdf_filename)
        self.get_logger().info(f"urdf file path : f{urdf_filename}")
        self.data = self.model.createData()
        self.armvidx = []
        for name in ARM_JOINTS:
            jid = self.model.getJointId(name)
            self.armvidx.append(self.model.idx_vs[jid])

        # 3. tau publisher & kp publisher & kv publisher 
        self.tau_pub = self.create_publisher(
            Float64MultiArray,
            "/left_forward_effort_controller/commands", 10)

        self.kp_pub = self.create_publisher(Float64MultiArray, "/left_stiffness_controller/commands")
        self.kv_pub = self.create_publisher(Float64MultiArray, "/left_damping_controller/commands")

        

        # 4. timer
        self.create_timer(0.01, self.timer_callback)   # 100 Hz


    def joint_state_callback(self, msg):
        self.latest_joint_state = msg

    def compute_tau(self):
        msg = self.latest_joint_state
        q = pinocchio.neutral(self.model)
        for name, position in zip(msg.name, msg.position):
            jid = self.model.getJointId(name)
            if jid < self.model.njoints:
                q[self.model.idx_qs[jid]] = position
        g = pinocchio.computeGeneralizedGravity(self.model, self.data, q)
        return [float(g[i]) for i in self.arm_vidx]

    # timer callback 100hz 
    def timer_callback(self):
        if self.latest_joint_state is None:
            return
        msg = Float64MultiArray()
        msg.data = self.compute_tau()
        self.tau_pub.publish(msg)



def main():
    rclpy.init(args=None)
    gvt_comp_node = GvtCompNode()
    try:
        rclpy.spin(gvt_comp_node)
    except KeyboardInterrupt:
        pass
    finally:
        gvt_comp_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()