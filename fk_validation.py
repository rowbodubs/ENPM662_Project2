import time
import numpy as np
import rclpy

from collections import deque
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from tf2_ros import TransformException
from scipy.spatial.transform import Rotation

from ur5_ik_demo import ArmKinematics, NAMES, tf_matrix

arm = ArmKinematics(open("validation/robot.urdf").read())

rclpy.init()
node = Node("fk_validation")
buffer = Buffer()
listener = TransformListener(buffer, node)
samples = deque(maxlen=100)

def callback(msg):
    positions = dict(zip(msg.name, msg.position))
    if all(name in positions for name in NAMES):
        q = np.array([positions[name] for name in NAMES])
        samples.append((msg.header.stamp, q))

sub = node.create_subscription(
    JointState, "/joint_states", callback, 10
)

deadline = time.monotonic() + 20
found = False

while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)

    for stamp, q in reversed(samples):
        try:
            tf = buffer.lookup_transform(
                "base_link", "ur5_tool0",
                Time.from_msg(stamp)
            )
        except TransformException:
            continue

        predicted = arm.forward(q)
        actual = tf_matrix(
            tf.transform.translation,
            tf.transform.rotation
        )

        error = np.linalg.norm(
            predicted[:3, 3] - actual[:3, 3]
        )

        angular_error = Rotation.from_matrix(
            predicted[:3, :3].T @ actual[:3, :3]
        ).magnitude()

        print("Joint angles (rad):", q)
        print("Calculated FK matrix:\n", predicted)
        print("ROS TF matrix:\n", actual)
        print("Calculated XYZ (m):", predicted[:3, 3])
        print("ROS TF XYZ (m):", actual[:3, 3])
        print("Position error (mm):", error * 1000)
        print("Orientation error (deg):",
              np.degrees(angular_error))

        found = True
        break

    if found:
        break

if not found:
    print("ERROR: No synchronized joint state and TF found.")

node.destroy_node()
rclpy.shutdown()
