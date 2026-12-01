import csv
import numpy as np
import rclpy

from rclpy.time import Time
from scipy.spatial.transform import Rotation
from grasp_demo import Demo

class ValidationDemo(Demo):

    def __init__(self):
        super().__init__()
        self.rows = []

    def reach(self, target):

        super().reach(target)

        actual = self.pose("gripper_contact")

        error = actual - target
        position_error = np.linalg.norm(error) * 1000

        tf = self.buffer.lookup_transform(
            "base_link", "gripper_contact", Time()
        )

        q = tf.transform.rotation

        orientation_error = np.degrees(
            Rotation.from_quat(
                [q.x, q.y, q.z, q.w]
            ).magnitude()
        )

        stages = ["Approach", "Grasp", "Lift", "Retreat"]
        stage = stages[len(self.rows)]

        print("\nStage:", stage)
        print("Target XYZ (m):", target)
        print("Actual XYZ (m):", actual)
        print("Position error (mm):", position_error)
        print("Orientation error (deg):", orientation_error)

        self.rows.append([
            stage, *target, *actual,
            position_error, orientation_error
        ])

        with open("validation/ik_results.csv", "w") as f:
            writer = csv.writer(f)
            writer.writerow([
                "Stage",
                "Target_X", "Target_Y", "Target_Z",
                "Actual_X", "Actual_Y", "Actual_Z",
                "Position_Error_mm",
                "Orientation_Error_deg"
            ])
            writer.writerows(self.rows)

rclpy.init()
demo = ValidationDemo()

try:
    demo.run(False)

    errors = np.array([row[7] for row in demo.rows])

    print("\nIK VALIDATION SUMMARY")
    print("Mean error (mm):", np.mean(errors))
    print("Maximum error (mm):", np.max(errors))
    print("RMSE (mm):", np.sqrt(np.mean(errors**2)))

finally:
    demo.destroy_node()
    rclpy.shutdown()
