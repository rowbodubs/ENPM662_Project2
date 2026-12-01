import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

from ur5_ik_demo import ArmKinematics, NAMES

arm = ArmKinematics(open("validation/robot.urdf").read())

print("UR5 JOINT LIMITS")

for name, low, high in zip(NAMES, arm.lower, arm.upper):
    print(name, np.degrees(low), np.degrees(high))

N = 10000

rng = np.random.default_rng(662)

angles = rng.uniform(
    arm.lower,
    arm.upper,
    size=(N, 6)
)

positions = np.zeros((N, 3))

offset = np.array([0.0, 0.0, 0.072])

for i, q in enumerate(angles):

    T = arm.forward(q)

    positions[i] = T[:3, 3] + T[:3, :3] @ offset

    if (i + 1) % 2000 == 0:
        print("Processed:", i + 1, "/", N)

x, y, z = positions.T

np.savetxt(
    "validation/workspace_points.csv",
    positions,
    delimiter=",",
    header="X_m,Y_m,Z_m",
    comments=""
)

targets = np.genfromtxt(
    "validation/ik_results.csv",
    delimiter=",",
    skip_header=1,
    usecols=(1, 2, 3)
)

# 3D workspace

fig = plt.figure(figsize=(10, 8))

ax = fig.add_subplot(111, projection="3d")

ax.scatter(
    x, y, z,
    c=z,
    cmap="viridis",
    s=2,
    alpha=0.35
)

ax.plot(
    targets[:, 0],
    targets[:, 1],
    targets[:, 2],
    color="red",
    marker="o",
    linewidth=2,
    label="Drone recovery waypoints"
)

ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")
ax.set_title("UR5 Gripper Reachable Workspace")
ax.set_box_aspect(np.ptp(positions, axis=0))
ax.legend()

plt.tight_layout()

plt.savefig(
    "validation/workspace_3d.png",
    dpi=300
)

plt.close()

# Workspace projections

projections = [
    (0, 1, "XY", "X", "Y"),
    (0, 2, "XZ", "X", "Z"),
    (1, 2, "YZ", "Y", "Z")
]

for a, b, plane, xlabel, ylabel in projections:

    plt.figure(figsize=(8, 7))

    plt.scatter(
        positions[:, a],
        positions[:, b],
        s=3,
        alpha=0.25,
        color="royalblue"
    )

    plt.plot(
        targets[:, a],
        targets[:, b],
        "ro-",
        linewidth=2,
        label="Recovery waypoints"
    )

    plt.xlabel(xlabel + " (m)")
    plt.ylabel(ylabel + " (m)")
    plt.title("UR5 Workspace - " + plane + " Plane")

    plt.axis("equal")
    plt.grid(alpha=0.3)
    plt.legend()
    plt.tight_layout()

    plt.savefig(
        "validation/workspace_" + plane.lower() + ".png",
        dpi=300
    )

    plt.close()

print("\nWORKSPACE ANALYSIS SUMMARY")
print("Total configurations:", N)

for i, axis in enumerate(["X", "Y", "Z"]):

    print(
        axis,
        "minimum:", round(positions[:, i].min(), 4),
        "maximum:", round(positions[:, i].max(), 4),
        "m"
    )

radius = np.sqrt(x**2 + y**2)

print("Maximum sampled horizontal radius (m):",
      round(radius.max(), 4))

print("Recovery waypoint positions (m):")

print(targets)

print("\nAll workspace graphs saved successfully.")
