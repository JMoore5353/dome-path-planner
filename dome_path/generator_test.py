import numpy as np
import matplotlib.pyplot as plt
from hemisphere_trajectory_generator import HemisphereTrajectoryGenerator


def plot_trajectory(trajectory, freq):
    # Extract data
    time = np.arange(len(trajectory)) / freq
    pos = np.array([p["pos"] for p in trajectory])
    vel = np.array([p["vel"] for p in trajectory])
    acc = np.array([p["acc"] for p in trajectory])
    psi = np.degrees([p["psi"] for p in trajectory])

    # Calculate magnitudes for scalar plots
    v_mag = np.linalg.norm(vel, axis=1)
    a_mag = np.linalg.norm(acc, axis=1)

    fig = plt.figure(figsize=(14, 10))

    # 1. 3D Position Plot
    ax1 = fig.add_subplot(2, 2, 1, projection="3d")
    ax1.plot(pos[:, 0], pos[:, 1], pos[:, 2], label="Path", color="b")
    ax1.scatter(0, 0, 0, color="r", marker="*", s=100, label="Origin (Object)")
    ax1.set_title("3D Trajectory (NED)")
    ax1.set_xlabel("North (m)")
    ax1.set_ylabel("East (m)")
    ax1.set_zlabel("Down (m)")
    ax1.invert_zaxis()  # Invert Z to show "up" visually as negative Down
    ax1.legend()

    # 2. Heading (Yaw) Plot
    ax2 = fig.add_subplot(2, 2, 2)
    ax2.plot(time, psi, color="orange")
    ax2.set_title("Heading (Yaw) vs Time")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Degrees")
    ax2.grid(True)

    # 3. Velocity Magnitude Plot
    ax3 = fig.add_subplot(2, 2, 3)
    ax3.plot(time, v_mag, label="Total Velocity", color="g")
    ax3.set_title("Velocity Magnitude vs Time")
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("m/s")
    ax3.grid(True)

    # 4. Acceleration Magnitude Plot
    ax4 = fig.add_subplot(2, 2, 4)
    ax4.plot(time, a_mag, label="Total Accel", color="r")
    ax4.set_title("Acceleration Magnitude vs Time")
    ax4.set_xlabel("Time (s)")
    ax4.set_ylabel("m/s²")
    ax4.grid(True)

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    # Parameters
    R = 10.0
    NUM_GEODESICS = 6
    V_MAX = 1.0
    A_MAX = 5.0
    FREQ = 100

    # TODO: Check heading. Wrap ROS2 wrapper around it. Simulate with ROScopter

    # Generate
    gen = HemisphereTrajectoryGenerator(R, NUM_GEODESICS, V_MAX, A_MAX, FREQ)
    trajectory = gen.generate_trajectory()

    # Save CSV
    # gen.save_to_csv(trajectory, "visual_check.csv")
    # print(f"Generated {len(trajectory)} setpoints. CSV saved.")

    # Plot
    plot_trajectory(trajectory, FREQ)
