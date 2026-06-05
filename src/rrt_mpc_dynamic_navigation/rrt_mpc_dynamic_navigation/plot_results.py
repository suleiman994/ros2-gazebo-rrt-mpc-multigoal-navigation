from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter


def save_outputs(output_dir, run_name, trajectory, cmd_log, scan_log, goals, goal_events, replan_events, final_obstacles, metrics):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    trajectory = np.array(trajectory, dtype=float)

    if len(trajectory) == 0:
        return

    # Trajectory
    fig, ax = plt.subplots(figsize=(9, 8))

    ax.plot(trajectory[:, 0], trajectory[:, 1], linewidth=2.5, label="executed trajectory")
    ax.scatter(trajectory[0, 0], trajectory[0, 1], marker="o", s=90, label="start")
    ax.scatter(trajectory[-1, 0], trajectory[-1, 1], marker="s", s=90, label="final")

    for i, g in enumerate(goals):
        ax.scatter(g[0], g[1], marker="x", s=120, label=f"goal {i+1}")

    for ev in goal_events:
        ax.scatter(ev["position"][0], ev["position"][1], marker="*", s=130)

    for ev in replan_events:
        ax.scatter(ev["pose"][0], ev["pose"][1], marker="^", s=70)

    for obs in final_obstacles:
        c = obs["center"]
        r = obs["radius"]
        circle = plt.Circle((c[0], c[1]), r, fill=False, linewidth=1.5)
        ax.add_patch(circle)

    ax.set_title("RRT + Sampling MPC Multi-Goal Trajectory")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True)
    ax.axis("equal")
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / f"{run_name}_trajectory.png", dpi=300)
    plt.close(fig)

    # cmd_vel
    if len(cmd_log) > 0:
        cmd_log = np.array(cmd_log, dtype=float)

        fig, ax = plt.subplots(figsize=(10, 6))
        ax.plot(cmd_log[:, 0], cmd_log[:, 1], label="linear velocity v")
        ax.plot(cmd_log[:, 0], cmd_log[:, 2], label="angular velocity omega")
        ax.set_xlabel("Time [s]")
        ax.set_ylabel("Command")
        ax.set_title("Sampling MPC Command Velocity")
        ax.grid(True)
        ax.legend()
        fig.tight_layout()
        fig.savefig(output_dir / f"{run_name}_cmd_vel.png", dpi=300)
        plt.close(fig)

    # min scan
    if len(scan_log) > 0:
        scan_log = np.array(scan_log, dtype=float)

        fig, ax = plt.subplots(figsize=(10, 6))
        ax.plot(scan_log[:, 0], scan_log[:, 1], linewidth=2.0)
        ax.set_xlabel("Time [s]")
        ax.set_ylabel("Minimum LiDAR range [m]")
        ax.set_title("Minimum LiDAR Range")
        ax.grid(True)
        fig.tight_layout()
        fig.savefig(output_dir / f"{run_name}_min_scan.png", dpi=300)
        plt.close(fig)

    # animation
    fig, ax = plt.subplots(figsize=(9, 8))

    for i, g in enumerate(goals):
        ax.scatter(g[0], g[1], marker="x", s=120, label=f"goal {i+1}")

    ax.scatter(trajectory[0, 0], trajectory[0, 1], marker="o", s=90, label="start")

    for obs in final_obstacles:
        c = obs["center"]
        r = obs["radius"]
        circle = plt.Circle((c[0], c[1]), r, fill=False, linewidth=1.5)
        ax.add_patch(circle)

    line, = ax.plot([], [], linewidth=2.5, label="executed trajectory")
    point, = ax.plot([], [], "o", markersize=8, label="robot")

    margin = 0.8
    ax.set_xlim(trajectory[:, 0].min() - margin, trajectory[:, 0].max() + margin)
    ax.set_ylim(trajectory[:, 1].min() - margin, trajectory[:, 1].max() + margin)

    ax.set_title("RRT + Sampling MPC Animation")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True)
    ax.axis("equal")
    ax.legend()

    n = len(trajectory)
    skip = max(1, n // 250)
    frames = list(range(0, n, skip))

    def update(frame):
        line.set_data(trajectory[:frame + 1, 0], trajectory[:frame + 1, 1])
        point.set_data([trajectory[frame, 0]], [trajectory[frame, 1]])
        return line, point

    anim = FuncAnimation(fig, update, frames=frames, interval=40, blit=True)
    anim.save(output_dir / f"{run_name}_animation.gif", writer=PillowWriter(fps=25))
    plt.close(fig)

    # summary
    with open(output_dir / f"{run_name}_summary.txt", "w") as f:
        f.write("RRT + Sampling MPC Dynamic Navigation Summary\n")
        f.write("============================================\n")
        for k, v in metrics.items():
            f.write(f"{k}: {v}\n")
