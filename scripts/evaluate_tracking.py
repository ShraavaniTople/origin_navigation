#!/usr/bin/env python3
"""
Evaluate path tracking performance: progress-aware pure pursuit vs baselines.

Experiments:
  1. Controller comparison on three reference paths
  2. Lookahead distance sensitivity sweep
  3. Odometry noise robustness sweep

Results (PNG plots + CSV + summary.json) saved to results/
"""

import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import csv
import json
import numpy as np
from pathlib import Path
from dataclasses import dataclass
from typing import List, Tuple, Optional, Dict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from origin_navigation.libs.trajectory_engine import TrajectoryEngine, TrajectoryPoint
from origin_navigation.libs.pure_pursuit_controller import PurePursuitController, ControlCommand


RESULTS_DIR = Path(__file__).resolve().parent.parent / "results"
RESULTS_DIR.mkdir(exist_ok=True)

DT = 0.05        # 20 Hz control loop [s]
MAX_STEPS = 4000
GOAL_TOL = 0.10  # meters

np.random.seed(42)

PATHS = {
    "straight": [(0.0, 0.0), (3.0, 0.0)],
    "curved":   [(0.0, 0.0), (1.0, 2.0), (2.0, 0.0)],
    "s_curve":  [(0.0, 0.0), (1.0, 0.8), (2.0, 0.0), (3.0, -0.8), (4.0, 0.0)],
}


# ---------------------------------------------------------------------------
# Baseline: proportional heading controller
# ---------------------------------------------------------------------------

class ProportionalController:
    """P-controller that steers toward the closest trajectory point."""

    def __init__(self, kp: float = 2.5, max_linear_velocity: float = 0.22,
                 max_angular_velocity: float = 2.84, goal_tolerance: float = GOAL_TOL):
        self.kp = kp
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.goal_tolerance = goal_tolerance

    def reset(self) -> None:
        pass  # stateless

    def compute_control_command(
        self,
        robot_pose: Tuple[float, float, float],
        trajectory: List[TrajectoryPoint],
        current_time: float,
    ) -> Optional[ControlCommand]:
        x, y, theta = robot_pose
        goal = trajectory[-1]
        if np.sqrt((goal.x - x) ** 2 + (goal.y - y) ** 2) < self.goal_tolerance:
            return ControlCommand(0.0, 0.0)

        traj_xs = np.array([pt.x for pt in trajectory])
        traj_ys = np.array([pt.y for pt in trajectory])
        dists = np.sqrt((traj_xs - x) ** 2 + (traj_ys - y) ** 2)
        closest = trajectory[int(np.argmin(dists))]

        desired = np.arctan2(closest.y - y, closest.x - x)
        err = np.arctan2(np.sin(desired - theta), np.cos(desired - theta))

        v = max(closest.velocity, 0.05)
        omega = self.kp * err
        return ControlCommand(
            np.clip(v, 0.0, self.max_linear_velocity),
            np.clip(omega, -self.max_angular_velocity, self.max_angular_velocity),
        )


# ---------------------------------------------------------------------------
# Progress-aware pure pursuit
# ---------------------------------------------------------------------------

class ProgressAwarePurePursuit:
    """
    Pure Pursuit with a monotonically advancing progress index.

    The standard controller searches all trajectory points every step to find
    the closest one, which can cause the robot to snap back to an earlier
    segment when the path self-intersects or the robot temporarily strays.
    This variant maintains _progress_index — a cursor that only advances —
    so the robot always looks forward regardless of its current position.
    """

    def __init__(self, lookahead_distance: float = 0.3,
                 max_linear_velocity: float = 0.22,
                 max_angular_velocity: float = 2.84,
                 goal_tolerance: float = GOAL_TOL):
        self.lookahead_distance = lookahead_distance
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.goal_tolerance = goal_tolerance
        self._progress_index: int = 0

    def reset(self) -> None:
        self._progress_index = 0

    def set_lookahead_distance(self, d: float) -> None:
        self.lookahead_distance = d

    def compute_control_command(
        self,
        robot_pose: Tuple[float, float, float],
        trajectory: List[TrajectoryPoint],
        current_time: float,
    ) -> Optional[ControlCommand]:
        if not trajectory:
            return None

        x, y, theta = robot_pose
        goal = trajectory[-1]
        if np.sqrt((goal.x - x) ** 2 + (goal.y - y) ** 2) < self.goal_tolerance:
            return ControlCommand(0.0, 0.0)

        # Advance progress index: nearest point from current progress onward
        traj_xs = np.array([pt.x for pt in trajectory[self._progress_index:]])
        traj_ys = np.array([pt.y for pt in trajectory[self._progress_index:]])
        dists = np.sqrt((traj_xs - x) ** 2 + (traj_ys - y) ** 2)
        self._progress_index += int(np.argmin(dists))  # never go back

        # First trajectory point at or beyond lookahead distance
        lookahead_pt: Optional[TrajectoryPoint] = None
        for i in range(self._progress_index, len(trajectory)):
            d = np.sqrt((trajectory[i].x - x) ** 2 + (trajectory[i].y - y) ** 2)
            if d >= self.lookahead_distance:
                lookahead_pt = trajectory[i]
                break
        if lookahead_pt is None:
            lookahead_pt = trajectory[-1]

        # Transform to robot frame and apply pure pursuit steering law
        dx = lookahead_pt.x - x
        dy = lookahead_pt.y - y
        gy = -np.sin(theta) * dx + np.cos(theta) * dy

        curvature = (2.0 * gy) / (self.lookahead_distance ** 2)
        v = max(lookahead_pt.velocity, 0.05)
        omega = curvature * v

        return ControlCommand(
            np.clip(v, 0.0, self.max_linear_velocity),
            np.clip(omega, -self.max_angular_velocity, self.max_angular_velocity),
        )


# ---------------------------------------------------------------------------
# Unicycle simulator
# ---------------------------------------------------------------------------

@dataclass
class SimResult:
    robot_path: List[Tuple[float, float]]
    cross_track_errors: List[float]
    final_error: float
    completed: bool
    steps: int

    @property
    def mean_cte(self) -> float:
        return float(np.mean(self.cross_track_errors)) if self.cross_track_errors else 0.0

    @property
    def max_cte(self) -> float:
        return float(np.max(self.cross_track_errors)) if self.cross_track_errors else 0.0


def simulate(
    controller,
    trajectory: List[TrajectoryPoint],
    x0: float = 0.0,
    y0: float = 0.0,
    theta0: float = 0.0,
    noise_std: float = 0.0,
) -> SimResult:
    """Simulate a unicycle robot tracking trajectory. noise_std adds Gaussian odometry noise."""
    traj_xs = np.array([pt.x for pt in trajectory])
    traj_ys = np.array([pt.y for pt in trajectory])

    if hasattr(controller, "reset"):
        controller.reset()

    x, y, theta = x0, y0, theta0
    robot_path = [(x, y)]
    cte_list: List[float] = []

    for step in range(MAX_STEPS):
        x_obs = x + np.random.normal(0.0, noise_std)
        y_obs = y + np.random.normal(0.0, noise_std)
        theta_obs = theta + np.random.normal(0.0, noise_std * 0.5)

        cmd = controller.compute_control_command((x_obs, y_obs, theta_obs), trajectory, step * DT)
        if cmd is None:
            break

        x += cmd.linear_velocity * np.cos(theta) * DT
        y += cmd.linear_velocity * np.sin(theta) * DT
        theta = np.arctan2(
            np.sin(theta + cmd.angular_velocity * DT),
            np.cos(theta + cmd.angular_velocity * DT),
        )

        robot_path.append((x, y))
        cte_list.append(float(np.min(np.sqrt((traj_xs - x) ** 2 + (traj_ys - y) ** 2))))

        if np.sqrt((trajectory[-1].x - x) ** 2 + (trajectory[-1].y - y) ** 2) < GOAL_TOL:
            break

    final_err = float(np.sqrt((trajectory[-1].x - x) ** 2 + (trajectory[-1].y - y) ** 2))
    return SimResult(robot_path, cte_list, final_err, final_err < GOAL_TOL, len(robot_path))


def _start_pose(waypoints: List[Tuple[float, float]]) -> Tuple[float, float, float]:
    x0, y0 = waypoints[0]
    theta0 = np.arctan2(waypoints[1][1] - waypoints[0][1], waypoints[1][0] - waypoints[0][0])
    return x0, y0, float(theta0)


# ---------------------------------------------------------------------------
# Experiment 1: controller comparison
# ---------------------------------------------------------------------------

def run_controller_comparison() -> List[dict]:
    print("Experiment 1: controller comparison")
    engine = TrajectoryEngine()

    def make_controllers():
        return {
            "Proportional":        ProportionalController(),
            "PurePursuit (std)":   PurePursuitController(lookahead_distance=0.3),
            "PurePursuit (prog)":  ProgressAwarePurePursuit(lookahead_distance=0.3),
        }

    n_paths = len(PATHS)
    n_ctrls = 3
    fig, axes = plt.subplots(n_paths, n_ctrls, figsize=(14, 10))

    rows: List[dict] = []
    for row_i, (path_name, waypoints) in enumerate(PATHS.items()):
        traj = engine.generate_trajectory(waypoints)
        ref_xs = [pt.x for pt in traj]
        ref_ys = [pt.y for pt in traj]
        x0, y0, theta0 = _start_pose(waypoints)

        for col_i, (ctrl_name, ctrl) in enumerate(make_controllers().items()):
            result = simulate(ctrl, traj, x0, y0, theta0)
            rows.append({
                "path":        path_name,
                "controller":  ctrl_name,
                "mean_cte":    f"{result.mean_cte:.4f}",
                "max_cte":     f"{result.max_cte:.4f}",
                "final_error": f"{result.final_error:.4f}",
                "completed":   result.completed,
                "steps":       result.steps,
            })

            ax = axes[row_i][col_i]
            rx = [p[0] for p in result.robot_path]
            ry = [p[1] for p in result.robot_path]
            ax.plot(ref_xs, ref_ys, "b--", lw=1.5, label="Reference")
            ax.plot(rx, ry, "r-", lw=1.5, label="Robot")
            ax.plot(*waypoints[0], "go", ms=7)
            ax.plot(*waypoints[-1], "rs", ms=7)
            status = "✓" if result.completed else "✗"
            ax.set_title(
                f"{path_name} | {ctrl_name}\nMCTE={result.mean_cte:.3f}m {status}",
                fontsize=8,
            )
            ax.set_aspect("equal")
            ax.grid(True, alpha=0.3)
            if row_i == 0 and col_i == 0:
                ax.legend(fontsize=7)

    plt.tight_layout()
    fig.savefig(RESULTS_DIR / "controller_comparison.png", dpi=120)
    plt.close(fig)

    with open(RESULTS_DIR / "controller_comparison.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)

    print(f"  → controller_comparison.png, controller_comparison.csv")
    return rows


# ---------------------------------------------------------------------------
# Experiment 2: lookahead sweep
# ---------------------------------------------------------------------------

def run_lookahead_sweep() -> List[dict]:
    print("Experiment 2: lookahead sweep")
    lookaheads = [0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.60, 0.80]
    waypoints = PATHS["curved"]
    traj = TrajectoryEngine().generate_trajectory(waypoints)
    x0, y0, theta0 = _start_pose(waypoints)

    std_means, std_maxes, prog_means, prog_maxes = [], [], [], []
    for ld in lookaheads:
        r_std = simulate(PurePursuitController(lookahead_distance=ld), traj, x0, y0, theta0)
        std_means.append(r_std.mean_cte)
        std_maxes.append(r_std.max_cte)

        r_prog = simulate(ProgressAwarePurePursuit(lookahead_distance=ld), traj, x0, y0, theta0)
        prog_means.append(r_prog.mean_cte)
        prog_maxes.append(r_prog.max_cte)

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, (std_v, prog_v, ylabel, title) in zip(axes, [
        (std_means, prog_means, "Mean CTE [m]",  "Mean CTE vs Lookahead"),
        (std_maxes, prog_maxes, "Max CTE [m]",   "Max CTE vs Lookahead"),
    ]):
        ax.plot(lookaheads, std_v,  "b-o", label="Standard PP")
        ax.plot(lookaheads, prog_v, "r-s", label="Progress PP")
        ax.set_xlabel("Lookahead distance [m]")
        ax.set_ylabel(ylabel)
        ax.set_title(title)
        ax.legend()
        ax.grid(True, alpha=0.3)

    plt.tight_layout()
    fig.savefig(RESULTS_DIR / "lookahead_sweep.png", dpi=120)
    plt.close(fig)

    rows = [
        {
            "lookahead":      ld,
            "std_mean_cte":   f"{std_means[i]:.4f}",
            "std_max_cte":    f"{std_maxes[i]:.4f}",
            "prog_mean_cte":  f"{prog_means[i]:.4f}",
            "prog_max_cte":   f"{prog_maxes[i]:.4f}",
        }
        for i, ld in enumerate(lookaheads)
    ]
    with open(RESULTS_DIR / "lookahead_sweep.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)

    print(f"  → lookahead_sweep.png, lookahead_sweep.csv")
    return rows


# ---------------------------------------------------------------------------
# Experiment 3: noise robustness sweep
# ---------------------------------------------------------------------------

def run_noise_sweep() -> List[dict]:
    print("Experiment 3: noise sweep")
    noise_levels = [0.000, 0.005, 0.010, 0.020, 0.030, 0.050, 0.075, 0.100]
    waypoints = PATHS["curved"]
    traj = TrajectoryEngine().generate_trajectory(waypoints)
    x0, y0, theta0 = _start_pose(waypoints)

    N_TRIALS = 5
    results: Dict[str, List[float]] = {
        "Proportional":       [],
        "PurePursuit (std)":  [],
        "PurePursuit (prog)": [],
    }

    for noise in noise_levels:
        trial_means: Dict[str, List[float]] = {k: [] for k in results}
        for seed in range(N_TRIALS):
            np.random.seed(seed)
            pairs = [
                ("Proportional",       ProportionalController()),
                ("PurePursuit (std)",  PurePursuitController(lookahead_distance=0.3)),
                ("PurePursuit (prog)", ProgressAwarePurePursuit(lookahead_distance=0.3)),
            ]
            for name, ctrl in pairs:
                r = simulate(ctrl, traj, x0, y0, theta0, noise_std=noise)
                trial_means[name].append(r.mean_cte)
        for k in results:
            results[k].append(float(np.mean(trial_means[k])))

    fig, ax = plt.subplots(figsize=(8, 5))
    colors = {"Proportional": "green", "PurePursuit (std)": "blue", "PurePursuit (prog)": "red"}
    for name, means in results.items():
        ax.plot(noise_levels, means, "-o", color=colors[name], label=name)
    ax.set_xlabel("Odometry noise std [m]")
    ax.set_ylabel("Mean CTE [m]")
    ax.set_title("Tracking Performance vs Odometry Noise (curved path, 5 trials)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    plt.tight_layout()
    fig.savefig(RESULTS_DIR / "noise_sweep.png", dpi=120)
    plt.close(fig)

    rows = []
    for i, noise in enumerate(noise_levels):
        row: dict = {"noise_std": noise}
        for name in results:
            row[f"{name.replace(' ', '_').replace('(', '').replace(')', '')}_mean_cte"] = (
                f"{results[name][i]:.4f}"
            )
        rows.append(row)
    with open(RESULTS_DIR / "noise_sweep.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)

    print(f"  → noise_sweep.png, noise_sweep.csv")
    return rows


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main() -> None:
    print(f"Saving results to: {RESULTS_DIR}\n")
    comparison = run_controller_comparison()
    lookahead  = run_lookahead_sweep()
    noise      = run_noise_sweep()

    with open(RESULTS_DIR / "summary.json", "w") as f:
        json.dump(
            {"controller_comparison": comparison, "lookahead_sweep": lookahead, "noise_sweep": noise},
            f, indent=2,
        )

    print("\n=== Controller Comparison Summary ===")
    print(f"{'Path':<10} {'Controller':<24} {'Mean CTE':>9} {'Max CTE':>9} {'Final':>8} {'OK':>4}")
    print("-" * 70)
    for row in comparison:
        ok = "YES" if row["completed"] else "NO"
        print(f"{row['path']:<10} {row['controller']:<24} {row['mean_cte']:>9} {row['max_cte']:>9} {row['final_error']:>8} {ok:>4}")

    print(f"\nAll results saved to {RESULTS_DIR}/")


if __name__ == "__main__":
    main()
