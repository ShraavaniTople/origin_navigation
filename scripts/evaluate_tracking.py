#!/usr/bin/env python3
"""
Evaluate path tracking performance across three controller families:
  - stop-and-turn  : rotate in place then drive forward, waypoint by waypoint
  - linear + PP    : linear-interpolated path + progress-aware pure pursuit
  - spline + PP    : cubic-spline path + progress-aware pure pursuit (best)

Experiments
-----------
  1. Baseline comparison on three reference paths
  2. Lookahead sensitivity sweep  (linear+PP vs spline+PP)
  3. Odometry noise robustness    (all three families)
  4. Per-step computation timing  (all three families)

Results saved to results/  (PNG plots + CSV tables + summary.json)
"""

import sys
import os
import time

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
from origin_navigation.libs.pure_pursuit_controller import ControlCommand


RESULTS_DIR = Path(__file__).resolve().parent.parent / "results"
RESULTS_DIR.mkdir(exist_ok=True)

DT = 0.05        # 20 Hz control loop [s]
MAX_STEPS = 5000
GOAL_TOL = 0.10  # [m]
MAX_V = 0.22     # TurtleBot3 Burger [m/s]
MAX_W = 2.84     # [rad/s]

np.random.seed(42)

PATHS = {
    "straight": [(0.0, 0.0), (3.0, 0.0)],
    "curved":   [(0.0, 0.0), (1.0, 2.0), (2.0, 0.0)],
    "s_curve":  [(0.0, 0.0), (1.0, 0.8), (2.0, 0.0), (3.0, -0.8), (4.0, 0.0)],
}


# ---------------------------------------------------------------------------
# Trajectory engines
# ---------------------------------------------------------------------------

class LinearTrajectoryEngine(TrajectoryEngine):
    """TrajectoryEngine with linear interpolation instead of cubic splines."""

    def _smooth_path_cubic_spline(
        self, waypoints: List[Tuple[float, float]]
    ) -> List[Tuple[float, float]]:
        path: List[Tuple[float, float]] = []
        for i in range(len(waypoints) - 1):
            x0, y0 = waypoints[i]
            x1, y1 = waypoints[i + 1]
            seg_len = np.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2)
            n = max(2, int(seg_len / self.sampling_resolution))
            for j in range(n):
                t = j / n
                path.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
        path.append(waypoints[-1])
        return path


# ---------------------------------------------------------------------------
# Controllers
# ---------------------------------------------------------------------------

class StopAndTurnController:
    """
    Classic two-phase controller: rotate in place to face the next waypoint,
    then drive straight to it.  Repeats for each waypoint in sequence.

    This is the simplest possible baseline — no path smoothing, no lookahead.
    """

    HEADING_TOL = 0.08  # rad (~5°) — switch from turning to driving

    def __init__(self, waypoints: List[Tuple[float, float]],
                 max_linear_velocity: float = MAX_V * 0.5,
                 max_angular_velocity: float = MAX_W,
                 goal_tolerance: float = GOAL_TOL):
        self._waypoints = waypoints
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.goal_tolerance = goal_tolerance
        self._wp_idx: int = 1

    def reset(self) -> None:
        self._wp_idx = 1

    def compute_control_command(
        self,
        robot_pose: Tuple[float, float, float],
        trajectory: List[TrajectoryPoint],
        current_time: float,
    ) -> Optional[ControlCommand]:
        x, y, theta = robot_pose

        # Advance waypoint index when close enough
        while self._wp_idx < len(self._waypoints):
            tx, ty = self._waypoints[self._wp_idx]
            if np.sqrt((tx - x) ** 2 + (ty - y) ** 2) >= self.goal_tolerance:
                break
            self._wp_idx += 1

        if self._wp_idx >= len(self._waypoints):
            return ControlCommand(0.0, 0.0)

        tx, ty = self._waypoints[self._wp_idx]
        desired = np.arctan2(ty - y, tx - x)
        err = np.arctan2(np.sin(desired - theta), np.cos(desired - theta))

        if abs(err) > self.HEADING_TOL:
            # Phase 1: turn in place
            omega = np.clip(2.5 * err, -self.max_angular_velocity, self.max_angular_velocity)
            return ControlCommand(0.0, omega)
        else:
            # Phase 2: drive forward
            return ControlCommand(self.max_linear_velocity, 0.0)


class ProgressAwarePurePursuit:
    """
    Pure Pursuit with a monotonically advancing progress index.

    Maintains _progress_index — a cursor that only moves forward — so the
    robot never snaps back to an earlier path segment, even when the path
    self-intersects or the robot temporarily strays.
    """

    def __init__(self, lookahead_distance: float = 0.3,
                 max_linear_velocity: float = MAX_V,
                 max_angular_velocity: float = MAX_W,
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

        # Advance progress index (never go back)
        sub = trajectory[self._progress_index:]
        traj_xs = np.array([pt.x for pt in sub])
        traj_ys = np.array([pt.y for pt in sub])
        self._progress_index += int(
            np.argmin(np.sqrt((traj_xs - x) ** 2 + (traj_ys - y) ** 2))
        )

        # Find first point at or beyond lookahead distance
        lookahead_pt: Optional[TrajectoryPoint] = None
        for i in range(self._progress_index, len(trajectory)):
            if np.sqrt((trajectory[i].x - x) ** 2 + (trajectory[i].y - y) ** 2) >= self.lookahead_distance:
                lookahead_pt = trajectory[i]
                break
        if lookahead_pt is None:
            lookahead_pt = trajectory[-1]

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
    x0: float = 0.0, y0: float = 0.0, theta0: float = 0.0,
    noise_std: float = 0.0,
) -> SimResult:
    """Simulate unicycle robot tracking trajectory. noise_std: Gaussian odometry noise [m]."""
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

    final_err = float(
        np.sqrt((trajectory[-1].x - x) ** 2 + (trajectory[-1].y - y) ** 2)
    )
    return SimResult(robot_path, cte_list, final_err, final_err < GOAL_TOL, len(robot_path))


def _start_pose(wps: List[Tuple[float, float]]) -> Tuple[float, float, float]:
    x0, y0 = wps[0]
    theta0 = float(np.arctan2(wps[1][1] - wps[0][1], wps[1][0] - wps[0][0]))
    return x0, y0, theta0


def _make_controllers(waypoints: List[Tuple[float, float]], ld: float = 0.3) -> Dict:
    return {
        "stop-and-turn":  StopAndTurnController(waypoints),
        "linear+PP":      ProgressAwarePurePursuit(lookahead_distance=ld),
        "spline+PP":      ProgressAwarePurePursuit(lookahead_distance=ld),
    }


# ---------------------------------------------------------------------------
# Experiment 1: baseline comparison
# ---------------------------------------------------------------------------

def run_baseline_comparison() -> List[dict]:
    print("Experiment 1: baseline comparison")
    spline_engine = TrajectoryEngine()
    linear_engine = LinearTrajectoryEngine()

    n_paths, n_ctrls = len(PATHS), 3
    fig, axes = plt.subplots(n_paths, n_ctrls, figsize=(14, 10))

    rows: List[dict] = []
    for row_i, (path_name, waypoints) in enumerate(PATHS.items()):
        spline_traj = spline_engine.generate_trajectory(waypoints)
        linear_traj = linear_engine.generate_trajectory(waypoints)
        x0, y0, theta0 = _start_pose(waypoints)

        # Each controller gets the trajectory appropriate to its type
        entries = [
            ("stop-and-turn", StopAndTurnController(waypoints), spline_traj),
            ("linear+PP",     ProgressAwarePurePursuit(),        linear_traj),
            ("spline+PP",     ProgressAwarePurePursuit(),        spline_traj),
        ]

        for col_i, (ctrl_name, ctrl, traj) in enumerate(entries):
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
            ref_xs = [pt.x for pt in traj]
            ref_ys = [pt.y for pt in traj]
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
    fig.savefig(RESULTS_DIR / "baseline_comparison.png", dpi=120)
    plt.close(fig)

    with open(RESULTS_DIR / "baseline_comparison.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)

    print("  → baseline_comparison.png, baseline_comparison.csv")
    return rows


# ---------------------------------------------------------------------------
# Experiment 2: lookahead sweep
# ---------------------------------------------------------------------------

def run_lookahead_sweep() -> List[dict]:
    print("Experiment 2: lookahead sweep")
    lookaheads = [0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.60, 0.80]
    waypoints = PATHS["curved"]
    x0, y0, theta0 = _start_pose(waypoints)
    spline_traj = TrajectoryEngine().generate_trajectory(waypoints)
    linear_traj = LinearTrajectoryEngine().generate_trajectory(waypoints)

    lin_means, lin_maxes, spl_means, spl_maxes = [], [], [], []
    for ld in lookaheads:
        r_lin = simulate(ProgressAwarePurePursuit(lookahead_distance=ld), linear_traj, x0, y0, theta0)
        lin_means.append(r_lin.mean_cte)
        lin_maxes.append(r_lin.max_cte)
        r_spl = simulate(ProgressAwarePurePursuit(lookahead_distance=ld), spline_traj, x0, y0, theta0)
        spl_means.append(r_spl.mean_cte)
        spl_maxes.append(r_spl.max_cte)

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, (lin_v, spl_v, ylabel, title) in zip(axes, [
        (lin_means, spl_means, "Mean CTE [m]", "Mean CTE vs Lookahead"),
        (lin_maxes, spl_maxes, "Max CTE [m]",  "Max CTE vs Lookahead"),
    ]):
        ax.plot(lookaheads, lin_v, "g-^", label="linear+PP")
        ax.plot(lookaheads, spl_v, "r-s", label="spline+PP")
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
            "lookahead":     ld,
            "linear_mean":   f"{lin_means[i]:.4f}",
            "linear_max":    f"{lin_maxes[i]:.4f}",
            "spline_mean":   f"{spl_means[i]:.4f}",
            "spline_max":    f"{spl_maxes[i]:.4f}",
        }
        for i, ld in enumerate(lookaheads)
    ]
    with open(RESULTS_DIR / "lookahead_sweep.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    print("  → lookahead_sweep.png, lookahead_sweep.csv")
    return rows


# ---------------------------------------------------------------------------
# Experiment 3: noise robustness
# ---------------------------------------------------------------------------

def run_noise_sweep() -> List[dict]:
    print("Experiment 3: noise sweep")
    noise_levels = [0.000, 0.005, 0.010, 0.020, 0.030, 0.050, 0.075, 0.100]
    waypoints = PATHS["curved"]
    x0, y0, theta0 = _start_pose(waypoints)
    spline_traj = TrajectoryEngine().generate_trajectory(waypoints)
    linear_traj = LinearTrajectoryEngine().generate_trajectory(waypoints)

    N_TRIALS = 5
    results: Dict[str, List[float]] = {
        "stop-and-turn": [],
        "linear+PP":     [],
        "spline+PP":     [],
    }

    for noise in noise_levels:
        trial_means: Dict[str, List[float]] = {k: [] for k in results}
        for seed in range(N_TRIALS):
            np.random.seed(seed)
            pairs = [
                ("stop-and-turn", StopAndTurnController(waypoints), spline_traj),
                ("linear+PP",     ProgressAwarePurePursuit(),        linear_traj),
                ("spline+PP",     ProgressAwarePurePursuit(),        spline_traj),
            ]
            for name, ctrl, traj in pairs:
                r = simulate(ctrl, traj, x0, y0, theta0, noise_std=noise)
                trial_means[name].append(r.mean_cte)
        for k in results:
            results[k].append(float(np.mean(trial_means[k])))

    colors = {"stop-and-turn": "blue", "linear+PP": "green", "spline+PP": "red"}
    fig, ax = plt.subplots(figsize=(8, 5))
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
        rows.append({
            "noise_std":          noise,
            "stop_and_turn_mean": f"{results['stop-and-turn'][i]:.4f}",
            "linear_PP_mean":     f"{results['linear+PP'][i]:.4f}",
            "spline_PP_mean":     f"{results['spline+PP'][i]:.4f}",
        })
    with open(RESULTS_DIR / "noise_sweep.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    print("  → noise_sweep.png, noise_sweep.csv")
    return rows


# ---------------------------------------------------------------------------
# Experiment 4: computation timing
# ---------------------------------------------------------------------------

def run_timing_experiment() -> List[dict]:
    """Time per-step compute_control_command for each controller family."""
    print("Experiment 4: timing")
    N_TIMING = 500
    waypoints = PATHS["curved"]
    x0, y0, theta0 = _start_pose(waypoints)
    spline_traj = TrajectoryEngine().generate_trajectory(waypoints)
    linear_traj = LinearTrajectoryEngine().generate_trajectory(waypoints)

    entries = [
        ("stop-and-turn", StopAndTurnController(waypoints), spline_traj),
        ("linear+PP",     ProgressAwarePurePursuit(),        linear_traj),
        ("spline+PP",     ProgressAwarePurePursuit(),        spline_traj),
    ]

    rows: List[dict] = []
    fig, ax = plt.subplots(figsize=(7, 4))
    names, means_us, stds_us = [], [], []

    for name, ctrl, traj in entries:
        ctrl.reset() if hasattr(ctrl, "reset") else None
        x, y, theta = x0, y0, theta0
        times: List[float] = []

        for step in range(N_TIMING):
            t0 = time.perf_counter()
            cmd = ctrl.compute_control_command((x, y, theta), traj, step * DT)
            times.append((time.perf_counter() - t0) * 1e6)  # → µs

            if cmd is None:
                break
            x += cmd.linear_velocity * np.cos(theta) * DT
            y += cmd.linear_velocity * np.sin(theta) * DT
            theta = np.arctan2(
                np.sin(theta + cmd.angular_velocity * DT),
                np.cos(theta + cmd.angular_velocity * DT),
            )

        mean_us = float(np.mean(times))
        std_us  = float(np.std(times))
        names.append(name)
        means_us.append(mean_us)
        stds_us.append(std_us)
        rows.append({
            "controller":  name,
            "n_calls":     len(times),
            "mean_us":     f"{mean_us:.2f}",
            "std_us":      f"{std_us:.2f}",
            "min_us":      f"{min(times):.2f}",
            "max_us":      f"{max(times):.2f}",
        })

    colors = ["blue", "green", "red"]
    ax.bar(names, means_us, yerr=stds_us, color=colors, alpha=0.7, capsize=5)
    ax.set_ylabel("Time per step [µs]")
    ax.set_title(f"Per-step Computation Time ({N_TIMING} calls, curved path)")
    ax.grid(True, axis="y", alpha=0.3)
    plt.tight_layout()
    fig.savefig(RESULTS_DIR / "timing.png", dpi=120)
    plt.close(fig)

    with open(RESULTS_DIR / "timing.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    print("  → timing.png, timing.csv")
    return rows


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main() -> None:
    print(f"Saving results to: {RESULTS_DIR}\n")
    comparison = run_baseline_comparison()
    lookahead  = run_lookahead_sweep()
    noise      = run_noise_sweep()
    timing     = run_timing_experiment()

    with open(RESULTS_DIR / "summary.json", "w") as f:
        json.dump(
            {
                "baseline_comparison": comparison,
                "lookahead_sweep":     lookahead,
                "noise_sweep":         noise,
                "timing":              timing,
            },
            f, indent=2,
        )

    print("\n=== Baseline Comparison Summary ===")
    print(f"{'Path':<10} {'Controller':<16} {'Mean CTE':>9} {'Max CTE':>9} {'Final':>8} {'OK':>4}")
    print("-" * 62)
    for row in comparison:
        ok = "YES" if row["completed"] else "NO"
        print(
            f"{row['path']:<10} {row['controller']:<16} "
            f"{row['mean_cte']:>9} {row['max_cte']:>9} {row['final_error']:>8} {ok:>4}"
        )

    print("\n=== Timing (µs / step) ===")
    print(f"{'Controller':<16} {'Mean':>8} {'Std':>8}")
    print("-" * 36)
    for row in timing:
        print(f"{row['controller']:<16} {row['mean_us']:>8} {row['std_us']:>8}")

    print(f"\nAll results saved to {RESULTS_DIR}/")


if __name__ == "__main__":
    main()
