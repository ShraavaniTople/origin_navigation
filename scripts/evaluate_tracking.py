#!/usr/bin/env python3
"""
evaluate_tracking.py - Quantitative evaluation of Origin Navigation.

Runs the project's own TrajectoryEngine and PurePursuitController on a
kinematic differential-drive (unicycle) robot model. No ROS2 / Gazebo needed.

Usage (from the repository root):
    python scripts/evaluate_tracking.py

Outputs go to ./results/ :
    results.json            all numbers
    table_main.csv          Experiment 1 (method comparison)
    table_lookahead.csv     Experiment 2 (lookahead sweep)
    table_noise.csv         Experiment 3 (noise robustness, 20 seeds)
    table_timing.csv        Experiment 4 (computation time)
    fig_paths.png           tracked paths
    fig_commands.png        v(t), w(t) for spline+PP vs stop-and-turn
    fig_lookahead.png       lookahead trade-off
    fig_stall.png           original vs progress-aware controller near the goal
"""

import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from origin_navigation.libs.trajectory_engine import TrajectoryEngine, TrajectoryPoint  # noqa: E402
from origin_navigation.libs.pure_pursuit_controller import (  # noqa: E402
    ControlCommand,
    PurePursuitController,
)

# --------------------------------------------------------------------------
# Robot / controller constants (same defaults as trajectory_node.py)
# --------------------------------------------------------------------------
V_MAX = 0.22          # m/s   TurtleBot3 Burger
W_MAX = 2.84          # rad/s TurtleBot3 Burger
A_MAX = 0.1           # m/s^2
LOOKAHEAD = 0.3       # m
GOAL_TOL = 0.1        # m
RES = 0.05            # m     spline sampling resolution
CONTROL_DT = 0.1      # s     10 Hz control loop (control_rate in the node)
SUBSTEPS = 10         # integration sub-steps per control step
STALL_TIME = 3.0      # s     robot "stalled" if stationary this long away from goal

OUT_DIR = "results"

# --------------------------------------------------------------------------
# Test paths
# --------------------------------------------------------------------------
_t8 = np.linspace(0, 2 * np.pi, 16)
PATHS = {
    "arch": [(0.0, 0.0), (1.0, 2.0), (2.0, 0.0)],
    "square": [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)],
    "figure8": [(float(a), float(b)) for a, b in zip(np.sin(_t8), np.sin(_t8) * np.cos(_t8))],
}


# --------------------------------------------------------------------------
# Controllers
# --------------------------------------------------------------------------
class ProgressAwarePurePursuit(PurePursuitController):
    """
    Pure Pursuit with three changes to the original controller:
      1. Monotonic progress index: the closest point is searched only in a
         forward window from the previous index (no jumps on closed or
         self-intersecting paths).
      2. Progress-gated goal check: "goal reached" is only accepted once the
         remaining arc length is shorter than the lookahead distance
         (closed paths no longer terminate at t = 0).
      3. Speed is read from the progress point (not the lookahead point), so
         the trapezoidal acceleration ramp is respected; the braking ramp is
         shifted so the robot slows to v_min at the goal-tolerance boundary;
         a minimum velocity v_min keeps the robot moving at the start and
         near the goal; and
         curvature computed with the actual distance d to the target point
         (kappa = 2*y / d^2), so the robot reaches the goal instead of
         stopping one lookahead distance short.
    """

    def __init__(self, *args, v_min=0.05, window_m=0.5, a_max=A_MAX, **kwargs):
        super().__init__(*args, **kwargs)
        self.v_min = v_min
        self.a_max = a_max
        self.window_m = window_m
        self._traj_id = None
        self._idx = 0
        self._s = None

    def _prepare(self, trajectory):
        if id(trajectory) != self._traj_id:
            xy = np.array([(p.x, p.y) for p in trajectory])
            seg = np.hypot(*np.diff(xy, axis=0).T)
            self._s = np.concatenate(([0.0], np.cumsum(seg)))
            self._xy = xy
            self._vel = np.array([p.velocity for p in trajectory])
            self._idx = 0
            self._traj_id = id(trajectory)

    def compute_control_command(self, robot_pose, trajectory, current_time):
        if not trajectory:
            raise ValueError("Cannot compute control for an empty trajectory")
        self._prepare(trajectory)
        rx, ry, _ = robot_pose
        n = len(trajectory)

        # 1. forward-window closest point
        end = int(np.searchsorted(self._s, self._s[self._idx] + self.window_m)) + 1
        end = min(max(end, self._idx + 2), n)
        d = np.hypot(self._xy[self._idx:end, 0] - rx, self._xy[self._idx:end, 1] - ry)
        self._idx += int(np.argmin(d))

        # 2. progress-gated goal check
        goal = trajectory[-1]
        dist_goal = float(np.hypot(goal.x - rx, goal.y - ry))
        remaining = self._s[-1] - self._s[self._idx]
        if remaining < self.lookahead_distance and dist_goal < self.goal_tolerance:
            return ControlCommand(0.0, 0.0)

        # lookahead point: first point ahead of the progress index at >= L
        target = trajectory[-1]
        for i in range(self._idx, n):
            if np.hypot(self._xy[i, 0] - rx, self._xy[i, 1] - ry) >= self.lookahead_distance:
                target = trajectory[i]
                break

        gx, gy = self._transform_to_robot_frame((target.x, target.y), robot_pose)
        d2 = max(gx * gx + gy * gy, 1e-6)
        curvature = 2.0 * gy / d2

        # 3. speed from the robot's current progress point (respects the
        #    trapezoidal profile), with a minimum approach velocity
        # robot's arc-length position: progress point + projection on next segment
        s_r = self._s[self._idx]
        if self._idx + 1 < n:
            seg = self._xy[self._idx + 1] - self._xy[self._idx]
            L2 = float(seg @ seg)
            if L2 > 1e-12:
                u = float(np.clip((np.array([rx, ry]) - self._xy[self._idx]) @ seg / L2, 0, 1))
                s_r += u * np.sqrt(L2)
        v_plan = float(np.interp(s_r, self._s, self._vel))
        v_brake = np.sqrt(2 * self.a_max * max(self._s[-1] - s_r - self.goal_tolerance, 0.0))
        v = max(min(v_plan, v_brake), self.v_min)
        v = float(np.clip(v, 0.0, self.max_linear_velocity))
        w = float(np.clip(curvature * v, -self.max_angular_velocity, self.max_angular_velocity))
        return ControlCommand(v, w)


class StopAndTurn:
    """Baseline: rotate in place to face the next waypoint, then drive straight."""

    def __init__(self, waypoints, v_max=V_MAX, a_max=A_MAX, w_max=W_MAX, k_heading=2.0,
                 heading_tol=0.03, pos_tol=0.03):
        self.wps = waypoints
        self.v_max, self.a_max, self.w_max = v_max, a_max, w_max
        self.k = k_heading
        self.heading_tol, self.pos_tol = heading_tol, pos_tol
        self.i = 1
        self.mode = "turn"
        self.v_prev = 0.0

    def compute(self, pose):
        if self.i >= len(self.wps):
            return ControlCommand(0.0, 0.0)
        x, y, th = pose
        tx, ty = self.wps[self.i]
        dist = np.hypot(tx - x, ty - y)
        err = _wrap(np.arctan2(ty - y, tx - x) - th)
        if self.mode == "turn":
            if abs(err) < self.heading_tol:
                self.mode = "drive"
            else:
                self.v_prev = 0.0
                return ControlCommand(0.0, float(np.clip(self.k * err, -self.w_max, self.w_max)))
        # drive
        if dist < self.pos_tol:
            self.i += 1
            self.mode = "turn"
            self.v_prev = 0.0
            return ControlCommand(0.0, 0.0)
        v = min(self.v_max, np.sqrt(2 * self.a_max * dist), self.v_prev + self.a_max * CONTROL_DT)
        v = max(v, 0.02)
        self.v_prev = v
        w = float(np.clip(self.k * err, -self.w_max, self.w_max)) if dist > 0.05 else 0.0
        return ControlCommand(float(v), w)


class LinearEngine(TrajectoryEngine):
    """Ablation: same velocity profile, but straight-line (C0) interpolation instead of splines."""

    def _smooth_path_cubic_spline(self, waypoints):
        pts = np.array(waypoints, dtype=float)
        out = [tuple(pts[0])]
        for a, b in zip(pts[:-1], pts[1:]):
            n = max(int(np.hypot(*(b - a)) / self.sampling_resolution), 1)
            for k in range(1, n + 1):
                out.append(tuple(a + (b - a) * k / n))
        return out


# --------------------------------------------------------------------------
# Simulation
# --------------------------------------------------------------------------
def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def simulate(step_fn, start_pose, goal_xy, t_max, rng=None, pose_noise=(0.0, 0.0),
             act_noise=0.0):
    """
    Closed-loop kinematic simulation.
    step_fn(measured_pose, t) -> ControlCommand
    Returns dict of arrays: t, x, y, th, v, w and final status.
    """
    x, y, th = start_pose
    log = {k: [] for k in ("t", "x", "y", "th", "v", "w")}
    t = 0.0
    still = 0.0
    traveled = 0.0
    status = "timeout"
    while t <= t_max:
        meas = (x, y, th)
        if rng is not None and pose_noise[0] > 0:
            meas = (x + rng.normal(0, pose_noise[0]), y + rng.normal(0, pose_noise[0]),
                    th + rng.normal(0, pose_noise[1]))
        cmd = step_fn(meas, t)
        v, w = cmd.linear_velocity, cmd.angular_velocity
        for k, val in zip(("t", "x", "y", "th", "v", "w"), (t, x, y, th, v, w)):
            log[k].append(val)
        if rng is not None and act_noise > 0:
            v *= 1 + rng.normal(0, act_noise)
            w *= 1 + rng.normal(0, act_noise)
        dt = CONTROL_DT / SUBSTEPS
        for _ in range(SUBSTEPS):
            x += v * np.cos(th) * dt
            y += v * np.sin(th) * dt
            th = _wrap(th + w * dt)
            traveled += abs(v) * dt
        t += CONTROL_DT
        dist_goal = np.hypot(goal_xy[0] - x, goal_xy[1] - y)
        if abs(cmd.linear_velocity) < 1e-4 and abs(cmd.angular_velocity) < 1e-4:
            still += CONTROL_DT
            if traveled < 0.01 and still >= 1.0:
                status = "no_motion"
                break
            if t > 1.0 and dist_goal < GOAL_TOL and still >= CONTROL_DT:
                status = "goal"
                break
            if still >= STALL_TIME:
                status = "stalled"
                break
        else:
            still = 0.0
    out = {k: np.array(v) for k, v in log.items()}
    out["status"] = status
    out["final"] = (x, y, th)
    return out


def cross_track(xs, ys, ref):
    """Distance from each robot position to the reference polyline."""
    a = ref[:-1][None, :, :]
    b = ref[1:][None, :, :]
    p = np.stack([xs, ys], axis=1)[:, None, :]
    ab = b - a
    tt = np.clip(np.sum((p - a) * ab, axis=2) / np.maximum(np.sum(ab * ab, axis=2), 1e-12), 0, 1)
    proj = a + tt[..., None] * ab
    return np.min(np.linalg.norm(p - proj, axis=2), axis=1)


def metrics(sim, ref, goal_xy):
    cte = cross_track(sim["x"], sim["y"], ref)
    w = sim["w"]
    v = sim["v"]
    alpha = np.diff(w) / CONTROL_DT if len(w) > 1 else np.array([0.0])
    acc = np.diff(np.concatenate(([0.0], v))) / CONTROL_DT
    moving = v > 0.01
    stops = int(np.sum(moving[:-1] & ~moving[1:]))
    fx, fy, _ = sim["final"]
    return {
        "status": sim["status"],
        "time_s": round(float(sim["t"][-1]), 2),
        "goal_error_m": round(float(np.hypot(goal_xy[0] - fx, goal_xy[1] - fy)), 4),
        "cte_mean_m": round(float(np.mean(cte)), 4),
        "cte_rms_m": round(float(np.sqrt(np.mean(cte ** 2))), 4),
        "cte_max_m": round(float(np.max(cte)), 4),
        "peak_w_rads": round(float(np.max(np.abs(w))), 3),
        "peak_lin_acc_ms2": round(float(np.max(np.abs(acc))), 3),
        "peak_lat_acc_ms2": round(float(np.max(np.abs(v * w))), 4),
        "rms_ang_acc_rads2": round(float(np.sqrt(np.mean(alpha ** 2))), 3),
        "stops": stops,
    }


def start_heading(points):
    (x0, y0), (x1, y1) = points[0], points[1]
    return float(np.arctan2(y1 - y0, x1 - x0))


def run_pp(waypoints, controller_cls, engine_cls=TrajectoryEngine, lookahead=LOOKAHEAD,
           heading=None, rng=None, pose_noise=(0.0, 0.0), act_noise=0.0):
    eng = engine_cls(max_velocity=V_MAX, max_acceleration=A_MAX, sampling_resolution=RES)
    traj = eng.generate_trajectory(waypoints)
    ctrl = controller_cls(lookahead_distance=lookahead, max_linear_velocity=V_MAX,
                          max_angular_velocity=W_MAX, goal_tolerance=GOAL_TOL)
    ref = np.array([(p.x, p.y) for p in traj])
    if heading is None:
        heading = start_heading(ref)
    goal = (traj[-1].x, traj[-1].y)
    sim = simulate(lambda pose, t: ctrl.compute_control_command(pose, traj, t),
                   (ref[0, 0], ref[0, 1], heading), goal,
                   t_max=2 * eng.get_trajectory_duration() + 30, rng=rng,
                   pose_noise=pose_noise, act_noise=act_noise)
    sim["ref"] = ref
    sim["duration_plan"] = eng.get_trajectory_duration()
    return sim, metrics(sim, ref, goal)


def run_stop_turn(waypoints, heading=None, rng=None, pose_noise=(0.0, 0.0), act_noise=0.0):
    ctrl = StopAndTurn(waypoints)
    ref = LinearEngine(sampling_resolution=0.01)._smooth_path_cubic_spline(waypoints)
    ref = np.array(ref)
    if heading is None:
        heading = start_heading(ref)
    goal = waypoints[-1]
    sim = simulate(lambda pose, t: ctrl.compute(pose), (waypoints[0][0], waypoints[0][1], heading),
                   goal, t_max=200, rng=rng, pose_noise=pose_noise, act_noise=act_noise)
    sim["ref"] = ref
    return sim, metrics(sim, ref, goal)


def spline_heading(waypoints):
    eng = TrajectoryEngine(sampling_resolution=RES)
    traj = eng.generate_trajectory(waypoints)
    return start_heading([(p.x, p.y) for p in traj])


# --------------------------------------------------------------------------
# Experiments
# --------------------------------------------------------------------------
METHODS = {
    "Stop-and-turn": lambda wps, h, **kw: run_stop_turn(wps, heading=h, **kw),
    "Linear + PP (progress-aware)": lambda wps, h, **kw: run_pp(
        wps, ProgressAwarePurePursuit, LinearEngine, heading=h, **kw),
    "Spline + PP (original)": lambda wps, h, **kw: run_pp(
        wps, PurePursuitController, heading=h, **kw),
    "Spline + PP (progress-aware)": lambda wps, h, **kw: run_pp(
        wps, ProgressAwarePurePursuit, heading=h, **kw),
}


def exp0_reproduce():
    """Original controller, robot starting at heading 0 (as in the Gazebo screenshot)."""
    sim, m = run_pp(PATHS["arch"], PurePursuitController, heading=0.0)
    fx, fy, fth = sim["final"]
    m["final_pose"] = [round(fx, 3), round(fy, 3), round(float(np.degrees(fth)), 1)]
    m["planned_duration_s"] = round(sim["duration_plan"], 2)
    return m


def exp1_main():
    rows, sims = [], {}
    for pname, wps in PATHS.items():
        h = spline_heading(wps)
        for mname, fn in METHODS.items():
            sim, m = fn(wps, h)
            rows.append({"path": pname, "method": mname, **m})
            sims[(pname, mname)] = sim
    return rows, sims


def exp2_lookahead():
    rows = []
    for pname in ("arch", "figure8"):
        wps = PATHS[pname]
        h = spline_heading(wps)
        for L in (0.15, 0.20, 0.25, 0.30, 0.40, 0.50):
            _, m = run_pp(wps, ProgressAwarePurePursuit, lookahead=L, heading=h)
            rows.append({"path": pname, "lookahead_m": L, **m})
    return rows


def exp3_noise(n_seeds=20, pose_noise=(0.02, 0.02), act_noise=0.05):
    rows = []
    for pname in ("arch", "square"):
        wps = PATHS[pname]
        h = spline_heading(wps)
        for mname in ("Stop-and-turn", "Linear + PP (progress-aware)", "Spline + PP (progress-aware)"):
            res = []
            for seed in range(n_seeds):
                rng = np.random.default_rng(seed)
                _, m = METHODS[mname](wps, h, rng=rng, pose_noise=pose_noise, act_noise=act_noise)
                res.append(m)
            succ = [r["status"] == "goal" for r in res]

            def ms(key):
                vals = np.array([r[key] for r in res], dtype=float)
                return round(float(vals.mean()), 4), round(float(vals.std()), 4)

            rows.append({
                "path": pname, "method": mname, "seeds": n_seeds,
                "success_rate": round(float(np.mean(succ)), 3),
                "cte_mean_m": ms("cte_mean_m"), "cte_max_m": ms("cte_max_m"),
                "goal_error_m": ms("goal_error_m"), "time_s": ms("time_s"),
                "rms_ang_acc_rads2": ms("rms_ang_acc_rads2"),
            })
    return rows


def exp4_timing(repeats=200):
    wps = PATHS["figure8"]
    eng = TrajectoryEngine(max_velocity=V_MAX, max_acceleration=A_MAX, sampling_resolution=RES)
    t0 = time.perf_counter()
    for _ in range(repeats):
        traj = eng.generate_trajectory(wps)
    gen_ms = (time.perf_counter() - t0) / repeats * 1000
    rows = [{"operation": "trajectory generation (figure8, %d pts)" % len(traj),
             "mean_ms": round(gen_ms, 3)}]
    pose = (traj[40].x, traj[40].y, 0.3)
    for name, cls in (("PP step (original)", PurePursuitController),
                      ("PP step (progress-aware)", ProgressAwarePurePursuit)):
        c = cls(lookahead_distance=LOOKAHEAD)
        c.compute_control_command(pose, traj, 0.0)
        t0 = time.perf_counter()
        for _ in range(repeats * 5):
            c.compute_control_command(pose, traj, 0.0)
        rows.append({"operation": name, "mean_ms": round((time.perf_counter() - t0) / (repeats * 5) * 1000, 4)})
    return rows


# --------------------------------------------------------------------------
# Output
# --------------------------------------------------------------------------
def write_csv(path, rows):
    import csv
    keys = list(rows[0].keys())
    with open(path, "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=keys)
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{r[k][0]} ± {r[k][1]}" if isinstance(r[k], tuple) else r[k]) for k in keys})


def make_figures(sims, lookahead_rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 9, "font.family": "serif"})

    # Fig: tracked paths
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.4))
    for ax, pname in zip(axes, PATHS):
        wps = np.array(PATHS[pname])
        prop = sims[(pname, "Spline + PP (progress-aware)")]
        st = sims[(pname, "Stop-and-turn")]
        ax.plot(prop["ref"][:, 0], prop["ref"][:, 1], "--", color="0.55", lw=1.2, label="Spline reference")
        ax.plot(st["x"], st["y"], color="tab:orange", lw=1.2, label="Stop-and-turn")
        ax.plot(prop["x"], prop["y"], color="tab:blue", lw=1.6, label="Spline + PP (proposed)")
        ax.plot(wps[:, 0], wps[:, 1], "ko", ms=3.5, label="Waypoints")
        ax.set_title(pname)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_xlabel("x (m)")
    axes[0].set_ylabel("y (m)")
    axes[0].legend(loc="lower center", fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "fig_paths.png"), dpi=300)
    plt.close(fig)

    # Fig: commands on the square path
    fig, axes = plt.subplots(2, 1, figsize=(6.5, 4), sharex=True)
    for name, col in (("Stop-and-turn", "tab:orange"), ("Spline + PP (progress-aware)", "tab:blue")):
        s = sims[("square", name)]
        axes[0].plot(s["t"], s["v"], color=col, label=name)
        axes[1].plot(s["t"], s["w"], color=col, label=name)
    axes[0].set_ylabel("v (m/s)")
    axes[1].set_ylabel("ω (rad/s)")
    axes[1].set_xlabel("time (s)")
    axes[0].legend(fontsize=7)
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "fig_commands.png"), dpi=300)
    plt.close(fig)

    # Fig: lookahead trade-off
    fig, ax1 = plt.subplots(figsize=(5.5, 3.2))
    for pname, mk in (("arch", "o"), ("figure8", "s")):
        r = [x for x in lookahead_rows if x["path"] == pname]
        Ls = [x["lookahead_m"] for x in r]
        ax1.plot(Ls, [x["cte_mean_m"] * 100 for x in r], "-" + mk, color="tab:blue",
                 label=f"mean CTE ({pname})")
    ax2 = ax1.twinx()
    for pname, mk in (("arch", "o"), ("figure8", "s")):
        r = [x for x in lookahead_rows if x["path"] == pname]
        Ls = [x["lookahead_m"] for x in r]
        ax2.plot(Ls, [x["rms_ang_acc_rads2"] for x in r], "--" + mk, color="tab:red",
                 label=f"RMS ang. acc. ({pname})")
    ax1.set_xlabel("lookahead distance L (m)")
    ax1.set_ylabel("mean cross-track error (cm)", color="tab:blue")
    ax2.set_ylabel("RMS angular acceleration (rad/s²)", color="tab:red")
    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, fontsize=6.5, loc="upper center")
    ax1.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "fig_lookahead.png"), dpi=300)
    plt.close(fig)

    # Fig: stall near goal
    fig, ax = plt.subplots(figsize=(4.2, 3.4))
    o = sims[("arch", "Spline + PP (original)")]
    p = sims[("arch", "Spline + PP (progress-aware)")]
    ax.plot(o["ref"][:, 0], o["ref"][:, 1], "--", color="0.55", label="Spline reference")
    ax.plot(o["x"], o["y"], color="tab:red", lw=1.6, label="Original PP")
    ax.plot(p["x"], p["y"], color="tab:blue", lw=1.2, label="Progress-aware PP")
    ax.add_patch(plt.Circle(o["ref"][-1], GOAL_TOL, fill=False, color="k", ls=":"))
    ax.plot(*o["final"][:2], "rx", ms=8)
    ax.set_xlim(1.3, 2.25)
    ax.set_ylim(-0.25, 1.0)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7, loc="upper right")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "fig_stall.png"), dpi=300)
    plt.close(fig)


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    print("Experiment 0: reproduce Gazebo screenshot (original controller, heading 0)")
    e0 = exp0_reproduce()
    print("  ", e0)
    print("Experiment 1: method comparison")
    e1, sims = exp1_main()
    for r in e1:
        print("  ", r)
    print("Experiment 2: lookahead sweep")
    e2 = exp2_lookahead()
    for r in e2:
        print("  ", r)
    print("Experiment 3: noise robustness (20 seeds)")
    e3 = exp3_noise()
    for r in e3:
        print("  ", r)
    print("Experiment 4: computation time")
    e4 = exp4_timing()
    for r in e4:
        print("  ", r)

    write_csv(os.path.join(OUT_DIR, "table_main.csv"), e1)
    write_csv(os.path.join(OUT_DIR, "table_lookahead.csv"), e2)
    write_csv(os.path.join(OUT_DIR, "table_noise.csv"), e3)
    write_csv(os.path.join(OUT_DIR, "table_timing.csv"), e4)
    with open(os.path.join(OUT_DIR, "results.json"), "w") as f:
        json.dump({"exp0_reproduction": e0, "exp1_main": e1, "exp2_lookahead": e2,
                   "exp3_noise": e3, "exp4_timing": e4,
                   "settings": {"v_max": V_MAX, "w_max": W_MAX, "a_max": A_MAX,
                                "lookahead": LOOKAHEAD, "goal_tol": GOAL_TOL, "res": RES,
                                "control_dt": CONTROL_DT, "substeps": SUBSTEPS}},
                  f, indent=2)
    make_figures(sims, e2)
    print(f"\nDone. Results written to ./{OUT_DIR}/")


if __name__ == "__main__":
    main()
