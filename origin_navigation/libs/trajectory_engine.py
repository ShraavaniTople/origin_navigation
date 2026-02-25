"""
Trajectory Engine: Path Smoothing and Time Parameterization

This module implements a sophisticated trajectory generation pipeline:
1. Cubic Spline Interpolation for C^2 continuous path smoothing
2. Trapezoidal Velocity Profile for time-optimal trajectory parameterization

Author: Robotics Software Apprentice Candidate
Date: 2026
"""

import numpy as np
from scipy.interpolate import CubicSpline
from typing import List, Tuple, Optional
from dataclasses import dataclass


@dataclass
class TrajectoryPoint:
    """
    Represents a single point on the trajectory.

    Attributes:
        x: X-coordinate in the world frame [meters]
        y: Y-coordinate in the world frame [meters]
        timestamp: Time at which the robot should reach this point [seconds]
        velocity: Desired velocity at this point [m/s]
    """

    x: float
    y: float
    timestamp: float
    velocity: float


class TrajectoryEngine:
    """
    Generates smooth, time-parameterized trajectories from discrete waypoints.

    This class encapsulates the mathematical algorithms required to transform
    a set of coarse waypoints into a smooth, dynamically feasible trajectory
    suitable for mobile robot navigation.

    Design Rationale:
    -----------------
    We separate trajectory generation from control to adhere to the Single
    Responsibility Principle. This allows independent testing and reuse of
    the trajectory generation logic across different control algorithms.
    """

    def __init__(
        self,
        max_velocity: float = 0.22,
        max_acceleration: float = 0.1,
        sampling_resolution: float = 0.05,
    ):
        """
        Initialize the trajectory engine with kinematic constraints.

        Args:
            max_velocity: Maximum linear velocity [m/s]
                         TurtleBot3 Burger: 0.22 m/s (manufacturer spec)
            max_acceleration: Maximum linear acceleration [m/s^2]
                             Conservative value for smooth motion
            sampling_resolution: Distance between interpolated points [meters]
                                Smaller values = smoother but more computation
        """
        self.max_velocity = max_velocity
        self.max_acceleration = max_acceleration
        self.sampling_resolution = sampling_resolution
        self.trajectory: List[TrajectoryPoint] = []

    def generate_trajectory(
        self, waypoints: List[Tuple[float, float]]
    ) -> List[TrajectoryPoint]:
        """
        Main entry point: Generate a complete trajectory from waypoints.

        This is a two-stage process:
        1. Path Smoothing: Cubic spline interpolation for spatial continuity
        2. Time Parameterization: Trapezoidal profile for temporal feasibility

        Args:
            waypoints: List of (x, y) tuples representing discrete waypoints

        Returns:
            List of TrajectoryPoint objects with position, time, and velocity

        Raises:
            ValueError: If waypoints list is empty or has fewer than 2 points
        """
        if not waypoints or len(waypoints) < 2:
            raise ValueError("At least 2 waypoints are required to generate a trajectory")

        # Stage 1: Geometric path smoothing
        smoothed_path = self._smooth_path_cubic_spline(waypoints)

        # Stage 2: Temporal parameterization
        self.trajectory = self._apply_trapezoidal_velocity_profile(smoothed_path)

        return self.trajectory

    def _smooth_path_cubic_spline(
        self, waypoints: List[Tuple[float, float]]
    ) -> List[Tuple[float, float]]:
        """
        Apply cubic spline interpolation to generate a smooth path.

        Mathematical Background:
        ------------------------
        A cubic spline is a piecewise polynomial function that is twice
        continuously differentiable (C^2 continuity). This means:

        - C^0: Position is continuous (no jumps)
        - C^1: Velocity is continuous (no kinks)
        - C^2: Acceleration is continuous (no jerks)

        Why Cubic Splines Over Linear Interpolation?
        ---------------------------------------------
        1. SMOOTHNESS: Linear interpolation only provides C^0 continuity,
           resulting in sharp corners where the robot must instantaneously
           change direction. This is physically impossible and causes:
           - Control instability near waypoints
           - Wheel slippage
           - Excessive wear on actuators
           - Poor tracking performance

        2. DIFFERENTIABILITY: Cubic splines are twice differentiable,
           providing smooth curvature. This allows us to:
           - Compute meaningful curvature for speed adjustment
           - Apply curvature-dependent velocity constraints
           - Ensure feasible reference trajectories for controllers

        3. MINIMAL CURVATURE: Among all C^2 interpolants, cubic splines
           minimize the integrated squared second derivative (curvature).
           This results in the "most natural" smooth curve.

        4. LOCAL SUPPORT: Changes to a waypoint only affect nearby segments,
           unlike global methods (e.g., Bezier curves).

        Implementation Notes:
        --------------------
        We use parametric representation where the spline parameter 'u'
        is proportional to cumulative arc length. This ensures:
        - Uniform sampling in Euclidean space
        - No velocity bias in straight vs. curved sections

        Args:
            waypoints: List of (x, y) tuples

        Returns:
            List of densely sampled (x, y) tuples along the smooth path
        """
        waypoints_array = np.array(waypoints)
        x_coords = waypoints_array[:, 0]
        y_coords = waypoints_array[:, 1]

        # Compute cumulative arc length as the spline parameter
        # This ensures uniform spatial sampling
        distances = np.sqrt(np.diff(x_coords) ** 2 + np.diff(y_coords) ** 2)
        cumulative_distances = np.concatenate(([0], np.cumsum(distances)))

        # Handle edge case: All waypoints are at the same location
        if cumulative_distances[-1] < 1e-6:
            return waypoints

        # Create cubic splines for x(u) and y(u)
        # bc_type='natural' sets second derivative to zero at endpoints
        # This minimizes curvature at the start/end of the path
        spline_x = CubicSpline(cumulative_distances, x_coords, bc_type="natural")
        spline_y = CubicSpline(cumulative_distances, y_coords, bc_type="natural")

        # Generate densely sampled points along the spline
        total_distance = cumulative_distances[-1]
        num_samples = max(int(total_distance / self.sampling_resolution), 2)
        u_samples = np.linspace(0, total_distance, num_samples)

        # Evaluate the splines at the sample points
        x_smooth = spline_x(u_samples)
        y_smooth = spline_y(u_samples)

        # Return as list of tuples for consistency
        smoothed_path = list(zip(x_smooth, y_smooth))

        return smoothed_path

    def _apply_trapezoidal_velocity_profile(
        self, path: List[Tuple[float, float]]
    ) -> List[TrajectoryPoint]:
        """
        Apply a trapezoidal velocity profile to time-parameterize the path.

        Mathematical Background:
        ------------------------
        A trapezoidal velocity profile consists of three phases:
        1. Acceleration phase: v(t) = a*t
        2. Constant velocity (cruise) phase: v(t) = v_max
        3. Deceleration phase: v(t) = v_max - a*(t - t_decel)

        This profile is time-optimal for bang-bang control and ensures:
        - Smooth acceleration (no infinite jerk)
        - Maximum utilization of velocity constraints
        - Comfortable motion for the robot and any payload

        Why Time Parameterization?
        --------------------------
        A geometric path (x(u), y(u)) does not specify WHEN the robot
        should be at each location. Time parameterization assigns timestamps
        to each point, converting a path into a trajectory.

        The trapezoidal profile balances:
        - Speed: Reach goal quickly by using maximum velocity
        - Smoothness: Gradual acceleration prevents control issues
        - Feasibility: Respects kinematic/dynamic constraints

        Implementation Details:
        -----------------------
        We compute the profile in velocity-space, then integrate to get
        position and time. The algorithm handles both cases:
        - Long paths: Full trapezoidal profile (accel → cruise → decel)
        - Short paths: Triangular profile (accel → decel, no cruise)

        Args:
            path: List of (x, y) tuples from the smoothed path

        Returns:
            List of TrajectoryPoint objects with timestamps and velocities

        Raises:
            ValueError: If path is empty
        """
        if not path:
            raise ValueError("Cannot parameterize an empty path")

        trajectory = []

        # Compute segment lengths (arc lengths between consecutive points)
        segment_lengths = []
        for i in range(len(path) - 1):
            dx = path[i + 1][0] - path[i][0]
            dy = path[i + 1][1] - path[i][1]
            length = np.sqrt(dx**2 + dy**2)
            segment_lengths.append(length)

        total_length = sum(segment_lengths)

        # Handle degenerate case: All points are coincident
        if total_length < 1e-6:
            trajectory.append(TrajectoryPoint(path[0][0], path[0][1], 0.0, 0.0))
            return trajectory

        # Calculate trapezoidal velocity profile parameters
        # Time to accelerate to max velocity: t_accel = v_max / a
        t_accel = self.max_velocity / self.max_acceleration

        # Distance covered during acceleration: s = 0.5 * a * t^2
        s_accel = 0.5 * self.max_acceleration * t_accel**2

        # Distance covered during deceleration (symmetric)
        s_decel = s_accel

        # Check if we have enough distance to reach maximum velocity
        if total_length >= (s_accel + s_decel):
            # Full trapezoidal profile: accel → cruise → decel
            s_cruise = total_length - s_accel - s_decel
            t_cruise = s_cruise / self.max_velocity
            t_total = t_accel + t_cruise + t_accel  # Symmetric deceleration time
            has_cruise_phase = True
        else:
            # Triangular profile: accel → decel (no cruise phase)
            # Maximum velocity reached: v_peak = sqrt(a * total_length)
            v_peak = np.sqrt(self.max_acceleration * total_length)
            t_accel = v_peak / self.max_acceleration
            t_cruise = 0.0
            t_total = 2 * t_accel
            s_accel = total_length / 2.0
            s_decel = s_accel
            s_cruise = 0.0
            has_cruise_phase = False

        # Assign timestamps and velocities to each point
        cumulative_distance = 0.0
        current_time = 0.0

        for i, (x, y) in enumerate(path):
            # Determine which phase we're in based on distance traveled
            if cumulative_distance <= s_accel:
                # Acceleration phase
                # v^2 = 2*a*s → v = sqrt(2*a*s)
                velocity = np.sqrt(2 * self.max_acceleration * cumulative_distance)
                # t = v / a
                current_time = velocity / self.max_acceleration if velocity > 1e-6 else 0.0
            elif cumulative_distance <= (s_accel + s_cruise):
                # Cruise phase (constant velocity)
                velocity = self.max_velocity
                distance_in_cruise = cumulative_distance - s_accel
                current_time = t_accel + (distance_in_cruise / self.max_velocity)
            else:
                # Deceleration phase
                distance_remaining = total_length - cumulative_distance
                # v^2 = 2*a*s → v = sqrt(2*a*s_remaining)
                velocity = np.sqrt(2 * self.max_acceleration * distance_remaining)
                if has_cruise_phase:
                    current_time = t_total - (velocity / self.max_acceleration)
                else:
                    # For triangular profile
                    distance_in_decel = cumulative_distance - s_accel
                    current_time = t_accel + (distance_in_decel / v_peak)

            trajectory.append(TrajectoryPoint(x, y, current_time, velocity))

            # Update cumulative distance for next iteration
            if i < len(segment_lengths):
                cumulative_distance += segment_lengths[i]

        # Ensure the last point has zero velocity (stopped at goal)
        if trajectory:
            trajectory[-1].velocity = 0.0

        return trajectory

    def get_trajectory_duration(self) -> float:
        """
        Get the total duration of the trajectory.

        Returns:
            Total time in seconds, or 0.0 if no trajectory exists
        """
        if not self.trajectory:
            return 0.0
        return self.trajectory[-1].timestamp

    def get_trajectory_length(self) -> float:
        """
        Get the total arc length of the trajectory.

        Returns:
            Total distance in meters, or 0.0 if no trajectory exists
        """
        if len(self.trajectory) < 2:
            return 0.0

        total_length = 0.0
        for i in range(len(self.trajectory) - 1):
            dx = self.trajectory[i + 1].x - self.trajectory[i].x
            dy = self.trajectory[i + 1].y - self.trajectory[i].y
            total_length += np.sqrt(dx**2 + dy**2)

        return total_length

    def clear_trajectory(self):
        """Clear the current trajectory."""
        self.trajectory.clear()
