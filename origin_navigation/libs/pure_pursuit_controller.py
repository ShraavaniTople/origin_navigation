"""
Pure Pursuit Controller

Implements the Pure Pursuit path tracking algorithm for differential drive robots.
This is a geometric path tracking controller widely used in autonomous vehicles.

Author: Robotics Software Apprentice Candidate
Date: 2026
"""

import numpy as np
from typing import Tuple, Optional, List
from dataclasses import dataclass

from .trajectory_engine import TrajectoryPoint


@dataclass
class ControlCommand:
    """
    Robot control command in the body frame.

    Attributes:
        linear_velocity: Forward velocity [m/s]
        angular_velocity: Rotational velocity [rad/s]
    """

    linear_velocity: float
    angular_velocity: float


class PurePursuitController:
    """
    Pure Pursuit Controller for differential drive robots.

    Algorithm Overview:
    -------------------
    Pure Pursuit is a geometric path tracking method that computes steering
    commands to drive the robot toward a "lookahead point" on the path.
    The lookahead point is selected as the point on the path that is a fixed
    lookahead distance ahead of the robot.

    Key Insight:
    ------------
    By selecting a point ahead of the robot (rather than the closest point),
    Pure Pursuit naturally handles:
    - Smooth cornering
    - Anticipatory steering
    - Stable tracking without oscillation

    Mathematical Derivation:
    ------------------------
    For a differential drive robot, the angular velocity ω required to reach
    a goal point (g_x, g_y) in the robot's frame is derived from the radius
    of curvature of the circular arc connecting the robot to the goal:

        R = L^2 / (2 * g_y)

    where L is the lookahead distance and g_y is the lateral offset.
    The angular velocity is then:

        ω = v / R = 2 * v * g_y / L^2

    Design Rationale:
    -----------------
    We chose Pure Pursuit over alternatives (e.g., Stanley, MPC) because:
    1. SIMPLICITY: No matrix inversions, no optimization loops
    2. TUNING: Single parameter (lookahead distance) is intuitive
    3. PERFORMANCE: Computationally cheap, suitable for embedded systems
    4. ROBUSTNESS: Inherently stable for smooth paths
    5. INDUSTRY ADOPTION: Widely used in agriculture, warehousing, and racing

    Limitations:
    ------------
    - Does not explicitly minimize tracking error (use MPC for that)
    - Requires smooth paths (our cubic splines provide this)
    - Lookahead distance must be tuned for speed/agility tradeoff
    """

    def __init__(
        self,
        lookahead_distance: float = 0.3,
        max_linear_velocity: float = 0.22,
        max_angular_velocity: float = 2.84,
        goal_tolerance: float = 0.1,
    ):
        """
        Initialize the Pure Pursuit controller.

        Args:
            lookahead_distance: Distance ahead to select goal point [meters]
                              Tuning guide:
                              - Larger: Smoother but less accurate tracking
                              - Smaller: More accurate but can oscillate
                              Recommended: 1-2x wheelbase (TurtleBot3: ~0.16m)
            max_linear_velocity: Maximum forward speed [m/s]
                                TurtleBot3 Burger: 0.22 m/s
            max_angular_velocity: Maximum rotation speed [rad/s]
                                 TurtleBot3 Burger: 2.84 rad/s
            goal_tolerance: Distance threshold for goal reached [meters]
        """
        self.lookahead_distance = lookahead_distance
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.goal_tolerance = goal_tolerance

    def compute_control_command(
        self,
        robot_pose: Tuple[float, float, float],
        trajectory: List[TrajectoryPoint],
        current_time: float,
    ) -> Optional[ControlCommand]:
        """
        Compute velocity commands to track the trajectory.

        Control Flow:
        -------------
        1. Find the lookahead point on the trajectory
        2. Transform lookahead point to robot frame
        3. Compute angular velocity using Pure Pursuit law
        4. Determine linear velocity from trajectory
        5. Apply velocity limits

        Args:
            robot_pose: Current robot pose (x, y, theta) in world frame
                       theta is in radians, measured from +X axis (REP 103)
            trajectory: List of TrajectoryPoint objects to follow
            current_time: Current time [seconds] for time-based lookup

        Returns:
            ControlCommand with linear and angular velocities,
            or None if goal is reached or trajectory is empty

        Raises:
            ValueError: If trajectory is empty
        """
        if not trajectory:
            raise ValueError("Cannot compute control for an empty trajectory")

        robot_x, robot_y, robot_theta = robot_pose

        # Check if we've reached the goal
        goal_point = trajectory[-1]
        distance_to_goal = np.sqrt(
            (goal_point.x - robot_x) ** 2 + (goal_point.y - robot_y) ** 2
        )

        if distance_to_goal < self.goal_tolerance:
            # Goal reached: Stop the robot
            return ControlCommand(linear_velocity=0.0, angular_velocity=0.0)

        # Find the lookahead point
        lookahead_point = self._find_lookahead_point(robot_pose, trajectory)

        if lookahead_point is None:
            # No valid lookahead point (e.g., past end of trajectory)
            # Command robot to stop
            return ControlCommand(linear_velocity=0.0, angular_velocity=0.0)

        # Transform lookahead point to robot frame
        goal_x_robot, goal_y_robot = self._transform_to_robot_frame(
            (lookahead_point.x, lookahead_point.y), robot_pose
        )

        # Compute angular velocity using Pure Pursuit law
        # ω = 2 * v * y / L^2
        # where y is lateral offset in robot frame, L is lookahead distance
        curvature = (2.0 * goal_y_robot) / (self.lookahead_distance**2)

        # Use the velocity from the trajectory (time-parameterized)
        linear_velocity = lookahead_point.velocity

        # Compute angular velocity
        angular_velocity = curvature * linear_velocity

        # Apply velocity limits
        linear_velocity = np.clip(linear_velocity, 0.0, self.max_linear_velocity)
        angular_velocity = np.clip(
            angular_velocity, -self.max_angular_velocity, self.max_angular_velocity
        )

        return ControlCommand(
            linear_velocity=linear_velocity, angular_velocity=angular_velocity
        )

    def _find_lookahead_point(
        self, robot_pose: Tuple[float, float, float], trajectory: List[TrajectoryPoint]
    ) -> Optional[TrajectoryPoint]:
        """
        Find the point on the trajectory at the lookahead distance.

        Strategy:
        ---------
        We search forward along the trajectory from the closest point until
        we find a point that is approximately at the lookahead distance.
        This prevents the robot from "looking backward" if it overshoots.

        Args:
            robot_pose: Current robot pose (x, y, theta)
            trajectory: List of TrajectoryPoint objects

        Returns:
            TrajectoryPoint at lookahead distance, or None if not found
        """
        robot_x, robot_y, _ = robot_pose

        # Find the closest point on the trajectory (for starting search)
        min_distance = float("inf")
        closest_index = 0

        for i, point in enumerate(trajectory):
            distance = np.sqrt((point.x - robot_x) ** 2 + (point.y - robot_y) ** 2)
            if distance < min_distance:
                min_distance = distance
                closest_index = i

        # Search forward from closest point to find lookahead point
        for i in range(closest_index, len(trajectory)):
            point = trajectory[i]
            distance = np.sqrt((point.x - robot_x) ** 2 + (point.y - robot_y) ** 2)

            if distance >= self.lookahead_distance:
                return point

        # If no point at lookahead distance found, return the last point
        # This handles the case where we're near the end of the trajectory
        return trajectory[-1]

    def _transform_to_robot_frame(
        self, world_point: Tuple[float, float], robot_pose: Tuple[float, float, float]
    ) -> Tuple[float, float]:
        """
        Transform a point from world frame to robot body frame.

        Coordinate Frames (REP 103):
        -----------------------------
        - World frame: Fixed inertial frame
        - Robot frame: Origin at robot center, X-axis forward, Y-axis left

        Transformation:
        ---------------
        1. Translate: Shift origin to robot position
        2. Rotate: Align axes with robot orientation

        Rotation matrix (2D):
            [x_robot]   [ cos(θ)  sin(θ)] [x_world - x_robot_world]
            [y_robot] = [-sin(θ)  cos(θ)] [y_world - y_robot_world]

        Args:
            world_point: Point coordinates (x, y) in world frame
            robot_pose: Robot pose (x, y, theta) in world frame

        Returns:
            Point coordinates (x, y) in robot frame
        """
        world_x, world_y = world_point
        robot_x, robot_y, robot_theta = robot_pose

        # Translate to robot-centered coordinates
        dx = world_x - robot_x
        dy = world_y - robot_y

        # Rotate to align with robot heading
        cos_theta = np.cos(robot_theta)
        sin_theta = np.sin(robot_theta)

        x_robot = cos_theta * dx + sin_theta * dy
        y_robot = -sin_theta * dx + cos_theta * dy

        return x_robot, y_robot

    def set_lookahead_distance(self, distance: float):
        """
        Update the lookahead distance (for adaptive lookahead strategies).

        Adaptive Lookahead:
        -------------------
        In practice, lookahead distance can be made velocity-dependent:
            L(v) = L_base + k * v
        This provides aggressive tracking at low speeds and smooth tracking
        at high speeds.

        Args:
            distance: New lookahead distance [meters]
        """
        if distance <= 0:
            raise ValueError("Lookahead distance must be positive")
        self.lookahead_distance = distance

    def is_goal_reached(
        self, robot_pose: Tuple[float, float, float], goal_point: TrajectoryPoint
    ) -> bool:
        """
        Check if the robot has reached the goal.

        Args:
            robot_pose: Current robot pose (x, y, theta)
            goal_point: Target goal point

        Returns:
            True if within goal tolerance, False otherwise
        """
        robot_x, robot_y, _ = robot_pose
        distance = np.sqrt((goal_point.x - robot_x) ** 2 + (goal_point.y - robot_y) ** 2)
        return distance < self.goal_tolerance
