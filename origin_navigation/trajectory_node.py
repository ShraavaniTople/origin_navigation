#!/usr/bin/env python3
"""
Origin Navigation - Trajectory Tracking Node

This ROS2 node orchestrates the complete navigation pipeline:
1. Accepts waypoints (hardcoded for demo, can be extended to topic/service)
2. Generates smooth trajectory using TrajectoryEngine
3. Tracks trajectory using PurePursuitController
4. Publishes velocity commands to /cmd_vel

Author: Robotics Software Apprentice Candidate
Date: 2026
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from typing import List, Tuple, Optional
from enum import Enum

from origin_navigation.libs.trajectory_engine import TrajectoryEngine, TrajectoryPoint
from origin_navigation.libs.pure_pursuit_controller import (
    PurePursuitController,
    ControlCommand,
)


class NavigationState(Enum):
    """
    State machine for navigation execution.

    States:
    -------
    IDLE: Waiting for waypoints or initialization
    GENERATING_TRAJECTORY: Computing smooth trajectory from waypoints
    TRACKING: Actively following the trajectory
    GOAL_REACHED: Successfully reached the final waypoint
    ERROR: Encountered an error (empty waypoints, transform timeout, etc.)
    """

    IDLE = 0
    GENERATING_TRAJECTORY = 1
    TRACKING = 2
    GOAL_REACHED = 3
    ERROR = 4


class TrajectoryNavigationNode(Node):
    """
    Main ROS2 node for trajectory-based navigation.

    Architecture:
    -------------
    This node follows a separation of concerns design:
    - TrajectoryEngine: Pure mathematical trajectory generation (no ROS)
    - PurePursuitController: Pure control algorithm (no ROS)
    - TrajectoryNavigationNode: ROS2 integration layer (this class)

    This design enables:
    - Unit testing of algorithms without ROS infrastructure
    - Reusability of algorithms in different contexts
    - Clear dependency management
    """

    def __init__(self):
        """Initialize the trajectory navigation node."""
        super().__init__("trajectory_navigation_node")

        # Declare and retrieve ROS parameters
        self._declare_parameters()

        # Initialize state machine
        self.state = NavigationState.IDLE

        # Initialize current robot pose (x, y, theta)
        self.current_pose: Optional[Tuple[float, float, float]] = None
        self.start_time: Optional[float] = None

        # Initialize trajectory generation and control
        self.trajectory_engine = TrajectoryEngine(
            max_velocity=self.max_linear_velocity,
            max_acceleration=self.max_acceleration,
            sampling_resolution=self.sampling_resolution,
        )

        self.controller = PurePursuitController(
            lookahead_distance=self.lookahead_distance,
            max_linear_velocity=self.max_linear_velocity,
            max_angular_velocity=self.max_angular_velocity,
            goal_tolerance=self.goal_tolerance,
        )

        # ROS2 Publishers and Subscribers
        self._setup_ros_interfaces()

        # Main control loop timer
        self.control_timer = self.create_timer(self.control_rate, self.control_loop_callback)

        self.get_logger().info("=" * 60)
        self.get_logger().info("Origin Navigation Node Initialized")
        self.get_logger().info("=" * 60)
        self.get_logger().info(f"Lookahead Distance: {self.lookahead_distance:.3f} m")
        self.get_logger().info(f"Max Linear Velocity: {self.max_linear_velocity:.3f} m/s")
        self.get_logger().info(f"Max Angular Velocity: {self.max_angular_velocity:.3f} rad/s")
        self.get_logger().info(f"Control Rate: {1.0/self.control_rate:.1f} Hz")
        self.get_logger().info("=" * 60)

        # For demonstration: Start navigation after a short delay
        self.create_timer(2.0, self.start_demo_navigation)

    def _declare_parameters(self):
        """
        Declare ROS2 parameters with default values.

        Parameters are the recommended way to configure ROS2 nodes.
        They can be overridden via:
        - Launch files
        - Command line: --ros-args -p param_name:=value
        - YAML config files
        """
        # Controller parameters
        self.declare_parameter("lookahead_distance", 0.3)
        self.declare_parameter("max_linear_velocity", 0.22)
        self.declare_parameter("max_angular_velocity", 2.84)
        self.declare_parameter("max_acceleration", 0.1)
        self.declare_parameter("goal_tolerance", 0.1)

        # Trajectory generation parameters
        self.declare_parameter("sampling_resolution", 0.05)

        # Control loop parameters
        self.declare_parameter("control_rate", 0.1)  # 10 Hz

        # Retrieve parameters
        self.lookahead_distance = (
            self.get_parameter("lookahead_distance").get_parameter_value().double_value
        )
        self.max_linear_velocity = (
            self.get_parameter("max_linear_velocity").get_parameter_value().double_value
        )
        self.max_angular_velocity = (
            self.get_parameter("max_angular_velocity").get_parameter_value().double_value
        )
        self.max_acceleration = (
            self.get_parameter("max_acceleration").get_parameter_value().double_value
        )
        self.goal_tolerance = (
            self.get_parameter("goal_tolerance").get_parameter_value().double_value
        )
        self.sampling_resolution = (
            self.get_parameter("sampling_resolution").get_parameter_value().double_value
        )
        self.control_rate = (
            self.get_parameter("control_rate").get_parameter_value().double_value
        )

    def _setup_ros_interfaces(self):
        """
        Set up ROS2 publishers and subscribers.

        QoS Configuration:
        ------------------
        We use BEST_EFFORT reliability for odometry because:
        - High frequency topic (typically 30-100 Hz)
        - Occasional message loss is acceptable (we use latest state)
        - Reduces network overhead compared to RELIABLE

        For cmd_vel, we use default (RELIABLE) to ensure commands are delivered.
        """
        # QoS profile for odometry (common for sensor data)
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Subscribe to odometry for robot pose
        self.odom_subscriber = self.create_subscription(
            Odometry, "/odom", self.odometry_callback, qos_profile
        )

        # Publish velocity commands
        self.cmd_vel_publisher = self.create_publisher(Twist, "/cmd_vel", 10)

    def odometry_callback(self, msg: Odometry):
        """
        Process odometry messages to update robot pose.

        Odometry Format (nav_msgs/Odometry):
        ------------------------------------
        - Position: msg.pose.pose.position (x, y, z)
        - Orientation: msg.pose.pose.orientation (quaternion)

        We extract (x, y, theta) where theta is yaw angle in radians.

        Args:
            msg: Odometry message from /odom topic
        """
        # Extract position
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Extract orientation (quaternion -> yaw)
        orientation_q = msg.pose.pose.orientation
        theta = self._quaternion_to_yaw(orientation_q)

        self.current_pose = (x, y, theta)

    def _quaternion_to_yaw(self, quaternion) -> float:
        """
        Convert quaternion to yaw angle (rotation about Z-axis).

        For 2D navigation, we only care about rotation in the XY plane.

        Formula:
        --------
        yaw = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2))

        Args:
            quaternion: geometry_msgs/Quaternion

        Returns:
            Yaw angle in radians [-π, π]
        """
        x = quaternion.x
        y = quaternion.y
        z = quaternion.z
        w = quaternion.w

        # Yaw (rotation about Z-axis)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = np.arctan2(siny_cosp, cosy_cosp)

        return yaw

    def start_demo_navigation(self):
        """
        Start navigation with a demo set of waypoints.

        Demo Trajectory:
        ----------------
        A simple square path to demonstrate the navigation capabilities.
        In a real application, waypoints would come from:
        - A path planner (e.g., Nav2, OMPL)
        - A user interface
        - A mission planning system
        - A topic/service interface

        Error Handling:
        ---------------
        We check for empty waypoints and handle the error gracefully.
        """
        self.get_logger().info("Starting demo navigation...")

        # Define waypoints for a square trajectory (in meters)
        waypoints: List[Tuple[float, float]] = [
            (0.0, 0.0),  # Start
            (1.0, 0.0),  # Move forward 1m
            (1.0, 1.0),  # Turn left, move forward 1m
            (0.0, 1.0),  # Turn left, move forward 1m
            (0.0, 0.0),  # Turn left, return to start
        ]

        # Error handling: Check for empty waypoints
        if not waypoints:
            self.get_logger().error("ERROR: Empty waypoints list!")
            self.state = NavigationState.ERROR
            return

        if len(waypoints) < 2:
            self.get_logger().error("ERROR: At least 2 waypoints required!")
            self.state = NavigationState.ERROR
            return

        # Generate trajectory
        self.state = NavigationState.GENERATING_TRAJECTORY
        self.get_logger().info(f"Generating trajectory from {len(waypoints)} waypoints...")

        try:
            trajectory = self.trajectory_engine.generate_trajectory(waypoints)
            duration = self.trajectory_engine.get_trajectory_duration()
            length = self.trajectory_engine.get_trajectory_length()

            self.get_logger().info("=" * 60)
            self.get_logger().info("Trajectory Generation Complete!")
            self.get_logger().info(f"  Total Points: {len(trajectory)}")
            self.get_logger().info(f"  Total Distance: {length:.3f} m")
            self.get_logger().info(f"  Estimated Duration: {duration:.3f} s")
            self.get_logger().info("=" * 60)

            # Start tracking
            self.state = NavigationState.TRACKING
            self.start_time = self.get_clock().now().nanoseconds / 1e9

        except Exception as e:
            self.get_logger().error(f"ERROR: Trajectory generation failed: {str(e)}")
            self.state = NavigationState.ERROR

    def control_loop_callback(self):
        """
        Main control loop executed at fixed frequency (default: 10 Hz).

        Control Flow:
        -------------
        1. Check if we have valid pose estimate
        2. Based on current state, execute appropriate action
        3. Compute control command using Pure Pursuit
        4. Publish velocity command to /cmd_vel

        Error Handling:
        ---------------
        - Transform timeout: No odometry received
        - Goal reached: Stop publishing commands
        """
        # Error handling: Check for pose availability
        if self.current_pose is None:
            if self.state == NavigationState.TRACKING:
                self.get_logger().warn(
                    "WARNING: No odometry received! Cannot compute control.", throttle_duration_sec=5.0
                )
            return

        # State machine
        if self.state == NavigationState.TRACKING:
            self._execute_tracking()
        elif self.state == NavigationState.GOAL_REACHED:
            self._handle_goal_reached()
        elif self.state == NavigationState.ERROR:
            self._handle_error()

    def _execute_tracking(self):
        """
        Execute trajectory tracking control.

        This method computes and publishes velocity commands using the
        Pure Pursuit controller.
        """
        if not self.trajectory_engine.trajectory:
            self.get_logger().error("ERROR: No trajectory available for tracking!")
            self.state = NavigationState.ERROR
            return

        # Get current time relative to trajectory start
        current_time = self.get_clock().now().nanoseconds / 1e9
        elapsed_time = current_time - self.start_time

        # Compute control command
        try:
            command = self.controller.compute_control_command(
                robot_pose=self.current_pose,
                trajectory=self.trajectory_engine.trajectory,
                current_time=elapsed_time,
            )

            if command is None:
                # Controller returned None (shouldn't happen with our implementation)
                self.get_logger().warn("Controller returned no command")
                self._publish_stop_command()
                return

            # Check if goal is reached (controller returns zero velocity)
            if abs(command.linear_velocity) < 1e-3 and abs(command.angular_velocity) < 1e-3:
                self.get_logger().info("=" * 60)
                self.get_logger().info("GOAL REACHED!")
                self.get_logger().info(f"Total time: {elapsed_time:.3f} seconds")
                self.get_logger().info("=" * 60)
                self.state = NavigationState.GOAL_REACHED
                self._publish_stop_command()
                return

            # Publish velocity command
            self._publish_velocity_command(command)

            # Log progress (throttled to avoid spam)
            self.get_logger().info(
                f"Tracking... | v: {command.linear_velocity:.3f} m/s | "
                f"ω: {command.angular_velocity:.3f} rad/s | "
                f"Time: {elapsed_time:.1f}s",
                throttle_duration_sec=1.0,
            )

        except Exception as e:
            self.get_logger().error(f"ERROR in control computation: {str(e)}")
            self.state = NavigationState.ERROR
            self._publish_stop_command()

    def _handle_goal_reached(self):
        """Handle the goal reached state."""
        # Ensure robot is stopped
        self._publish_stop_command()

    def _handle_error(self):
        """Handle error state."""
        # Stop the robot
        self._publish_stop_command()
        self.get_logger().error("Navigation in ERROR state. Robot stopped.", throttle_duration_sec=5.0)

    def _publish_velocity_command(self, command: ControlCommand):
        """
        Publish velocity command to /cmd_vel.

        Args:
            command: ControlCommand with linear and angular velocities
        """
        msg = Twist()
        msg.linear.x = command.linear_velocity
        msg.angular.z = command.angular_velocity
        self.cmd_vel_publisher.publish(msg)

    def _publish_stop_command(self):
        """Publish zero velocity command to stop the robot."""
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.cmd_vel_publisher.publish(msg)


def main(args=None):
    """
    Main entry point for the ROS2 node.

    This function handles:
    - ROS2 initialization
    - Node creation
    - Event loop (spinning)
    - Graceful shutdown
    """
    rclpy.init(args=args)

    node = TrajectoryNavigationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received. Shutting down...")
    finally:
        # Ensure robot stops on shutdown
        node._publish_stop_command()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
