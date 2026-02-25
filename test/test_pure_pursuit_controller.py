"""
Unit Tests for PurePursuitController

Tests cover:
1. Control command computation
2. Lookahead point selection
3. Coordinate frame transformations
4. Goal detection
5. Edge cases and error handling

Author: Robotics Software Apprentice Candidate
Date: 2026
"""

import pytest
import numpy as np
from origin_navigation.libs.pure_pursuit_controller import (
    PurePursuitController,
    ControlCommand,
)
from origin_navigation.libs.trajectory_engine import TrajectoryPoint


class TestPurePursuitController:
    """Test suite for the PurePursuitController class."""

    @pytest.fixture
    def controller(self):
        """Fixture: Create a controller with standard parameters."""
        return PurePursuitController(
            lookahead_distance=0.3,
            max_linear_velocity=0.22,
            max_angular_velocity=2.84,
            goal_tolerance=0.1,
        )

    @pytest.fixture
    def straight_trajectory(self):
        """Fixture: Create a simple straight-line trajectory."""
        return [
            TrajectoryPoint(0.0, 0.0, 0.0, 0.1),
            TrajectoryPoint(0.5, 0.0, 1.0, 0.2),
            TrajectoryPoint(1.0, 0.0, 2.0, 0.2),
            TrajectoryPoint(1.5, 0.0, 3.0, 0.1),
            TrajectoryPoint(2.0, 0.0, 4.0, 0.0),
        ]

    def test_initialization(self, controller):
        """Test controller initialization."""
        assert controller.lookahead_distance == 0.3
        assert controller.max_linear_velocity == 0.22
        assert controller.max_angular_velocity == 2.84
        assert controller.goal_tolerance == 0.1

    def test_empty_trajectory_error(self, controller):
        """Test that empty trajectory raises an error."""
        robot_pose = (0.0, 0.0, 0.0)
        with pytest.raises(ValueError, match="empty trajectory"):
            controller.compute_control_command(robot_pose, [], 0.0)

    def test_goal_reached(self, controller, straight_trajectory):
        """
        Test that controller detects goal reached.

        When robot is within goal_tolerance of the final waypoint,
        command should be zero velocity.
        """
        # Robot is at the goal (within tolerance)
        robot_pose = (2.0, 0.0, 0.0)
        command = controller.compute_control_command(robot_pose, straight_trajectory, 4.0)

        assert command is not None
        assert np.isclose(command.linear_velocity, 0.0, atol=1e-6)
        assert np.isclose(command.angular_velocity, 0.0, atol=1e-6)

    def test_straight_path_zero_angular_velocity(self, controller, straight_trajectory):
        """
        Test tracking a straight path.

        When robot is on a straight path pointing forward,
        angular velocity should be near zero.
        """
        # Robot at start, facing forward
        robot_pose = (0.0, 0.0, 0.0)
        command = controller.compute_control_command(robot_pose, straight_trajectory, 0.0)

        assert command is not None
        assert command.linear_velocity > 0
        # Angular velocity should be very small for straight path
        assert abs(command.angular_velocity) < 0.1

    def test_left_turn_positive_angular_velocity(self, controller):
        """
        Test that a left turn produces positive angular velocity.

        In ROS convention (REP 103), positive angular velocity is counter-clockwise.
        """
        # Trajectory that curves to the left
        trajectory = [
            TrajectoryPoint(0.0, 0.0, 0.0, 0.2),
            TrajectoryPoint(0.5, 0.1, 1.0, 0.2),
            TrajectoryPoint(1.0, 0.3, 2.0, 0.2),
            TrajectoryPoint(1.5, 0.6, 3.0, 0.0),
        ]

        # Robot at start, facing forward
        robot_pose = (0.0, 0.0, 0.0)
        command = controller.compute_control_command(robot_pose, trajectory, 0.0)

        assert command is not None
        # Should have positive angular velocity for left turn
        assert command.angular_velocity > 0

    def test_right_turn_negative_angular_velocity(self, controller):
        """
        Test that a right turn produces negative angular velocity.
        """
        # Trajectory that curves to the right
        trajectory = [
            TrajectoryPoint(0.0, 0.0, 0.0, 0.2),
            TrajectoryPoint(0.5, -0.1, 1.0, 0.2),
            TrajectoryPoint(1.0, -0.3, 2.0, 0.2),
            TrajectoryPoint(1.5, -0.6, 3.0, 0.0),
        ]

        # Robot at start, facing forward
        robot_pose = (0.0, 0.0, 0.0)
        command = controller.compute_control_command(robot_pose, trajectory, 0.0)

        assert command is not None
        # Should have negative angular velocity for right turn
        assert command.angular_velocity < 0

    def test_velocity_limits(self, controller):
        """
        Test that velocity limits are respected.
        """
        # Create trajectory with very high velocities
        trajectory = [
            TrajectoryPoint(0.0, 0.0, 0.0, 10.0),  # Unrealistic high velocity
            TrajectoryPoint(1.0, 1.0, 1.0, 10.0),
        ]

        robot_pose = (0.0, 0.0, 0.0)
        command = controller.compute_control_command(robot_pose, trajectory, 0.0)

        # Check limits are enforced
        assert command.linear_velocity <= controller.max_linear_velocity
        assert abs(command.angular_velocity) <= controller.max_angular_velocity

    def test_transform_to_robot_frame_identity(self, controller):
        """
        Test coordinate transformation with robot at origin.

        When robot is at origin with zero rotation, transformation
        should be identity.
        """
        robot_pose = (0.0, 0.0, 0.0)
        world_point = (1.0, 2.0)

        robot_point = controller._transform_to_robot_frame(world_point, robot_pose)

        assert np.isclose(robot_point[0], 1.0, atol=1e-6)
        assert np.isclose(robot_point[1], 2.0, atol=1e-6)

    def test_transform_to_robot_frame_translation(self, controller):
        """
        Test coordinate transformation with translation only.
        """
        robot_pose = (1.0, 1.0, 0.0)  # Robot offset but no rotation
        world_point = (2.0, 3.0)

        robot_point = controller._transform_to_robot_frame(world_point, robot_pose)

        # In robot frame: (2-1, 3-1) = (1, 2)
        assert np.isclose(robot_point[0], 1.0, atol=1e-6)
        assert np.isclose(robot_point[1], 2.0, atol=1e-6)

    def test_transform_to_robot_frame_rotation_90deg(self, controller):
        """
        Test coordinate transformation with 90-degree rotation.

        Robot facing left (π/2 radians), point directly ahead in world frame.
        """
        robot_pose = (0.0, 0.0, np.pi / 2)  # Facing left (+Y direction)
        world_point = (0.0, 1.0)  # Point directly ahead of robot in world frame

        robot_point = controller._transform_to_robot_frame(world_point, robot_pose)

        # Should be (1, 0) in robot frame (ahead on X-axis)
        assert np.isclose(robot_point[0], 1.0, atol=1e-6)
        assert np.isclose(robot_point[1], 0.0, atol=1e-6)

    def test_transform_to_robot_frame_rotation_180deg(self, controller):
        """
        Test coordinate transformation with 180-degree rotation.
        """
        robot_pose = (0.0, 0.0, np.pi)  # Facing backward
        world_point = (1.0, 0.0)  # Point in positive X direction

        robot_point = controller._transform_to_robot_frame(world_point, robot_pose)

        # Should be (-1, 0) in robot frame (behind the robot)
        assert np.isclose(robot_point[0], -1.0, atol=1e-6)
        assert np.isclose(robot_point[1], 0.0, atol=1e-6)

    def test_find_lookahead_point_simple(self, controller, straight_trajectory):
        """
        Test lookahead point selection on a straight trajectory.
        """
        robot_pose = (0.0, 0.0, 0.0)
        lookahead = controller._find_lookahead_point(robot_pose, straight_trajectory)

        assert lookahead is not None
        # Lookahead distance is 0.3, so should find a point around x=0.3
        assert lookahead.x >= 0.3

    def test_find_lookahead_point_near_end(self, controller, straight_trajectory):
        """
        Test lookahead point selection near the end of trajectory.

        When no point at lookahead distance is available, should return
        the last point.
        """
        robot_pose = (1.8, 0.0, 0.0)  # Near the end
        lookahead = controller._find_lookahead_point(robot_pose, straight_trajectory)

        assert lookahead is not None
        # Should return the last point
        assert lookahead.x == straight_trajectory[-1].x

    def test_is_goal_reached_true(self, controller):
        """Test goal reached detection (true case)."""
        robot_pose = (1.0, 1.0, 0.0)
        goal = TrajectoryPoint(1.05, 1.05, 0.0, 0.0)

        # Distance is ~0.07m, which is less than goal_tolerance (0.1m)
        assert controller.is_goal_reached(robot_pose, goal) == True

    def test_is_goal_reached_false(self, controller):
        """Test goal reached detection (false case)."""
        robot_pose = (1.0, 1.0, 0.0)
        goal = TrajectoryPoint(1.2, 1.2, 0.0, 0.0)

        # Distance is ~0.28m, which is greater than goal_tolerance (0.1m)
        assert controller.is_goal_reached(robot_pose, goal) == False

    def test_set_lookahead_distance_valid(self, controller):
        """Test setting a valid lookahead distance."""
        controller.set_lookahead_distance(0.5)
        assert controller.lookahead_distance == 0.5

    def test_set_lookahead_distance_invalid(self, controller):
        """Test that setting invalid lookahead distance raises error."""
        with pytest.raises(ValueError, match="must be positive"):
            controller.set_lookahead_distance(0.0)

        with pytest.raises(ValueError, match="must be positive"):
            controller.set_lookahead_distance(-0.1)

    def test_robot_off_track_correction(self, controller, straight_trajectory):
        """
        Test that controller generates corrective commands when robot is off track.

        Robot displaced laterally from straight path should generate
        angular velocity to return to path.
        """
        # Robot displaced 0.5m to the right of the path
        robot_pose = (0.5, -0.5, 0.0)
        command = controller.compute_control_command(robot_pose, straight_trajectory, 0.0)

        assert command is not None
        # Should generate positive (left) angular velocity to correct
        assert command.angular_velocity > 0

    def test_adaptive_lookahead_distance(self, controller):
        """
        Test the ability to change lookahead distance (adaptive strategy).

        This demonstrates how lookahead can be made velocity-dependent
        in advanced implementations.
        """
        initial_distance = controller.lookahead_distance

        # Increase lookahead for high-speed sections
        controller.set_lookahead_distance(0.5)
        assert controller.lookahead_distance == 0.5

        # Decrease lookahead for low-speed sections
        controller.set_lookahead_distance(0.2)
        assert controller.lookahead_distance == 0.2

        # Restore original
        controller.set_lookahead_distance(initial_distance)


class TestControlCommand:
    """Test the ControlCommand dataclass."""

    def test_control_command_creation(self):
        """Test creating a ControlCommand."""
        cmd = ControlCommand(linear_velocity=0.2, angular_velocity=0.5)

        assert cmd.linear_velocity == 0.2
        assert cmd.angular_velocity == 0.5

    def test_control_command_equality(self):
        """Test ControlCommand equality."""
        cmd1 = ControlCommand(0.2, 0.5)
        cmd2 = ControlCommand(0.2, 0.5)

        assert cmd1 == cmd2


class TestIntegration:
    """
    Integration tests combining TrajectoryEngine and PurePursuitController.

    These tests verify that the two components work together correctly.
    """

    def test_full_navigation_pipeline(self):
        """
        Test the complete pipeline: waypoints -> trajectory -> control.

        This simulates one step of the navigation loop.
        """
        from origin_navigation.libs.trajectory_engine import TrajectoryEngine

        # Generate trajectory
        engine = TrajectoryEngine()
        waypoints = [(0, 0), (1, 0), (1, 1), (0, 1)]
        trajectory = engine.generate_trajectory(waypoints)

        # Create controller
        controller = PurePursuitController()

        # Simulate robot at start
        robot_pose = (0.0, 0.0, 0.0)
        command = controller.compute_control_command(robot_pose, trajectory, 0.0)

        # Should get a valid command
        assert command is not None
        assert isinstance(command, ControlCommand)
        assert command.linear_velocity >= 0.0
        assert abs(command.angular_velocity) <= controller.max_angular_velocity


# Run tests with: pytest test/test_pure_pursuit_controller.py -v
# Run with coverage: pytest test/test_pure_pursuit_controller.py --cov=origin_navigation.libs.pure_pursuit_controller
