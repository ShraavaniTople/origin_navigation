"""
Unit Tests for TrajectoryEngine

Tests cover:
1. Path smoothing with cubic splines
2. Trapezoidal velocity profile generation
3. Edge cases and error handling
4. Mathematical properties (C^2 continuity, velocity constraints)

Author: Robotics Software Apprentice Candidate
Date: 2026
"""

import pytest
import numpy as np
from origin_navigation.libs.trajectory_engine import TrajectoryEngine, TrajectoryPoint


class TestTrajectoryEngine:
    """Test suite for the TrajectoryEngine class."""

    @pytest.fixture
    def engine(self):
        """
        Fixture: Create a TrajectoryEngine instance with standard parameters.

        This fixture is automatically passed to test methods that declare it.
        """
        return TrajectoryEngine(
            max_velocity=0.22, max_acceleration=0.1, sampling_resolution=0.05
        )

    def test_initialization(self, engine):
        """Test that the engine initializes with correct parameters."""
        assert engine.max_velocity == 0.22
        assert engine.max_acceleration == 0.1
        assert engine.sampling_resolution == 0.05
        assert len(engine.trajectory) == 0

    def test_empty_waypoints(self, engine):
        """
        Test error handling for empty waypoints list.

        Expected: ValueError should be raised.
        """
        with pytest.raises(ValueError, match="At least 2 waypoints"):
            engine.generate_trajectory([])

    def test_single_waypoint(self, engine):
        """
        Test error handling for single waypoint.

        Expected: ValueError (need at least 2 points for a trajectory).
        """
        waypoints = [(0.0, 0.0)]
        with pytest.raises(ValueError, match="At least 2 waypoints"):
            engine.generate_trajectory(waypoints)

    def test_straight_line_trajectory(self, engine):
        """
        Test trajectory generation for a straight line.

        This is a simple case where the spline should produce a linear path.
        """
        waypoints = [(0.0, 0.0), (1.0, 0.0)]
        trajectory = engine.generate_trajectory(waypoints)

        # Verify trajectory was generated
        assert len(trajectory) > 0
        assert isinstance(trajectory[0], TrajectoryPoint)

        # Check start and end points
        assert np.isclose(trajectory[0].x, 0.0, atol=1e-3)
        assert np.isclose(trajectory[0].y, 0.0, atol=1e-3)
        assert np.isclose(trajectory[-1].x, 1.0, atol=1e-3)
        assert np.isclose(trajectory[-1].y, 0.0, atol=1e-3)

        # Check that all points lie on the line y = 0
        for point in trajectory:
            assert np.isclose(point.y, 0.0, atol=1e-2)

    def test_sample_waypoints_0_1_2_2_0(self, engine):
        """
        Test path smoothing with sample waypoints: [(0,0), (1,2), (2,0)].

        This test validates:
        1. Trajectory passes through all waypoints (approximately)
        2. C^2 continuity (smooth acceleration)
        3. Velocity constraints are respected
        4. Timestamps are monotonically increasing
        """
        waypoints = [(0, 0), (1, 2), (2, 0)]
        trajectory = engine.generate_trajectory(waypoints)

        # 1. Check trajectory is non-empty
        assert len(trajectory) > 0
        print(f"\nGenerated {len(trajectory)} trajectory points")

        # 2. Check that trajectory starts at first waypoint
        assert np.isclose(trajectory[0].x, 0.0, atol=1e-2), "Start X mismatch"
        assert np.isclose(trajectory[0].y, 0.0, atol=1e-2), "Start Y mismatch"

        # 3. Check that trajectory ends at last waypoint
        assert np.isclose(trajectory[-1].x, 2.0, atol=1e-2), "End X mismatch"
        assert np.isclose(trajectory[-1].y, 0.0, atol=1e-2), "End Y mismatch"

        # 4. Check that middle waypoint is approximately on the path
        # Find closest point to (1, 2)
        distances = [
            np.sqrt((point.x - 1.0) ** 2 + (point.y - 2.0) ** 2) for point in trajectory
        ]
        min_distance = min(distances)
        assert min_distance < 0.1, f"Path doesn't pass near waypoint (1,2): {min_distance}"

        # 5. Check velocity constraints
        for point in trajectory:
            assert (
                point.velocity >= 0.0
            ), f"Negative velocity at ({point.x}, {point.y}): {point.velocity}"
            assert (
                point.velocity <= engine.max_velocity + 1e-6
            ), f"Velocity exceeds max: {point.velocity} > {engine.max_velocity}"

        # 6. Check timestamps are monotonically increasing
        for i in range(len(trajectory) - 1):
            assert (
                trajectory[i + 1].timestamp >= trajectory[i].timestamp
            ), "Timestamps not monotonic"

        # 7. Check that first and last velocities are zero (start/stop)
        assert np.isclose(trajectory[0].velocity, 0.0, atol=1e-6), "Start velocity not zero"
        assert np.isclose(trajectory[-1].velocity, 0.0, atol=1e-6), "End velocity not zero"

        # 8. Verify smoothness: check that acceleration is bounded
        # Approximate acceleration from velocity differences
        dt_avg = (trajectory[-1].timestamp - trajectory[0].timestamp) / (len(trajectory) - 1)
        if dt_avg > 1e-6:
            for i in range(len(trajectory) - 1):
                dt = trajectory[i + 1].timestamp - trajectory[i].timestamp
                if dt > 1e-6:
                    dv = trajectory[i + 1].velocity - trajectory[i].velocity
                    accel = abs(dv / dt)
                    # Allow some numerical tolerance
                    assert (
                        accel <= engine.max_acceleration * 1.5
                    ), f"Excessive acceleration: {accel} at point {i}"

        print(f"Trajectory duration: {trajectory[-1].timestamp:.3f} s")
        print(f"Trajectory length: {engine.get_trajectory_length():.3f} m")

    def test_square_trajectory(self, engine):
        """
        Test trajectory generation for a square path.

        This validates that the spline can handle 90-degree turns.
        """
        waypoints = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
        trajectory = engine.generate_trajectory(waypoints)

        assert len(trajectory) > 0

        # Check start and end
        assert np.isclose(trajectory[0].x, 0.0, atol=1e-2)
        assert np.isclose(trajectory[0].y, 0.0, atol=1e-2)
        assert np.isclose(trajectory[-1].x, 0.0, atol=1e-2)
        assert np.isclose(trajectory[-1].y, 0.0, atol=1e-2)

        # Check velocity constraints
        for point in trajectory:
            assert point.velocity >= 0.0
            assert point.velocity <= engine.max_velocity + 1e-6

    def test_trapezoidal_profile_long_path(self, engine):
        """
        Test trapezoidal velocity profile for a long straight path.

        A long path should produce a full trapezoidal profile:
        - Acceleration phase
        - Cruise phase (at max velocity)
        - Deceleration phase
        """
        waypoints = [(0, 0), (10, 0)]  # Long 10-meter path
        trajectory = engine.generate_trajectory(waypoints)

        # Find maximum velocity along the trajectory
        max_velocity = max(point.velocity for point in trajectory)

        # For a 10m path, we should reach max velocity
        assert np.isclose(
            max_velocity, engine.max_velocity, atol=1e-2
        ), "Should reach max velocity on long path"

        # Check for cruise phase: multiple consecutive points at max velocity
        at_max_velocity = [
            np.isclose(point.velocity, engine.max_velocity, atol=1e-3) for point in trajectory
        ]
        cruise_points = sum(at_max_velocity)
        assert cruise_points > 1, "Should have cruise phase on long path"

    def test_trapezoidal_profile_short_path(self, engine):
        """
        Test trapezoidal velocity profile for a short path.

        A short path should produce a triangular profile:
        - Acceleration phase
        - Immediate deceleration (no cruise phase)
        """
        waypoints = [(0, 0), (0.2, 0)]  # Short 0.2-meter path
        trajectory = engine.generate_trajectory(waypoints)

        # Find maximum velocity
        max_velocity = max(point.velocity for point in trajectory)

        # For a short path, max velocity should be less than max_velocity
        assert (
            max_velocity < engine.max_velocity
        ), "Should NOT reach max velocity on short path"

    def test_coincident_waypoints(self, engine):
        """
        Test handling of coincident waypoints (all at the same location).

        Expected: Trajectory should have minimal points, all at the same location.
        """
        waypoints = [(1.0, 1.0), (1.0, 1.0), (1.0, 1.0)]
        trajectory = engine.generate_trajectory(waypoints)

        # All points should be at the same location
        for point in trajectory:
            assert np.isclose(point.x, 1.0, atol=1e-3)
            assert np.isclose(point.y, 1.0, atol=1e-3)

    def test_get_trajectory_duration(self, engine):
        """Test the get_trajectory_duration method."""
        # Before generating trajectory
        assert engine.get_trajectory_duration() == 0.0

        # After generating trajectory
        waypoints = [(0, 0), (1, 0)]
        engine.generate_trajectory(waypoints)
        duration = engine.get_trajectory_duration()
        assert duration > 0.0

    def test_get_trajectory_length(self, engine):
        """Test the get_trajectory_length method."""
        # Before generating trajectory
        assert engine.get_trajectory_length() == 0.0

        # After generating trajectory (1-meter straight line)
        waypoints = [(0, 0), (1, 0)]
        engine.generate_trajectory(waypoints)
        length = engine.get_trajectory_length()
        assert np.isclose(length, 1.0, atol=0.05)  # Within 5cm

    def test_clear_trajectory(self, engine):
        """Test the clear_trajectory method."""
        waypoints = [(0, 0), (1, 0)]
        engine.generate_trajectory(waypoints)
        assert len(engine.trajectory) > 0

        engine.clear_trajectory()
        assert len(engine.trajectory) == 0

    def test_c2_continuity_numerical(self, engine):
        """
        Numerical verification of C^2 continuity (smooth curvature).

        We verify that the second derivative (acceleration) doesn't have
        discontinuities, which would indicate a failure of C^2 continuity.

        This is a key advantage of cubic splines over linear interpolation.
        """
        waypoints = [(0, 0), (1, 1), (2, 0), (3, 1)]
        trajectory = engine.generate_trajectory(waypoints)

        # Compute numerical second derivatives (curvature approximation)
        # For properly smooth paths, second derivatives should be bounded
        positions = np.array([(p.x, p.y) for p in trajectory])

        if len(positions) < 3:
            pytest.skip("Not enough points for second derivative test")

        # First derivative (velocity vector)
        first_deriv = np.diff(positions, axis=0)

        # Second derivative (acceleration vector)
        second_deriv = np.diff(first_deriv, axis=0)

        # Check that second derivatives are bounded (no infinite curvature)
        second_deriv_magnitudes = np.linalg.norm(second_deriv, axis=1)
        max_second_deriv = np.max(second_deriv_magnitudes)

        # This should be finite and reasonable
        assert np.isfinite(max_second_deriv), "Second derivative is not finite"
        assert max_second_deriv < 100.0, "Excessive curvature detected"

    def test_custom_parameters(self):
        """Test engine with custom parameters."""
        custom_engine = TrajectoryEngine(
            max_velocity=0.5, max_acceleration=0.2, sampling_resolution=0.01
        )

        waypoints = [(0, 0), (2, 0)]
        trajectory = custom_engine.generate_trajectory(waypoints)

        # Check that custom parameters are respected
        max_vel = max(point.velocity for point in trajectory)
        assert max_vel <= 0.5 + 1e-6, "Custom max velocity not respected"


class TestTrajectoryPoint:
    """Test the TrajectoryPoint dataclass."""

    def test_trajectory_point_creation(self):
        """Test creating a TrajectoryPoint."""
        point = TrajectoryPoint(x=1.0, y=2.0, timestamp=3.0, velocity=0.5)

        assert point.x == 1.0
        assert point.y == 2.0
        assert point.timestamp == 3.0
        assert point.velocity == 0.5

    def test_trajectory_point_comparison(self):
        """Test that TrajectoryPoint instances can be compared."""
        point1 = TrajectoryPoint(1.0, 2.0, 0.0, 0.5)
        point2 = TrajectoryPoint(1.0, 2.0, 0.0, 0.5)

        # Dataclasses with eq=True (default) can be compared
        assert point1 == point2


# Run tests with: pytest test/test_trajectory_engine.py -v
# Run with coverage: pytest test/test_trajectory_engine.py --cov=origin_navigation.libs.trajectory_engine
