#!/usr/bin/env python3
"""
Trajectory Visualization Script

This script demonstrates the trajectory generation offline without ROS.
Useful for:
- Debugging trajectory generation
- Understanding algorithm behavior
- Creating figures for documentation
- Testing parameter effects

Usage:
    python3 scripts/visualize_trajectory.py

Requires: matplotlib
    pip install matplotlib
"""

import sys
import os

# Add parent directory to path to import our package
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
import matplotlib.pyplot as plt
from origin_navigation.libs.trajectory_engine import TrajectoryEngine


def plot_trajectory(waypoints, trajectory, title="Trajectory Visualization"):
    """
    Plot the trajectory with waypoints and velocity profile.

    Args:
        waypoints: List of (x, y) waypoint tuples
        trajectory: List of TrajectoryPoint objects
        title: Plot title
    """
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))

    # Extract trajectory data
    x_traj = [p.x for p in trajectory]
    y_traj = [p.y for p in trajectory]
    t_traj = [p.timestamp for p in trajectory]
    v_traj = [p.velocity for p in trajectory]

    # Plot 1: Spatial trajectory
    ax1.plot(x_traj, y_traj, 'b-', linewidth=2, label='Smooth Trajectory')

    # Plot waypoints
    waypoints_array = np.array(waypoints)
    ax1.plot(waypoints_array[:, 0], waypoints_array[:, 1],
             'ro', markersize=10, label='Waypoints')

    # Annotate waypoints
    for i, (x, y) in enumerate(waypoints):
        ax1.annotate(f'  W{i}', xy=(x, y), fontsize=10, color='red')

    # Mark start and goal
    ax1.plot(waypoints[0][0], waypoints[0][1], 'go', markersize=15,
             label='Start', zorder=5)
    ax1.plot(waypoints[-1][0], waypoints[-1][1], 'mo', markersize=15,
             label='Goal', zorder=5)

    # Color trajectory by velocity
    scatter = ax1.scatter(x_traj, y_traj, c=v_traj, cmap='viridis',
                         s=20, alpha=0.6, zorder=3)
    plt.colorbar(scatter, ax=ax1, label='Velocity (m/s)')

    ax1.set_xlabel('X Position (m)', fontsize=12)
    ax1.set_ylabel('Y Position (m)', fontsize=12)
    ax1.set_title(f'{title}\nPath in XY Plane', fontsize=14)
    ax1.legend()
    ax1.grid(True, alpha=0.3)
    ax1.axis('equal')

    # Plot 2: Velocity profile
    ax2.plot(t_traj, v_traj, 'g-', linewidth=2, label='Velocity')
    ax2.fill_between(t_traj, 0, v_traj, alpha=0.3, color='green')

    # Annotate acceleration and deceleration phases
    max_v = max(v_traj)
    max_v_idx = v_traj.index(max_v)
    ax2.axvline(t_traj[max_v_idx], color='r', linestyle='--', alpha=0.5,
                label=f'Max Velocity ({max_v:.3f} m/s)')

    ax2.set_xlabel('Time (s)', fontsize=12)
    ax2.set_ylabel('Velocity (m/s)', fontsize=12)
    ax2.set_title('Velocity Profile (Trapezoidal)', fontsize=14)
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    return fig


def example_square_trajectory():
    """Demonstrate square trajectory."""
    print("=" * 60)
    print("Example 1: Square Trajectory")
    print("=" * 60)

    waypoints = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]

    engine = TrajectoryEngine(
        max_velocity=0.22,
        max_acceleration=0.1,
        sampling_resolution=0.05
    )

    trajectory = engine.generate_trajectory(waypoints)

    print(f"Waypoints: {len(waypoints)}")
    print(f"Trajectory Points: {len(trajectory)}")
    print(f"Total Distance: {engine.get_trajectory_length():.3f} m")
    print(f"Total Duration: {engine.get_trajectory_duration():.3f} s")
    print()

    plot_trajectory(waypoints, trajectory, "Square Trajectory")


def example_assignment_trajectory():
    """Demonstrate the assignment test case: [(0,0), (1,2), (2,0)]."""
    print("=" * 60)
    print("Example 2: Assignment Test Case")
    print("Waypoints: [(0,0), (1,2), (2,0)]")
    print("=" * 60)

    waypoints = [(0, 0), (1, 2), (2, 0)]

    engine = TrajectoryEngine(
        max_velocity=0.22,
        max_acceleration=0.1,
        sampling_resolution=0.05
    )

    trajectory = engine.generate_trajectory(waypoints)

    print(f"Waypoints: {len(waypoints)}")
    print(f"Trajectory Points: {len(trajectory)}")
    print(f"Total Distance: {engine.get_trajectory_length():.3f} m")
    print(f"Total Duration: {engine.get_trajectory_duration():.3f} s")
    print()

    # Verify continuity
    print("Sample trajectory points:")
    for i in range(0, len(trajectory), max(1, len(trajectory)//10)):
        p = trajectory[i]
        print(f"  t={p.timestamp:5.2f}s: ({p.x:5.2f}, {p.y:5.2f}) v={p.velocity:.3f} m/s")
    print()

    plot_trajectory(waypoints, trajectory, "Assignment Test Case: [(0,0), (1,2), (2,0)]")


def example_figure_eight():
    """Demonstrate figure-eight trajectory."""
    print("=" * 60)
    print("Example 3: Figure-Eight Trajectory")
    print("=" * 60)

    # Create figure-eight waypoints
    t = np.linspace(0, 2*np.pi, 16)
    x = np.sin(t)
    y = np.sin(t) * np.cos(t)
    waypoints = list(zip(x, y))

    engine = TrajectoryEngine(
        max_velocity=0.22,
        max_acceleration=0.1,
        sampling_resolution=0.05
    )

    trajectory = engine.generate_trajectory(waypoints)

    print(f"Waypoints: {len(waypoints)}")
    print(f"Trajectory Points: {len(trajectory)}")
    print(f"Total Distance: {engine.get_trajectory_length():.3f} m")
    print(f"Total Duration: {engine.get_trajectory_duration():.3f} s")
    print()

    plot_trajectory(waypoints, trajectory, "Figure-Eight Trajectory")


def compare_sampling_resolutions():
    """Compare different sampling resolutions."""
    print("=" * 60)
    print("Example 4: Sampling Resolution Comparison")
    print("=" * 60)

    waypoints = [(0, 0), (1, 2), (2, 0)]
    resolutions = [0.01, 0.05, 0.1]

    fig, axes = plt.subplots(1, 3, figsize=(18, 5))

    for i, res in enumerate(resolutions):
        engine = TrajectoryEngine(
            max_velocity=0.22,
            max_acceleration=0.1,
            sampling_resolution=res
        )
        trajectory = engine.generate_trajectory(waypoints)

        x_traj = [p.x for p in trajectory]
        y_traj = [p.y for p in trajectory]

        waypoints_array = np.array(waypoints)
        axes[i].plot(x_traj, y_traj, 'b-', linewidth=2)
        axes[i].plot(waypoints_array[:, 0], waypoints_array[:, 1],
                    'ro', markersize=10)
        axes[i].set_title(f'Resolution: {res}m\n{len(trajectory)} points')
        axes[i].set_xlabel('X (m)')
        axes[i].set_ylabel('Y (m)')
        axes[i].grid(True, alpha=0.3)
        axes[i].axis('equal')

        print(f"Resolution {res}m: {len(trajectory)} points")

    plt.tight_layout()
    print()


def main():
    """Run all examples."""
    print("\n")
    print("╔" + "="*58 + "╗")
    print("║" + " "*10 + "TRAJECTORY VISUALIZATION DEMO" + " "*19 + "║")
    print("║" + " "*15 + "Origin Navigation" + " "*26 + "║")
    print("╚" + "="*58 + "╝")
    print()

    try:
        # Run examples
        example_square_trajectory()
        example_assignment_trajectory()
        example_figure_eight()
        compare_sampling_resolutions()

        print("=" * 60)
        print("Visualization complete! Close the plot windows to exit.")
        print("=" * 60)

        plt.show()

    except ImportError as e:
        print(f"\n❌ Error: {e}")
        print("\nPlease install matplotlib:")
        print("  pip install matplotlib\n")
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
