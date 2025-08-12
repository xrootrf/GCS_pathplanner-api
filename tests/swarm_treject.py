# -*- coding: utf-8 -*-
"""
***************************************************************************
Title:        swarm_treject
Author:       Senthilkumar Lakshmanan
Date:         06-05-2025
Description:  Brief description of swarm_treject
Copyright     (C) 2025, Senthilkumar Lakshmanan
Version:      1.0
Last Updated: 06-05-2025
***************************************************************************
"""

__author__ = 'Senthilkumar Lakshmanan'
__date__ = '06-05-2025'
__copyright__ = '(C) 2025, Senthilkumar Lakshmanan'

import numpy as np
import math
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# Constants
EARTH_RADIUS = 6371000  # Earth radius in meters
SAFETY_RADIUS = 1.0  # Safety radius per UAV (meters)
MIN_SAFE_DISTANCE = 2 * SAFETY_RADIUS  # Minimum distance to avoid collision
ANIMATION_FRAMES = 50  # Number of frames for animation
METERS_PER_WAYPOINT = 5  # Generate waypoint every 5 meters
ANIMATION_INTERVAL = 10  # Milliseconds between frames (controls animation speed)

# Function to convert lat/lon to Cartesian coordinates (flat-Earth approximation)
def latlon_to_cartesian(lat, lon, ref_lat, ref_lon):
    lat_rad = math.radians(lat)
    lon_rad = math.radians(lon)
    ref_lat_rad = math.radians(ref_lat)
    ref_lon_rad = math.radians(ref_lon)
    
    x = EARTH_RADIUS * (lon_rad - ref_lon_rad) * math.cos(ref_lat_rad)
    y = EARTH_RADIUS * (lat_rad - ref_lat_rad)
    return x, y

# Function to convert Cartesian coordinates to lat/lon
def cartesian_to_latlon(x, y, ref_lat, ref_lon):
    ref_lat_rad = math.radians(ref_lat)
    ref_lon_rad = math.radians(ref_lon)
    
    lat_rad = ref_lat_rad + y / EARTH_RADIUS
    lon_rad = ref_lon_rad + x / (EARTH_RADIUS * math.cos(ref_lat_rad))
    
    lat = math.degrees(lat_rad)
    lon = math.degrees(lon_rad)
    return lat, lon

# Function to compute Euclidean distance in Cartesian coordinates
def cartesian_distance(x1, y1, x2, y2):
    return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
# Function to rotate a point (x, y) by angle (degrees) around origin
def rotate_point(x, y, angle_deg):
    angle_rad = math.radians(angle_deg)
    cos_theta = math.cos(angle_rad)
    sin_theta = math.sin(angle_rad)
    x_new = x * cos_theta - y * sin_theta
    y_new = x * sin_theta + y * cos_theta
    return x_new, y_new

# Function to check for collisions
def check_collisions(uav_positions_cartesian):
    N = len(uav_positions_cartesian)
    for i in range(N):
        for j in range(i + 1, N):
            x1, y1 = uav_positions_cartesian[i]
            x2, y2 = uav_positions_cartesian[j]
            distance = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
            if distance < MIN_SAFE_DISTANCE:
                return False, (i, j, distance)
    return True, None

# Function to generate rotated positions and animate
def rotate_formation(initial_positions, rotation_angle):
    # Number of UAVs
    N = len(initial_positions)
    
    # Extract initial positions (lat, lon)
    uav_positions = np.array(initial_positions)  # Shape: (N, 2)

    # Compute centroid of initial positions
    centroid_lat = np.mean(uav_positions[:, 0])
    centroid_lon = np.mean(uav_positions[:, 1])

    # Use centroid as reference point for coordinate conversion
    ref_lat, ref_lon = centroid_lat, centroid_lon

    # Convert initial positions to Cartesian coordinates
    uav_cartesian = np.array([latlon_to_cartesian(lat, lon, ref_lat, ref_lon) 
                              for lat, lon in initial_positions])  # Shape: (N, 2)

    # Compute centroid in Cartesian coordinates
    centroid_x = np.mean(uav_cartesian[:, 0])
    centroid_y = np.mean(uav_cartesian[:, 1])

    # Compute relative positions of UAVs w.r.t. centroid
    relative_positions = uav_cartesian - np.array([centroid_x, centroid_y])

    # Apply rotation to relative positions for final state
    rotated_relative_positions = np.array([
        rotate_point(x, y, rotation_angle)
        for x, y in relative_positions
    ])

    # Compute final positions in Cartesian coordinates
    final_positions_cartesian = rotated_relative_positions + np.array([centroid_x, centroid_y])

    # Check for collisions
    is_safe, collision_info = check_collisions(final_positions_cartesian)
    if not is_safe:
        i, j, distance = collision_info
        print(f"Collision detected between UAV {i+1} and UAV {j+1}: Distance = {distance:.2f} meters")
        return None, None, None, is_safe

    # Convert FINAL positions back to lat/lon
    final_positions_latlon = np.array([
        cartesian_to_latlon(x, y, ref_lat, ref_lon)
        for x, y in final_positions_cartesian
    ])

    # Generate intermediate positions for animation (smooth rotation)
    angles = np.linspace(0, rotation_angle, ANIMATION_FRAMES)
    trajectories = []
    for i in range(N):
        # Rotate relative position for each angle
        traj_x = []
        traj_y = []
        for angle in angles:
            x_rot, y_rot = rotate_point(relative_positions[i, 0], relative_positions[i, 1], angle)
            x = centroid_x + x_rot
            y = centroid_y + y_rot
            traj_x.append(x)
            traj_y.append(y)
        # Convert trajectory to lat/lon
        traj_latlon = np.array([cartesian_to_latlon(x, y, ref_lat, ref_lon) 
                                for x, y in zip(traj_x, traj_y)])
        trajectories.append(traj_latlon)

    return trajectories, ref_lat, ref_lon, is_safe, final_positions_latlon

# Function to generate trajectories for N UAVs
# Function to generate trajectories for N UAVs with rotation
def generate_trajectories(initial_positions, goal_position, rotation_angle):
    # Number of UAVs
    N = len(initial_positions)
    
    # Extract initial positions (lat, lon)
    uav_positions = np.array(initial_positions)  # Shape: (N, 2)
    goal_lat, goal_lon = goal_position

    # Compute centroid of initial positions
    centroid_lat = np.mean(uav_positions[:, 0])
    centroid_lon = np.mean(uav_positions[:, 1])

    # Use centroid as reference point for coordinate conversion
    ref_lat, ref_lon = centroid_lat, centroid_lon

    # Convert initial positions and goal to Cartesian coordinates
    uav_cartesian = np.array([latlon_to_cartesian(lat, lon, ref_lat, ref_lon) 
                              for lat, lon in initial_positions])  # Shape: (N, 2)
    goal_x, goal_y = latlon_to_cartesian(goal_lat, goal_lon, ref_lat, ref_lon)

    # Compute centroid in Cartesian coordinates
    centroid_x = np.mean(uav_cartesian[:, 0])
    centroid_y = np.mean(uav_cartesian[:, 1])

    # Compute relative positions of UAVs w.r.t. centroid
    relative_positions = uav_cartesian - np.array([centroid_x, centroid_y])

    # Apply rotation to relative positions
    rotated_relative_positions = np.array([
        rotate_point(x, y, rotation_angle)
        for x, y in relative_positions
    ])

    # Compute distance from initial centroid to goal
    total_distance = cartesian_distance(centroid_x, centroid_y, goal_x, goal_y)

    # Number of waypoints (every 5 meters)
    num_waypoints = int(np.ceil(total_distance / METERS_PER_WAYPOINT)) + 1

    # Generate waypoints for centroid
    t = np.linspace(0, 1, num_waypoints)
    centroid_traj_x = centroid_x + t * (goal_x - centroid_x)
    centroid_traj_y = centroid_y + t * (goal_y - centroid_y)

    # Generate trajectories for each UAV
    trajectories = []
    for i in range(N):
        # Trajectory for UAV i: centroid trajectory + rotated relative position
        uav_traj_x = centroid_traj_x + rotated_relative_positions[i, 0]
        uav_traj_y = centroid_traj_y + rotated_relative_positions[i, 1]
        
        # Convert back to lat/lon
        uav_traj_latlon = np.array([cartesian_to_latlon(x, y, ref_lat, ref_lon) 
                                    for x, y in zip(uav_traj_x, uav_traj_y)])
        trajectories.append(uav_traj_latlon)

    return trajectories, ref_lat, ref_lon

# Example input for N UAVs (e.g., 4 UAVs)
# initial_positions = [
#     [40.0, -74.0],    # UAV1
#     [40.0, -74.001],  # UAV2
#     [40.001, -74.0],  # UAV3
#     [40.0, -73.999],  # UAV4
#     # Add more UAVs as needed, e.g., [39.999, -74.0], [40.001, -74.001]
# ]
# goal_position = [40.1, -74.1]  # Goal (centroid)

# Example input for 6 UAVs
# Initial positions (latitude, longitude)
# Note: These coordinates are for demonstration purposes and may not represent actual UAV positions.
# You can replace them with actual coordinates as needed.
# Example input for 6 UAVs
# initial_positions = [[11.538448266540385, 79.10006718749804],
#  [11.53739086755914, 79.10579037200336],
#  [11.535584996721752, 79.1097963341694],
#  [11.53328009974095, 79.10591727632811],
#  [11.532034333671206, 79.1016578394653],
#  [11.535957533410297, 79.10254651540066]]

initial_positions = [[11.534114621830312, 79.09266625723649],
 [11.534343470837456, 79.10076934888741],
 [11.535705762727275, 79.1084111374276],
 [11.531507396285079, 79.09312955644941],
 [11.53218893398467, 79.10123255933564],
 [11.533437642933421, 79.108874802819]]


goal_position = [11.490094830662542, 79.12532607278581]

rotation_angle = 90  # Rotate formation by 90 degrees clockwise

# Generate rotated positions and trajectories
trajectories, ref_lat, ref_lon, is_safe, final_positions_latlon = rotate_formation(initial_positions, rotation_angle)

# Print final positions if no collision
if is_safe:
    print("\nFinal Positions (lat, lon):")
    for i, (lat, lon) in enumerate(final_positions_latlon):
        print(f"UAV {i+1}: ({lat:.6f}, {lon:.6f})")
else:
    print("Animation skipped due to collision.")
    exit()

# Set up the plot
fig, ax = plt.subplots(figsize=(10, 8))
ax.set_xlabel('Longitude')
ax.set_ylabel('Latitude')
ax.set_title('Interactive UAV Formation Movement')
ax.grid(True)

# Plot the goal position
ax.plot(goal_position[1], goal_position[0], 'r*', markersize=15, label='Goal')

# Initialize plot elements for each UAV
N = len(initial_positions)
uav_plots = [ax.plot([], [], 'o-', markersize=10, label=f'UAV {i+1}')[0] for i in range(N)]
trail_plots = [ax.plot([], [], 'k-', alpha=0.3)[0] for i in range(N)]  # Trails
ax.legend()

# Store trail data
trails = [[] for _ in range(N)]

# Animation initialization function
def init():
    for uav_plot, trail_plot in zip(uav_plots, trail_plots):
        uav_plot.set_data([], [])
        trail_plot.set_data([], [])
    return uav_plots + trail_plots

# Animation update function
def update(frame):
    for i, (uav_plot, trail_plot, traj) in enumerate(zip(uav_plots, trail_plots, trajectories)):
        # Get position at current frame (interpolate if needed)
        if frame < len(traj):
            lat, lon = traj[frame]
        else:
            lat, lon = traj[-1]  # Stay at final position
            
        # Update UAV position
        uav_plot.set_data([lon], [lat])
        
        # Update trail
        trails[i].append((lon, lat))
        trail_lons, trail_lats = zip(*trails[i]) if trails[i] else ([], [])
        trail_plot.set_data(trail_lons, trail_lats)
    
    return uav_plots + trail_plots

# Create animation
num_frames = max(len(traj) for traj in trajectories)
ani = FuncAnimation(fig, update, frames=num_frames, init_func=init, 
                    blit=True, interval=ANIMATION_INTERVAL)

# Adjust plot limits
all_lats = [lat for traj in trajectories for lat, _ in traj] + [goal_position[0]]
all_lons = [lon for traj in trajectories for _, lon in traj] + [goal_position[1]]
ax.set_xlim(min(all_lons) - 0.005, max(all_lons) + 0.005)
ax.set_ylim(min(all_lats) - 0.005, max(all_lats) + 0.005)

# Show the plot
plt.show()

# Optional: Save the animation as a video (requires ffmpeg)
# ani.save('uav_movement.mp4', writer='ffmpeg', fps=10)