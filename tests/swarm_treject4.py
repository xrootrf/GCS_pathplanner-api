"""
***************************************************************************
Title:        swarm_treject4
Author:       Senthilkumar Lakshmanan
Date:         06-05-2025
Description:  Brief description of swarm_treject4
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
METERS_PER_WAYPOINT = 5  # Waypoint every 5 meters during translation
ANIMATION_INTERVAL = 1  # Milliseconds between frames
ROTATION_FRAMES = 50  # Frames for each rotation phase
FPS = 10  # Frames per second for video saving
DESIRED_RELATIVE_ANGLE = 0  # Desired angle between formation front and trajectory (degrees)
DISTANCE_TOLERANCE = 0.1  # Tolerance for considering positions identical (meters)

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

# Function to compute bearing between two lat/lon points (degrees)
def calculate_bearing(lat1, lon1, lat2, lon2):
    lat1_rad = math.radians(lat1)
    lat2_rad = math.radians(lat2)
    lon_diff_rad = math.radians(lon2 - lon1)
    y = math.sin(lon_diff_rad) * math.cos(lat2_rad)
    x = math.cos(lat1_rad) * math.sin(lat2_rad) - \
        math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(lon_diff_rad)
    bearing_rad = math.atan2(y, x)
    bearing_deg = math.degrees(bearing_rad)
    return (bearing_deg + 360) % 360  # Normalize to [0, 360]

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

# Function to generate trajectories for multiple goals with consistent relative angle
def generate_trajectories(initial_positions, goal_positions, desired_relative_angle):
    # Number of UAVs and goals
    N = len(initial_positions)
    num_goals = len(goal_positions)
    
    # Initialize trajectories and other outputs
    trajectories = [[] for _ in range(N)]  # List of lat/lon trajectories per UAV
    rotation_angles = []
    is_safe = True
    collision_info = None
    current_positions = np.array(initial_positions)  # Shape: (N, 2)
    ref_lat, ref_lon = None, None
    prev_trajectory_bearing = None  # Store bearing for repeated goals

    # Process each goal
    for goal_idx, (goal_lat, goal_lon) in enumerate(goal_positions):
        print(f"\nProcessing Goal {goal_idx + 1}: ({goal_lat}, {goal_lon})")

        # Compute current centroid
        centroid_lat = np.mean(current_positions[:, 0])
        centroid_lon = np.mean(current_positions[:, 1])

        # Set reference point for coordinate conversion (use initial centroid for consistency)
        if goal_idx == 0:
            ref_lat, ref_lon = centroid_lat, centroid_lon

        # Convert current positions and goal to Cartesian coordinates
        uav_cartesian = np.array([latlon_to_cartesian(lat, lon, ref_lat, ref_lon) 
                                  for lat, lon in current_positions])
        goal_x, goal_y = latlon_to_cartesian(goal_lat, goal_lon, ref_lat, ref_lon)

        # Compute centroid in Cartesian coordinates
        centroid_x = np.mean(uav_cartesian[:, 0])
        centroid_y = np.mean(uav_cartesian[:, 1])

        # Compute relative positions w.r.t. centroid
        relative_positions = uav_cartesian - np.array([centroid_x, centroid_y])

        # Check if already at goal (within tolerance)
        total_distance = cartesian_distance(centroid_x, centroid_y, goal_x, goal_y)
        at_goal = total_distance < DISTANCE_TOLERANCE

        # Calculate rotation angle
        # Reference direction: bearing from centroid to UAV1
        ref_lat_uav1, ref_lon_uav1 = current_positions[0]  # UAV1
        ref_bearing = calculate_bearing(centroid_lat, centroid_lon, ref_lat_uav1, ref_lon_uav1)
        
        if at_goal:
            # Use previous trajectory bearing or default (e.g., 0°) if first goal
            trajectory_bearing = prev_trajectory_bearing if prev_trajectory_bearing is not None else 0
            print(f"Already at Goal {goal_idx + 1} (distance: {total_distance:.2f} meters), "
                  f"using previous trajectory bearing: {trajectory_bearing:.2f}°")
        else:
            # Trajectory direction: bearing from centroid to goal
            trajectory_bearing = calculate_bearing(centroid_lat, centroid_lon, goal_lat, goal_lon)
            prev_trajectory_bearing = trajectory_bearing  # Update for next goal

        # Desired formation bearing: trajectory bearing + desired relative angle
        desired_formation_bearing = (trajectory_bearing + desired_relative_angle) % 360
        
        # Rotation angle: difference between desired formation bearing and reference bearing
        rotation_angle = (desired_formation_bearing - ref_bearing) % 360
        if rotation_angle > 180:
            rotation_angle -= 360  # Use shortest rotation
        rotation_angles.append(rotation_angle)
        print(f"Rotation angle for Goal {goal_idx + 1}: {rotation_angle:.2f} degrees "
              f"(relative angle: {desired_relative_angle}°)")
        # Apply rotation to relative positions
        rotated_relative_positions = np.array([
            rotate_point(x, y, rotation_angle)
            for x, y in relative_positions
        ])

        # Check collisions after rotation
        rotated_positions_cartesian = rotated_relative_positions + np.array([centroid_x, centroid_y])
        is_safe, collision_info = check_collisions(rotated_positions_cartesian)
        if not is_safe:
            i, j, distance = collision_info
            print(f"Collision detected at Goal {goal_idx + 1} between UAV {i+1} and UAV {j+1}: "
                  f"Distance = {distance:.2f} meters")
            return None, None, None, is_safe, None, None

        # Generate trajectories for this goal
        traj_x_list = [[] for _ in range(N)]
        traj_y_list = [[] for _ in range(N)]
        
        # Rotation phase
        for i in range(N):
            angles = np.linspace(0, rotation_angle, ROTATION_FRAMES)
            for angle in angles:
                x_rot, y_rot = rotate_point(relative_positions[i, 0], relative_positions[i, 1], angle)
                x = centroid_x + x_rot
                y = centroid_y + y_rot
                traj_x_list[i].append(x)
                traj_y_list[i].append(y)

        # Translation phase (skip if at goal)
        if not at_goal:
            # Number of waypoints for translation (every 5 meters)
            num_translation_waypoints = int(np.ceil(total_distance / METERS_PER_WAYPOINT)) + 1

            # Generate waypoints for centroid during translation
            t = np.linspace(0, 1, num_translation_waypoints)
            centroid_traj_x = centroid_x + t * (goal_x - centroid_x)
            centroid_traj_y = centroid_y + t * (goal_y - centroid_y)

            # Add translation waypoints
            for i in range(N):
                for j in range(num_translation_waypoints):
                    x = centroid_traj_x[j] + rotated_relative_positions[i, 0]
                    y = centroid_traj_y[j] + rotated_relative_positions[i, 1]
                    traj_x_list[i].append(x)
                    traj_y_list[i].append(y)
        else:
            # Add a single waypoint to maintain position
            for i in range(N):
                x = centroid_x + rotated_relative_positions[i, 0]
                y = centroid_y + rotated_relative_positions[i, 1]
                traj_x_list[i].append(x)
                traj_y_list[i].append(y)

        # Convert trajectories to lat/lon and append
        for i in range(N):
            traj_latlon = np.array([cartesian_to_latlon(x, y, ref_lat, ref_lon) 
                                    for x, y in zip(traj_x_list[i], traj_y_list[i])])
            trajectories[i].extend(traj_latlon)

        # Update current positions for next goal
        current_positions = np.array([
            cartesian_to_latlon(
                traj_x_list[i][-1],
                traj_y_list[i][-1],
                ref_lat, ref_lon
            )
            for i in range(N)
        ])

    # Final positions (after last goal)
    final_positions_latlon = current_positions

    return trajectories, ref_lat, ref_lon, is_safe, final_positions_latlon, rotation_angles


if __name__ == "__main__":

    # Provided input
    initial_positions = [
        [11.534114621830312, 79.09266625723649],   # UAV1
        [11.534343470837456, 79.10076934888741],   # UAV2
        [11.535705762727275, 79.1084111374276],    # UAV3
        [11.531507396285079, 79.09312955644941],   # UAV4
        [11.53218893398467, 79.10123255933564],    # UAV5
        [11.533437642933421, 79.108874802819]      # UAV6
    ]
    goal_positions = [
        [11.490094830662542, 79.12532607278581],   # Goal 1
        [11.49700613572459, 79.14416926465583],    # Goal 2
        [11.512203905548589, 79.12703766673906],   # Goal 3
        [11.532331513447375, 79.14075158309879],   # Goal 4
        [11.49700613572459, 79.14416926465583]     # Goal 5
    ]
    desired_relative_angle = 0  # Formation front aligns with trajectory (0° offset)

    # Generate trajectories
    trajectories, ref_lat, ref_lon, is_safe, final_positions_latlon, rotation_angles = generate_trajectories(
        initial_positions, goal_positions, desired_relative_angle
    )

    # Print final positions if no collision
    if is_safe:
        print("\nFinal Positions (lat, lon) after all goals:")
        for i, (lat, lon) in enumerate(final_positions_latlon):
            print(f"UAV {i+1}: ({lat:.6f}, {lon:.6f})")
    else:
        print("Animation skipped due to collision.")
        exit()

    # Set up the plot
    fig, ax = plt.subplots(figsize=(10, 8))
    ax.set_xlabel('Longitude')
    ax.set_ylabel('Latitude')
    ax.set_title(f'UAV Formation: Consistent Trajectory Angle ({desired_relative_angle}° Offset)')
    ax.grid(True)

    # Plot goal positions
    for idx, (goal_lat, goal_lon) in enumerate(goal_positions):
        ax.plot(goal_lon, goal_lat, 'r*', markersize=15, label=f'Goal {idx+1}' if idx == 0 else None)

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
            # Get position at current frame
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
    all_lats = [lat for traj in trajectories for lat, _ in traj] + [lat for lat, _ in goal_positions]
    all_lons = [lon for traj in trajectories for _, lon in traj] + [lon for _, lon in goal_positions]
    ax.set_xlim(min(all_lons) - 0.005, max(all_lons) + 0.005)
    ax.set_ylim(min(all_lats) - 0.005, max(all_lats) + 0.005)

    # Show the plot
    plt.show()

    # Save the animation as a video
    # ani.save('uav_consistent_trajectory_angle.mp4', writer='ffmpeg', fps=FPS)