import numpy as np
import math
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# Constants
EARTH_RADIUS = 6371000  # Earth radius in meters
SAFETY_RADIUS = 1.0  # Safety radius per UAV (meters)
MIN_SAFE_DISTANCE = 2 * SAFETY_RADIUS  # Minimum distance to avoid collision
METERS_PER_WAYPOINT = 5  # Waypoint every 5 meters during translation
ANIMATION_INTERVAL = 100  # Milliseconds between frames
ROTATION_FRAMES = 50  # Frames for each rotation phase
FPS = 10  # Frames per second for video saving
DISTANCE_TOLERANCE = 0.1  # Tolerance for considering positions identical (meters)
TRANSLATION_SPEED = 10.0  # Constant translation speed (m/s)
ROTATION_TIME = 5.0  # Time to complete rotation (seconds)
MAX_SPEED = 15.0  # Maximum allowed speed (m/s)
MIN_SPEED = 1.0  # Minimum allowed speed (m/s)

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

# Function to calculate angle between trajectory and orientation
def calculate_trajectory_orientation_angle(centroid_lat, centroid_lon, uav1_lat, uav1_lon, goal_lat, goal_lon, at_goal=False, prev_trajectory_bearing=None):
    if at_goal and prev_trajectory_bearing is not None:
        trajectory_bearing = prev_trajectory_bearing
    else:
        trajectory_bearing = calculate_bearing(centroid_lat, centroid_lon, goal_lat, goal_lon)
    orientation_bearing = calculate_bearing(centroid_lat, centroid_lon, uav1_lat, uav1_lon)
    angle_diff = (orientation_bearing - trajectory_bearing) % 360
    if angle_diff > 180:
        angle_diff -= 360  # Normalize to [-180, 180]
    return angle_diff, trajectory_bearing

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

# Function to calculate velocities for each trajectory waypoint
def calculate_velocities(total_distance, rotation_angle, relative_positions, at_goal, trajectory_bearing, rotation_frames, translation_waypoints):
    N = len(relative_positions)
    # Translation velocity (same for all UAVs)
    if at_goal:
        translation_velocity = 0.0
        translation_time = 0.0
    else:
        translation_velocity = TRANSLATION_SPEED
        translation_time = total_distance / translation_velocity if total_distance > 0 else 0.0

    # Rotation velocity (varies by UAV)
    angular_velocity = rotation_angle / ROTATION_TIME if ROTATION_TIME > 0 else 0.0  # deg/s
    rotation_velocities = []
    for i in range(N):
        r = math.sqrt(relative_positions[i, 0]**2 + relative_positions[i, 1]**2)
        v_rot = abs(angular_velocity * math.pi / 180 * r)
        v_rot = min(max(v_rot, MIN_SPEED), MAX_SPEED) if v_rot > 0 else 0.0
        rotation_velocities.append(v_rot)

    # Velocity profile per waypoint
    trajectory_velocities = [[] for _ in range(N)]
    for i in range(N):
        # Rotation phase
        for _ in range(rotation_frames):
            trajectory_velocities[i].append(rotation_velocities[i])  # Magnitude only
        # Translation phase
        if not at_goal:
            for _ in range(translation_waypoints):
                trajectory_velocities[i].append(translation_velocity)
        else:
            trajectory_velocities[i].append(0.0)  # Single waypoint with zero velocity

    return translation_velocity, translation_time, angular_velocity, rotation_velocities, trajectory_velocities

# Function to generate trajectories for multiple goals with provided rotation angles
def generate_trajectories(initial_positions, goal_positions, rotation_angles):
    N = len(initial_positions)
    num_goals = len(goal_positions)
    
    if len(rotation_angles) < num_goals:
        print(f"Warning: rotation_angles length ({len(rotation_angles)}) < num_goals ({num_goals}). "
              f"Using last angle or 0 for remaining goals.")
        rotation_angles = rotation_angles + [rotation_angles[-1] if rotation_angles else 0] * (num_goals - len(rotation_angles))
    
    trajectories_latlon = [[] for _ in range(N)]
    trajectories_cartesian = [[] for _ in range(N)]
    all_trajectory_velocities = [[] for _ in range(N)]  # Store velocities per waypoint
    is_safe = True
    collision_info = None
    current_positions = np.array(initial_positions)
    ref_lat, ref_lon = None, None
    prev_trajectory_bearing = None

    # Store velocities for output
    translation_velocities = []
    translation_times = []
    angular_velocities = []
    rotation_velocities_list = []

    for goal_idx, (goal_lat, goal_lon) in enumerate(goal_positions):
        print(f"\nProcessing Goal {goal_idx + 1}: ({goal_lat}, {goal_lon})")

        centroid_lat = np.mean(current_positions[:, 0])
        centroid_lon = np.mean(current_positions[:, 1])

        if goal_idx == 0:
            ref_lat, ref_lon = centroid_lat, centroid_lon

        uav_cartesian = np.array([latlon_to_cartesian(lat, lon, ref_lat, ref_lon) 
                                  for lat, lon in current_positions])
        goal_x, goal_y = latlon_to_cartesian(goal_lat, goal_lon, ref_lat, ref_lon)

        centroid_x = np.mean(uav_cartesian[:, 0])
        centroid_y = np.mean(uav_cartesian[:, 1])
        relative_positions = uav_cartesian - np.array([centroid_x, centroid_y])

        total_distance = cartesian_distance(centroid_x, centroid_y, goal_x, goal_y)
        at_goal = total_distance < DISTANCE_TOLERANCE

        rotation_angle = rotation_angles[goal_idx]
        print(f"Applying rotation angle for Goal {goal_idx + 1}: {rotation_angle:.2f} degrees")

        # Compute number of translation waypoints
        num_translation_waypoints = int(np.ceil(total_distance / METERS_PER_WAYPOINT)) + 1 if not at_goal else 1

        # Calculate velocities
        translation_velocity, translation_time, angular_velocity, rotation_velocities, trajectory_velocities = calculate_velocities(
            total_distance, rotation_angle, relative_positions, at_goal, 
            prev_trajectory_bearing if at_goal else calculate_bearing(centroid_lat, centroid_lon, goal_lat, goal_lon)[0],
            ROTATION_FRAMES, num_translation_waypoints
        )
        translation_velocities.append(translation_velocity)
        translation_times.append(translation_time)
        angular_velocities.append(angular_velocity)
        rotation_velocities_list.append(rotation_velocities)
        print(f"Translation velocity: {translation_velocity:.2f} m/s, Time: {translation_time:.2f} s")
        print(f"Angular velocity: {angular_velocity:.2f} deg/s")
        print("Rotation linear velocities (m/s): " + ", ".join(f"UAV {i+1}: {v:.2f}" for i, v in enumerate(rotation_velocities)))

        rotated_relative_positions = np.array([
            rotate_point(x, y, rotation_angle)
            for x, y in relative_positions
        ])

        rotated_positions_cartesian = rotated_relative_positions + np.array([centroid_x, centroid_y])
        is_safe, collision_info = check_collisions(rotated_positions_cartesian)
        if not is_safe:
            i, j, distance = collision_info
            print(f"Collision detected at Goal {goal_idx + 1} between UAV {i+1} and UAV {j+1}: "
                  f"Distance = {distance:.2f} meters")
            return None, None, None, is_safe, None, None, None, None

        uav1_x, uav1_y = rotated_positions_cartesian[0]
        uav1_lat, uav1_lon = cartesian_to_latlon(uav1_x, uav1_y, ref_lat, ref_lon)
        angle_diff, trajectory_bearing = calculate_trajectory_orientation_angle(
            centroid_lat, centroid_lon, uav1_lat, uav1_lon, goal_lat, goal_lon, 
            at_goal, prev_trajectory_bearing
        )
        print(f"Angle between trajectory and orientation for Goal {goal_idx + 1}: {angle_diff:.2f} degrees")
        if not at_goal:
            prev_trajectory_bearing = trajectory_bearing

        traj_x_list = [[] for _ in range(N)]
        traj_y_list = [[] for _ in range(N)]
        
        for i in range(N):
            angles = np.linspace(0, rotation_angle, ROTATION_FRAMES)
            for angle in angles:
                x_rot, y_rot = rotate_point(relative_positions[i, 0], relative_positions[i, 1], angle)
                x = centroid_x + x_rot
                y = centroid_y + y_rot
                traj_x_list[i].append(x)
                traj_y_list[i].append(y)

        if not at_goal:
            t = np.linspace(0, 1, num_translation_waypoints)
            centroid_traj_x = centroid_x + t * (goal_x - centroid_x)
            centroid_traj_y = centroid_y + t * (goal_y - centroid_y)
            for i in range(N):
                for j in range(num_translation_waypoints):
                    x = centroid_traj_x[j] + rotated_relative_positions[i, 0]
                    y = centroid_traj_y[j] + rotated_relative_positions[i, 1]
                    traj_x_list[i].append(x)
                    traj_y_list[i].append(y)
        else:
            for i in range(N):
                x = centroid_x + rotated_relative_positions[i, 0]
                y = centroid_y + rotated_relative_positions[i, 1]
                traj_x_list[i].append(x)
                traj_y_list[i].append(y)

        for i in range(N):
            traj_latlon = np.array([cartesian_to_latlon(x, y, ref_lat, ref_lon) 
                                    for x, y in zip(traj_x_list[i], traj_y_list[i])])
            traj_cartesian = np.array(list(zip(traj_x_list[i], traj_y_list[i])))
            trajectories_latlon[i].extend(traj_latlon)
            trajectories_cartesian[i].extend(traj_cartesian)
            all_trajectory_velocities[i].extend(trajectory_velocities[i])

        current_positions = np.array([
            cartesian_to_latlon(
                traj_x_list[i][-1],
                traj_y_list[i][-1],
                ref_lat, ref_lon
            )
            for i in range(N)
        ])

    final_positions_latlon = current_positions
    final_positions_cartesian = np.array([latlon_to_cartesian(lat, lon, ref_lat, ref_lon)
                                         for lat, lon in final_positions_latlon])

    return (trajectories_latlon, trajectories_cartesian, ref_lat, ref_lon, 
            is_safe, final_positions_latlon, final_positions_cartesian, 
            (translation_velocities, translation_times, angular_velocities, rotation_velocities_list, all_trajectory_velocities))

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
rotation_angles = [118.00, 132.00, -55.00, 100.00, 0.00]  # Replace with your own

# Generate trajectories
(trajectories_latlon, trajectories_cartesian, ref_lat, ref_lon, is_safe, 
 final_positions_latlon, final_positions_cartesian, velocities) = generate_trajectories(
    initial_positions, goal_positions, rotation_angles
)
translation_velocities, translation_times, angular_velocities, rotation_velocities_list, all_trajectory_velocities = velocities

# Print final positions and velocity summary if no collision
if is_safe:
    print("\nFinal Positions (lat, lon) after all goals:")
    for i, (lat, lon) in enumerate(final_positions_latlon):
        print(f"UAV {i+1}: ({lat:.6f}, {lon:.6f})")
    print("\nFinal Positions (x, y) in Cartesian (meters):")
    for i, (x, y) in enumerate(final_positions_cartesian):
        print(f"UAV {i+1}: ({x:.2f}, {y:.2f})")
    print("\nVelocity Summary (average per goal):")
    for goal_idx in range(len(goal_positions)):
        print(f"\nGoal {goal_idx + 1}:")
        print(f"  Translation velocity: {translation_velocities[goal_idx]:.2f} m/s")
        print(f"  Translation time: {translation_times[goal_idx]:.2f} s")
        print(f"  Angular velocity: {angular_velocities[goal_idx]:.2f} deg/s")
        print("  Rotation linear velocities (m/s): " + ", ".join(f"UAV {i+1}: {v:.2f}" for i, v in enumerate(rotation_velocities_list[goal_idx])))
else:
    print("Animation skipped due to collision.")
    exit()

# Set up the plot with two subplots
fig = plt.figure(figsize=(12, 6))

# Latitude-Longitude subplot
ax_latlon = fig.add_subplot(121)
ax_latlon.set_xlabel('Longitude')
ax_latlon.set_ylabel('Latitude')
ax_latlon.set_title('Lat-Lon: UAV Formation Trajectories')
ax_latlon.grid(True)

# Cartesian subplot
ax_cartesian = fig.add_subplot(122)
ax_cartesian.set_xlabel('X (meters)')
ax_cartesian.set_ylabel('Y (meters)')
ax_cartesian.set_title('Cartesian: UAV Formation Trajectories')
ax_cartesian.grid(True)
ax_cartesian.set_aspect('equal')

# Plot goal positions
goal_positions_cartesian = [latlon_to_cartesian(lat, lon, ref_lat, ref_lon) 
                           for lat, lon in goal_positions]
for idx, ((goal_lat, goal_lon), (goal_x, goal_y)) in enumerate(zip(goal_positions, goal_positions_cartesian)):
    ax_latlon.plot(goal_lon, goal_lat, 'r*', markersize=15, label=f'Goal {idx+1}' if idx == 0 else None)
    ax_cartesian.plot(goal_x, goal_y, 'r*', markersize=15, label=f'Goal {idx+1}' if idx == 0 else None)

# Initialize plot elements for each UAV
N = len(initial_positions)
uav_plots_latlon = [ax_latlon.plot([], [], 'o-', markersize=10, label=f'UAV {i+1}')[0] for i in range(N)]
trail_plots_latlon = [ax_latlon.plot([], [], 'k-', alpha=0.3)[0] for i in range(N)]
uav_plots_cartesian = [ax_cartesian.plot([], [], 'o-', markersize=10, label=f'UAV {i+1}')[0] for i in range(N)]
trail_plots_cartesian = [ax_cartesian.plot([], [], 'k-', alpha=0.3)[0] for i in range(N)]
ax_latlon.legend()

# Store trail data
trails_latlon = [[] for _ in range(N)]
trails_cartesian = [[] for _ in range(N)]

# Animation initialization function
def init():
    for uav_plot, trail_plot in zip(uav_plots_latlon + uav_plots_cartesian, 
                                    trail_plots_latlon + trail_plots_cartesian):
        uav_plot.set_data([], [])
        trail_plot.set_data([], [])
    return uav_plots_latlon + trail_plots_latlon + uav_plots_cartesian + trail_plots_cartesian

# Animation update function
def update(frame):
    for i in range(N):
        traj_latlon = trajectories_latlon[i]
        if frame < len(traj_latlon):
            lat, lon = traj_latlon[frame]
        else:
            lat, lon = traj_latlon[-1]
        uav_plots_latlon[i].set_data([lon], [lat])
        trails_latlon[i].append((lon, lat))
        trail_lons, trail_lats = zip(*trails_latlon[i]) if trails_latlon[i] else ([], [])
        trail_plots_latlon[i].set_data(trail_lons, trail_lats)

        traj_cartesian = trajectories_cartesian[i]
        if frame < len(traj_cartesian):
            x, y = traj_cartesian[frame]
        else:
            x, y = traj_cartesian[-1]
        uav_plots_cartesian[i].set_data([x], [y])
        trails_cartesian[i].append((x, y))
        trail_xs, trail_ys = zip(*trails_cartesian[i]) if trails_cartesian[i] else ([], [])
        trail_plots_cartesian[i].set_data(trail_xs, trail_ys)

    return uav_plots_latlon + trail_plots_latlon + uav_plots_cartesian + trail_plots_cartesian

# Create animation
num_frames = max(len(traj) for traj in trajectories_latlon)
ani = FuncAnimation(fig, update, frames=num_frames, init_func=init, 
                    blit=True, interval=ANIMATION_INTERVAL)

# Adjust plot limits
all_lats = [lat for traj in trajectories_latlon for lat, _ in traj] + [lat for lat, _ in goal_positions]
all_lons = [lon for traj in trajectories_latlon for _, lon in traj] + [lon for _, lon in goal_positions]
all_xs = [x for traj in trajectories_cartesian for x, _ in traj] + [x for x, _ in goal_positions_cartesian]
all_ys = [y for traj in trajectories_cartesian for _, y in traj] + [y for _, y in goal_positions_cartesian]
ax_latlon.set_xlim(min(all_lons) - 0.005, max(all_lons) + 0.005)
ax_latlon.set_ylim(min(all_lats) - 0.005, max(all_lats) + 0.005)
ax_cartesian.set_xlim(min(all_xs) - 500, max(all_xs) + 500)
ax_cartesian.set_ylim(min(all_ys) - 500, max(all_ys) + 500)

# Tight layout to prevent overlap
plt.tight_layout()

# Show the plot
plt.show()

# # Save the animation as a video (use ffmpeg if available, fallback to Pillow)
# try:
#     ani.save('uav_trajectory_both_domains.mp4', writer='ffmpeg', fps=FPS)
# except ValueError as e:
#     print(f"Error saving with ffmpeg: {e}")
#     print("Falling back to Pillow writer (saving as GIF).")
#     ani.save('uav_trajectory_both_domains.gif', writer='pillow', fps=FPS)