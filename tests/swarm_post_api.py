

from swarm_obstacle_avoidance import *
from swarm_treject4 import *


init_pos = [[11.534114621830312, 79.09266625723649],
            [11.534343470837456, 79.10076934888741],
            [11.535705762727275, 79.1084111374276],
            [11.531507396285079, 79.09312955644941],
            [11.53218893398467, 79.10123255933564],
            [11.533437642933421, 79.108874802819]]


uav_positions = [(lat, lon, 100) for lat, lon in init_pos]

# Spear-like formation: At least N points (angles in degrees, distances in meters)
fp = [
    (0, 0),      # Lead UAV (tip of the spear)
    (150, 500),   # Middle pair, left (30° from backward)
    (210, 500),   # Middle pair, right
    (135, 1000),  # Rear pair 1, left (45° from backward)
    (225, 1000),  # Rear pair 1, right
    (180, 1000),  # Rear pair 2, left (60° from backward)
    (240, 1500),  # Rear pair 2, right (extra point for N=7)
]

#       O  (Lead, 0m, 0°)
#      / \ 
#     O   O  (Middle pair, 50m, 150° and 210°)
#    /     \ 
#   O       O  (Rear pair 1, 100m, 135° and 225°)
#     \    /  
#       O            (Rear pair 2, 150m, 180°)
# Reference position (using a specific point)
# ref_position = (11.490094830662542, 79.12532607278581, 100)
ref_position = (11.533437642933421, 79.108874802819, 100)


goal_positions = [
    [11.490094830662542, 79.12532607278581],   # Goal 1
    [11.49700613572459, 79.14416926465583],    # Goal 2
    [11.512203905548589, 79.12703766673906],   # Goal 3
    [11.532331513447375, 79.14075158309879],   # Goal 4
    [11.49700613572459, 79.14416926465583]     # Goal 5
]

desired_relative_angle = 0

data = {}

data['init_pos'] = init_pos 
data['fp'] = fp
data['ref_position'] = ref_position
data['goal_positions'] = goal_positions
data['desired_relative_angle'] = desired_relative_angle




import requests

url = "http://127.0.0.1:8000/swarm_formation_trajectories"  # Use port 5000 for Flask
response = requests.post(url, json=data)
# print(response.json())
trajectories = response.json().get('trajectories', [])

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
N = len(init_pos)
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