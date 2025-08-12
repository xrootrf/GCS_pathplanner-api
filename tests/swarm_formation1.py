import math
import matplotlib.pyplot as plt
import numpy as np

def haversine_distance(lat1, lon1, lat2, lon2):
    """
    Calculate the great-circle distance between two points on Earth.
    
    Args:
        lat1, lon1 (float): Latitude and longitude of first point in degrees
        lat2, lon2 (float): Latitude and longitude of second point in degrees
    
    Returns:
        float: Distance in meters
    """
    R = 6371000  # Earth's radius in meters
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
    
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    
    a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    
    return R * c

def calculate_new_position(ref_lat, ref_lon, ref_alt, angle_deg, distance_m):
    """
    Calculate new position given a reference point, angle, and distance.
    
    Args:
        ref_lat (float): Reference latitude in degrees
        ref_lon (float): Reference longitude in degrees
        ref_alt (float): Reference altitude in meters
        angle_deg (float): Bearing angle in degrees (0 = North, clockwise)
        distance_m (float): Distance to move in meters
    
    Returns:
        tuple: (new_lat, new_lon, new_alt) in degrees, degrees, meters
    """
    R = 6371000  # Earth's radius in meters
    
    lat1 = math.radians(ref_lat)
    lon1 = math.radians(ref_lon)
    bearing = math.radians(angle_deg)
    angular_distance = distance_m / R
    
    lat2 = math.asin(
        math.sin(lat1) * math.cos(angular_distance) +
        math.cos(lat1) * math.sin(angular_distance) * math.cos(bearing)
    )
    
    lon2 = lon1 + math.atan2(
        math.sin(bearing) * math.sin(angular_distance) * math.cos(lat1),
        math.cos(angular_distance) - math.sin(lat1) * math.sin(lat2)
    )
    
    new_lat = math.degrees(lat2)
    new_lon = math.degrees(lon2)
    new_alt = ref_alt
    
    return new_lat, new_lon, new_alt

def latlon_to_cartesian(lat, lon, ref_lat, ref_lon):
    """
    Convert latitude-longitude to Cartesian coordinates relative to reference point.
    
    Args:
        lat, lon (float): Latitude and longitude in degrees
        ref_lat, ref_lon (float): Reference latitude and longitude in degrees
    
    Returns:
        tuple: (x, y) in meters (x = East-West, y = North-South)
    """
    meters_per_deg_lat = 111139
    meters_per_deg_lon = 111139 * math.cos(math.radians(ref_lat))
    
    x = (lon - ref_lon) * meters_per_deg_lon
    y = (lat - ref_lat) * meters_per_deg_lat
    
    return x, y

def formation_to_cartesian(angle_deg, distance_m):
    """
    Convert formation point (angle, distance) to Cartesian coordinates.
    
    Args:
        angle_deg (float): Angle in degrees (0 = North, clockwise)
        distance_m (float): Distance in meters
    
    Returns:
        tuple: (x, y) in meters (x = East-West, y = North-South)
    """
    angle_rad = math.radians(angle_deg)
    x = distance_m * math.sin(angle_rad)
    y = distance_m * math.cos(angle_rad)
    return x, y

def visualize_formation_cartesian(initial_positions, final_positions, ref_position, fp):
    """
    Visualize initial and final UAV positions in Cartesian coordinates.
    
    Args:
        initial_positions (list): List of (lat, lon, alt) for initial UAV positions
        final_positions (list): List of (lat, lon, alt) for final UAV positions
        ref_position (tuple): Reference (lat, lon, alt)
        fp (list): Formation points (angle_deg, distance_m)
    """
    plt.figure(figsize=(8, 8))
    
    ref_lat, ref_lon, _ = ref_position
    
    # Convert initial positions to Cartesian
    init_xy = [latlon_to_cartesian(lat, lon, ref_lat, ref_lon) for lat, lon, _ in initial_positions]
    init_x, init_y = zip(*init_xy)
    
    # Convert final positions to Cartesian
    final_xy = [latlon_to_cartesian(lat, lon, ref_lat, ref_lon) for lat, lon, _ in final_positions]
    final_x, final_y = zip(*final_xy)
    
    # Plot initial positions (red)
    plt.scatter(init_x, init_y, c='red', label='Initial Positions', s=100, marker='o')
    # Plot final positions (blue)
    plt.scatter(final_x, final_y, c='blue', label='Final Positions (Spear)', s=100, marker='^')
    
    # Plot reference position (green star at origin)
    plt.scatter([0], [0], c='green', label='Reference Position', s=200, marker='*')
    
    # Plot movement lines
    for i in range(len(initial_positions)):
        plt.plot(
            [init_x[i], final_x[i]],
            [init_y[i], final_y[i]],
            'k--', alpha=0.5
        )
    
    # Label UAVs
    for i in range(len(initial_positions)):
        plt.text(init_x[i], init_y[i], f'UAV{i+1}', fontsize=10, ha='right')
        plt.text(final_x[i], final_y[i], f'UAV{i+1}', fontsize=10, ha='left')
    
    plt.xlabel('X (meters, East-West)')
    plt.ylabel('Y (meters, North-South)')
    plt.title(f'UAV Spear Formation: {len(initial_positions)} UAVs in Cartesian Coordinates')
    plt.grid(True)
    plt.legend()
    plt.axis('equal')
    
    # Save the plot
    plt.savefig('spear_formation_cartesian.png')
    plt.close()

def move_uavs_to_formation(uav_positions, fp, ref_position=None, Isplot=False):
    """
    Move N UAVs to a spear-like formation, assigning each to the closest formation position.
    
    Args:
        uav_positions (list): List of N tuples (lat, lon, alt) for initial UAV positions
        fp (list): List of at least N tuples (angle_deg, distance_m) for spear formation
        ref_position (tuple, optional): Reference (lat, lon, alt). If None, use centroid.
    
    Returns:
        list: List of new positions (lat, lon, alt)
    """
    N = len(uav_positions)
    if len(fp) < N:
        raise ValueError(f"Formation requires at least {N} points, but only {len(fp)} provided.")
    
    # Calculate reference position (centroid if not provided)
    if ref_position is None:
        avg_lat = sum(pos[0] for pos in uav_positions) / N
        avg_lon = sum(pos[1] for pos in uav_positions) / N
        avg_alt = sum(pos[2] for pos in uav_positions) / N
        ref_position = (avg_lat, avg_lon, avg_alt)
    
    ref_lat, ref_lon, ref_alt = ref_position
    
    # Use first N formation points
    formation_points = [
        calculate_new_position(ref_lat, ref_lon, ref_alt, angle, distance)
        for angle, distance in fp[:N]
    ]
    
    # Initialize assignments
    new_positions = [None] * N
    available_points = list(range(N))
    
    # Assign each UAV to the closest formation point
    for uav_idx, (uav_lat, uav_lon, uav_alt) in enumerate(uav_positions):
        min_distance = float('inf')
        best_point_idx = None
        
        # Find the closest available formation point
        for point_idx in available_points:
            form_lat, form_lon, _ = formation_points[point_idx]
            distance = haversine_distance(uav_lat, uav_lon, form_lat, form_lon)
            if distance < min_distance:
                min_distance = distance
                best_point_idx = point_idx
        
        # Assign the UAV to the closest point
        new_positions[uav_idx] = formation_points[best_point_idx]
        available_points.remove(best_point_idx)
    
    # Visualize the formation in Cartesian coordinates
    if Isplot:
        visualize_formation_cartesian(uav_positions, new_positions, ref_position, fp)
    
    return new_positions

# Example usage
if __name__ == "__main__":
    # Initial UAV positions: N=6 UAVs near New York (lat, lon, alt)
    uav_positions = [
        (40.7128, -74.0060, 100),  # UAV1
        (40.7130, -74.0065, 100),  # UAV2
        (40.7126, -74.0055, 100),  # UAV3
        (40.7132, -74.0062, 100),  # UAV4
        (40.7124, -74.0058, 100),  # UAV5
        (40.7134, -74.0068, 100),  # UAV6
    ]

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
        (150, 50),   # Middle pair, left (30° from backward)
        (210, 50),   # Middle pair, right
        (135, 100),  # Rear pair 1, left (45° from backward)
        (225, 100),  # Rear pair 1, right
        (180, 100),  # Rear pair 2, left (60° from backward)
        (240, 150),  # Rear pair 2, right (extra point for N=7)
    ]
    
#       O  (Lead, 0m, 0°)
#      / \ 
#     O   O  (Middle pair, 50m, 150° and 210°)
#    /     \ 
#   O       O  (Rear pair 1, 100m, 135° and 225°)
#  /          
# O            (Rear pair 2, 150m, 120°)
    # Reference position (using a specific point)
    # ref_position = (11.490094830662542, 79.12532607278581, 100)
    ref_position = (11.533437642933421, 79.108874802819, 100)
    
    # Calculate new positions
    new_positions = move_uavs_to_formation(uav_positions, fp, ref_position)
    
    # Print results
    print(f"New UAV Positions (Spear Formation, N={len(uav_positions)}):")
    for i, pos in enumerate(new_positions):
        print(f"UAV {i+1}: Lat={pos[0]:.6f}, Lon={pos[1]:.6f}, Alt={pos[2]:.1f}m")
    print("Visualization saved as 'spear_formation_cartesian.png'")