
"""
Title:        collition avoidance and swarm path
Author:       Senthilkumar Lakshmanan
Date:         Dec 6, 2024
Description:  collition avoidance and swarm path
Version:      0.1
Last Updated: Dec 11, 2024
"""



import math
from patern_pts import *
from nt_path import *
from scipy.optimize import linear_sum_assignment

# from patern_pts import *
# from nt_path import *
from shapely.geometry import Polygon
from shapely import affinity
from shapely.geometry import Point, Polygon

def getPattern(numDrones):
    # print(init_delta)
    init_delta = 50
    slavePos_m = [[init_delta, 0.0], [init_delta/2, init_delta/2], [0, init_delta],
                    [-1*init_delta/2, init_delta/2],
                    
                    [-1*init_delta, 0]
                    ]

    return slavePos_m

def convertgps2cartesian(polyn, start):
    """
        polyn : lat, lon
        start : lat, lon
    """

    return [gps_coordinates_to_meters(pt, start) for pt in polyn]

def convertcartesian2gps(poyn, start):
    """
        polyn : lat, lon
        start : lat, lon
    """

    return e.array_meters_to_gps(np.array(poyn), start).tolist()


# inPoints_gps = all_points_gps
def get_base_pt_gps(inPoints_gps, bs_fs = 5):
    rndPt_gps = inPoints_gps[0]
    inPoints_m = convertgps2cartesian(inPoints_gps, rndPt_gps)
    XX, YY = zip(*inPoints_m)
    xmin, xmax = min(XX) - bs_fs, max(XX) + bs_fs
    ymin, ymax = min(YY) - bs_fs, max(YY) + bs_fs
    base_pt_m = [xmin, ymin]
    return e.array_meters_to_gps(np.array([base_pt_m]), rndPt_gps).tolist()[0]

def create_grid_frm_np(grid_data, obstacles):
    graph = nx.from_numpy_array(grid_data)
    for obs in obstacles:
        if obs in graph:
            graph.remove_node(obs)  # Remove obstacle nodes
    return graph

def get_gridmap(all_points_gps, bs_fs, N):

    all_points_m = convertgps2cartesian(all_points_gps, all_points_gps[-1])


    base_pt_gps = get_base_pt_gps(all_points_gps, bs_fs = bs_fs)

    base_pt_m = convertgps2cartesian([base_pt_gps], base_pt_gps)

    
    all_points_m = convertgps2cartesian(all_points_gps, base_pt_gps) + base_pt_m


    print(base_pt_m)




    XX, YY = zip(*all_points_m)


    delta = max([abs(max(XX) - min(XX)), abs(max(YY)-min(YY))]) + bs_fs 

    xmin = min(XX) 
    xmax = xmin + delta
    ymin = min(YY) 
    ymax = ymin + delta 

    bb = [[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    print(bb)

    reso = abs(xmax-xmin)/N
    print(reso)
    offset = 0#int(N*0.1)

    grid_map, grid_data = grid_xy(bb, reso, offset_grid = int(offset))

    return grid_map, grid_data, base_pt_gps, bb

def get_gridmap_v0(all_points_gps, bs_fs, bs_of, N):

    all_points_m = convertgps2cartesian(all_points_gps, all_points_gps[-1])

    # nxt_slave_pos_m = convertgps2cartesian(nxt_slave_pos_gps, master_node_pos_gps)
    # slave_ct_pos_m = convertgps2cartesian(slave_ct_pos_gps, master_node_pos_gps)
    # master_pos_m = convertgps2cartesian([master_node_pos_gps], master_node_pos_gps)

    # all_points_gps = nxt_slave_pos_gps + slave_ct_pos_gps + [master_node_pos_gps]

    base_pt_gps = get_base_pt_gps(all_points_gps, bs_fs = bs_fs)


    # nxt_slave_pos_m = convertgps2cartesian(nxt_slave_pos_gps, base_pt_gps)
    # slave_ct_pos_m = convertgps2cartesian(slave_ct_pos_gps, base_pt_gps)
    # master_node_pos_m = convertgps2cartesian([master_node_pos_gps], base_pt_gps)

    base_pt_m = convertgps2cartesian([base_pt_gps], base_pt_gps)


    # all_points = slave_ct_pos_m + nxt_slave_pos_m + master_node_pos_m + base_pt_m


    XX, YY = zip(*all_points_m)


    delta = max([abs(max(XX) - min(XX)), abs(max(YY)-min(YY))]) + 2*bs_of 

    xmin = min(XX) -  bs_of
    xmax = xmin + delta
    ymin = min(YY) - bs_of
    ymax = ymin + delta 

    bb = [[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    print(bb)

    reso = abs(xmax-xmin)/N
    print(reso)
    offset = 0#int(N*0.1)

    grid_map, grid_data = grid_xy(bb, reso, offset_grid = int(offset))

    return grid_map, grid_data, base_pt_gps, bb

def get_swarm_paths_astar(slave_ct_pos_gps, nxt_slave_pos_gps, master_node_pos_gps, bs_fs, bs_of, N):

    nxt_slave_pos_m = convertgps2cartesian(nxt_slave_pos_gps, master_node_pos_gps)
    slave_ct_pos_m = convertgps2cartesian(slave_ct_pos_gps, master_node_pos_gps)
    master_pos_m = convertgps2cartesian([master_node_pos_gps], master_node_pos_gps)

    all_points_gps = nxt_slave_pos_gps + slave_ct_pos_gps + [master_node_pos_gps]

    base_pt_gps = get_base_pt_gps(all_points_gps, bs_fs = bs_fs)


    nxt_slave_pos_m = convertgps2cartesian(nxt_slave_pos_gps, base_pt_gps)
    slave_ct_pos_m = convertgps2cartesian(slave_ct_pos_gps, base_pt_gps)
    master_node_pos_m = convertgps2cartesian([master_node_pos_gps], base_pt_gps)

    base_pt_m = convertgps2cartesian([base_pt_gps], base_pt_gps)


    all_points = slave_ct_pos_m + nxt_slave_pos_m + master_node_pos_m + base_pt_m


    XX, YY = zip(*all_points)


    delta = max([max(XX), max(YY)]) + bs_of

    xmin, xmax = min(XX) -  bs_of, delta
    ymin, ymax = min(YY) - bs_of, delta 

    bb = [[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]

    reso = abs(xmax-xmin)/N
    offset = 0#int(N*0.1)

    grid_map, grid_data = grid_xy(bb, reso, offset_grid = int(offset))

    slave_ct_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in slave_ct_pos_m]

    slave_nxt_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in nxt_slave_pos_m]


    # grid_map = set_val_grid(slave_ct_inx, grid_map, 1)
    # grid_data = np.reshape(np.array(grid_map.data), (grid_map.height, grid_map.width))

    # sns.heatmap(grid_data, center=0).invert_yaxis()

    # grid_map = set_val_grid(slave_nxt_inx, grid_map, 2)
    # grid_data = np.reshape(np.array(grid_map.data), (grid_map.height, grid_map.width))


    # sns.heatmap(grid_data, center=0).invert_yaxis()

    # slave_ct_pos_m_hat = get_xy_pos_from_inx(grid_map, slave_ct_inx)

    # draw_poly(slave_ct_pos_m_hat, ".r")
    # draw_poly(slave_ct_pos_m, ".g")

    g = grid_data.tolist()

    # sns.heatmap(g, center=0).invert_yaxis()

    obstacles = []
    G = get_graph(grid_data)
    for obs in obstacles:
        if obs in G:
            G.remove_node(obs)  # Remove obstacle nodes

    goal_pos = slave_nxt_inx
    # show_graph(G)
    NN = 5
    paths = cooperative_astar(G, slave_ct_inx, goal_pos)


    # plot_paths(G, paths, slave_ct_inx, goal_pos, [])

    paths_m = []

    for path in paths:
        path_m = get_xy_pos_from_inx(grid_map, path)
        paths_m.append(path_m)

    # print(paths_m)

    paths_gps = []
    for path_m in paths_m:
        path_gps = e.array_meters_to_gps(np.array(path_m), base_pt_gps).tolist()
        paths_gps.append(path_gps)


    return paths_gps
    

def assignment_solver(nodes, goals):
    """
    nodes: [(x, y), (), ....]
    goals: [(x, y), (), ....]
    """
    node_ids = [str(i) for i in range(len(nodes))]
    distance_matrix = np.zeros((len(nodes), len(goals)))
    for i, (x1, y1) in enumerate(nodes):
        for j, (x2, y2) in enumerate(goals):
            distance_matrix[i, j] = np.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)

    row_ind, col_ind = linear_sum_assignment(distance_matrix)
    # Display the results
    assignments = [(nodes[i], goals[j]) for i, j in zip(row_ind, col_ind)]
    assignments_id = [({node_ids[i]:nodes[i]}, goals[j]) for i, j in zip(row_ind, col_ind)]

    total_cost = distance_matrix[row_ind, col_ind].sum()

    print("Optimal assignments:")
    start_pos = []
    goal_pos_new = []
    for node, goal in assignments:
        start_pos.append(node)
        goal_pos_new.append(goal)
        # print(f"Node {node} -> Goal {goal}")
    # print(f"Total cost: {total_cost:.2f}")
    return goal_pos_new

def get_assignmet_gps(nodes_gps, goals_gps):
    nodes__m = convertgps2cartesian(nodes_gps, nodes_gps[0])
    goals__m = convertgps2cartesian(goals_gps, nodes_gps[0])
    goal_m_new = assignment_solver(nodes__m, goals__m)
    goal_gps_new = convertcartesian2gps(goal_m_new, nodes_gps[0])
    # print(goal_gps_new)
    return goal_gps_new


def get_gridmap(all_points_gps, bs_fs, N):

    all_points_m = convertgps2cartesian(all_points_gps, all_points_gps[-1])


    base_pt_gps = get_base_pt_gps(all_points_gps, bs_fs = bs_fs)

    base_pt_m = convertgps2cartesian([base_pt_gps], base_pt_gps)

    # grid_map, grid_data, base_pt_gps, bb = get_gridmap(all_points_gps, bs_fs, N)
    all_points_m = convertgps2cartesian(all_points_gps, base_pt_gps) + base_pt_m


    print(base_pt_m)




    XX, YY = zip(*all_points_m)


    delta = max([abs(max(XX) - min(XX)), abs(max(YY)-min(YY))]) + bs_fs 

    xmin = min(XX) 
    xmax = xmin + delta
    ymin = min(YY) 
    ymax = ymin + delta 

    bb = [[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    print(bb)

    reso = abs(xmax-xmin)/N
    print(reso)
    offset = 0#int(N*0.1)

    grid_map, grid_data = grid_xy(bb, reso, offset_grid = int(offset))

    return grid_map, grid_data, base_pt_gps, bb

def get_cartesian(all_points_gps, bs_fs, N):
    all_points_m = convertgps2cartesian(all_points_gps, all_points_gps[-1])


    base_pt_gps = get_base_pt_gps(all_points_gps, bs_fs = bs_fs)

    base_pt_m = convertgps2cartesian([base_pt_gps], base_pt_gps)

    # grid_map, grid_data, base_pt_gps, bb = get_gridmap(all_points_gps, bs_fs, N)
    all_points_m = convertgps2cartesian(all_points_gps, base_pt_gps) + base_pt_m
    return all_points_m, base_pt_m, base_pt_gps


def get_gridmap_gps(all_points_gps, bs_fs, N):


    all_points_m, base_pt_m, base_pt_gps = get_cartesian(all_points_gps, bs_fs, N)


    XX, YY = zip(*all_points_m)


    delta = max([abs(max(XX) - min(XX)), abs(max(YY)-min(YY))]) + bs_fs 

    xmin = min(XX) 
    xmax = xmin + delta
    ymin = min(YY) 
    ymax = ymin + delta 

    bb = [[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    print(bb)

    reso = abs(xmax-xmin)/N
    print(reso)
    offset = 0#int(N*0.1)

    grid_map, grid_data = grid_xy(bb, reso, offset_grid = int(offset))

    return grid_map, grid_data, base_pt_gps, bb

def get_gridmap_m(all_points_m, bs_fs, N):





    XX, YY = zip(*all_points_m)


    delta = max([abs(max(XX) - min(XX)), abs(max(YY)-min(YY))]) + bs_fs 

    xmin = min(XX) 
    xmax = xmin + delta
    ymin = min(YY) 
    ymax = ymin + delta 

    bb = [[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    print(bb)

    reso = abs(xmax-xmin)/N
    print(reso)
    offset = 0#int(N*0.1)

    grid_map, grid_data = grid_xy(bb, reso, offset_grid = int(offset))

    return grid_map, grid_data, bb

def get_collisn_av_path(obstacle_m, start_m, goal_m, bs_fs, N, base_pt_m = [[0.0, 0.0]]):


    grid_map, grid_data, bb = get_gridmap_m(obstacle_m+base_pt_m+start_m+goal_m, bs_fs, N)

    original_polygon_coords = obstacle_m #[(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]  # Note: the last point should be the same as the first to close the polygon

    # Create the original polygon
    original_polygon = Polygon(original_polygon_coords)

    # Define the buffer distance (e.g., 0.1 units along each side)
    buffer_distance = 2*grid_map.resolution

    # Buffer the polygon to create a new one that encloses the original
    # 'join_style' is set to 'round' to make the corners smooth, you can change this or omit for sharp corners
    enclosing_polygon = original_polygon.buffer(buffer_distance, join_style=2)  # 2 is for JOIN_STYLE.round

    # If you want to get the coordinates of the new polygon:
    enclosing_coords = list(enclosing_polygon.exterior.coords)
    obstacle_m_original = obstacle_m.copy()
    obstacle_m = enclosing_coords

    obstacle_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in obstacle_m]
    start_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in start_m]
    goal_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in goal_m]
    bb_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in bb]



    grid = [(x, y) for x in range(1,N) for y in range(1,N)]  # Replace N with the desired size
    poly_points = obstacle_inx
    polygon = Polygon(poly_points)
    inside_points = [point for point in grid if polygon.contains(Point(point))]

    print(inside_points)

    print("Grid points inside the polygon:", inside_points)

    points_in_or_on_polygon = [
        point for point in grid if polygon.contains(Point(point)) or polygon.touches(Point(point))
    ]


    for obs in points_in_or_on_polygon:
        grid_data[obs[0]-1, int(obs[1]-1)] = 1
        
        
    G = get_graph(grid_data)
    paths = cooperative_astar(G, start_inx, goal_inx)
    paths_m = []
    for path in paths:
        path_m = get_xy_pos_from_inx(grid_map, path)
        paths_m.append(path_m)

    return paths_m

def get_path_gps(start_gps, goal_gps, obstacle_gps, bs_fs, N):
    """
    start_gps: start gps point
    goal_gps: goal gps point
    obstacle_gps: obstacle gps points
    bs_fs: bs_fs
    N: number of nodes
    """
    all_points_m, base_pt_m, base_pt_gps = get_cartesian(start_gps + goal_gps + obstacle_gps, bs_fs, N)

    obstacle_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in obstacle_gps]
    start_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in start_gps]
    goal_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in goal_gps]

    paths_m = get_collisn_av_path(obstacle_m, start_m, goal_m, bs_fs, N)

    paths_gps = []
    for i, path_m in enumerate(paths_m):
        path_gps = convertcartesian2gps(path_m, base_pt_gps)
        paths_gps.append(path_gps)
        
    return paths_gps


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




if __name__ == "__main__":

    
    #------------------------Swarm multi agent path------------------------------------------------------------
    #-------------Author: Senthilkumar Lakshmanan, Date: 6-12-2024---------------------------------------------
    
            

    slave_ct_pos_gps = [[77.76025342054402,10.972717366843284],
    [77.76074151377952,10.972956951686598],
    [77.76118893257876,10.973296363215368],
    [77.76171770025212,10.973476051513956],
    [77.76226680514202,10.973655739704043]]




    master_node_pos_gps = [
                            77.76216840487905,
                            10.971948302080605
                        ][::-1]
    
    ptrn_angle = 30
    bs_fs = 5

    bs_of = 100
    N = 100



    slave_ct_pos_gps = inv_pts(slave_ct_pos_gps)

    pattern = getPattern(len(slave_ct_pos_gps))

    

    # nxt_slave_pos_gps = get_slave_pos_gps(master_node_pos_gps, pattern, ptrn_angle)[::-1]

    # print(nxt_slave_pos_gps)

    nxt_slave_pos_gps = get_assignmet_gps(slave_ct_pos_gps, get_slave_pos_gps(master_node_pos_gps, pattern, ptrn_angle))


    paths_gps = get_swarm_paths_astar(slave_ct_pos_gps, nxt_slave_pos_gps, master_node_pos_gps, bs_fs, bs_of, N)


    draw_poly(slave_ct_pos_gps, "*")
    draw_poly(nxt_slave_pos_gps, "*")

    for path_gps in paths_gps:

        draw_poly(path_gps, "-")

    plt.savefig("paths.jpg")
    plt.show()

    #-----------------------------------------------------------------------------------------------------------
    #-----------------------------------------------------------------------------------------------------------

    
    #------------------------Coition avoidance--------------------------------------------------------------------------
    #-------------Author: Senthilkumar Lakshmanan, Date: 11-12-2024---------------------------------------------
    """
    1. inputs: start, goal, obstacle poly
    2. obstacle poly into grid points (gps->meeter-> indexes)
    3. use astar alg to find grid paths
    4. grid paths -> meter -> gps
    
    """
        
        
    #-----------------------------------------------------------------------------------------------------------
    #-----------------------------------------------------------------------------------------------------------
    



