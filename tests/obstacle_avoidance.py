import networkx as nx
from shapely.geometry import Point, LineString, Polygon
from geopy.distance import geodesic
from functools import partial

def validate_coordinates(lat, lon):
    if not -90 <= lat <= 90:
        raise ValueError(f"Invalid latitude: {lat}. Latitude must be between -90 and 90.")
    if not -180 <= lon <= 180:
        raise ValueError(f"Invalid longitude: {lon}. Longitude must be between -180 and 180.")
    return lat, lon

def geo_to_local(lat, lon):
    # Basic approximation; consider using a proper projection for accurate results
    return lat * 100000, lon * 100000

def heuristic(node, goal):
    local_node = geo_to_local(*node)
    local_goal = geo_to_local(*goal)
    return geodesic(local_node, local_goal).meters

def intersects_obstacle(line, obstacles):
    for obstacle in obstacles:
        if LineString([Point(line[0]), Point(line[1])]).intersects(obstacle):
            return True
    return False

def a_star(start, goal, obstacles, step_size=100):  # meters
    start = validate_coordinates(*start)
    goal = validate_coordinates(*goal)
    
    G = nx.Graph()

    start_local = geo_to_local(*start)
    goal_local = geo_to_local(*goal)

    G.add_node(start_local)
    G.add_node(goal_local)

    open_list = [(heuristic(start, goal), start_local, None)]  # (f, current, parent)
    closed_set = set()

    while open_list:
        _, current, parent = min(open_list)
        open_list.remove((heuristic(current, goal), current, parent))

        if current == goal_local:
            path = []
            while current:
                path.append(current)
                current = parent
                parent = next((p for _, c, p in open_list if c == current), None)
            return list(reversed(path))

        closed_set.add(current)

        for dx, dy in [(step_size, 0), (-step_size, 0), (0, step_size), (0, -step_size)]:
            neighbor = (current[0] + dx, current[1] + dy)
            if neighbor in closed_set:
                continue

            if intersects_obstacle([current, neighbor], obstacles):
                continue

            G.add_edge(current, neighbor, weight=step_size)
            g_cost = G[current][neighbor]['weight'] + (G.nodes[current]['g'] if 'g' in G.nodes[current] else 0)
            h_cost = heuristic(neighbor, goal)
            f_cost = g_cost + h_cost

            existing = next((i for i, (f, n, _) in enumerate(open_list) if n == neighbor), None)
            if existing is None or f_cost < open_list[existing][0]:
                if existing is not None:
                    open_list.pop(existing)
                open_list.append((f_cost, neighbor, current))
                G.nodes[neighbor].update({'g': g_cost, 'h': h_cost})

    return None  # No path found

def normalize_coordinates(lat, lon):
    lat = (lat + 180) % 360 - 180  # Normalize latitude to be within [-180, 180]
    if lat > 90:
        lat = 180 - lat
    elif lat < -90:
        lat = -180 - lat
    lon = (lon + 540) % 360 - 180  # Normalize longitude to be within [-180, 180]
    return lat, lon


# Example usage
if __name__ == "__main__":
    # # Example start and goal in (latitude, longitude)
    # start = [12.936759852309677, 78.85229189544958]
    # goal = [12.93665609479941, 78.85446313266573]

    # # Example obstacles as polygons (simplified, should be in the same coordinate system)
    # obstacles = [
    #     Polygon([[12.936437392339457, 78.85318450348927],
    #         [12.93651947579579, 78.85349841843652],
    #         [12.93685527147214, 78.85373959699353],
    #         [12.936896313134909, 78.85321130110674],
    #         [12.936437392339457, 78.85318450348927]]),
    #     # Add more polygons as needed
    #          ]
    start = (40.7128, -74.0060)  # NYC
    goal = (40.7589, -73.9851)   # Central Park
    start = normalize_coordinates(*start)
    goal = normalize_coordinates(*goal)

    # Example obstacles (in local coordinates for simplicity)
    obstacles = [
        Polygon([(0, 0), (0, 1000), (1000, 1000), (1000, 0)]),
        # Add more polygons representing obstacles
    ]

    path = a_star(start, goal, obstacles)
    if path:
        print("Path found:", path)
    else:
        print("No path found")