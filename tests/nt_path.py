import networkx as nx
from collections import defaultdict
import matplotlib.pyplot as plt


def get_graph(g):
    grid_size = g.shape[0]
    # Create a graph
    G = nx.Graph()

    # Define directions for movement: 8 possible directions
    directions = [
        (-1, 0),  # Up
        (1, 0),   # Down
        (0, -1),  # Left
        (0, 1),   # Right
        (-1, -1), # Top-left diagonal
        (-1, 1),  # Top-right diagonal
        (1, -1),  # Bottom-left diagonal
        (1, 1),   # Bottom-right diagonal
    ]

    # Add nodes and edges
    for i in range(grid_size):
        for j in range(grid_size):
            if g[i, j] == 1:  # Skip obstacles
                continue
            G.add_node((i, j))  # Add node for each cell

            # Add edges to neighbors
            for dx, dy in directions:
                ni, nj = i + dx, j + dy
                if 0 <= ni < grid_size and 0 <= nj < grid_size and g[ni, nj] == 0:
                    G.add_edge((i, j), (ni, nj))
    return G

def show_graph(G):
    # Visualize the graph
    pos = {(x, y): (y, -x) for x, y in G.nodes()}  # Layout for grid visualization
    nx.draw(G, pos, node_size=50, node_color="lightblue", with_labels=False)
    plt.show()




# Create a grid graph
def create_grid(width, height, obstacles):
    graph = nx.grid_2d_graph(width, height)
    for obs in obstacles:
        if obs in graph:
            graph.remove_node(obs)  # Remove obstacle nodes
    return graph

# Heuristic for A* (Manhattan Distance)
def manhattan_heuristic(u, v):
    return abs(u[0] - v[0]) + abs(u[1] - v[1])

# Cooperative A* Planning
def cooperative_astar(graph, start_positions, goal_positions):
    # Store paths for all agents
    agent_paths = []

    # Plan for each agent sequentially
    for agent_id, (start, goal) in enumerate(zip(start_positions, goal_positions)):
        reserved_nodes = set(node for path in agent_paths for node in path)  # Nodes already occupied by others
        path = astar_with_reservations(graph, start, goal, reserved_nodes)
        if not path:
            print(f"Agent {agent_id + 1} could not find a valid path!")
            # raise ValueError(f"Agent {agent_id + 1} could not find a valid path!")
        agent_paths.append(path)
    return agent_paths

# A* with Reservations (for Collision Avoidance)
def astar_with_reservations(graph, start, goal, reserved_nodes):
    open_set = [(0, start)]
    came_from = {}
    g_score = {start: 0}
    f_score = {start: manhattan_heuristic(start, goal)}

    while open_set:
        _, current = open_set.pop(0)

        if current == goal:
            # Reconstruct path
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            return path[::-1]  # Reverse path

        for neighbor in graph.neighbors(current):
            if neighbor in reserved_nodes:
                continue

            tentative_g_score = g_score[current] + 1
            if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g_score
                f_score[neighbor] = g_score[neighbor] + manhattan_heuristic(neighbor, goal)
                open_set.append((f_score[neighbor], neighbor))
                open_set.sort()  # Sort by f_score for priority

    return None  # No path found

# Plot the grid and paths
def plot_paths(graph, paths, start_positions, goal_positions, obstacles):
    pos = {node: (node[1], -node[0]) for node in graph.nodes()}  # Flip y-axis for visualization
    
    # Draw grid
    nx.draw(graph, pos, node_size=50, node_color="lightgray", with_labels=False)

    # Draw obstacles
    obstacle_nodes = [node for node in obstacles if node in graph.nodes()]
    nx.draw_networkx_nodes(graph, pos, nodelist=obstacle_nodes, node_color="black", node_size=100)

    # Draw start and goal positions
    nx.draw_networkx_nodes(graph, pos, nodelist=start_positions, node_color="green", node_size=200, label="Start")
    nx.draw_networkx_nodes(graph, pos, nodelist=goal_positions, node_color="red", node_size=200, label="Goal")

    # Draw paths
    for i, path in enumerate(paths):
        edges = [(path[j], path[j + 1]) for j in range(len(path) - 1)]
        nx.draw_networkx_edges(graph, pos, edgelist=edges, width=2, edge_color=f"C{i}", label=f"Agent {i + 1}")

    plt.legend()
    plt.title("Multi-Agent Path Visualization with Collision Avoidance")
    plt.gca().invert_yaxis()  # Invert y-axis for proper orientation
    plt.show()





if __name__ == "__main__":

    # Define grid parameters
    width, height = 5, 5
    # obstacles = [(1, 1), (1, 3), (3, 1)]
    obstacles = [(1, 1), (1, 3)]

    # obstacles = []

    start_positions = [(0, 0), (4, 0), (2,0)]
    goal_positions = [(2, 2), (0, 4), (2,1)]

    # Create grid graph
    grid = create_grid(width, height, obstacles)

    # Plan paths
    paths = cooperative_astar(grid, start_positions, goal_positions)

    # Plot the paths
    plot_paths(grid, paths, start_positions, goal_positions, obstacles)
