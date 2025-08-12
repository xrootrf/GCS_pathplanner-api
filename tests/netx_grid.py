
"""
Title:        netx_grid
Author:       Senthilkumar Lakshmanan
Date:         11-12-2024
Description:  Brief description of netx_grid
Version:      1.0
Last Updated: 11-12-2024
"""


import numpy as np
import networkx as nx
import matplotlib.pyplot as plt

from nt_path import *


if __name__=="__main__":
    # # Example grid dimensions and obstacle list
    # grid_size = 10
    # obstacles = [(2, 3), (4, 6)]

    width, height = 5, 5
    grid_size = 5
    # obstacles = [(1, 1), (1, 3), (3, 1)]
    obstacles = [(1, 1), (1, 3)]




    # Create a 10x10 grid with obstacles
    g = np.zeros((grid_size, grid_size), dtype=int)
    for obs in obstacles:
        g[obs] = 1
    
    print(g.shape)
    G = get_graph(g)

    # show_graph(G)

    # obstacles = []

    start_positions = [(0, 0), (4, 0), (2,0)]
    goal_positions = [(2, 2), (0, 4), (2,1)]

    # Create grid graph
    # grid = create_grid(width, height, obstacles)

    # Plan paths
    paths = cooperative_astar(G, start_positions, goal_positions)

    # Plot the paths
    plot_paths(G, paths, start_positions, goal_positions, obstacles)

