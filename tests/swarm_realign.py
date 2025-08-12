
import math

from grid_map_lib import *
import seaborn as sns

from multi_drone_km import *
from grid_map_lib import GridMap

from patern_pts import *
import mCpp as e
import numpy as np
import matplotlib.pyplot as plt

from astar.search import AStar
from astar.demo import make_a_maze, walk_through


# get_xy_pos_from_inx
# grid_map.get_xy_index_from_xy_pos
# gps_coordinates_to_meters
# convertgps2cartesian
# e.array_meters_to_gps

master_gps = [28.70941710762401, 77.37070178331922]
next_point_gps = [28.709417131256103, 77.36993420716597]
master_m = [0,0]
reso = 1

followrs_gps = [[28.708967950019375, 77.37070176534237], [28.70919252093824, 77.37095783087531], [28.7094170918571, 77.37121389640826], [28.709641678542877, 77.37095784885216], [28.709866265228648, 77.37070180129606]]


followers_m = convertgps2cartesian(followrs_gps, master_gps)

# print(followers_m)

all_pts = followers_m + [master_m]

xx, yy = zip(*all_pts)



delta = max( abs(max(xx) - min(xx)), abs(max(yy) - min(yy))   )

xmin = min(xx) - delta
ymin = min(yy) - delta
xmax, ymax = max(xx) + delta, max(yy) + delta

box_m = [[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax], [xmin, ymin]]

# draw_poly(followers_m, "*")
# draw_poly([master_m], "*r")
# draw_poly(box_m, "-r")

# [(25, 25), (30, 29), (35, 34), (30, 39), (25, 44), (25, 35)]

def get_grid(box_m, reso, all_pts):

    grid_map, grid_data = grid_xy(box_m, reso)

    all_pts_inx = get_grid_index_frm_xy(all_pts, grid_map)


    print(all_pts_inx)

    grid_map = set_val_grid(all_pts_inx, grid_map, 1)
    grid_data = np.reshape(np.array(grid_map.data), (grid_map.height, grid_map.width))

    return grid_map, grid_data

def set_gridmap_val(all_pts_inx, grid_map, val):
    grid_map = set_val_grid(all_pts_inx, grid_map, val)
    grid_data = np.reshape(np.array(grid_map.data), (grid_map.height, grid_map.width))

    return grid_map, grid_data


grid_map, grid_data = get_grid(box_m, reso, all_pts)

h, w = grid_data.shape


all_pts_inx = get_grid_index_frm_xy(all_pts, grid_map)
p1 = all_pts_inx[0]
p2 = all_pts_inx[3]
start = (p1[0]+1, p1[1]+1)
goal = (p2[0]+1, p2[1]+1)

for i in range(len(all_pts_inx)):
    x, y = all_pts_inx[i]
    cluster = get_neighbors(w, h, x, y)
    sgrid_map, grid_data = set_gridmap_val(cluster, grid_map, 1)

nbr = []

# for x, y in inx:
#     n = get_neighbors(h, w, x, y)
#     nbr = nbr + n



# world = [
#     [0,0,0],
#     [1,1,0],
#     [0,0,0],
#     ]

world = grid_data.tolist()

path = AStar(world).search(start, goal)
# grid_data[path] = 5
print(grid_data[path])
print(path)
# path_xy = get_xy_pos_from_inx(grid_map, path)

# sgrid_map, grid_data = set_gridmap_val(path, grid_map, 2)
# print(grid_data.tolist())

# draw_poly(followers_m, "*")

# draw_poly(path_xy, "-")
sns.heatmap(grid_data, center=0).invert_yaxis()

# walk_through(world, path)

plt.show()


