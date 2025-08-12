"""
Title:        swarm_object_avoidance
Author:       Senthilkumar Lakshmanan
Date:         20-12-2024
Description:  Brief description of swarm_object_avoidance
Version:      1.0
Last Updated: 20-12-2024
"""


from swarm_obstacle_avoidance import *
from patern_pts import *
from nt_path import *
# from shapely.geometry import Polygon
from shapely import affinity
from shapely.geometry import Point, Polygon

def get_gridmap_m(all_points_m, bs_fs):
    XX, YY = zip(*all_points_m)


    delta = max([abs(max(XX) - min(XX)), abs(max(YY)-min(YY))]) + bs_fs 

    xmin = min(XX) 
    xmax = xmin + delta
    ymin = min(YY) 
    ymax = ymin + delta 

    bb = [[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    # print(bb)

    reso = abs(xmax-xmin)/N
    # print(reso)
    offset = 0#int(N*0.1)

    grid_map, grid_data = grid_xy(bb, reso, offset_grid = int(offset))

    return grid_map, grid_data, bb


def get_gridmap(all_points_gps, bs_fs, N):

    all_points_m = convertgps2cartesian(all_points_gps, all_points_gps[-1])


    base_pt_gps = get_base_pt_gps(all_points_gps, bs_fs = bs_fs)

    base_pt_m = convertgps2cartesian([base_pt_gps], base_pt_gps)

    
    all_points_m = convertgps2cartesian(all_points_gps, base_pt_gps) + base_pt_m


    # print(base_pt_m)




    XX, YY = zip(*all_points_m)


    delta = max([abs(max(XX) - min(XX)), abs(max(YY)-min(YY))]) + bs_fs 

    xmin = min(XX) 
    xmax = xmin + delta
    ymin = min(YY) 
    ymax = ymin + delta 

    bb = [[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    # print(bb)

    reso = abs(xmax-xmin)/N
    # print(reso)
    offset = 0#int(N*0.1)

    grid_map, grid_data = grid_xy(bb, reso, offset_grid = int(offset))

    return grid_map, grid_data, base_pt_gps, bb

def get_astar_path_m(start_m, goal_m, obstacle_m, bs_fs, N):
    pass


def get_astar_path_gps_v1(start_gps, goal_gps, obstacle_gps, bs_fs, N):
    all_points_gps = [start_gps, goal_gps] + obstacle_gps

    all_points_gps = start_gps + goal_gps + obstacle_gps   
    grid_map, grid_data, base_pt_gps, bb = get_gridmap(all_points_gps, bs_fs, N)

    obstacle_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in obstacle_gps]
    start_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in start_gps]
    goal_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in goal_gps]

    all_points_m = convertgps2cartesian(all_points_gps, all_points_gps[-1])


    base_pt_gps = get_base_pt_gps(all_points_gps, bs_fs = bs_fs)

    base_pt_m = convertgps2cartesian([base_pt_gps], base_pt_gps)

    
    all_points_m = convertgps2cartesian(all_points_gps, base_pt_gps) + base_pt_m



def get_astar_path_gps(start_gps, goal_gps, obstacle_gps, bs_fs, N):
    all_points_gps = [start_gps, goal_gps] + obstacle_gps

    all_points_gps = start_gps + goal_gps + obstacle_gps   
    grid_map, grid_data, base_pt_gps, bb = get_gridmap(all_points_gps, bs_fs, N)

    obstacle_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in obstacle_gps]
    start_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in start_gps]
    goal_m = [gps_coordinates_to_meters(pt, base_pt_gps) for pt in goal_gps]

    original_polygon_coords = obstacle_m.copy() #[(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]  # Note: the last point should be the same as the first to close the polygon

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
    obstacle_m = enclosing_coords.copy()

    # draw_poly(obstacle_m)
    # draw_poly(start_m, "*")
    # draw_poly(goal_m, "*")
    # draw_poly(bb, '-b')

    obstacle_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in obstacle_m]
    start_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in start_m]
    goal_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in goal_m]
    bb_inx = [grid_map.get_xy_index_from_xy_pos(pos_m[0], pos_m[1]) for pos_m in bb]

    # draw_poly(obstacle_inx)
    # draw_poly(start_inx, "*")
    # draw_poly(goal_inx, "*")
    # draw_poly(bb_inx, '-b')

    grid = [(x, y) for x in range(1,N) for y in range(1,N)]  # Replace N with the desired size
    poly_points = obstacle_inx
    polygon = Polygon(poly_points)
    inside_points = [point for point in grid if polygon.contains(Point(point))]

    # print(inside_points)

    # print("Grid points inside the polygon:", inside_points)

    points_in_or_on_polygon = [
        point for point in grid if polygon.contains(Point(point)) or polygon.touches(Point(point))
    ]

    # draw_poly(obstacle_inx, "-r")
    # draw_poly(start_inx, "*")
    # draw_poly(goal_inx, "*")
    # draw_poly(bb_inx, '-b')
    # draw_poly(points_in_or_on_polygon, '*b')

    for obs in points_in_or_on_polygon:
        grid_data[obs[0]-1, int(obs[1]-1)] = 1


    G = get_graph(grid_data)
    # show_graph(G)
    paths = cooperative_astar(G, start_inx, goal_inx)
    # plot_paths(G, paths, start_inx, goal_inx, [])

    paths_m = []
    for path in paths:
        path_m = get_xy_pos_from_inx(grid_map, path)
        paths_m.append(path_m)

    # start_pos = start_m
    # goal_pos = goal_m
    # draw_poly(start_pos, "*")
    # draw_poly(goal_pos, "*")

    # draw_poly(obstacle_m_original, "-")

    # for i, path_m in enumerate(paths_m):
    #     print(i)
    #     draw_poly([start_pos[i]] + path_m[1:-1] + [goal_pos[i]])
    #     # draw_poly(path_m )

    paths_gps = []
    for i, path_m in enumerate(paths_m):
        path_gps = convertcartesian2gps(path_m, base_pt_gps)
        paths_gps.append(path_gps)
    return paths_gps

if __name__ == "__main__":

    start_gps = [[12.484915163146681, 79.11445740289264], [12.484793202107639, 79.11446781246582]]
    goal_gps = [[12.484945653397446,79.11516525386736], [12.484816916758618, 79.1151479045788]]
    obstacle_gps = [[12.485148921644111, 79.11467253407085],
                    [12.484698343482037, 79.11467253407085],
                    [12.484698343482037, 79.11496400211888],
                    [12.485148921644111, 79.11496400211888],
                    [12.485148921644111, 79.11467253407085]]
    bs_fs = 50

    N = 100


    # draw_poly_meters_1(start_gps + goal_gps, start_gps[0], "*")
    # draw_poly_meters_1(obstacle_gps, start_gps[0], "-")

    # plt.show()

    # draw_poly(start_gps + goal_gps, "*")
    # draw_poly(obstacle_gps)

    paths_gps = get_astar_path_gps(start_gps, goal_gps, obstacle_gps, bs_fs, N)
    print(len(paths_gps))

    draw_poly(obstacle_gps, "-")
    draw_poly(start_gps + goal_gps, "*")
    # draw_poly(obstacle_gps)
    for i, path_gps in enumerate(paths_gps):
        # print(path_gps)
        draw_poly(path_gps)

    plt.show()