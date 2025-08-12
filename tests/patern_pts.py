import math

from grid_map_lib import *
import seaborn as sns

from multi_drone_km import *
from grid_map_lib import GridMap


import mCpp as e
import numpy as np
import matplotlib.pyplot as plt



def rotate_point(pt, angle_radians):
    x, y = pt
    x_new = x * math.cos(angle_radians) - y * math.sin(angle_radians)
    y_new = x * math.sin(angle_radians) + y * math.cos(angle_radians)
    return [x_new, y_new]

def rotate_points(points, angle_degrees):
    angle_radians = math.radians(angle_degrees)
    rotated_points = [rotate_point(pt, angle_radians) for pt in points]
    return rotated_points

def calculate_distance(pt1, pt2):
    x1, y1 = pt1
    x2, y2 = pt2
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

def calculate_distances(points):
    distances = [calculate_distance(points[i], points[i + 1]) for i in range(len(points) - 1)]
    return distances
def calculate_angle_between_points(pt1, pt2, epsilon=1e-10):
    ang = e.util_angle_between_vectors(pt1, pt2, [pt2[0], 0])
    return math.degrees(ang)

def angle_with_respect_to_origin(pt):
    x, y = pt
    angle_radians = math.atan2(y, x)
    angle_degrees = math.degrees(angle_radians)
    return angle_degrees

def point_from_angle_and_distance(angle_degrees, distance):
    angle_radians = math.radians(angle_degrees)
    x = distance * math.cos(angle_radians)
    y = distance * math.sin(angle_radians)
    return [x, y]


def gps_coordinates_to_meters(point: (float, float), lat_lon_origin: (float, float)) -> (float, float):
    """
    Transform points in gps latitude, longitude into meters relatively to lat_lon_origin
    :param point: point to transform
    :param lat_lon_origin: relative point to gent the position from
    """
    # TODO: This function ignores Earth curvature. This has to be replaced with a better calculation
    METERS_IN_DEGREE = 111319.5

    meters_in_long_degree = math.cos((lat_lon_origin[0] / 180.0) * math.pi) * METERS_IN_DEGREE
    return [point[1] * meters_in_long_degree - lat_lon_origin[1] * meters_in_long_degree, point[0] * METERS_IN_DEGREE - \
           lat_lon_origin[0] * METERS_IN_DEGREE]


def convertgps2cartesian(polyn, start):
    """
        polyn : lat, lon
        start : lat, lon
    """

    return [gps_coordinates_to_meters(pt, start) for pt in polyn]


def draw_poly_meters(poly, orign, c = '-g'):
    poly_inv = [pt[::-1] for pt in poly]
    poly_m = [gps_coordinates_to_meters(pt, orign) for pt in poly_inv]

    x, y = zip(*poly)
    plt.plot(x,y,c)

def draw_poly_meters_1(poly, orign, c = '-g'):
    """
    poly: [(lat, lon), .....]
    orign: [lat, lon]
    """
    # poly_inv = [pt[::-1] for pt in poly]
    poly_m = [gps_coordinates_to_meters(pt, orign) for pt in poly]

    x, y = zip(*poly_m)
    plt.plot(x,y,c)
    
def inv_pts(pts):
    tmp = []
    for pt in pts:
        xx, yy = pt
        tmp.append([yy, xx])
    return tmp
def draw_poly(poly, c = '-g'):
    x, y = zip(*poly)
    plt.plot(x,y,c)


def convertgps2cartesian(polyn, start):
    """
        polyn : lat, lon
        start : lat, lon
    """

    return [gps_coordinates_to_meters(pt, start) for pt in polyn]

def grid_xy(poly, reso, offset_grid=10):
    ox, oy = zip(*poly)

    

    width = math.ceil((max(ox) - min(ox)) / reso) + offset_grid
    height = math.ceil((max(oy) - min(oy)) / reso) + offset_grid
    center_x = (np.max(ox)+np.min(ox))/2.0
    center_y = (np.max(oy)+np.min(oy))/2.0
    grid_map = GridMap(width, height, reso, center_x, center_y)

    grid_map.set_value_from_polygon(ox, oy,1.0, inside=False)
    #grid_map.set_value_from_polygon(ox, oy,rx, ry, 1.0, inside=False)
    grid_map.expand_grid()
    grid_data = np.reshape(np.array(grid_map.data), (grid_map.height, grid_map.width))
    return grid_map, grid_data

def get_grid_index_frm_xy(ply_m, grid_map):
    ox, oy = zip(*ply_m)

    edges = []
    for k in range(len(ox)):
        x,y=grid_map.get_xy_index_from_xy_pos(ox[k],oy[k])
        edges.append((x,y))
    return edges

def set_val_grid(inx, grid_map, val):
    for x, y in inx:
        grid_map.set_value_from_xy_index(x,y, val)
    return grid_map
        
def get_xy_pos_from_inx(grid_map, inx_pts):
    xy_pts = []
    for ix in inx_pts:
        x,y = ix
        XX = grid_map.left_lower_x + grid_map.resolution * x
        YY = grid_map.left_lower_y + grid_map.resolution * y
        xy_pts.append([XX, YY])
    return xy_pts

def dist_pts_m(p1, p2):
    x1, y1 = p1
    x2 = p2[0]
    y2 = p2[1]
    return math.sqrt( ( (x1 - x2)**2 ) + ( (y1 - y2)**2 )   )



def get_neighbors(W, H, x, y):
    """
    Given the width (W) and height (H) of a grid and a specific position (x, y),
    return a list of valid neighboring positions.
    """
    # Define the relative positions for the four possible neighbors (up, down, left, right)
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1), (1,1), (-1,1), (1, -1)]
    
    neighbors = []
    
    for dx, dy in directions:
        nx, ny = x + dx, y + dy
        # Check if the new position is within the bounds of the grid
        if 0 <= nx < W and 0 <= ny < H:
            neighbors.append((nx, ny))
        else:
            print("outside grid")




    return neighbors


def get_slave_pos_gps(orginList_gps, slavePos_m, angle_degrees = 0):
    slavePos_m_angle_i = rotate_points(slavePos_m, angle_degrees)
    return e.array_meters_to_gps(np.array(slavePos_m_angle_i), orginList_gps).tolist()


def get_angle_frm_nxt_pt(masterPos_gps, nxt_pt_gps):
    nxt_pt_m = convertgps2cartesian([nxt_pt_gps], masterPos_gps)[0]
    return angle_with_respect_to_origin(nxt_pt_m)

def get_pts(line, distalng):
    """Convert a line into points"""
    x1, y1 = line[0] #lon, lat
    x2, y2 = line[1]

    x, y = zip(*line)
    
    #print(y1, x1, y2, x2)


    a1, a2, d = vincentyinverse(y1, x1, y2, x2)#12.774027784856443 77.78122869006052 12.77437664628711 77.78059954966761
    pts = [[x1, y1]]
    n = 1
    while True:
        if d < n*distalng:
            pts.append([x2,y2])
            break

        y3, x3, _ = vincentydirect(y1,x1, a1, n*distalng)
        pts.append([x3,y3])
        n = n+1
    
    return pts

def get_bnd_pts(poly, dt):
    #Getting bountry points of poly
    """
        poly: long, lat
    """
    dt = dt/6
    pts = []
    for i in range(len(poly)-1):
        line = [poly[i], poly[i+1]]
        pts = pts + get_pts(line, dt)
    return pts

from collections import deque

def get_cluster(W, H, x, y, radius):
    """
    Given the width (W) and height (H) of a grid and a specific position (x, y),
    return a list of points within a given radius from (x, y).
    """
    # Directions for moving in 4 directions: up, down, left, right
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1), (1,1), (-1,1), (1, -1)]
    cluster = []
    visited = set()
    
    # Initialize the queue with the starting point and distance 0
    queue = deque([(x, y, 0)])
    
    while queue:
        cx, cy, dist = queue.popleft()
        
        if dist > radius:
            continue
        
        # If the point is within the grid and not visited
        if 0 <= cx < W and 0 <= cy < H and (cx, cy) not in visited:
            visited.add((cx, cy))
            cluster.append((cx, cy))
            
            # Explore neighbors
            for dx, dy in directions:
                nx, ny = cx + dx, cy + dy
                queue.append((nx, ny, dist + 1))
    
    return cluster


if __name__ == "__main__":

    path =   [
          [
            77.37146935947209,
            28.709417079637078
          ],
          [
            77.36083594235009,
            28.709417079637078
          ],
          [
            77.36087856125681,
            28.70779105240868
          ],
          [
            77.37155459728564,
            28.707734982053594
          ],
          [
            77.37159721619065,
            28.706351903779847
          ],
          [
            77.36100641797532,
            28.706632258961505
          ],
          [
            77.3610703463338,
            28.704819282174327
          ],
          [
            77.37157590673729,
            28.704482850036783
          ]
        ]
    


    bountry = get_bnd_pts(path, 450)
    masterPos_gps = bountry[1][::-1]
    nxt_pt_gps = bountry[2][::-1]

    print(f"master: {masterPos_gps}, next point: {nxt_pt_gps}")

    init_delta = 50.0

    slavePos_m = [[init_delta, 0.0], [init_delta/2, init_delta/2], [0, init_delta],
    [-1*init_delta/2, init_delta/2],
    
    [-1*init_delta, 0]
    ]


    angle = get_angle_frm_nxt_pt(masterPos_gps, nxt_pt_gps)
    slave_gps = get_slave_pos_gps(masterPos_gps, slavePos_m, angle + 90)

    print(slave_gps)

    draw_poly(slave_gps, "-")
    # draw_poly(slavePos_m_angle_i_gps, ".r")

    draw_poly([masterPos_gps], "*r")

    draw_poly([nxt_pt_gps], ">r")




    plt.show()


    for kk in range(len(bountry)-1):
        masterPos_gps = bountry[kk][::-1]
        nxt_pt_gps = bountry[kk+1][::-1]

        angle = get_angle_frm_nxt_pt(masterPos_gps, nxt_pt_gps)
        slave_gps = get_slave_pos_gps(masterPos_gps, slavePos_m, angle + 90)

        draw_poly(slave_gps, "-")
        # draw_poly(slavePos_m_angle_i_gps, ".r")

        draw_poly([masterPos_gps], "*r")

        draw_poly([nxt_pt_gps], ">r")

    plt.show()
