import numpy as np
import matplotlib.pyplot as plt
import random
import math
import os
import sys
from enum import IntEnum
# from grid_map_lib import GridMap
import numpy as np
import seaborn as sns
import json
import geojson
import random
from multi_drone_lib_util import *
from pathCalclib import *
from airport_path import *
import geopandas as gpd
from subprocess import PIPE, Popen
import mCpp as e
from shapely.ops import linemerge, unary_union, polygonize
from shapely.geometry import LineString, Polygon

from datetime import datetime

from visualize_paths import *



def convertgps2cartesian(polyn, start):
    """
        polyn : lat, lon
        start : lat, lon
    """

    return [gps_coordinates_to_meters(pt, start) for pt in polyn]

def calculate_side_length(x1, y1, x2, y2):
    return np.sqrt((x2 - x1)**2 + (y2 - y1)**2)

def longest_side_index(polygon):
    max_length = 0
    longest_side_idx = 0
    
    for i in range(len(polygon) - 1):
        x1, y1 = polygon[i]
        x2, y2 = polygon[i + 1]
        length = np.sqrt((x2 - x1)**2 + (y2 - y1)**2)
        if length > max_length:
            max_length = length
            longest_side_idx = i
    
    return longest_side_idx


def extend_line(line_coords, factor=2):
    (x1, y1), (x2, y2) = line_coords
    
    # Calculate the direction vector of the line
    dx = x2 - x1
    dy = y2 - y1
    
    # Calculate the length of the original line
    original_length = (dx**2 + dy**2)**0.5
    
    # Calculate the normalized direction vector
    direction_x = dx / original_length
    direction_y = dy / original_length
    
    # Calculate the extension distance
    extension_distance = (factor - 1) * original_length / 2
    
    # Calculate the new endpoints
    new_x1 = x1 - direction_x * extension_distance
    new_y1 = y1 - direction_y * extension_distance
    new_x2 = x2 + direction_x * extension_distance
    new_y2 = y2 + direction_y * extension_distance
    
    return [(new_x1, new_y1), (new_x2, new_y2)]

def generate_parallel_lines_c(polygon, ref_side_index, c, dt):
    poly = Polygon(polygon)
    sides = [(polygon[i], polygon[(i + 1) % len(polygon)]) for i in range(len(polygon) - 1)]
    ref_side = sides[ref_side_index]
    
    (x1, y1), (x2, y2) = ref_side
    
    # Calculate the direction vector of the reference side
    dx = x2 - x1
    dy = y2 - y1
    
    # Normalize the direction vector
    length = (dx**2 + dy**2)**0.5
    dx /= length
    dy /= length
    
    # Calculate the normal vector
    nx = -dy
    ny = dx
    
    # Determine the maximum distance to place parallel lines within the bounding box
    minx, miny, maxx, maxy = poly.bounds
    max_dist = max(maxx - minx, maxy - miny) * 2  # Ensuring the lines are long enough
    
    # Generate parallel lines spaced 'dt' meters apart
    parallel_lines = []
    num_lines = int(max_dist // dt)

    num_lines = 8

    if c == 0:
    
        for i in range(-num_lines, num_lines + 1):
            offset = i * dt
            new_x1 = x1 + nx * offset
            new_y1 = y1 + ny * offset
            new_x2 = x2 + nx * offset
            new_y2 = y2 + ny * offset
            new_line = extend_line([(new_x1, new_y1), (new_x2, new_y2)])
            line = LineString(new_line)
            parallel_lines.append(line)
    if c == 1:
        for i in range(-num_lines, num_lines + 1):
            offset = i * dt
            new_x1 = x1 - nx * offset
            new_y1 = y1 - ny * offset
            new_x2 = x2 - nx * offset
            new_y2 = y2 - ny * offset
            new_line = extend_line([(new_x1, new_y1), (new_x2, new_y2)])
            line = LineString(new_line)
            parallel_lines.append(line)

    
    # Clip the lines to the polygon
    # clipped_lines = [line.intersection(poly) for line in parallel_lines if line.intersects(poly)]
    
    return parallel_lines

def get_adjacent_side(polygon_coords, longest_side_idx):
    # Ensure the indices wrap around properly
    num_points = len(polygon_coords)
    next_side_idx = (longest_side_idx + 1) % (num_points - 1)  # Exclude the closing point
    
    # Get the coordinates of the adjacent side
    adjacent_side = (polygon_coords[next_side_idx], polygon_coords[(next_side_idx + 1) % (num_points - 1)])
    
    return adjacent_side

def cut_polygon_by_line(polygon, line):
    merged = linemerge([polygon.boundary, line])
    borders = unary_union(merged)
    polygons = polygonize(borders)
    return list(polygons)
def find_smallest_polygon(polygons):
    min_area = float('inf')
    min_index = -1
    for i, polygon in enumerate(polygons):
        area = polygon.area
        if area < min_area:
            min_area = area
            min_index = i
    return min_index

# Function to find the adjacent polygon
def find_adjacent_polygon(polygons, index):
    target_polygon = polygons[index]
    adjacent_index = -1
    for i, polygon in enumerate(polygons):
        if i != index and target_polygon.touches(polygon):
            adjacent_index = i
            break
    return adjacent_index

# Function to merge two polygons
def merge_polygons(polygon1, polygon2):
    return polygon1.union(polygon2)


def cut_polygon_by_lines(polygon, lines):
    result_polygons = [polygon]
    
    for line in lines:
        temp_polygons = []
        for poly in result_polygons:
            if line.intersects(poly):
                cut_polys = cut_polygon_by_line(poly, line)
                temp_polygons.extend(cut_polys)
            else:
                temp_polygons.append(poly)
        result_polygons = temp_polygons
    
    return result_polygons

def calculate_side_length(x1, y1, x2, y2):
    return np.sqrt((x2 - x1)**2 + (y2 - y1)**2)


def get_side_length(side):
    (x1, y1), (x2, y2) = side
    return calculate_side_length(x1, y1, x2, y2)


def split_poly(polygon, N):

    poly = Polygon(polygon)

    # x, y = poly.exterior.xy
    # plt.plot(x, y, color='black')

    ref_side_index = longest_side_index(polygon)  # Index of the side of the polygon to use as reference
    adj_side = get_adjacent_side(polygon, ref_side_index)
    side_ln = get_side_length(adj_side)
    dt = side_ln/N
    # print(dt)

    lines = generate_parallel_lines_c(polygon, ref_side_index, 0, dt)

    lines_inc = []
    for line in lines:
        if line.intersects(poly):
            lines_inc.append(line)
            # x, y = line.xy
            # plt.plot(x, y, "--")

    result = cut_polygon_by_lines(poly, lines_inc)

    if len(result) > N:
        smallest_polygon_index = find_smallest_polygon(result)
        adjacent_polygon_index = find_adjacent_polygon(result, smallest_polygon_index)
        if adjacent_polygon_index != -1:
            # Merge the smallest polygon with its adjacent polygon
            merged_polygon = merge_polygons(result[smallest_polygon_index], result[adjacent_polygon_index])
            
            # Remove the original polygons and add the merged polygon
            result.pop(max(smallest_polygon_index, adjacent_polygon_index))
            result.pop(min(smallest_polygon_index, adjacent_polygon_index))
            result.append(merged_polygon)


    split_polys_m = []
    for i, rst in enumerate(result):
        x, y = rst.exterior.xy
        split_polys_m.append(list(zip(x, y)))
        # print(x)
        # plt.plot(x, y, cc[i])
        # draw_poly(list(zip(x, y)), f"-{cc[i]}")
    
    return split_polys_m[:N]

def get_gps_split(poly_gps, N):

    orginList_gps = inv_pts(poly_gps)[0]


    poly_m = convertgps2cartesian(inv_pts(poly_gps), orginList_gps)

    # polygon = poly_m#[(0, 0), (10, 0), (10, 5), (0, 5), (0, 0)]

    split_polys_m = split_poly(poly_m, N)
    split_polys_gps = []
    for split_poly_i_m in split_polys_m:

        split_poly_i_m = linetiple2list(split_poly_i_m)

        # print(orginList_gps, split_poly_i_m)

        split_poly_i_gps = e.array_meters_to_gps(np.array(split_poly_i_m), orginList_gps).tolist()
        split_polys_gps.append(inv_pts(split_poly_i_gps))
    return split_polys_gps


def linetiple2list(linetuple):
    line_list = []
    for ln in linetuple:
        x,y = ln
        line_list.append([x, y])
    return line_list

def calculate_distance(point1, point2):
    return np.sqrt((point1[0] - point2[0])**2 + (point1[1] - point2[1])**2)

# Function to rearrange points in p1 based on closest points in p2
def rearrange_points(p1, p2):
    # Create a list to store the closest point index in p2 for each point in p1
    closest_points = []
    
    for point1 in p1:
        distances = [calculate_distance(point1, point2) for point2 in p2]
        closest_point_index = np.argmin(distances)
        closest_points.append((point1, closest_point_index))
    
    # Sort p1 based on the closest point index
    closest_points.sort(key=lambda x: x[1])
    
    # Extract the sorted points
    sorted_p1 = [point for point, _ in closest_points]
    
    return sorted_p1
def rearrange_points_with_index_changes(p1, p2):
    # Create a list to store the closest point index in p2 for each point in p1
    closest_points = []
    
    for i, point1 in enumerate(p1):
        distances = [calculate_distance(point1, point2) for point2 in p2]
        closest_point_index = np.argmin(distances)
        closest_points.append((point1, i, closest_point_index))
    
    # Sort p1 based on the closest point index
    closest_points.sort(key=lambda x: x[2])
    
    # Extract the sorted points and their original indices
    sorted_p1 = [point for point, _, _ in closest_points]
    original_indices = [index for _, index, _ in closest_points]
    
    # Create a dictionary to track the original index to new index mapping
    index_changes = {original_idx: new_idx for new_idx, original_idx in enumerate(original_indices)}
    
    return sorted_p1, index_changes


def get_base_arrange(bs_list1, pth_hd):

    """
        lat, lon
    """

    p1 = convertgps2cartesian(bs_list1, bs_list1[0])

    p2 = convertgps2cartesian(pth_hd, bs_list1[0])

    sorted_p1, index_changes = rearrange_points_with_index_changes(p1, p2)

    # print(index_changes)

    bs_list1_sorted = e.array_meters_to_gps(np.array(sorted_p1), bs_list1[0]).tolist()

    return bs_list1_sorted, index_changes





if __name__ == "__main__":

    poly_gps = [
            [
                87.2129089638344,
                22.349265819341806
            ],
            [
                87.21338393663473,
                22.34932311859485
            ],
            [
                87.21609462093855,
                22.32995132860081
            ],
            [
                87.21566744519073,
                22.32985181121834
            ],
            [
                87.2129089638344,
                22.349265819341806
            ]
        ]
    
    poly_gps = [
        [
            87.21298122851587,
            22.349033244661612
        ],
        [
            87.21355251753968,
            22.348911311569253
        ],
        [
            87.21614529080162,
            22.330091692496932
        ],
        [
            87.21548611115874,
            22.32996974283856
        ],
        [
            87.21298122851587,
            22.349033244661612
        ]
    ]
    
    N = 4

    
    
    split_polys_gps = get_gps_split(poly_gps, N)

    print(len(split_polys_gps))


    cc = ["g", "r", "y", "k", "b", "m", "g", "r", "y", "k", "b", "m"]

    # draw_poly(poly_gps, "-k")

    # for i, pl in enumerate([split_polys_m[3]]):
    #     draw_poly(pl, f"-{cc[i]}")

    # for i, pl in enumerate(split_polys_gps):
    #     draw_poly(inv_pts(pl), f"--{cc[i]}")




    # plt.show()


    bs_list = [[87.21568501904531, 22.330070546838044], [87.21576484105842, 22.330083062234067], [87.21582918464075, 22.330089840491297], [87.2159098342121, 22.330095510995974], [87.21595856848742, 22.330100207219633], [87.216022642839, 22.330106258047532]]


    pth_hd = [[22.330136209924223, 87.21603146878932], [22.330124151469057, 87.21593799082643], [22.33011918826391, 87.21589951578513], [22.33011052629279, 87.21583236770505], [22.33010186432167, 87.21576521962497], [22.330093202350547, 87.21569807154488]]

    bs_list1 = inv_pts(bs_list)

    bs_list1 = [[22.327438758579085, 87.21602096698135], [22.327449682884186, 87.21608473291299], [22.327463049535062, 87.21616438347442], [22.327461859977902, 87.21624629338953], [22.32747403056119, 87.21634206961102], [22.327486838825433, 87.21640582971484]] 
    pth_hd =  [[22.32747798446597, 87.21613189131412], [22.327482593510943, 87.2161704153321], [22.32749493877331, 87.21627360137434], [22.327503415926977, 87.21634445640447], [22.327511893080644, 87.21641531143456], [22.327469507312298, 87.21606103628402]]
    bs_list1_sorted, index_changes = get_base_arrange(bs_list1, pth_hd)

    print(bs_list1_sorted)


    for k in range(len(pth_hd)):
        ln = [bs_list1_sorted[k], pth_hd[k]]
        draw_poly(ln, "-")

    plt.show()


