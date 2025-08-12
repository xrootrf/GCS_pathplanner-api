# -*- coding: utf-8 -*-

"""
***************************************************************************
Title:        pixel_long_lat_trej
Author:       Senthilkumar Lakshmanan
Date:         28-03-2025
Description:  Brief description of pixel_long_lat_trej
Copyright     (C) 2025, Senthilkumar Lakshmanan
Version:      1.0
Last Updated: 28-03-2025
***************************************************************************
"""

__author__ = 'Senthilkumar Lakshmanan'
__date__ = '28-03-2025'
__copyright__ = '(C) 2025, Senthilkumar Lakshmanan'

import numpy as np
from math import radians, degrees, sin, cos, tan, atan2, sqrt

# Example UAV and camera parameters (replace with your actual data)
uav_lat = 37.7749  # UAV latitude in degrees (example)
uav_lon = -122.4194  # UAV longitude in degrees (example)
uav_alt = 100.0  # UAV altitude in meters above ground
yaw = 0.0  # UAV heading in degrees (north = 0, clockwise)
pitch = 0.0  # Pitch in degrees
roll = 0.0  # Roll in degrees

# Camera parameters
focal_length = 5.0  # Focal length in mm
sensor_width = 6.17  # Sensor width in mm (e.g., for a 1/2.3" sensor)
sensor_height = 4.55  # Sensor height in mm
image_width = 420  # Image width in pixels
image_height = 420  # Image height in pixels

# Field of View (in radians)
fov_x = 2 * atan2(sensor_width / 2, focal_length)
fov_y = 2 * atan2(sensor_height / 2, focal_length)

# Earth's radius (approx, for flat terrain assumption)
R_EARTH = 6371000  # meters

def rotation_matrix(yaw, pitch, roll):
    """Create a rotation matrix from yaw, pitch, and roll (in radians)."""
    yaw, pitch, roll = radians(yaw), radians(pitch), radians(roll)
    R_yaw = np.array([
        [cos(yaw), -sin(yaw), 0],
        [sin(yaw), cos(yaw), 0],
        [0, 0, 1]
    ])
    R_pitch = np.array([
        [cos(pitch), 0, sin(pitch)],
        [0, 1, 0],
        [-sin(pitch), 0, cos(pitch)]
    ])
    R_roll = np.array([
        [1, 0, 0],
        [0, cos(roll), -sin(roll)],
        [0, sin(roll), cos(roll)]
    ])
    return R_yaw @ R_pitch @ R_roll

def pixel_to_geocoordinates(pixel_x, pixel_y, uav_lat, uav_lon, uav_alt, R):
    """Convert pixel coordinates to latitude/longitude."""
    # Normalize pixel coordinates to [-0.5, 0.5] range relative to image center
    x_norm = (pixel_x - image_width / 2) / image_width * fov_x
    y_norm = (pixel_y - image_height / 2) / image_height * fov_y

    # Direction vector in camera frame (assuming lens at origin)
    direction = np.array([x_norm, y_norm, 1.0])
    direction /= np.linalg.norm(direction)  # Normalize

    # Transform direction to world frame using rotation matrix
    world_direction = R @ direction

    # Calculate ground intersection (assuming flat terrain at z = 0)
    if world_direction[2] >= 0:  # Pointing upward, no ground intersection
        return None, None

    # Distance to ground along the ray
    t = -uav_alt / world_direction[2]
    if t < 0:
        return None, None

    # Ground point in meters relative to UAV
    ground_x = t * world_direction[0]
    ground_y = t * world_direction[1]

    # Convert to latitude/longitude (approximation for small distances)
    delta_lat = degrees(ground_y / R_EARTH)
    delta_lon = degrees(ground_x / (R_EARTH * cos(radians(uav_lat))))

    lat = uav_lat + delta_lat
    lon = uav_lon + delta_lon

    return lat, lon

# Example usage
R = rotation_matrix(yaw, pitch, roll)

# Test a few pixels
pixel_coords = [(0, 0), (image_width // 2, image_height // 2), (image_width - 1, image_height - 1)]
for px, py in pixel_coords:
    lat, lon = pixel_to_geocoordinates(px, py, uav_lat, uav_lon, uav_alt, R)
    if lat is not None and lon is not None:
        print(f"Pixel ({px}, {py}) -> Lat: {lat:.6f}, Lon: {lon:.6f}")
    else:
        print(f"Pixel ({px}, {py}) -> No ground intersection")

# To process the entire image, create a grid and loop over all pixels
def process_full_image():
    lat_lon_map = np.zeros((image_height, image_width, 2))
    for y in range(image_height):
        for x in range(image_width):
            lat, lon = pixel_to_geocoordinates(x, y, uav_lat, uav_lon, uav_alt, R)
            lat_lon_map[y, x] = [lat if lat is not None else np.nan, 
                               lon if lon is not None else np.nan]
    return lat_lon_map

# Uncomment to run for full image (might take a while!)
lat_lon_map = process_full_image()
print(lat_lon_map)