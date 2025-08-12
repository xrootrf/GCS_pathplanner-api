import os, sys, time
import matplotlib.pyplot as plt
import numpy as np
import geojson
from area import area
import geopy
from geopy import distance
from geopy import Point
import math


# -----------------------------------
# Point class for computing functions
# -----------------------------------
class Point(object):
    global x, y, Point
    def __init__(self, x, y):
        self.x = x
        self.y = y

# -------------------------------------------------------------------------
# Function to create a list from a string of values in the parameters table
# -------------------------------------------------------------------------
def extractlist(string, separator):
    lststring = string.split(separator)
    ndx = 0
    lst = []
    for x in lststring:
        lst = lst + [float(lststring[ndx])]
        ndx += 1
    return lst

def pointinpolygon(x, y, poly):
    inside = False
    p1x, p1y = poly[0], poly[1]
    for index in range(0, len(poly), 2):
        p2x = poly[index]
        p2y = poly[index + 1]
        if y > min(p1y, p2y):
            if y <= max(p1y, p2y):
                if x <= max(p1x, p2x):
                    if p1y != p2y:
                        xints = (y - p1y) * (p2x - p1x) / (p2y - p1y) + p1x
                    if p1x == p2x or x <= xints:
                        inside = not inside
        p1x, p1y = p2x, p2y
    return inside

def vincentydirect(lat1deg, lon1deg, brg12deg, dist):
    point1 = (lat1deg, lon1deg)

    # Calculate the destination latitude and longitude coordinates
    point2 = distance.distance(kilometers=dist / 1000).destination(point1, bearing= brg12deg)
    lat2, lon2 = point2.latitude, point2.longitude
    brg21deg = (brg12deg + 180) % 360
    return lat2, lon2, brg21deg

# -------------------------------------------------------------------------
# Vincenty Direct geodetic computation function (Andre Verville)
# generates latitude, longitude and inverse bearing
# from a given point in lat lon, bearing and distance
# https://www.ngs.noaa.gov/PUBS_LIB/inverse.pdf
# -------------------------------------------------------------------------
def vincentydirect2(lat1deg, lon1deg, brg12deg, dist):
    import math
    if dist < 0:  # if distance negative, we reverse bearing (can be useful)
        dist = abs(dist)
        brg12deg = brg12deg + 180
    brg12deg = brg12deg % 360  # make sure it does not exceed 360 degrees
    a, b = 6378137.0, 6356752.3141 # GRS80 ellipsoid, edit as required

    lat1rad = math.radians(lat1deg)
    lon1rad = math.radians(lon1deg)
    brg12rad = math.radians(brg12deg)

    e2 = ((a * a) - (b * b)) / (a * a)
    sinlat1 = math.sin(lat1rad)
    coslat1 = math.cos(lat1rad)
    sinbrg12 = math.sin(brg12rad)
    cosbrg12 = math.cos(brg12rad)
    N1 = a / ((1.0 - e2 * (sinlat1 * sinlat1))) ** 0.5
    M1 = (a * (1.0 - e2)) / ((1 - (e2 * sinlat1 * sinlat1)) ** 1.5)
    R = (M1 * N1) / ((M1 * sinbrg12 * sinbrg12) + (N1 * cosbrg12 * cosbrg12))
    d12 = dist - (dist * dist * dist) / (24.0 * R * R)
    X1 = N1 * math.cos(lat1rad)
    Z1 = N1 * (1.0 - e2) * sinlat1
    mu = math.asin(d12 / (2.0 * R))
    sinmu = math.sin(mu)
    cosmu = math.cos(mu)

    while 1: # iterative section to compute X2, Y2 and Z2 while minimizing h
        X2 = X1 - d12 * (coslat1 * math.sin(mu) + sinlat1 * cosbrg12 * cosmu)
        Y2 = d12 * sinbrg12 * math.cos(mu)
        Z2 = Z1 + d12 * (coslat1 * cosbrg12 * math.cos(mu) - sinlat1 * sinmu)
        h = (((X2 * X2) + (Y2 * Y2) + ((Z2 * Z2) / (1.0 - e2))) ** 0.5) - a
        sigmamu = h / (d12 * math.cos(mu))
        mu = mu + sigmamu
        if abs(h) < 0.0001:
            break

    lat2rad = math.atan2(Z2, ((1.0 - e2) * ((X2 * X2) + (Y2 * Y2)) ** 0.5))
    sinlat2 = math.sin(lat2rad)
    coslat2 = math.cos(lat2rad)
    deltalon = math.atan2(Y2, X2)
    cosdeltalon = math.cos(deltalon)
    lon2rad = lon1rad + deltalon
    N2 = a / ((1 - e2 * math.sin(lat2rad) ** 2) ** 0.5)
    temp = (Z2 - Z1) * coslat2 - (N2 * coslat2 - X1 * cosdeltalon) * sinlat2
    brg21rad = math.atan(X1 * math.sin(deltalon) / temp)

    lat2deg = math.degrees(lat2rad)
    lon2deg = math.degrees(lon2rad)
    brg21deg = math.degrees(brg21rad)
    if abs(brg21deg - brg12deg) < 10:  # reverse bearing if at 180 degrees
        brg21deg = brg21deg + 180
        brg21deg = brg21deg % 360
    return lat2deg, lon2deg, brg21deg


def vincentyinverse(lat1deg, lon1deg, lat2deg, lon2deg):
    lat1,lon1 = (lat1deg, lon1deg) 
    lat2,lon2 = (lat2deg, lon2deg)
    dLon = lon2 - lon1
    y = math.sin(dLon) * math.cos(lat2);
    x = math.cos(lat1)*math.sin(lat2) - math.sin(lat1)*math.cos(lat2)*math.cos(dLon);
    brng = np.rad2deg(math.atan2(y, x));
    if brng < 0: brng+= 360

    brng2 = (brng+180)%360

    p1 = (lat1, lon1)
    p2 = (lat2, lon2)
    brng,brng2, _ = vincentyinverse2(lat1, lon1, lat2, lon2)
    dist = distance.distance(p1, p2).meters
    return brng,brng2, dist


# -------------------------------------------------------------------------
# Vincenty Inverse geodetic computation function (Andre Verville)
# generates bearing and distance from two given points in lat lon
# https://www.ngs.noaa.gov/PUBS_LIB/inverse.pdf
# -------------------------------------------------------------------------
def vincentyinverse2(lat1deg, lon1deg, lat2deg, lon2deg):
    import math
    a, b = 6378137.0, 6356752.3141 # GRS80 ellipsoid, edit as required

    lat1rad = math.radians(lat1deg)
    lon1rad = math.radians(lon1deg)
    lat2rad = math.radians(lat2deg)
    lon2rad = math.radians(lon2deg)

    e2 = ((a * a) - (b * b)) / (a * a)
    sinlat1 = math.sin(lat1rad)
    coslat1 = math.cos(lat1rad)
    sinlat2 = math.sin(lat2rad)
    coslat2 = math.cos(lat2rad)

    deltalon = lon2rad - lon1rad
    N1 = a / ((1.0 - e2 * (sinlat1 * sinlat1))) ** 0.5
    M1 = (a * (1.0 - e2)) / ((1 - (e2 * sinlat1 * sinlat1)) ** 1.5)
    N2 = a / ((1.0 - e2 * (sinlat2 * sinlat2))) ** 0.5
    M2 = (a * (1.0 - e2)) / ((1 - (e2 * sinlat2 * sinlat2)) ** 1.5)
    X1 = N1 * coslat1
    Z1 = N1 * (1.0 - e2) * sinlat1
    X2 = N2 * coslat2
    Z2 = N2 * (1.0 - e2) * sinlat2
    Y = math.sin(deltalon) * X2
    temp = (N1 * coslat1) - (math.cos(deltalon) * X2)
    X = (temp * sinlat1) - ((Z1 - Z2) * coslat1)
    brg12 = math.atan2(Y, X)
    Y = math.sin(deltalon) * X1
    temp = (N2 * coslat2) - (math.cos(deltalon) * X1)
    X = ((Z2 - Z1) * coslat2) - (temp * sinlat2)
    brg21 = math.atan2(Y, X)
    X2P = math.cos(deltalon) * X2
    Y2 = math.sin(deltalon) * X2
    d12 = (((X2P - X1) * (X2P - X1)) + (Y2 * Y2) + ((Z2 - Z1) * (Z2 - Z1)))
    d12 = d12 ** 0.5
    brgb12 = (brg12 + brg21) / 2.0
    sinsqb = (math.sin(brgb12)) ** 2.0
    cossqb = (math.cos(brgb12)) ** 2.0
    Y = (N1 + N2) * (M1 + M2)
    X = (((M1 + M2) * sinsqb) + ((N1 + N2) * cossqb)) * 2.0
    RB = Y / X
    dist = d12 + ((d12 * d12 * d12) / (24.0 * RB * RB))
    brg12deg = math.degrees(brg12)
    brg21deg = math.degrees(brg21)
    if brg12deg < 0.0: brg12deg = brg12deg + 360.0  # adjust bearing (0-360)
    if brg21deg < 0.0: brg21deg = brg21deg + 360.0  # adjust bearing (0-360)
    brg21deg = (brg21deg + 180.0) % 360.0  # inverse bearing at 180 degrees
    return brg12deg, brg21deg, dist  # return 2 bearings and distance



if __name__ == "__main__":
    clat, clon = (8.546006318909392, 47.39782972315055)
    distalng = 2.6112
    angle = 90
    chklat, chklon, brg = vincentydirect(clat, clon,angle, distalng)
    print(chklat, chklon, brg)
    
    chklat, chklon, brg = vincentydirect1(clat, clon,angle, distalng)
    print(chklat, chklon, brg)
    