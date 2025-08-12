# from multi_drone_lib_util import *
from pathCalclib import *
import os, sys, time
import matplotlib.pyplot as plt
import numpy as np
import geojson
from area import area
from geojson import Point, Feature, FeatureCollection, dump
from geojson import LineString, Polygon
from tqdm import tqdm
import json
import itertools


class base_config:
    def __init__(self,lat, lon):
        self.lat = lat
        self.lon = lon
    def set(self,lat, lon):
        self.lat = lat
        self.lon = lon

f = open('config.json')
config_data = json.load(f)
blon = config_data['base_lon']
blat = config_data['base_lat']
bConfig = base_config(blat, blon)


def get_max_width_of_poly(poly):
    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)
    # polygon
    return calc_max_scanwidth(polygon)

def get_polygon(poly):
    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)
    # polygon
    return polygon

def draw_flight_lines(flightlines):
    for i in range(len(flightlines)):

        lin = flightlines[i]
        y1, x1 = lin[0]
        y2, x2 = lin[1]
        plt.text(x1, y1, str(i))
        plt.plot([x1, x2], [y1, y2])

def get_dist(p1, p2):
    """point(lon, lat)"""
    lon1, lat1 = p1
    lon2, lat2 = p2
    _,_,d = vincentyinverse(lat1, lon1, lat2, lon2)
    return d

def path_plan_multi(gj, angle, distalng, ccs, drone_home_pos):

    print("path_plan_multi called")

    polys = []
    polygons = []
    flightlines_all = []
    paths = []

    
    for polygj in gj['features']:
        poly = polygj["geometry"]["coordinates"][0]

        polygon = get_polygon(poly)

        polygons.append(polygon)
        polys.append(poly)



        flightlines = path_lines1(angle, distalng, polygon)
        flightlines_all.append(flightlines)



       
    bases = []
    bases.append(drone_home_pos)

    i = 0
    for polygon in polygons:
        cc = ccs[i]
        path, pd = full_path1(angle, cc, distalng, polygon, plt_en=False)
        path = path[1:-1]
        paths.append(path)

        bases.append(path[-1])

        i = i+1



    full_path = []
    for path in paths:
        full_path = full_path + path

    full_path = [bases[0]] + full_path + [bases[0]]



    bases_cn = []
    for path in paths:
        bases_cn.append([path[0],path[-1]])
    route, _ = full_path_bases_cn(angle, 0, distalng, polygon, bases_cn,  plt_en = False)



    all_paths_arranged = []
    dummy = paths.copy()
    for r in route:

        for i, path in enumerate(dummy):

            d = get_dist(path[0], r)

            if d < 1e-7:

                all_paths_arranged = all_paths_arranged + path
                dummy.pop(i)

            d = get_dist(path[-1], r)

            if d < 1e-7:

                all_paths_arranged = all_paths_arranged + path[::-1]
                dummy.pop(i)

    return [bases[0]] + all_paths_arranged + [bases[0]]
    
    

def path_plan_multi_opt_ent(gj, angle, distalng, drone_home_pos, NUM_REGIONS):
    cc_lst = list(itertools.product([0, 1], repeat=NUM_REGIONS))
    print("path_plan_multi_opt_ent called")
    
    pds_c = []
    paths_c = []
    for cc in cc_lst:
        path_c = path_plan_multi(gj, angle, distalng,cc,  drone_home_pos)
        # print(cc,len(path_c), angle)
        dt_c = sum(dist_est(path_c))
        # print(dt_c)
        pds_c.append(dt_c)
        paths_c.append(path_c)
    pds_arr = np.array(pds_c)
    i = np.argmin(pds_arr)
    # print(len(paths_c),i)
    return paths_c[i], pds_c[i]

def path_plan_multi_opt_angle(gj, distalng, drone_home_pos, NUM_REGIONS):
    all_angles = list(range(0,180,10))
    pds_a = []
    paths_a = []
    
    for angle in all_angles:
        try:
            path_opt, dt = path_plan_multi_opt_ent(gj, angle, distalng, drone_home_pos, NUM_REGIONS)
            pds_a.append(dt)
            paths_a.append(path_opt)
            print(angle, dt)
        except:
            print(f'Err at angle = {angle}')
            pds_a.append(1e11)
            paths_a.append(None)
            continue    
    # print(paths)
    pds_arr_a = np.array(pds_a)
    i = np.argmin(pds_arr_a)
        
    return paths_a[i], all_angles[i]   
        





def calc_max_scanwidth(polygon):
    latmin, latmax, lonmin, lonmax = 90, -90, 180, -180
    for index in range(0, len(polygon) - 2, 2):  # last pair same as first
        if polygon[index] < latmin: latmin = polygon[index]
        if polygon[index] > latmax: latmax = polygon[index]
        if polygon[index + 1] < lonmin: lonmin = polygon[index + 1]
        if polygon[index + 1] > lonmax: lonmax = polygon[index + 1]
    gclat = (latmin + latmax) / 2  # gravity center latitude
    gclon = (lonmin + lonmax) / 2  # gravity center longitude

    # Compute the scan width and angles in all directions
    # Using AOI maximum size measured from lat lon extents
    # ---------------------------------------------------
    brg12, brg21, maxdist = vincentyinverse(latmin, lonmin, latmax, lonmax)
    return maxdist

def rm_duplicates(test_list):
    res = []
    for i in test_list:
        if i not in res:
            res.append(i)
    return res


def path_lines(angle, distalng, polygon): 
    if angle >= 180:
        angle = angle -180
    incDist = 0.001
    #----------------------------------------------------------

    latmin, latmax, lonmin, lonmax = 90, -90, 180, -180
    for index in range(0, len(polygon) - 2, 2):  # last pair same as first
        if polygon[index] < latmin: latmin = polygon[index]
        if polygon[index] > latmax: latmax = polygon[index]
        if polygon[index + 1] < lonmin: lonmin = polygon[index + 1]
        if polygon[index + 1] > lonmax: lonmax = polygon[index + 1]
    gclat = (latmin + latmax) / 2  # gravity center latitude
    gclon = (lonmin + lonmax) / 2  # gravity center longitude

    #--------------------------------------------------------------


    boxpoly = [(lonmin, latmin), (lonmin, latmax), (lonmax, latmax), (lonmax, latmin), (lonmin, latmin)]
    boxpolygon = []
    for p1, p2 in boxpoly:
        boxpolygon.append(p2)
        boxpolygon.append(p1)
    # boxpolygon
    _, ran,_ = vincentyinverse(latmin, lonmin, latmax, lonmax)
    _, lan,_ = vincentyinverse(latmax, lonmin, latmin, lonmax)

    if angle < 90:
        m = lan
    else:
        m = ran
    #------------------------------------------------------------------    


    lines_points = []
    lat1, lon1 = gclat, gclon
    while True:
        lines_points.append((lon1, lat1))
        lat2deg, lon2deg, brg21deg =  vincentydirect(lat1, lon1 , m, distalng)
        lat1, lon1 = lat2deg, lon2deg

        chk = pointinpolygon(lat1, lon1, boxpolygon)
        if chk == False:
            break
        # plt.plot(lon2deg, lat2deg,'>')

    lat1, lon1 = gclat, gclon
    chk = False
    while True:
        lines_points.append((lon1, lat1))
        lat2deg, lon2deg, brg21deg =  vincentydirect(lat1, lon1 , m+180, distalng)
        lat1, lon1 = lat2deg, lon2deg
        chk = pointinpolygon(lat1, lon1, boxpolygon)
        if chk == False:
            break
        # plt.plot(lon2deg, lat2deg,'<')

    
    linend1 = []
    # y, x = zip(*poly)
    # plt.plot(x, y)

    k = 0
    line_pts1 = [0]*len(lines_points)
    line_pts_dist1 = [0]*len(lines_points)
    i = 0
    for line in lines_points:
        clon, clat = line
        distalong = incDist
        chk = True
        chke = False


        line_pts1[i] = []
        line_pts_dist1[i] = []
        while True:
            chklat, chklon, brg = vincentydirect(clat, clon,angle, distalong)
            brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)
            chk = pointinpolygon(chklat, chklon, polygon)
            chke = pointinpolygon(chklat, chklon, boxpolygon)
            distalong = incDist#distalong + incDist
            if chke == False:
                break
            elif chk == True:            
                line_pts1[i].append((chklon,chklat))
                
                
                if line_pts1[i] != []:                       
                    # print(line_pts1[i-1])#==========
                    if len(line_pts1[i])>1:
                        lon11, lat11 = line_pts1[i][-2]
                        _, _, ddd = vincentyinverse(lat11, lon11, chklat, chklon)
                        if ddd > 2*incDist:
                            print(ddd)
                        line_pts_dist1[i].append(ddd)
            clat, clon =chklat, chklon
        i = i+1

        linend1.append((chklon, chklat))
        # plt.plot(clon, clat,  '*')
        # plt.plot([clon, chklon],[clat, chklat],  '-')

    i = 0
    linend2 = []
    line_pts2 = [0]*len(lines_points)
    line_pts_dist2 = [0]*len(lines_points)
    for line in lines_points:
        clon, clat = line
        distalong = incDist
        line_pts2[i] = []
        line_pts_dist2[i] = []
        chk = True
        while True:
            chklat, chklon, brg = vincentydirect(clat, clon,angle+180, distalong)
            brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)
            chk = pointinpolygon(chklat, chklon, polygon)
            chke = pointinpolygon(chklat, chklon, boxpolygon)
            distalong = incDist#distalong + incDist
            if chke == False:
                break
            elif chk == True:            
                line_pts2[i].append((chklon,chklat))
                # lon11, lat11 = line_pts2[i-1]
                # brg12, brg21, maxdist = vincentyinverse(lat11, lon11, chklat, chklon)
                line_pts_dist2[i].append(maxdist)
            clat, clon =chklat, chklon
        linend2.append((chklon, chklat))
        i = i+1
        # plt.plot([clon, chklon],[clat, chklat],  '-')

    #---------------------------------------------------------
    # y, x = zip(*poly)
    # plt.plot(x, y)
    flightlines = [0]*len(lines_points)
    end_pts1 = []
    end_pts2 = []
    for i in range(len(line_pts1)):
        flightlines[i] = []
        l1chk = len(line_pts1[i])> 1
        l2chk = len(line_pts2[i])> 1
        if l1chk:
            end_pts1.append(line_pts1[i][-1])

            x, y = zip(*line_pts1[i])
            # plt.plot(x, y )
        if l2chk:
            end_pts2.append(line_pts2[i][-1])
            x, y = zip(*line_pts2[i])
            # plt.plot(x, y )
        if l1chk and (not l2chk):
            # print('1:',i)
            flightlines[i].append(line_pts1[i][0])
            flightlines[i].append(line_pts1[i][-1])
        if (not l1chk) and l2chk:
            # print('2:',i)
            flightlines[i].append(line_pts2[i][0])
            flightlines[i].append(line_pts2[i][-1])      

        if l1chk and l2chk:
            flightlines[i].append(line_pts1[i][-1])
            flightlines[i].append(line_pts2[i][-1])      

        if (not l1chk) and (not l2chk):

            x, y = lines_points[i]
            # plt.plot(x, y, '*')
            # flightlines[i].append(line_pts1[i][0])
            # flightlines[i].append(line_pts1[i][-1]
    for i in range(len(flightlines)):

        try:
            rr = flightlines.index([])
            flightlines.pop(rr)
        except:
            break
    flightlines = rm_duplicates(flightlines)
    return flightlines

def rm_zeros(test_list):
    res = []
    for i in test_list:
        if i !=0:
            res.append(i)
    return res




def flow_cn(ii, c, flightlines):
    debug = False
    path = []
    nxt = 1-c
   
    index_k = list(range(len(flightlines)))
    if debug:
        print(ii,index_k)
    baseline = flightlines[index_k[ii]]
    index_k.pop(ii)
    path.append(baseline[c])
    path.append(baseline[nxt])
    
    
    if debug:
        print(index_k)
        x1, y1 = baseline[c]
        plt.text(x1, y1, 'entry')

    while len(index_k)>0:
        dists_k = []
        lon1, lat1 = baseline[nxt]
        for kk, k in enumerate(index_k):

            targetline = flightlines[k]

            # path.append(baseline[c])
            # path.append(baseline[nxt])

            dists_j = []
            for j , target in enumerate(targetline):    
                lon2, lat2 = target
                # _, _, dist = vincentyinverse(lat1, lon1, lat2, lon2)
                _, _, dist = vincentyinverse(lon1, lat1, lon2, lat2)
                dists_j.append(dist)
            cc = np.argmin(dists_j)
            dists_k.append((kk,cc, dists_j))
        ll = np.argmin([d[2][d[1]] for d in dists_k])
        if debug:
            print(dists_k[ll])
        k_opt = dists_k[ll][0]
        c_opt = dists_k[ll][1]
        baseline = flightlines[index_k[k_opt]]
        index_k.pop(k_opt)
        nxt = 1-c_opt
        path.append(baseline[c_opt])
        path.append(baseline[nxt])
        # x1, y1 = baseline[nxt]

        if debug:
            print(index_k)
        # plt.plot(x1, y1, '*')

    return path

def out_geo(path, gj_r, poly, fileName = 'out.geojson', write_en = False, with_poly = True):
    # write_en = True
    # with_poly = True
    path_r = []
    for p in path:
        lon, lat = p
        path_r.append((lat, lon))
        
    
    if len(gj_r["features"])>1:
        
        gj_r["features"] = []
    

    gj_r["features"].append(Feature(geometry=LineString(path_r)))
    if write_en:
        with open(fileName, 'w') as f:
            dump(gj_r, f)
    return gj_r


def out_geo_multi(paths, poly, fileName = 'out.geojson', write_en = False, with_poly = True):
    # write_en = True
    # with_poly = True
    gj_r = {'features':[], 'type':'FeatureCollection'}
    
    if len(gj_r["features"])>1:

        gj_r["features"] = []

    for pth in paths:
        if pth == None:
            path_r = [(0,0)]
        else:
            path_r = []
            for p in pth:
                lon, lat = p
                path_r.append((lat, lon))       



            gj_r["features"].append(Feature(geometry=LineString(path_r)))
    if with_poly:
        gj_r["features"].append(Feature(geometry=LineString(poly)))
    if write_en:
        with open(fileName, 'w') as f:
            dump(gj_r, f)


    return gj_r



def dist_est(path, Isploten = False):

    """
    path: lon, lat
    
    """
    
    if Isploten:
        plt.figure(figsize=(16, 8), dpi=80)
    all_dists = []
    for i in range(len(path)-1):
        lon1, lat1 = path[i]
        lon2, lat2 = path[i+1] 
        if Isploten:
            plt.plot([lon1, lon2], [lat1, lat2], '-')
        brg12, brg21, dist = vincentyinverse(lat1, lon1, lat2, lon2)
        all_dists.append(dist)
        if Isploten:
            plt.text(lon2, lat2, f'{i}-{i+1}=>{dist:.3f}', fontsize = 8)
    all_dists_arr = np.array(all_dists)

    return all_dists_arr


def full_path(angle, c, distalng, polygon, plt_en = False):
    
    flightlines = path_lines(angle, distalng, polygon)
    inx=0
    dd = []
    # print(len(flightlines))
    for inx in range(len(flightlines)):
        path = flow_cn(inx, c, flightlines.copy())

        d = dist_est(path, Isploten = False)
        d.sum()
        dd.append(d.sum())
        # print(f'{inx}:Total distance {d.sum():.3f}')

    inx_opt = np.argmin(dd)
    # print(f'Optimal selection {inx_opt}')

    path = flow_cn(inx_opt, c, flightlines.copy())

    d = dist_est(path, Isploten = False)
    d.sum()
    dd.append(d.sum())
    # print(f'{inx}:Total distance {d.sum():.3f}')

    if plt_en:
        lon, lat = [], []
        for i in range(len(flightlines)):

            lin = flightlines[i]
            x1, y1 = lin[0]
            x2, y2 = lin[1]
            lon.append(x1)
            lat.append(y1)
            lon.append(x2)
            lat.append(y2)
        # lines = []
        # for i in range(0,len(lon),2):
        #     x = (lon[i], lon[i+1])
        #     y = (lat[i], lat[i+1])
        #     lines.append(((lon[i],lat[i]),(lon[i+1],lat[i+1])))


        x1, y1 = path[0]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'entry')

        x1, y1 = path[-1]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'exit')

        x, y = zip(*path)
        plt.plot(x, y, '-r')

        for i in range(0,len(lon),2):
            x = (lon[i], lon[i+1])
            y = (lat[i], lat[i+1])

            plt.plot(x, y, "--g")
    return path, d.sum()

def calc_base_dist(path, base_coor):
    lon1, lat1 = base_coor
    lon2, lat2 = path[0]
    _,_,d1 = vincentyinverse(lat1, lon1, lat2, lon2)
    return d1

def get_base_coor_corner(polygon):
    latmin, latmax, lonmin, lonmax = 90, -90, 180, -180
    for index in range(0, len(polygon) - 2, 2):  # last pair same as first
        if polygon[index] < latmin: latmin = polygon[index]
        if polygon[index] > latmax: latmax = polygon[index]
        if polygon[index + 1] < lonmin: lonmin = polygon[index + 1]
        if polygon[index + 1] > lonmax: lonmax = polygon[index + 1]
    gclat = (latmin + latmax) / 2  # gravity center latitude
    gclon = (lonmin + lonmax) / 2  # gravity center longitude
    return [lonmin, latmin]

def get_base_coor(polygon):
    # latmin, latmax, lonmin, lonmax = 90, -90, 180, -180
    # for index in range(0, len(polygon) - 2, 2):  # last pair same as first
    #     if polygon[index] < latmin: latmin = polygon[index]
    #     if polygon[index] > latmax: latmax = polygon[index]
    #     if polygon[index + 1] < lonmin: lonmin = polygon[index + 1]
    #     if polygon[index + 1] > lonmax: lonmax = polygon[index + 1]
    # gclat = (latmin + latmax) / 2  # gravity center latitude
    # gclon = (lonmin + lonmax) / 2  # gravity center longitude
    # f = open('config.json')
    # config_data = json.load(f)

    blon = bConfig.lon#config_data['base_lon']
    blat = bConfig.lat#config_data['base_lat']
    # print('base:', blon, blat )
    return (blat, blon)

def full_path3(flightlines, c, polygon, plt_en = False, base_inc = False):
    
    # flightlines = path_lines1(angle, distalng, polygon)
    inx=0
    base_dist = 0
    # base_inc = True
    
    base_coor = get_base_coor(polygon)
    dd = []
    # print(len(flightlines))
    for inx in range(len(flightlines)):
        path = flow_cn(inx, c, flightlines.copy())

        d = dist_est(path, Isploten = False)
        if base_inc:
            base_dist = calc_base_dist(path, base_coor)
        tot_dist = base_dist + d.sum()
        dd.append(tot_dist)
        # print(f'{inx}:Total distance {d.sum():.3f}')

    inx_opt = np.argmin(dd)
    # print(f'Optimal selection {inx_opt}')

    path = flow_cn(inx_opt, c, flightlines.copy())

    d = dist_est(path, Isploten = False)
    d.sum()
    dd.append(d.sum())
    # print(f'{inx}:Total distance {d.sum():.3f}')
    st = 0
    ed = -1
    if base_inc:
        path = [base_coor] + path
        path.append(base_coor)
        st = 1
        ed = -2

    if plt_en:
        lon, lat = [], []
        for i in range(len(flightlines)):

            lin = flightlines[i]
            x1, y1 = lin[0]
            x2, y2 = lin[1]
            lon.append(x1)
            lat.append(y1)
            lon.append(x2)
            lat.append(y2)
        # lines = []
        # for i in range(0,len(lon),2):
        #     x = (lon[i], lon[i+1])
        #     y = (lat[i], lat[i+1])
        #     lines.append(((lon[i],lat[i]),(lon[i+1],lat[i+1])))

        
        x1, y1 = path[st]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'entry')

        x1, y1 = path[ed]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'exit')

        x, y = zip(*path)
        plt.plot(x, y, '-r')

        for i in range(0,len(lon),2):
            x = (lon[i], lon[i+1])
            y = (lat[i], lat[i+1])

            plt.plot(x, y, "--g")
    return path, d.sum()

def full_path_bases_cn(angle, c, distalng, polygon, flightlines,  plt_en = False):
    
    #flightlines = path_lines1(angle, distalng, polygon)
    inx=0
    base_dist = 0
    base_inc = False
    
    base_coor = get_base_coor(polygon)
    dd = []
    # print(len(flightlines))
    for inx in range(len(flightlines)):
        path = flow_cn(inx, c, flightlines.copy())

        d = dist_est(path, Isploten = False)
        if base_inc:
            base_dist = calc_base_dist(path, base_coor)
        tot_dist = base_dist + d.sum()
        dd.append(tot_dist)
        # print(f'{inx}:Total distance {d.sum():.3f}')

    inx_opt = np.argmin(dd)
    # print(f'Optimal selection {inx_opt}')

    path = flow_cn(inx_opt, c, flightlines.copy())

    d = dist_est(path, Isploten = False)
    d.sum()
    dd.append(d.sum())
    # print(f'{inx}:Total distance {d.sum():.3f}')
    st = 0
    ed = -1
    if base_inc:
        path = [base_coor] + path
        path.append(base_coor)
        st = 1
        ed = -2
    d = dist_est(path, Isploten = False)
    if plt_en:
        lon, lat = [], []
        for i in range(len(flightlines)):

            lin = flightlines[i]
            x1, y1 = lin[0]
            x2, y2 = lin[1]
            lon.append(x1)
            lat.append(y1)
            lon.append(x2)
            lat.append(y2)
        # lines = []
        # for i in range(0,len(lon),2):
        #     x = (lon[i], lon[i+1])
        #     y = (lat[i], lat[i+1])
        #     lines.append(((lon[i],lat[i]),(lon[i+1],lat[i+1])))

        
        x1, y1 = path[st]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'entry')

        x1, y1 = path[ed]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'exit')

        x, y = zip(*path)
        plt.plot(x, y, '-r')

        for i in range(0,len(lon),2):
            x = (lon[i], lon[i+1])
            y = (lat[i], lat[i+1])

            plt.plot(x, y, "--g")
    return path, d.sum()


def full_path_no_bases(angle, c, distalng, polygon, plt_en = False):
    
    flightlines = path_lines1(angle, distalng, polygon)
    inx=0
    base_dist = 0
    base_inc = False
    
    base_coor = get_base_coor(polygon)
    dd = []
    # print(len(flightlines))
    for inx in range(len(flightlines)):
        path = flow_cn(inx, c, flightlines.copy())

        d = dist_est(path, Isploten = False)
        if base_inc:
            base_dist = calc_base_dist(path, base_coor)
        tot_dist = base_dist + d.sum()
        dd.append(tot_dist)
        # print(f'{inx}:Total distance {d.sum():.3f}')

    inx_opt = np.argmin(dd)
    # print(f'Optimal selection {inx_opt}')

    path = flow_cn(inx_opt, c, flightlines.copy())

    d = dist_est(path, Isploten = False)
    d.sum()
    dd.append(d.sum())
    # print(f'{inx}:Total distance {d.sum():.3f}')
    st = 0
    ed = -1
    if base_inc:
        path = [base_coor] + path
        path.append(base_coor)
        st = 1
        ed = -2
    d = dist_est(path, Isploten = False)
    if plt_en:
        lon, lat = [], []
        for i in range(len(flightlines)):

            lin = flightlines[i]
            x1, y1 = lin[0]
            x2, y2 = lin[1]
            lon.append(x1)
            lat.append(y1)
            lon.append(x2)
            lat.append(y2)
        # lines = []
        # for i in range(0,len(lon),2):
        #     x = (lon[i], lon[i+1])
        #     y = (lat[i], lat[i+1])
        #     lines.append(((lon[i],lat[i]),(lon[i+1],lat[i+1])))

        
        x1, y1 = path[st]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'entry')

        x1, y1 = path[ed]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'exit')

        x, y = zip(*path)
        plt.plot(x, y, '-r')

        for i in range(0,len(lon),2):
            x = (lon[i], lon[i+1])
            y = (lat[i], lat[i+1])

            plt.plot(x, y, "--g")
    return path, d.sum()


def full_path1(angle, c, distalng, polygon, plt_en = False):
    
    flightlines = path_lines1(angle, distalng, polygon)
    print("--------distalng, angle---------")
    print(distalng,angle)
    # print(flightlines)
    inx=0
    base_dist = 0
    base_inc = False
    
    base_coor = get_base_coor(polygon)
    dd = []
    # print(len(flightlines))
    for inx in range(len(flightlines)):
        path = flow_cn(inx, c, flightlines.copy())

        d = dist_est(path, Isploten = False)
        if base_inc:
            base_dist = calc_base_dist(path, base_coor)
        tot_dist = base_dist + d.sum()
        dd.append(tot_dist)
        # print(f'{inx}:Total distance {d.sum():.3f}')

    inx_opt = np.argmin(dd)
    # print(f'Optimal selection {inx_opt}')

    path = flow_cn(inx_opt, c, flightlines.copy())

    d = dist_est(path, Isploten = False)
    d.sum()
    dd.append(d.sum())
    # print(f'{inx}:Total distance {d.sum():.3f}')
    st = 0
    ed = -1
    if base_inc:
        path = [base_coor] + path
        path.append(base_coor)
        st = 1
        ed = -2
    d = dist_est(path, Isploten = False)
    if plt_en:
        lon, lat = [], []
        for i in range(len(flightlines)):

            lin = flightlines[i]
            x1, y1 = lin[0]
            x2, y2 = lin[1]
            lon.append(x1)
            lat.append(y1)
            lon.append(x2)
            lat.append(y2)
        # lines = []
        # for i in range(0,len(lon),2):
        #     x = (lon[i], lon[i+1])
        #     y = (lat[i], lat[i+1])
        #     lines.append(((lon[i],lat[i]),(lon[i+1],lat[i+1])))

        
        x1, y1 = path[st]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'entry')

        x1, y1 = path[ed]
        plt.plot(x1, y1, '>r')
        plt.text(x1, y1, 'exit')

        x, y = zip(*path)
        plt.plot(x, y, '-r')

        for i in range(0,len(lon),2):
            x = (lon[i], lon[i+1])
            y = (lat[i], lat[i+1])

            plt.plot(x, y, "--g")
    path = [base_coor] + path
    path.append(base_coor)
    return path, d.sum()

from osgeo import ogr
def get_geojson(nfz):
    geo_poly = {
    "type": "FeatureCollection",
    "features": [
        {
        "type": "Feature",
        "properties": {},
        "geometry": {
            "coordinates": [
            nfz
            ],
            "type": "Polygon"
        },
        "id": 0
        }
    ]
    }
    return geo_poly
def get_envelope(poly):
    geo_poly = get_geojson(poly)

    geom = geo_poly['features'][0]["geometry"]
    geom = json.dumps(geom)

    polygn = ogr.CreateGeometryFromJson(geom)

    env = polygn.GetEnvelope()

    return env
def get_opt_step_sz(polygon):
    
    new_poly = []
    for i in range(0,len(polygon)-1, 2):
        new_poly.append((polygon[i], polygon[i+1]))
    new_poly


    env = get_envelope(new_poly)
    x1, x2, y1, y2 = env
    lat = y1#12.506241332885836
    lon = x1#77.72919710343342
    p1 = (x1, y1)
    p2 = (x2, y2)

    cs = get_dist(p1, p2)

    incDist = cs/100

    return incDist, cs

def path_lines1(angle, distalng, polygon): 
    if angle >= 180:
        angle = angle -180
    incDist = 0.01
    max_dist = calc_max_scanwidth(polygon)
    incDist = max_dist/700
    incDist = max(incDist, 0.001)
    if incDist > distalng/2:
        incDist = distalng/2
    if incDist > 0.1:
        incDist = 0.1
    
    incDist, cs = get_opt_step_sz(polygon)

    # incDist = 1.5

    # if distalng > cs/2:
    #     print("dtt is very large")
    #     return []

    print("------incdist-----")
    print(incDist)
    # incDist = max(incDist, 0.001)
    #----------------------------------------------------------

    latmin, latmax, lonmin, lonmax = 90, -90, 180, -180
    for index in range(0, len(polygon) - 2, 2):  # last pair same as first
        if polygon[index] < latmin: latmin = polygon[index]
        if polygon[index] > latmax: latmax = polygon[index]
        if polygon[index + 1] < lonmin: lonmin = polygon[index + 1]
        if polygon[index + 1] > lonmax: lonmax = polygon[index + 1]
    gclat = (latmin + latmax) / 2  # gravity center latitude
    gclon = (lonmin + lonmax) / 2  # gravity center longitude

    #--------------------------------------------------------------


    boxpoly = [(lonmin, latmin), (lonmin, latmax), (lonmax, latmax), (lonmax, latmin), (lonmin, latmin)]
    boxpolygon = []
    for p1, p2 in boxpoly:
        boxpolygon.append(p2)
        boxpolygon.append(p1)
    # boxpolygon
    _, ran,_ = vincentyinverse(latmin, lonmin, latmax, lonmax)
    _, lan,_ = vincentyinverse(latmax, lonmin, latmin, lonmax)

    if angle < 90:
        m = lan
    else:
        m = ran
    #------------------------------------------------------------------    


    lines_points = []
    lat1, lon1 = gclat, gclon
    while True:
        lines_points.append((lon1, lat1))
        try:
            lat2deg, lon2deg, brg21deg =  vincentydirect(lat1, lon1 , m, distalng)
        except:
            print(f"Exception for distalng = {distalng}, m = {m}")
        lat1, lon1 = lat2deg, lon2deg

        chk = pointinpolygon(lat1, lon1, boxpolygon)
        if chk == False:
            break
        # plt.plot(lon2deg, lat2deg,'>')

    lat1, lon1 = gclat, gclon
    chk = False
    while True:
        lines_points.append((lon1, lat1))
        lat2deg, lon2deg, brg21deg =  vincentydirect(lat1, lon1 , m+180, distalng)
        lat1, lon1 = lat2deg, lon2deg
        chk = pointinpolygon(lat1, lon1, boxpolygon)
        if chk == False:
            break
        # plt.plot(lon2deg, lat2deg,'<')


    linend1 = []
    # y, x = zip(*poly)
    # plt.plot(x, y)

    k = 0
    line_pts1 = [0]*len(lines_points)
    line_pts_dist1 = [0]*len(lines_points)
    i = 0
    for line in lines_points:
        clon, clat = line
        distalong = incDist
        chk = True
        chke = False


        line_pts1[i] = []
        line_pts_dist1[i] = []
        while True:
            try:
                chklat, chklon, brg = vincentydirect(clat, clon,angle, distalong)
            except:
                print(f"Exception vincentydirect for coor = {(clat, clon)}, distalng = {distalng}, angle = {angle}")

            brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)
            chk = pointinpolygon(chklat, chklon, polygon)
            chke = pointinpolygon(chklat, chklon, boxpolygon)
            distalong = incDist#distalong + incDist
            if chke == False:
                break
            elif chk == True:            
                line_pts1[i].append((chklon,chklat))


                if line_pts1[i] != []:                       
                    # print(line_pts1[i-1])#==========
                    if len(line_pts1[i])>1:
                        lon11, lat11 = line_pts1[i][-2]
                        _, _, ddd = vincentyinverse(lat11, lon11, chklat, chklon)

                        line_pts_dist1[i].append(ddd)
            clat, clon =chklat, chklon
        i = i+1

        linend1.append((chklon, chklat))
        # plt.plot(clon, clat,  '*')
        # plt.plot([clon, chklon],[clat, chklat],  '-')

    i = 0
    linend2 = []
    line_pts2 = [0]*len(lines_points)
    line_pts_dist2 = [0]*len(lines_points)
    for line in lines_points:
        clon, clat = line
        distalong = incDist
        line_pts2[i] = []
        line_pts_dist2[i] = []
        chk = True
        while True:
            chklat, chklon, brg = vincentydirect(clat, clon,angle+180, distalong)
            brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)
            chk = pointinpolygon(chklat, chklon, polygon)
            chke = pointinpolygon(chklat, chklon, boxpolygon)
            distalong = incDist#distalong + incDist
            if chke == False:
                break
            elif chk == True:            
                line_pts2[i].append((chklon,chklat))
                # lon11, lat11 = line_pts2[i-1]
                # brg12, brg21, maxdist = vincentyinverse(lat11, lon11, chklat, chklon)
                line_pts_dist2[i].append(maxdist)
            clat, clon =chklat, chklon
        linend2.append((chklon, chklat))
        i = i+1
        # plt.plot([clon, chklon],[clat, chklat],  '-')

    #-------------------------------------------------------------------------------------------

    line_pts= [] 
    for i in range(len(line_pts1)):
        line_pts.append(line_pts2[i][::-1] + line_pts1[i])
    
    for line in line_pts:
        if line == []:
            line_pts.remove(line)
            continue
        x1, y1 = line[0]
        for pt in line:
            x, y = pt
            brg12, brg21, maxdist = vincentyinverse(y, x, y1, x1)
            x1, y1 = x, y 
            # plt.plot(x,y, '.b')
    delta = incDist
    pick_lines = [0]*(2*len(line_pts))
    pp = 0
    for h in range(len(line_pts)):
        line = line_pts[h]

        # pick_lines[pp] = [line[0]]
        brk = False
        st  = 0 
        for k in range(len(line)-1):
            x1, y1 = line[k]
            x2, y2 = line[k+1]
            _,_,d = vincentyinverse(y1, x1, y2, x2)
            if d > 3*delta:
                brk = True

                pick_lines[pp] = [line[st], line[k]]
                pp = pp+1
                st = k+1
                # print(d)
                # plt.text(x1,y1, '<')
                # plt.text(x2,y2, '>')
            # plt.plot(x1,y1, '.b')
        try:
            if k+1<len(line):
    
                pick_lines[pp] = [line[st], line[k+1]]
        except:
            print('-->', st, k+1, len(line))
        pp = pp + 1

        # plt.plot(x2,y2, '.b')


    pick_lines = rm_zeros(pick_lines)
    pick_lines = rm_duplicates(pick_lines)

    # for i in range(len(pick_lines)):  
    #     # if pick_lines[i] != 0:
    #     x, y = zip(*pick_lines[i])
    #     plt.plot(x, y, '-r')
    return pick_lines






if __name__=='__main__':
    file_name = '../map6.geojson'

    i=0
    with open(file_name) as f:
        gj = geojson.load(f)
        poly = gj['features'][i]["geometry"]["coordinates"][0]
    poly_area = area(gj["features"][i]["geometry"])
    print(f"Area of the polygon = {poly_area:.3f}")
    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)
    polygon
    max_dist = calc_max_scanwidth(polygon)


    angle = 245
    c = 0
    distalng = (max_dist/10)
    flightlines = path_lines1(angle, distalng, polygon)

    path, pd = full_path1(angle, c, distalng, polygon, plt_en=False)

    print(path)

    # y, x = zip(*poly)
    # plt.plot(x, y)
    # for i in range(len(flightlines)):

    #     lin = flightlines[i]
    #     x1, y1 = lin[0]
    #     x2, y2 = lin[1]
    #     plt.text(x1, y1, str(i))
    #     plt.plot([x1, x2], [y1, y2])

    # plt.show()