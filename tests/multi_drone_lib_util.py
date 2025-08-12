from shapely.geometry import Point
from shapely.geometry.polygon import Polygon
import numpy as np
from airport_path import *
from multi_drone_km import *
import warnings
warnings.filterwarnings("ignore")


import random
random.seed(100)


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

def pt_inv(p1):
    x1, y1 = p1
    return (y1, x1)


def get_nearest_pt_inx(point1, region_tmp):
    ds = []
    for point2 in region_tmp:

    #     point2 = region[k+1]

        d = distance_est(point1, point2)

        ds.append(d)
    ds = np.array(ds)   


    inx = np.argmin(ds)
    return region_tmp[inx], inx

def get_dist_angle(p1, p2):
    """point(lon, lat)-> similar to geojson"""
    lon1, lat1 = p1
    lon2, lat2 = p2
    a1,a2,d = vincentyinverse(lat1, lon1, lat2, lon2)
    return  a1,a2, d

def get_line_update(path_new1):
    line_update1= [path_new1[0]]
    k_pt = path_new1[0]
    a,a2, _ = get_dist_angle(k_pt, path_new1[1])
    for kk in range(1, len(path_new1)):
        a1,a2, _ = get_dist_angle(k_pt, path_new1[kk])
        if abs(a-a1)>0.01:
            # print(a, a1, a2, abs(a-a1))
            line_update1.append(path_new1[kk])
            
            k_pt = path_new1[kk]
        a = a1
    line_update1.append(path_new1[-1])
    return line_update1


def get_line_turn(path_new1):
    # line_update1= [path_new1[0]]
    k_pt = path_new1[0]
    a,a2, _ = get_dist_angle(k_pt, path_new1[1])
    turn = 1
    for kk in range(1, len(path_new1)):
        a1,a2, _ = get_dist_angle(k_pt, path_new1[kk])
        if abs(a-a1)>0.01:
            turn += 1
            # print(a, a1, a2, abs(a-a1))
            # line_update1.append(path_new1[kk])

            
            k_pt = path_new1[kk]
        a = a1
    # line_update1.append(path_new1[-1])
    return turn

def get_rt_pts(inx1, inx2, nfz_pts):
    i1, i2 = min(inx1, inx2), max(inx1, inx2)

    NN = len(nfz_pts)
    ind1 = list(range(i1, i2+1))
    ind2 = [(i2 + 1 + kk)%NN  for kk in range(NN-len(ind1))][::-1]
    new_rt1 = [nfz_pts[kk] for kk in ind2]
    new_rt2 = [nfz_pts[kk] for kk in ind1]
    dd1 = dist_est(new_rt1)
    dd2 = dist_est(new_rt2)
    if dd1.sum() <= dd2.sum():
        new_rt = new_rt1
    else:
        new_rt = new_rt2
    return new_rt, new_rt1, new_rt2

def get_envelope(poly):
    geo_poly = get_geojson(poly)

    geom = geo_poly['features'][0]["geometry"]
    geom = json.dumps(geom)

    polygn = ogr.CreateGeometryFromJson(geom)

    env = polygn.GetEnvelope()

    return env


def get_env(poly):
    env = get_envelope(poly)
    x1, x2, y1, y2 = env
    return (y1, x1), (y2, x2)

def path_lines2(angle, distalng, polygon, incDist=None): 
    if angle >= 180:
        angle = angle -180
    max_dist = calc_max_scanwidth(polygon)
    if incDist == None:    
        incDist = 0.01

        incDist = max_dist/700
        incDist = max(incDist, 0.001)
        if incDist > distalng/2:
            incDist = distalng/2
        if incDist > 0.1:
            incDist = 0.1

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


def full_path_2(angle, c, distalng, polygon, incDist = None):
    # print("full_path_2 called")
    if incDist == None:
        flightlines = path_lines2(angle, distalng, polygon)  
    else:
        flightlines = path_lines2(angle, distalng, polygon, incDist = incDist)
    # print("--------distalng---------")
    # print(distalng)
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

    path = [base_coor] + path
    path.append(base_coor)
    return path, d.sum()


def get_nfz_path(nfz, path1, dt1=None, dt2=None):

    if dt1 == None:
        dt1 = 20
    if dt2 == None:
        dt2 = 20
    nfz_pts = get_bnd_pts(nfz, dt1)
    path_pts = get_bnd_pts(path1, dt2)

    geo_poly = get_geojson(nfz)
    geom = geo_poly['features'][0]["geometry"]
    geom = json.dumps(geom)
    polygn = ogr.CreateGeometryFromJson(geom)

    tmp1 = False
    tmp2 = False
    et = []
    ex = []
    inx1, inx2 = 0, 0
    test_path = []

    Isbefren = True
    Isaftrex = False
    trace_path = []
    for kk in range(len(path_pts)-1):   
        x1, y1 = path_pts[kk]
        x2, y2 = path_pts[kk+1]

        if isInPoly(x1, y1, polygn):
            tmp1 = True
        else:
            tmp1 =False
            test_path.append(path_pts[kk])

        if isInPoly(x2, y2, polygn):
            tmp2 = True
        else:
            tmp2 =False

        if (tmp1==False) and (tmp2==True):
            et.append(path_pts[kk])
            nr_pt, inx1 = get_nearest_pt_inx(path_pts[kk], nfz_pts)


            Isaftrex = False
            Isbefren = False
        if (tmp1==True) and (tmp2==False):
            ex.append(path_pts[kk+1])  
            nr_pt, inx2 = get_nearest_pt_inx(path_pts[kk+1], nfz_pts)
            # print("inx1 =", inx1)

            # print("inx2 =", inx2)
            # print("------")
            new_rt, new_rt1, new_rt2 = get_rt_pts(inx1, inx2, nfz_pts)
            # new_rt_line_update1 = get_line_update(new_rt)
            # test_path = get_line_update(test_path)

            # test_path = test_path + new_rt

            test_path = expand_list(test_path.copy(), new_rt.copy())[:-1]

            trace_path.append(test_path)




            Isbefren = False 
            Isaftrex = True

    return test_path


def area_split(poly, NUM_DRONES, dt):
    """_summary_

    Args:
        poly (list): list of coordinates of polygon
        NUM_DRONES (int): Number of drones
        dt (double): distance threshold for Voronoi diagram

    Returns:
        final_rgns: list of regions for each drone
    1. Split the polygon into regions based on Voronoi diagram
    2. Expand the regions to include boundary points
    3. Return the final regions for each drone
    """
    data1 = get_geojson(poly)
    final_rgns = [poly]
    # print("final_rgns:", final_rgns)
    # print("NUM_DRONES:", NUM_DRONES)

    if NUM_DRONES > 1:


        # bs = gj_rq['bs']

        X, Y, poly, polygon = data_dist(data1)
        data = list(zip(X,Y))
        vts, kmeans = get_vor_pts(NUM_DRONES, data, polygon)
        pts = get_bnd_pts(poly, dt)
        midPt = get_mid_pt(pts, kmeans)
        vert_all = get_vert_rgn(NUM_DRONES, vts, kmeans, dt)
        m, n = pts.index(midPt[0]), pts.index(midPt[1])
        pts1 = reArrange(pts, n)
        bndary = get_rgn_bnd_pts(pts1,NUM_DRONES, kmeans)
        final_rgns = [] 
        for kk in range(NUM_DRONES):
            final_rgn = bndary[str(kk)].copy()
            if len(vts)> 0:
                region_tmp = vert_all[str(kk)].copy()
                final_rgn = expand_list(final_rgn, region_tmp)
                final_rgns.append(final_rgn)
                

                # draw_poly(bndary[str(kk)], '-')
                # draw_poly(vert_all[str(kk)], '*')
            else:
                final_rgn.append(final_rgn[0])
                final_rgns.append(final_rgn)
    return final_rgns

def get_path_rgn(rgn, angle, c, dtt, bs=None, incDist=1):
    if bs == None:
        env = get_envelope(rgn)
        x1, x2, y1, y2 = env
        bConfig.lat = y1#12.506241332885836
        bConfig.lon = x1#77.72919710343342
    else:
        bConfig.lat = bs[0]
        bConfig.lon = bs[1]

    polygon = []

    for p1, p2 in rgn:
        polygon.append(p1)
        polygon.append(p2)

    full_path = full_path_2(angle, c, dtt, polygon, incDist)


    return full_path


def get_nfz_all(nfzs, path1, dt1=30, dt2=30):
    """
        path1: lat, lon
        nfzs: lat, lon
    """
    final_path = path1
    for nfz in nfzs:
        final_path = get_nfz_path(nfz, final_path, dt1=30, dt2=30)
    return final_path


def get_path_rgn_opt(rgn, dtt, bs, incDist, incAngle):
    bConfig.lat = bs[0]#12.506241332885836
    bConfig.lon = bs[1]#77.72919710343342

    pds = []
    all_angles = list(range(0,180,20))
    paths_k = []
    turns_k = []
    obj_fun = []

    w1, w2 = 1, 1
    c = 0
    for angle in all_angles:
        
        try:
            path_k, pd = get_path_rgn(rgn, angle, 0, dtt, bs=bs, incDist=incDist)
            turn_k = get_line_turn(path_k)

            obj_fun_k = w1*pd + w2*turn_k

            # print(cc, angle, pd, path)
            pds.append(pd)
            paths_k.append(path_k)
            turns_k.append(turn_k)
            obj_fun.append(obj_fun_k)
        except:
            # print(f'Err at cc = {cc}, angle = {angle}')
            pds.append(1e11)
            paths_k.append(None)
            continue
    pds_arr = np.array(pds)
    turns_arr = np.array(turns_k)
    obj_fun_arr = np.array(obj_fun)


    i = np.argmin(pds_arr)
    j = np.argmin(turns_arr)

    k = np.argmin(obj_fun_arr)
    opt_inx = k
    angle_opt = all_angles[opt_inx]
    print(f"Optimal angle={angle_opt}")

    # path_c =
    # for c in [0,1]:



    path_opt = paths_k[opt_inx]
    dist_opt = pds_arr[opt_inx]
    # print(f"Optimal angle = {angle_opt}")
    return path_opt, dist_opt



def path_plan_multi_2(gj, angle, distalng, ccs, drone_home_pos, incDist):

    # print("path_plan_multi_2 called")

    polys = []
    polygons = []
    flightlines_all = []
    paths = []

    
    for polygj in gj['features']:
        poly = polygj["geometry"]["coordinates"][0]

        polygon = get_polygon(poly)

        polygons.append(polygon)
        polys.append(poly)



        # flightlines = path_lines1(angle, distalng, polygon)
        # flightlines_all.append(flightlines)



       
    bases = []
    bases.append(drone_home_pos)
    # print("Ploygon...")

    i = 0
    for polygon in polygons:
        cc = ccs[i]
        # path, pd = full_path1(angle, cc, distalng, polygon, plt_en=False)
        path, pd = full_path_2(angle, cc, distalng, polygon, incDist = incDist)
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
    

def path_plan_multi_opt_ent_2(gj, angle, distalng, drone_home_pos, NUM_REGIONS, incDist):
    cc_lst = list(itertools.product([0, 1], repeat=NUM_REGIONS))
    # print("path_plan_multi_opt_ent_2 called")
    
    pds_c = []
    paths_c = []
    for cc in cc_lst:
        path_c = path_plan_multi_2(gj, angle, distalng,cc,  drone_home_pos, incDist)
        # print(cc,len(path_c), angle)
        dt_c = sum(dist_est(path_c))
        # print(dt_c)
        pds_c.append(dt_c)
        paths_c.append(path_c)
    pds_arr = np.array(pds_c)
    i = np.argmin(pds_arr)
    # print(len(paths_c),i)
    return paths_c[i], pds_c[i]