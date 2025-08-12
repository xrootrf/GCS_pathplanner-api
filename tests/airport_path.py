import matplotlib.pyplot as plt
# from sklearn.cluster import KMeans
import json
import geojson
import random
from scipy.spatial import Voronoi, voronoi_plot_2d
from pathCalclib import *
from pathNewLib import *
from geojson import Point, Feature, FeatureCollection, dump
from geojson import LineString, Polygon


def get_height(GSD,ht, wt, sw, sh, f1):
    print(GSD,ht, wt, sw, sh, f1)
    pxSizeX = sw/wt
    pxSizeY = sh/ht
    print(">>>",pxSizeX, pxSizeY, f1, GSD)
    hx = GSD*f1/pxSizeX
    hy = GSD*f1/pxSizeY
    
    h = min(hx, hy)
    return h

def get_dt(GSD, ht, wt, overlap):
    # print(GSD, ht, wt, overlap)
    dy = GSD*ht
    dx = GSD*wt
    dt = (1-overlap)*min(dx, dy)
    return dt


def get_ln_angle(poly):
    ds = []
    aa = []
    for i in range(len(poly)-1):
        u, v = i, i+1
        x1, y1 = poly[u]
        x2, y2 = poly[v]
        a1, a2, d = vincentyinverse(x1, y1, x2, y2)
        ds.append(d)
        aa.append(a1)
        # print(a1, a2, d)
    ds_array = np.array(ds)

    inx  = np.argmax(ds_array)
    return aa[inx]



def get_ln_angle_dist1(poly):
    ds = []
    aa = []
    for i in range(len(poly)-1):
        u, v = i, i+1
        x1, y1 = poly[u]
        x2, y2 = poly[v]
        a1, a2, d = vincentyinverse(y1, x1, y2, x2)
        ds.append(d)
        aa.append(a1)
        # print(a1, a2, d)
    ds_array = np.array(ds)

    inx  = np.argmax(ds_array)
    return aa[inx], np.max(ds_array)



def get_ln_angle_dist(poly):
    ds = []
    aa = []
    for i in range(len(poly)-1):
        u, v = i, i+1
        x1, y1 = poly[u]
        x2, y2 = poly[v]
        a1, a2, d = vincentyinverse(x1, y1, x2, y2)
        ds.append(d)
        aa.append(a1)
        # print(a1, a2, d)
    ds_array = np.array(ds)

    inx  = np.argmax(ds_array)
    return aa[inx], np.max(ds_array)



def get_sm_line(poly):
    ds = []
    aa = []
    for i in range(len(poly)-1):
        u, v = i, i+1
        x1, y1 = poly[u]
        x2, y2 = poly[v]
        a1, a2, d = vincentyinverse(x1, y1, x2, y2)
        ds.append(d)
        aa.append(a1)
        # print(a1, a2, d)
    ds_array = np.array(ds)

    inx  = np.argmin(ds_array)
    return poly[inx], poly[inx+1]


def get_coor_corner(polygon):
    latmin, latmax, lonmin, lonmax = 90, -90, 180, -180
    for index in range(0, len(polygon) - 2, 2):  # last pair same as first
        if polygon[index] < latmin: latmin = polygon[index]
        if polygon[index] > latmax: latmax = polygon[index]
        if polygon[index + 1] < lonmin: lonmin = polygon[index + 1]
        if polygon[index + 1] > lonmax: lonmax = polygon[index + 1]
    gclat = (latmin + latmax) / 2  # gravity center latitude
    gclon = (lonmin + lonmax) / 2  # gravity center longitude
    return [[latmin, lonmin], [latmax, lonmax], [latmin, lonmax], [latmax, lonmin]]



def distance_est(point1, point2):
    x1, y1 = point1
    x2, y2 = point2
#     print(y1, x1, y2, x2)
    a1, a2, d = vincentyinverse(y1, x1, y2, x2)
    return d




def get_nearest_pt(point1, region_tmp):
    ds = []
    for point2 in region_tmp:

    #     point2 = region[k+1]

        d = distance_est(point1, point2)

        ds.append(d)
    ds = np.array(ds)   


    inx = np.argmin(ds)
    return region_tmp[inx]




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
    if write_en:
        with open(fileName, 'w') as f:
            dump(gj_r, f)


    return gj_r


def draw_poly(poly, c = '-g'):
    x, y = zip(*poly)
    plt.plot(x,y,c)

def draw_line_no(lines):
    x, y = zip(*lines)
    plt.plot(x,y)
    for i, line in enumerate(lines):
        x, y = line
        plt.text(x,y, str(i))

def inv_pts(pts):
    tmp = []
    for pt in pts:
        xx, yy = pt
        tmp.append([yy, xx])
    return tmp

def distance_est(point1, point2):
    x1, y1 = point1
    x2, y2 = point2
#     print(y1, x1, y2, x2)
    a1, a2, d = vincentyinverse(y1, x1, y2, x2)
    return d

def get_nearest_pt(point1, region_tmp):
    ds = []
    for point2 in region_tmp:

    #     point2 = region[k+1]

        d = distance_est(point1, point2)

        ds.append(d)
    ds = np.array(ds)   


    inx = np.argmin(ds)
    return region_tmp[inx], inx



def full_path2(c, flightlines, base_coor):
    
    inx=0
    base_dist = 0
    base_inc = False
    
    # base_coor = get_base_coor(polygon)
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


def partline2poly(partlines):
    NN = len(partlines)
    # tmp = []
    part = []
    for jj in range(NN-1):
        # print(jj)
        l1 = partlines[jj]
        l2 = partlines[jj+1][::-1]
        # print(l1, l2)
        ll = l1+l2
        ll.append(ll[0])
        part.append(ll)
        # tmp += ll
    return part


def path_planning_airport_single_flightline(poly,GSD, hpts, ht, wt, overlap):
    NUM_DRONES = 1
    

    # gj_rq = request.json
    # poly = gj['features'][0]["geometry"]["coordinates"][0] 

    dtt = get_dt(GSD, ht, wt, overlap)

    # print("-->",dtt)

    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)
        
    b3 = hpts[0]
    #Find the closest point
    nrpt, inx = get_nearest_pt(b3, poly)

    #Find the base line
    i = inx
    rect = poly[:-1]
    m = (inx - 1)%len(rect)
    n = (inx + 1)%len(rect)
    # print(m, i, n)
    rgn = [rect[m], rect[n]]
    endPt, inx = get_nearest_pt(rect[i], rgn)

    base_line = [rect[i], endPt]
    #Create distribution points
    chklat, chklon = base_line[1]
    clat, clon = base_line[0]
    brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)


    

    # dtt = maxdist/NUM
    N = int(maxdist/dtt)

    # print(N, maxdist, dtt)


    # print(brg12, brg21, maxdist)


    disPts = [base_line[0]]
    for ii in range(N):

        chklat, chklon, brg = vincentydirect(clat, clon,brg12, dtt)
        disPts.append([chklat, chklon])

        clat, clon = chklat, chklon

    p2 = [chklat, chklon]
    p1 = base_line[0]
    
    
    
    
    angle, maxDist = get_ln_angle_dist(poly)


    #Draw flightlines
    flightlines = []
    for pt in disPts:
        clat, clon = pt
        chklat, chklon, brg = vincentydirect(clat, clon,angle, maxDist)
        flightlines.append([pt, [chklat, chklon]])

    # print(flightlines)

 
 
 
    return flightlines



def path_planning_airport_split(poly,NUM, hpts, ht, wt, overlap):
    NUM_DRONES = 1
    

    # gj_rq = request.json
    # poly = gj['features'][0]["geometry"]["coordinates"][0] 

    # dtt = get_dt(GSD, ht, wt, overlap)

    # print("-->",dtt)

    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)
        
    b3 = hpts[0]
    #Find the closest point
    nrpt, inx = get_nearest_pt(b3, poly)

    #Find the base line
    i = inx
    rect = poly[:-1]
    m = (inx - 1)%len(rect)
    n = (inx + 1)%len(rect)
    # print(m, i, n)
    rgn = [rect[m], rect[n]]
    endPt, inx = get_nearest_pt(rect[i], rgn)

    base_line = [rect[i], endPt]
    #Create distribution points
    chklat, chklon = base_line[1]
    clat, clon = base_line[0]
    brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)


    

    dtt = maxdist/NUM
    N = int(maxdist/dtt)

    # print(N, maxdist, dtt)


    # print(brg12, brg21, maxdist)


    disPts = [base_line[0]]
    for ii in range(N):

        chklat, chklon, brg = vincentydirect(clat, clon,brg12, dtt)
        disPts.append([chklat, chklon])

        clat, clon = chklat, chklon

    p2 = [chklat, chklon]
    p1 = base_line[0]
    
    
    
    
    angle, maxDist = get_ln_angle_dist(poly)


    #Draw flightlines
    flightlines = []
    for pt in disPts:
        clat, clon = pt
        chklat, chklon, brg = vincentydirect(clat, clon,angle, maxDist)
        flightlines.append([pt, [chklat, chklon]])

    # print(flightlines)

 
 
 
    return flightlines



def path_planning_airport_flightlines(gj_rq,hpts, ht, wt, overlap):
    plt_en = True
    NUM_DRONES = 1
    gj = gj_rq['gj']

    # gj_rq = request.json
    poly = gj['features'][0]["geometry"]["coordinates"][0] 

    if len(poly)> 5:
        return {"Ack": "Poly is not rectangle"}

    if gj_rq['angle'] == "null":
        gj_rq['angle'] = get_ln_angle(poly)

    if gj_rq['dt'] == 'null':
        gj_rq['dt'] = None
    GSD  = 0
    if "GSD" in list(gj_rq.keys()):
        # print('---')
        GSD = gj_rq["GSD"]
        gj_rq['dt'] = get_dt(GSD, ht, wt, overlap)

    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)
        
    b3 = hpts[0]
    #Find the closest point
    nrpt, inx = get_nearest_pt(b3, poly)

    #Find the base line
    i = inx
    rect = poly[:-1]
    m = (inx - 1)%len(rect)
    n = (inx + 1)%len(rect)
    # print(m, i, n)
    rgn = [rect[m], rect[n]]
    endPt, inx = get_nearest_pt(rect[i], rgn)

    base_line = [rect[i], endPt]
    #Create distribution points
    chklat, chklon = base_line[1]
    clat, clon = base_line[0]
    brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)


    

    dtt = gj_rq['dt']
    N = int(maxdist/dtt)

    # print(N, maxdist, dtt)


    # print(brg12, brg21, maxdist)


    disPts = [base_line[0]]
    for ii in range(N):

        chklat, chklon, brg = vincentydirect(clat, clon,brg12, dtt)
        disPts.append([chklat, chklon])

        clat, clon = chklat, chklon

    p2 = [chklat, chklon]
    p1 = base_line[0]
    
    
    
    
    angle, maxDist = get_ln_angle_dist(poly) #+ 180


    #Draw flightlines
    flightlines = []
    for pt in disPts:
        clat, clon = pt
        chklat, chklon, brg = vincentydirect(clat, clon,angle, maxDist)
        flightlines.append([pt, [chklat, chklon]])

    # print(flightlines)

 
 
 
    return flightlines



def path_planning_airport(gj_rq, hpts, ht, wt, overlap):
    plt_en = True
    NUM_DRONES = len(hpts)
    gj = gj_rq['gj']

    # gj_rq = request.json
    poly = gj['features'][0]["geometry"]["coordinates"][0] 

    if len(poly)> 5:
        return {"Ack": "Poly is not rectangle"}

    if gj_rq['angle'] == "null":
        gj_rq['angle'] = get_ln_angle(poly)

    if gj_rq['dt'] == 'null':
        gj_rq['dt'] = None
    GSD  = 0
    if "GSD" in list(gj_rq.keys()):
        # print('---')
        GSD = gj_rq["GSD"]
        gj_rq['dt'] = get_dt(GSD, ht, wt, overlap)

    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)
        
    b3 = hpts[0]
    #Find the closest point
    nrpt, inx = get_nearest_pt(b3, poly)

    #Find the base line
    i = inx
    rect = poly[:-1]
    m = (inx - 1)%len(rect)
    n = (inx + 1)%len(rect)
    # print(m, i, n)
    rgn = [rect[m], rect[n]]
    endPt, inx = get_nearest_pt(rect[i], rgn)

    base_line = [rect[i], endPt]
    #Create distribution points
    chklat, chklon = base_line[1]
    clat, clon = base_line[0]
    brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)


    

    dtt = gj_rq['dt']
    N = int(maxdist/dtt)

    print(N, maxdist, dtt)


    # print(brg12, brg21, maxdist)


    disPts = [base_line[0]]
    for ii in range(N):

        chklat, chklon, brg = vincentydirect(clat, clon,brg12, dtt)
        disPts.append([chklat, chklon])

        clat, clon = chklat, chklon

    p2 = [chklat, chklon]
    p1 = base_line[0]
    
    #Create Home points
    chklat, chklon = base_line[1]
    clat, clon = base_line[0]
    brg12, brg21, maxdist = vincentyinverse(clat, clon, chklat, chklon)


    # NUM_DRONES = 5

    dtt = maxdist/NUM_DRONES
    M = int(maxdist/dtt)

    # print(brg12, brg21, maxdist)


    hpts = [base_line[0]]
    for ii in range(M-1):

        chklat, chklon, brg = vincentydirect(clat, clon,brg12, dtt)
        hpts.append([chklat, chklon])

        clat, clon = chklat, chklon

    p2 = [chklat, chklon]
    p1 = base_line[0]
    
    angle, maxDist = get_ln_angle_dist(poly)


    #Draw flightlines
    flightlines = []
    for pt in disPts:
        clat, clon = pt
        chklat, chklon, brg = vincentydirect(clat, clon,angle, maxDist)
        flightlines.append([pt, [chklat, chklon]])

    # print(flightlines)

    #Distribute the flight lines
    batchs = []
    # NUM_DRONES = 5

    MM = int(len(flightlines)/NUM_DRONES)
    # print(MM, NUM_DRONES, len(flightlines))

    pp = 0
    for kk in range(NUM_DRONES):
        batch = []

        for vv in range(MM):
            batch.append(flightlines[pp])
            # print("-->",flightlines[pp])
            pp +=1
        # print(batch)
        batchs.append(batch)

    if pp <= len(flightlines):
        # batch = []
        for ll in range(pp,len(flightlines)):
            batchs[-1].append(flightlines[pp])
            pp +=1
        # if len(batch)>0:
        #     batchs.append(batch)

    # draw_poly(poly, "--")
    # cc = ["r", "g", "y", "m", "b"]
    # for jj, batch in enumerate(batchs):
    #     for line in batch:
    #         try:
    #             draw_poly(line, cc[jj])
    #         except:
    #             print(batch)

    # print(batchs)
    entry_pts = []



    for batch in batchs:
        entry_pts.append(batch[0][0])

  
    batch_bs = [0]*NUM_DRONES
    entry_pts_cp = entry_pts.copy()
    for hpt in hpts:
        pt, inx  = get_nearest_pt(hpt, entry_pts_cp)
        entry_pts_cp.remove(pt)
        print(pt, inx)
        batch_bs[inx] = hpt

    print(batch_bs)

    if plt_en:
        draw_poly(poly, "--")
        cc = ["r", "g", "y", "m", "b"]
    paths = []
    for kk, batch in enumerate(batchs):
        path, _ = full_path2(0, batch, batch_bs[kk])
        paths.append(path)
        if plt_en:
            draw_poly([batch_bs[kk]], "*")
            draw_poly(path, cc[kk])
    return paths



def get_ln_angle_dist1(poly):
    ds = []
    aa = []
    for i in range(len(poly)-1):
        u, v = i, i+1
        x1, y1 = poly[u]
        x2, y2 = poly[v]
        a1, a2, d = vincentyinverse(y1, x1, y2, x2)
        ds.append(d)
        aa.append(a1)
        # print(a1, a2, d)
    ds_array = np.array(ds)


    inx  = np.argmax(ds_array)
    return aa[inx], np.max(ds_array)


def get_partlines(dtt, bs, poly):

    b3 = bs
    #Find the closest point
    nrpt, inx = get_nearest_pt(b3, poly)
    i = inx
    rect = poly[:-1]
    m = (inx - 1)%len(rect)
    n = (inx + 1)%len(rect)
    # print(m, i, n)
    rgn = [rect[m], rect[n]]
    endPt, inx = get_nearest_pt(rect[i], rgn)

    base_line = [rect[i], endPt]

    #Create distribution points
    chklat, chklon = base_line[1]
    clat, clon = base_line[0]
    brg12, brg21, maxdist = vincentyinverse(clon, clat, chklon, chklat)
    # print(clat, clon, chklat, chklon)

    # dtt = maxdist/NUM
    N = int(maxdist/dtt)

    # print(N, maxdist, dtt)


    # print(brg12, brg21, maxdist)

    x1, y1 = base_line[0]
    disPts = [base_line[0]]
    for ii in range(N):

        y2, x2, brg = vincentydirect(y1, x1,brg12, dtt)
        disPts.append([x2, y2])

        x1, y1 = x2, y2

    print(dist_est(disPts))

    #Create angle

    angle, maxDist = get_ln_angle_dist1(poly)
    print(angle)

    inx = int(len(disPts)/2)

    x1, y1 = disPts[inx]
    y2, x2, brg = vincentydirect(y1, x1,angle, maxDist*0.1)

    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)


    # draw_poly([[x2, y2]], ">r")
    cc = pointinpolygon(x2, y2, polygon)
    if not cc:
        angle = (angle+180)%360


        # x1, y1 = disPts[inx]
        # y2, x2, brg = vincentydirect(y1, x1,angle, maxDist*0.1)


    partlines = []
    for pt in disPts:
        x1, y1 = pt
        y2, x2, brg = vincentydirect(y1, x1,angle, maxDist)
        partlines.append([[x1, y1], [x2, y2]])
    # print(partlines)

    return partlines



def get_splitlines(NUM, bs, poly):

    b3 = bs
    #Find the closest point
    nrpt, inx = get_nearest_pt(b3, poly)
    i = inx
    rect = poly[:-1]
    m = (inx - 1)%len(rect)
    n = (inx + 1)%len(rect)
    # print(m, i, n)
    rgn = [rect[m], rect[n]]
    endPt, inx = get_nearest_pt(rect[i], rgn)

    base_line = [rect[i], endPt]

    #Create distribution points
    chklat, chklon = base_line[1]
    clat, clon = base_line[0]
    brg12, brg21, maxdist = vincentyinverse(clon, clat, chklon, chklat)
    # print(clat, clon, chklat, chklon)

    dtt = maxdist/NUM
    N = int(maxdist/dtt)

    # print(N, maxdist, dtt)


    # print(brg12, brg21, maxdist)

    x1, y1 = base_line[0]
    disPts = [base_line[0]]
    for ii in range(N):

        y2, x2, brg = vincentydirect(y1, x1,brg12, dtt)
        disPts.append([x2, y2])

        x1, y1 = x2, y2

    print(dist_est(disPts))

    #Create angle

    angle, maxDist = get_ln_angle_dist1(poly)
    print(angle)

    inx = int(len(disPts)/2)

    x1, y1 = disPts[inx]
    y2, x2, brg = vincentydirect(y1, x1,angle, maxDist*0.1)

    polygon = []
    for p1, p2 in poly:
        polygon.append(p1)
        polygon.append(p2)


    # draw_poly([[x2, y2]], ">r")
    cc = pointinpolygon(x2, y2, polygon)
    if not cc:
        angle = (angle+180)%360


        # x1, y1 = disPts[inx]
        # y2, x2, brg = vincentydirect(y1, x1,angle, maxDist*0.1)


    partlines = []
    for pt in disPts:
        x1, y1 = pt
        y2, x2, brg = vincentydirect(y1, x1,angle, maxDist)
        partlines.append([[x1, y1], [x2, y2]])
    # print(partlines)

    return partlines




def path_airport(NUM, bs_corr, dtt):

    splitlines = get_splitlines(NUM, bs_corr[0], poly)
        
    part = partline2poly(splitlines)
    paths = []

    for inx, pp in enumerate(part):
        partlines = get_partlines(dtt, bs_corr[inx], pp)
        path, _ = full_path2(0, partlines, bs_corr[inx])
        paths.append(path)
        # draw_poly(path)
    return paths


def get_final_path_airport(NUM, poly, bs):
    NM = int(NUM*2 + 1)
    # draw_poly(poly, "--")
    splitlines = get_splitlines(NM, bs, poly)
    splitlines = splitlines[1:-1]

    flp = []
    paths = []
    for kk in range(0, len(splitlines),2):
        # print(kk)
        fl = [splitlines[kk], splitlines[kk+1]]
        # print(fl)
        p_pth, _ = full_path2(0, fl, bs)
        paths.append(p_pth)
        # print(p_pth)
        # draw_poly(p_pth)
        # flp.append(flp)
    return paths



if __name__=="__main__":


    gj_rq = {
    "gj": {
        "type": "featureCollection",
        "features": [
        {
            "type": "Feature",
            "geometry": {
            "coordinates": [
            [
            [
            80.8820702902737,
                26.988849960034173
                ],
                [
                80.88206751704922,
                26.988917918152893
                ],
                [
            80.90359837828493,
                26.988182291839223          ],
            [
                80.90359694408556,
                    26.98811255350543
                ],
                [
                    80.8820702902737,
                26.988849960034173
                ]
                ]
            ],
            "type": "Polygon",
            "id": "0_646df499a4178b26c7cf08c8_Varun"
            }
        }
        ]
    },
    "th": 99999999,
    "dt": "null",
    "bs": {
        "lat": 28.5223808,
    "lon": 77.5267746
    },
    "GSD": 0.001/2,
    "angle": "null"
    }

    rect =           [
            [
              80.87601520560821,
              26.98946644777223
            ],
            [
              80.87601520560821,
              26.988982030746953
            ],
            [
              80.87847995265412,
              26.988982030746953
            ],
            [
              80.87847995265412,
              26.98946644777223
            ],
            [
              80.87601520560821,
              26.98946644777223
            ]
          ]
    # gj = gj_rq['gj']

    gj_rq['gj']['features'][0]["geometry"]["coordinates"][0] = rect
    gj_rq['dt'] = 1.77


    sw = 23.5
    sh = 15.6
    wt = 4912
    ht = 3264
    f1 = 18

    h = 100
    overlap = 0.2

    hpts = [[80.87601520560821, 26.98946644777223],
            [80.87601520565953, 26.989369564367177],
            [80.87601520571083, 26.98927268096212],
            [80.87601520576214, 26.989175797557063],
            [80.87601520581345, 26.989078914152007]]


    flightlines = path_planning_airport_flightlines(gj_rq,hpts, ht, wt, overlap) # gj_rq,hpts, ht, wt, overlap
    print(path_planning_airport_flightlines)

    path, d = full_path2(0, flightlines, hpts[0])

    print(path)

    print("--->",d)

    draw_poly(rect, "m")

    draw_poly(path[1:-1])

    # for line in flightlines:
    #     draw_poly(line, '--r')
    plt.show()