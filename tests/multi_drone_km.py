from osgeo import ogr
import matplotlib.pyplot as plt
from sklearn.cluster import KMeans
import json
import geojson
import random
from scipy.spatial import Voronoi, voronoi_plot_2d
from pathCalclib import *
from pathNewLib import *

plt_en = True



def path_planning(poly1, debug=False, opt=True, cc=0, angle=0, distalng = None):
    # print('--->',angle)

    # cc = -1
    
    polygon = []
    for p1, p2 in poly1:
        polygon.append(p1)
        polygon.append(p2)
    # polygon
    max_dist = calc_max_scanwidth(polygon)
    
    if distalng == None:
        distalng = (max_dist/10)    
    
    
    if opt:
        
        pds_c = []
        angle_c = []
        paths_c = []
        for cc in [0,1]:        
        
            pds = []
            paths = []
            all_angles = list(range(0,180,20))
            for angle in all_angles:
                
                # flightlines = path_lines1(angle, distalng, polygon)
                try:
                    path, pd = full_path1(angle, cc, distalng, polygon, plt_en=False)
                    # print(cc, angle, pd, path)
                    pds.append(pd)
                    paths.append(path)
                except:
                    print(f'Err at cc = {cc}, angle = {angle}')
                    pds.append(1e11)
                    paths.append(None)
                    continue
            pds_arr = np.array(pds)
            i = np.argmin(pds_arr)
            angle = all_angles[i]
            pds_c.append(pds_arr[i])
            path = paths[i]
            paths_c.append(path)
            
            angle_c.append(angle)
        # print(pds_c)
        
        cc = np.argmin(np.array(pds_c))
        angle = angle_c[cc]
        path = paths_c[cc]
        pd = pds_c[cc]

        
    else:
        
        if cc == -1:
            pds_c = []

            paths_c = []
            
            for cc in [0,1]:
    
                # flightlines = path_lines1(angle, distalng, polygon)
                try:
                    path, pd = full_path1(angle, cc, distalng, polygon, plt_en=False)
                    # print(path)
                    pds_c.append(pd)
                    # print(cc, angle, pd)
                    paths_c.append(path)
                except:
                    print(f'Err at cc = {cc}, angle = {angle}')
                    pds_c.append(1e11)
                    paths_c.append(None)
            cc = np.argmin(np.array(pds_c))

 
            path = paths_c[cc]
            pd = pds_c[cc]
        
        else:
            # flightlines = path_lines1(angle, distalng, polygon)
            path, pd = full_path1(angle, cc, distalng, polygon, plt_en=False)


    print('Optimal:',cc, angle, pd)
    
    return path, angle


def get_pts(line, distalng):
    """Convert a line into points"""
    x1, y1 = line[0] #lon, lat
    x2, y2 = line[1]

    x, y = zip(*line)
    
    #print(y1, x1, y2, x2)


    a1, a2, d = vincentyinverse(y1, x1, y2, x2)#12.774027784856443 77.78122869006052 12.77437664628711 77.78059954966761
    pts = [(x1, y1)]
    n = 1
    while True:
        if d < n*distalng:
            pts.append((x2,y2))
            break

        y3, x3, _ = vincentydirect(y1,x1, a1, n*distalng)
        pts.append([x3,y3])
        n = n+1
    
    return pts

def isInPoly(x, y, polygon):
    """polygn = ogr.CreateGeometryFromJson(geom)"""
    point = ogr.Geometry(ogr.wkbPoint)
    point.AddPoint(x, y )
    
    return point.Within(polygon)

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
    """Get the nearest point from the point1 to the region
        point1: long, lat
        region_tmp : long, lat
    """
    ds = []
    for point2 in region_tmp:

    #     point2 = region[k+1]

        d = distance_est(point1, point2)

        ds.append(d)
    ds = np.array(ds)   


    inx = np.argmin(ds)
    return region_tmp[inx]

def cn_points(region):
    """Connect all closest points"""
    region_tmp = region.copy()
    n = len(region)

    # region_tmp = region[i+1:]
    start = region[0]
    point1 = region[0]
    final_rgn = [start]
    for i in range(n-1):



        region_tmp.remove(point1)
        #print("1:",point1)

        nxtpt = get_nearest_pt(point1, region_tmp)

        #print("->", nxtpt)
        point1 = nxtpt

        # print(point1)
        final_rgn.append(nxtpt)
    final_rgn.append(start)
    return final_rgn


def expand_list(final_rgn, region_tmp):
    """Connect 2 different line string create poly"""
    point1 = final_rgn[-1]
    for i in range(len(region_tmp)):




        #print("1:",point1)

        nxtpt = get_nearest_pt(point1, region_tmp)

        #print("->", nxtpt)
        point1 = nxtpt

        # print(point1)
        final_rgn.append(nxtpt)

        region_tmp.remove(nxtpt)
    final_rgn.append(final_rgn[0])
    return final_rgn



def data_dist(data):
    for feature in data['features']:


        geom = feature['geometry']
        geom = json.dumps(geom)
        # print("-----------------------------data_dist-----------------------")
        polygon = ogr.CreateGeometryFromJson(geom)
        # print(polygon)

    env = polygon.GetEnvelope()
    xmin, ymin, xmax, ymax = env[0],env[2],env[1],env[3]

    num_points = 10000

    counter = 0

    multipoint = ogr.Geometry(ogr.wkbMultiPoint)

    for i in range(num_points):
        while counter < num_points:

            point = ogr.Geometry(ogr.wkbPoint)
            point.AddPoint(random.uniform(xmin, xmax),
                        random.uniform(ymin, ymax))

            if point.Within(polygon):

                multipoint.AddGeometry(point)

                counter += 1
    
    rand_pts_str = multipoint.ExportToJson()
    rand_pts_dict = json.loads(rand_pts_str)

    X = []
    Y = []
    for pt in rand_pts_dict['coordinates']:
        x1, y1, _ = pt
        X.append(x1)
        Y.append(y1)

    poly = eval(geom)['coordinates'][0]


    return X, Y, poly, polygon

def get_vor_pts(NUM_DRONES, data, polygon):
    kmeans = KMeans(n_clusters=NUM_DRONES, n_init=25, max_iter = 600, random_state=0)
    kmeans.fit(data)

    centers=kmeans.cluster_centers_
    vts = []
    try:
        vor = Voronoi(centers)
        vts = vor.vertices.tolist()
    except:
        print("No voronoi points")
        vts = []
        return vts, kmeans
    vts1 = []
    for vt in vts:
        x, y = vt
        if isInPoly(x, y, polygon):
            vts1.append(vt)
    return vts1, kmeans

def get_vert_rgn(NUM_DRONES, vts, kmeans, dt):
    dt = dt/6
    vert = {}
    for k in range(NUM_DRONES):
        vert[str(k)] = None
    vert_all = {}
    for k in range(NUM_DRONES):
        vert_all[str(k)] = []

    if not (len(vts)==0):
        kk = 0
        for vt1 in vts:
            x1, y1 = vt1
            vvv = []

            for a1 in range(360):
                y3, x3, _ = vincentydirect(y1,x1, a1, dt)
                vvv.append((x3,y3))
                uuu = kmeans.predict([(x3,y3)]).tolist()
                vert[str(uuu[0])] = (x3,y3)
            for k in range(NUM_DRONES):

                if not (vert[str(k)] == None):
                    vert_all[str(k)].append(vert[str(k)])
        
    return vert_all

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
def reArrange(pts, n):
    kk = n
    pts1 = []
    for i in range(len(pts)):
        jj = kk%len(pts)
        pts1.append(pts[jj])
        
        kk = kk + 1
    return pts1

def get_mid_pt(pts, kmeans):
    frst = True

    for i in range(len(pts)-1):
        vv = kmeans.predict([pts[i], pts[i+1]]).tolist()
        inRgn = (vv[0] == vv[1])
        if not inRgn:
            
            if frst:
                
                midPt = [pts[i], pts[i+1]]
                
                return midPt
    return None


def get_rgn_bnd_pts(pts, NUM_DRONES, kmeans):
    inx = kmeans.predict(pts).tolist()
    boundary = {}
    for k in range(NUM_DRONES):
        boundary[str(k)] = []
    for kk in range(len(inx)):
        ii = inx[kk]
        pt = pts[kk]
        boundary[str(ii)].append(pt)
    return boundary

def km_area_pliting(data, poly, polygon, NUM_DRONES):

    kmeans = KMeans(n_clusters=NUM_DRONES)
    kmeans.fit(data)

    centers=kmeans.cluster_centers_

    # plt.scatter(centers[:,0],centers[:,1], marker='s', s=100)

    # plt.scatter(X, Y, c=kmeans.labels_)
    direct = False
    vts = []
    try:
        vor = Voronoi(centers)
    except:
        print("No voronoi points")
        vts = []
        direct = True


    #Getting bountry points of poly
    dt = 20
    pts = []
    for i in range(len(poly)-1):
        line = (poly[i], poly[i+1])
        pts = pts + get_pts(line, dt)

    
    


    if not direct:
        vts = vor.vertices.tolist()

        #Remove verticis which are not in the polygon
        vts1 = []
        for vt in vts:
            x, y = vt
            if isInPoly(x, y, polygon):
                vts1.append(vt)
    #Get verticis for all region
    vert = {}
    for k in range(NUM_DRONES):
        vert[str(k)] = None
    vert_all = {}
    for k in range(NUM_DRONES):
        vert_all[str(k)] = []

    if not direct:
        kk = 0
        for vt1 in vts1:
            x1, y1 = vt1
            vvv = []

            for a1 in range(360):
                y3, x3, _ = vincentydirect(y1,x1, a1, dt)
                vvv.append((x3,y3))
                uuu = kmeans.predict([(x3,y3)]).tolist()
                vert[str(uuu[0])] = (x3,y3)
            for k in range(NUM_DRONES):

                if not (vert[str(k)] == None):
                    vert_all[str(k)].append(vert[str(k)])

        vts = vts1 

    rgns = list(range(NUM_DRONES))
    inx = kmeans.predict(pts).tolist()
    bundry = {}
    for k in range(NUM_DRONES):
        bundry[str(k)] = []
    for kk in range(len(inx)):
        ii = inx[kk]
        pt = pts[kk]
        bundry[str(ii)].append(pt)


    final_lines = []
    for k in range(NUM_DRONES):
        region = vert_all[str(k)] + bundry[str(k)]
        # draw_poly(pts, '.b')
        # draw_poly(region, '.r')
        final_rgn = cn_points(region)
        final_lines.append(final_rgn)

    return final_lines

def get_envelop(polygon):
    env = polygon.GetEnvelope()
    xmin, ymin, xmax, ymax = env[0],env[2],env[1],env[3]

    return xmin, ymin, xmax, ymax
    

def find_path(final_lines, NUM_DRONES, bases, ddt, angle1):
    print("Base:", bases)
    # bConfig.lat = bs[0]
    # bConfig.lon = bs[1]
    print("-------find_path-----------")
    paths = []
    for i in range(NUM_DRONES):
        bs = bases[i]
        bConfig.lat = bs[0]
        bConfig.lon = bs[1]
        # print(dist_est(final_lines[i]), ddt)
        # dl1 = dist_est(final_lines[i])
        # lm = min(dl1)

        # if lm < 3*ddt:
        #     ddt = ddt/20
        #     print(ddt)
                       
        path, a = path_planning(final_lines[i], opt=False, angle=angle1, distalng=ddt)

        # print(f"-------path{i}------")
        # print(ddt, path)

        
        paths.append(inv_pts(path))
    
    return paths





if __name__=="__main__":
    with open('map.geojson') as f:
        data = json.load(f)

    X, Y, poly, polygon = data_dist(data)

    if plt_en:
    
        plt.plot(X, Y, '.g')