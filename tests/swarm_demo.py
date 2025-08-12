from patern_pts import *

def get_master_pos(droneId):
    """return (lat, long)"""

    return [28.709417079637078, 77.37146935947209]

def getYawAngle(droneId):
    return 90

def IsPrecheck(droneId, follwerList):

    return True


def getPattern(numDrones):
    # print(init_delta)
    init_delta = 50
    slavePos_m = [[init_delta, 0.0], [init_delta/2, init_delta/2], [0, init_delta],
                    [-1*init_delta/2, init_delta/2],
                    
                    [-1*init_delta, 0]
                    ]

    return slavePos_m

def yaw2angle(yaw):
    return yaw

def goto_offboard(fpi, fId):
    pass



masterDroneId = "0"
pattern = getPattern(5)
follwerIds = [str(i) for i in range(0,len(pattern))]


i = 0
while i< 2:
    yaw = getYawAngle(masterDroneId)
    masterPos_gps = get_master_pos(masterDroneId)


    angle = yaw2angle(yaw)





    fps = get_slave_pos_gps(masterPos_gps, pattern, angle)

    print(fps)

    i +=1


    # for fpi, fId in zip(fps, follwerIds):
    #     if IsPrecheck(fId, follwerIds):
    #         goto_offboard(fpi, fId)  





