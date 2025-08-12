"""
***************************************************************************
Title:        swarm_fapi
Author:       Senthilkumar Lakshmanan
Date:         15-05-2025
Description:  Brief description of swarm_fapi 
Copyright     (C) 2025, Senthilkumar Lakshmanan
Version:      1.0
Last Updated: 15-05-2025
***************************************************************************
"""

__author__ = 'Senthilkumar Lakshmanan'
__date__ = '15-05-2025'
__copyright__ = '(C) 2025, Senthilkumar Lakshmanan'


from swarm_obstacle_avoidance import *
from swarm_treject4 import *
from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse
app = FastAPI()

@app.get("/")
def read_root():
    return {"message": "Swarm api"}


@app.post("/swarm_trajectories")
async def swarm_trajectory(request: Request):
    
    """_summary_
    Generate trajectories for a swarm of UAVs while maintaining formation.
    Parameters:
        request (Request): The HTTP request object containing the input data.
        new_positions_lat_lon (list): List of tuples containing the latitude and longitude of the UAVs.
        goal_positions (list): List of goal positions for the UAVs.
        desired_relative_angle (float): Desired relative angle for the formation.


    Returns:
        _type_: _description_
    """
    
    data = await request.json()
    new_positions_lat_lon = data['new_positions_lat_lon']
    goal_positions = data['goal_positions']
    desired_relative_angle = data['desired_relative_angle']

    trajectories, ref_lat, ref_lon, is_safe, final_positions_latlon, rotation_angles = generate_trajectories(
        new_positions_lat_lon, goal_positions, desired_relative_angle
    )
    return {"trajectories": trajectories}

@app.post("/swarm_formation_trajectories")
async def swarm_formation_trajectories(request: Request):
    """
    Generate trajectories for a swarm of UAVs in a spear-like formation.
    
    Parameters:
        init_pos (list): Initial positions of the UAVs.
        fp (list): Formation parameters.
        ref_position (tuple): Reference position for the formation.
        goal_positions (list): List of goal positions for the UAVs.
        desired_relative_angle (float): Desired relative angle for the formation.

    Returns:
        list: Generated trajectories for the UAVs.
    """
    print("swarm_formation_trajectories")
    data = await request.json()
    print("data", data)
    init_pos = data['init_pos'] 
    fp = data['fp'] 
    ref_position = data['ref_position']
    goal_positions = data['goal_positions']
    desired_relative_angle = data['desired_relative_angle']
    # Calculate new positions
    print("---------------------")
    # print(init_pos, fp, ref_position)
    uav_positions = [(lat, lon, 100) for lat, lon in init_pos]
    new_positions = move_uavs_to_formation(uav_positions, fp, ref_position)
    new_positions_lat_lon = [(lat, lon) for lat, lon, _ in new_positions]
    
    print("------------------------------------------------")
    print("new_positions_lat_lon", new_positions_lat_lon)

    # Generate trajectories
    trajectories, ref_lat, ref_lon, is_safe, final_positions_latlon, rotation_angles = generate_trajectories(
        new_positions_lat_lon, goal_positions, desired_relative_angle
    )
    
    trajectories_list = []
    for i, trajectory in enumerate(trajectories):
        lat_lon = []
        for lat, lon in trajectory:
            lat_lon.append([lat, lon])
        trajectories_list.append(lat_lon)
    print("trajectories_list", trajectories_list)
    
    # print("trajectories", trajectories)

    return {"trajectories": trajectories_list}

# uvicorn swarm_fapi:app
"""
if __name__ == "__main__":
    
    init_pos = [[11.534114621830312, 79.09266625723649],
                [11.534343470837456, 79.10076934888741],
                [11.535705762727275, 79.1084111374276],
                [11.531507396285079, 79.09312955644941],
                [11.53218893398467, 79.10123255933564],
                [11.533437642933421, 79.108874802819]]


    uav_positions = [(lat, lon, 100) for lat, lon in init_pos]

    # Spear-like formation: At least N points (angles in degrees, distances in meters)
    fp = [
        (0, 0),      # Lead UAV (tip of the spear)
        (150, 50),   # Middle pair, left (30° from backward)
        (210, 50),   # Middle pair, right
        (135, 100),  # Rear pair 1, left (45° from backward)
        (225, 100),  # Rear pair 1, right
        (180, 100),  # Rear pair 2, left (60° from backward)
        (240, 150),  # Rear pair 2, right (extra point for N=7)
    ]

    #       O  (Lead, 0m, 0°)
    #      / \ 
    #     O   O  (Middle pair, 50m, 150° and 210°)
    #    /     \ 
    #   O       O  (Rear pair 1, 100m, 135° and 225°)
    #  /          
    # O            (Rear pair 2, 150m, 120°)
    # Reference position (using a specific point)
    # ref_position = (11.490094830662542, 79.12532607278581, 100)
    ref_position = (11.533437642933421, 79.108874802819, 100)


    goal_positions = [
        [11.490094830662542, 79.12532607278581],   # Goal 1
        [11.49700613572459, 79.14416926465583],    # Goal 2
        [11.512203905548589, 79.12703766673906],   # Goal 3
        [11.532331513447375, 79.14075158309879],   # Goal 4
        [11.49700613572459, 79.14416926465583]     # Goal 5
    ]
    
    trajectories = swarm_formation_trajectories(init_pos, fp, ref_position, goal_positions, 0)

"""