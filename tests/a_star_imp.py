# pip install python-astar

from astar.search import AStar

# # Make a map (any size!)
# world = [
#     [0,0,0],
#     [1,1,0],
#     [0,0,0],
#     ]

# # define a start and end goals (x, y) (vertical, horizontal)
# start = (0, 0)
# goal = (2, 0)

# # search
# path = AStar(world).search(start, goal)

# print(path)



from astar.demo import make_a_maze, walk_through


if __name__ == "__main__":
    # Given a map size
    size_x, size_y = 16, 32
    
    # Build a map
    world = make_a_maze(size_x, size_y, density=0.1)
    
    # Set start and end goal
    start = (0, 0)
    goal = (size_x-1, size_y-1)
    
    # Search for path
    path = AStar(world).search(start, goal)

    # Show the path
    walk_through(world, path)