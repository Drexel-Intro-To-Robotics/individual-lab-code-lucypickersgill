#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# Author:       Lucy Pickersgill
# Course:       ME571 - Introduction to Robotics Technology
# Date:         April 23rd, 2026
# Version:      1.0
# Description:  Dijkstra shortest path algorithm for maze solving.
#               Visualises the final path, expanded nodes, and frontier nodes.
# Usage:        py -3.9 dijkstra.py maps/trivial.gif
# -----------------------------------------------------------------------------

import sys
from PIL import Image
import copy
import queue
import math

'''
These variables are determined at runtime
'''
start = (0, 0)  # a single (x,y) tuple, representing the start position of the search algorithm
end = (0, 0)  # a single (x,y) tuple, representing the end position of the search algorithm
difficulty = ""  # a string reference to the original import file
G = 0
E = 0
e_list = []

'''
These variables determine display colour
'''
NEON_GREEN = (0, 255, 0)
PURPLE = (85, 26, 139)
LIGHT_GRAY = (50, 50, 50)
DARK_GRAY = (100, 100, 100)

'''
These variables are determined and filled algorithmically
'''
path = []      # an ordered list of (x,y) tuples, representing the path to traverse from start-->goal
expanded = {}  # a dictionary of (x,y) tuples, representing nodes that have been expanded
frontier = {}  # a dictionary of (x,y) tuples, representing nodes to expand to in the future

open = queue.PriorityQueue()
came_from = {}
cost_so_far = {}

def search(map):
    """
    Dijkstra's algorithm - expands nodes in order of lowest path cost.

    g(n) = cost from the start node to the current node.

    :param map: pixel access object from PIL image
    :return: None (modifies global path, expanded, frontier)
    """
    global path, expanded, frontier

    frontier[start] = 0

    while not open.empty():
        current_cost, current = open.get()

        # skip if already expanded
        if current in expanded:
            continue

        # move from frontier to expanded
        if current in frontier:
            del frontier[current]
        expanded[current] = current_cost

        # found the goal - reconstruct path
        if current == end:
            node = end
            while node is not None:
                path.append(node)
                node = came_from[node]
            path.reverse()
            print("Path found! Length:", len(path))
            return

        x, y = current

        # check all 4 neighbours
        neighbours = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]

        for neighbour in neighbours:
            nx, ny = neighbour

            # reject out of bounds
            if nx < 0 or ny < 0:
                continue

            # check if pixel is passable
            # white = passable, black = wall
            try:
                pixel = map[nx, ny]
            except (IndexError, TypeError):
                continue

            if not pixel:
                continue

            # skip already expanded nodes
            if neighbour in expanded:
                continue

            # g(n) = cost so far + 1 step
            new_cost = cost_so_far[current] + 1

            # update if cheaper path found
            if neighbour not in cost_so_far or new_cost < cost_so_far[neighbour]:
                cost_so_far[neighbour] = new_cost
                came_from[neighbour] = current
                frontier[neighbour] = new_cost
                open.put((new_cost, neighbour))

    print("No path found!")


def visualise_search(save_file="do_not_save.png"):
    """
    Visualises the search result on the maze image.

    :param save_file: optional filename to save the result image
    :return: None
    """
    im = Image.open(difficulty).convert("RGB")
    pixel_access = im.load()

    # draw expanded pixels
    for pixel in expanded.keys():
        pixel_access[pixel[0], pixel[1]] = DARK_GRAY

    # draw frontier pixels
    for pixel in frontier.keys():
        pixel_access[pixel[0], pixel[1]] = LIGHT_GRAY

    # draw path pixels
    for pixel in path:
        pixel_access[pixel[0], pixel[1]] = PURPLE

    # draw start and end pixels
    pixel_access[start[0], start[1]] = NEON_GREEN
    pixel_access[end[0], end[1]] = NEON_GREEN

    # print colour legend
    print("\n--- Colour Legend ---")
    print("GREEN = Start and End points")
    print("PURPLE = Final shortest path")
    print("DARK GRAY = Expanded nodes (visited)")
    print("LIGHT GRAY = Frontier nodes (discovered, not yet visited)")

    # display and (maybe) save results
    im.show()
    if (save_file != "do_not_save.png"):
        im.save(save_file)

    im.close()

if __name__ == "__main__":
    """
    Throw Errors && Such
    global difficulty, start, end
    assert sys.version_info[0] == 2  # require python 2 (instead of python 3)
    assert len(sys.argv) == 2, "Incorrect Number of arguments"  # require difficulty input
    """

    # parse input arguments
    function_name = str(sys.argv[0])
    difficulty = str(sys.argv[1])
    print("running " + function_name + " with " + difficulty + " difficulty.")

    # hard code start and end positions of search for each difficulty level
    if difficulty == "maps/trivial.gif":
        start = (8, 1)
        end = (20, 1)
    elif difficulty == "maps/medium.gif":
        start = (8, 201)
        end = (110, 1)
    elif difficulty == "maps/super_hard.gif":
        start = (10, 1)
        end = (401, 220)
    elif difficulty == "maps/very_hard.gif":
        start = (1, 324)
        end = (580, 1)
    elif difficulty == "maps/my_maze.gif":
        start = (0, 0)
        end = (500, 205)
    elif difficulty == "maps/my_maze2.gif":
        start = (0, 0)
        end = (599, 350)
    else:
        assert False, "Incorrect difficulty level provided"
    G = 1000000000000000000
    E = 1000000000000000000

    # initialise start node
    open.put((0, start))
    came_from[start] = None
    cost_so_far[start] = 0

    # perform search on given image
    im = Image.open(difficulty)
    im = im.convert('1')
    search(im.load())

    # print results
    print("Final path cost:", len(path) - 1)  # cost = number of steps
    print("Nodes expanded:", len(expanded))
    print("Nodes in frontier:", len(frontier))
    
    visualise_search()
    
    # visualise_search("dijkstra_results/trivial_result.png")
    # visualise_search("dijkstra_results/medium_result.png")
    # visualise_search("dijkstra_results/super_hard_result.png")
    # visualise_search("dijkstra_results/very_hard_result.png")
    # visualise_search("dijkstra_results/my_maze_result.png")
    # visualise_search("dijkstra_results/my_maze2_result.png")