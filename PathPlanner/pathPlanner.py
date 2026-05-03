# Import any libraries required
#import random


# Node class used to store information for each cell explored by A*
class Node:
    def __init__(self, position, parent=None):
        self.position = position      # (col,row) coordinate
        self.parent = parent          # parent node used for path reconstruction

        self.g = 0  # cost from start node to this node
        self.h = 0  # heuristic cost estimate to goal
        self.f = 0  # total cost f(n) = g(n) + h(n)



# The main path planning function. Additional functions, classes, 
# variables, libraries, etc. can be added to the file, but this
# function must always be defined with these arguments and must 
# return an array ('list') of coordinates (col,row).
#DO NOT EDIT THIS FUNCTION DECLARATION
def do_a_star(grid, start, end, display_message):
    #EDIT ANYTHING BELOW HERE

    # A* Explanation and methodology:

    # A* algorithm evaluates nodes using this function:
    #       f(n) = g(n) + h(n)
    # where:
    # g(n) = actual cost from start node to node n
    # h(n) = heuristic estimate of cost from node n to goal
    # The heuristic used here is Euclidean distance between 
    # the current node and the goal node.
    #
    # Following the original paper, I maintain two main lists:
    # OPEN LIST
    #   Nodes discovered but not yet expanded
    # CLOSED LIST
    #   Nodes already evaluated

    # At each iteration the node with the lowest f(n) value is selected.
    # Its neighbours are expanded and added to the open list as long as they are valid.
    # The movement constraints with only four directions allowed:
    #     up, down, left, right

    # Path cost for each move = 1

    # Once the goal node is reached, the final path is reconstructed
    # by following parent nodes back to the start.

    # Get the size of the grid
    COL = len(grid)
    ROW = len(grid[0])

    start_node = Node(start)
    end_node = Node(end)

    open_list = []
    closed_list = []

    open_list.append(start_node)

    # Possible movements (4-directional)
    moves = [(0,1),(0,-1),(1,0),(-1,0)]

    while len(open_list) > 0:

        # Select node with lowest f value
        current_node = open_list[0]
        current_index = 0

        for index, node in enumerate(open_list):
            if node.f < current_node.f:
                current_node = node
                current_index = index

        # Move node from open list to closed list
        open_list.pop(current_index)
        closed_list.append(current_node)

        # Check if goal reached
        if current_node.position == end_node.position:

            path = []
            node = current_node

            # Path reconstruction by tracing parents
            while node is not None:
                path.append(node.position)
                node = node.parent

            path.reverse()

            display_message("[DEBUG] Path found")
            return path

        # Generate neighbours
        for move in moves:

            new_col = current_node.position[0] + move[0]
            new_row = current_node.position[1] + move[1]

            # Check grid boundaries
            if new_col < 0 or new_col >= COL or new_row < 0 or new_row >= ROW:
                continue

            # Check obstacle
            if grid[new_col][new_row] == 0:
                continue

            neighbour = Node((new_col,new_row), current_node)

            # Skip if already evaluated
            skip = False
            for closed_node in closed_list:
                if neighbour.position == closed_node.position:
                    skip = True
                    break
            if skip:
                continue

            # Compute cost values
            neighbour.g = current_node.g + 1

            # Euclidean heuristic
            dx = neighbour.position[0] - end_node.position[0]
            dy = neighbour.position[1] - end_node.position[1]
            neighbour.h = (dx*dx + dy*dy) ** 0.5

            neighbour.f = neighbour.g + neighbour.h

            # Check if node already in open list with lower cost
            add_node = True
            for open_node in open_list:
                if neighbour.position == open_node.position and neighbour.g >= open_node.g:
                    add_node = False
                    break

            if add_node:
                open_list.append(neighbour)

    display_message("[WARN] No path found")
    return []
