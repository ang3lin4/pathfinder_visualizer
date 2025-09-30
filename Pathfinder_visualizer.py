#A* AND Dijkstra pathfinder
import pygame
from queue import PriorityQueue

#Setting up the display
WIDTH = 800
WIN = pygame.display.set_mode((WIDTH,WIDTH))
pygame.display.set_caption("Pathfinding Visualizer")
pygame.init()

#Colors used in the visualizer
RED = (255, 0, 0)
ORANGE = (255, 128, 0)
GREEN = (0, 255, 0)
TURQOISE = (65, 225, 215)
BLUE = (0, 0, 255)

WHITE = (255, 255, 255)
BLACK = (0,0,0)
GRAY = (128, 128, 128)

#Building the visualization tool
class Node:
    def __init__(self, row, col, width, total_rows):
        self.row = row
        self.col = col
        #To keep track the exact coordinate position
        self.x = row*width
        self.y = col*width
        self.color = WHITE #At start all the cubes are white
        self.neighbors = []
        self.width = width
        self.total_rows = total_rows

#Functions to tell the state of the node
    def get_position(self):
        return self.row, self.col
    
    #Has the node been already looked at
    def closed(self):
        return self.color == RED
    
    #The node available to look at
    def open(self):
        return self.color == GREEN
    
    #Barrier of the display
    def barrier(self):
        return self.color == GRAY
    
    #Start node
    def start_node(self):
        return self.color == ORANGE
    
    #End node
    def end_node(self):
        return self.color == TURQOISE
    
    def reset(self):
        self.color = WHITE
    
#Functions to change the state
    def make_closed(self):
        self.color = RED
    
    def make_open(self):
        self.color = GREEN
    
    def make_barrier(self):
        self.color = GRAY
    
    def make_start(self):
        self.color = ORANGE
    
    def make_end(self):
        self.color = TURQOISE 

    #Colors the node that is on the path
    def make_path(self):
        self.color = BLUE
    
    #Function to draw the cubes
    def draw(self, win):
        pygame.draw.rect(win, self.color, (self.x, self.y, self.width, self.width))

    def update_neighbors(self, grid):
        self.neighbors = []
        if self.row < self.total_rows -1 and not grid[self.row + 1][self.col].barrier(): #If algorithm can move down
            self.neighbors.append(grid[self.row + 1][self.col])

        if self.row > 0 and not grid[self.row - 1][self.col].barrier(): #UP
            self.neighbors.append(grid[self.row - 1][self.col])

        if self.col < self.total_rows -1 and not grid[self.row][self.col+1].barrier(): #RIGHT
            self.neighbors.append(grid[self.row][self.col+1])

        if self.col >  0 and not grid[self.row][self.col-1].barrier(): #LEFT
            self.neighbors.append(grid[self.row][self.col-1])

    #To compare nodes
    def __lt__(self, other):
        return False
    
def h(p1, p2):
    #Manhattan distance for A*
    x1, y1 = p1
    x2, y2 = p2
    return abs(x1-x2)+abs(y1-y2)


def reconstruct_path(came_from, current, draw):
    while current in came_from:
        current = came_from[current]
        current.make_path()
        draw()

#Defining the A* algorithm
def a_star_algorithm(draw, grid, start, end):
    count = 0
    open_set = PriorityQueue()
    open_set.put((0, count, start))
    came_from = {} # Used to reconstructing the shortest path
    g_score = {node: float ("inf") for row in grid for node in row} #G_score is cost from start to current node
    g_score[start]=0
    f_score = {node: float ("inf") for row in grid for node in row} #F_score estimates the total cost from start to goal
    f_score[start] = h(start.get_position(), end.get_position()) #Need to go the heuristic distance

    open_set_hash = {start} #Set to keep track all the items that are and aren't in the priority queue

    while not open_set.empty(): #If empty, algorithm has considered every possible node that it was going to
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit() #To be able to quit even if the algorithm is running
        
        current = open_set.get()[2] #PriorityQue to get the smallest element every time
        open_set_hash.remove(current)

        if current == end:
            reconstruct_path(came_from, end, draw)
            end.make_end() #To not color the end node blue
            start.make_start()
            return True
        
        #Consider each of the neighbors
        for neighbor in current.neighbors:
            temp_g_score = g_score[current] +1
            #If we find a better way to reach this neighbor than before, update
            if temp_g_score < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor]=temp_g_score
                f_score[neighbor] = temp_g_score + h(neighbor.get_position(), end.get_position())
                if neighbor not in open_set_hash:
                    count += 1
                    open_set.put((f_score[neighbor], count, neighbor))
                    open_set_hash.add(neighbor)
                    neighbor.make_open()
        draw()
        #If the node that the algorithm looked at is not the start node, turn it red
        if current != start:
            current.make_closed()

#Defining the Dijkstra algorithm
def dijkstra_algorithm(draw, grid, start, end):
    count = 0
    open_set = PriorityQueue()
    open_set.put((0, count, start))
    came_from = {}

    distance = {node: float ("inf") for row in grid for node in row}
    distance[start]=0

    open_set_hash = {start}

    while not open_set.empty():
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
    
        current = open_set.get()[2]
        open_set_hash.remove(current)

        if current == end:
            reconstruct_path(came_from, end, draw)
            end.make_end() #To not color the end node blue
            start.make_start() #To not color the start node blue
            return True
        
        for neighbor in current.neighbors:
            temp_distance = distance[current] + 1
            if temp_distance <distance[neighbor]:
                came_from[neighbor]= current
                distance[neighbor] = temp_distance
                if neighbor not in open_set_hash:
                    count += 1
                    open_set.put((distance[neighbor], count, neighbor))
                    open_set_hash.add(neighbor)
                    neighbor.make_open()
        draw()
        if current != start:
            current.make_closed()

def draw_instructions(win, width):
    overlay = pygame.Surface((width, width))
    overlay.fill((GRAY))
    overlay.set_alpha(200)
    win.blit(overlay, (0,0))

    font = pygame.font.SysFont('Arial', 30, bold=True)
    #To display instructions as multiline text
    instructions = [
        "Instructions:",
        "Left click: Set start node, end node and boundaries",
        "Right click: Delete node",
        "A: A* algorithm",
        "D: Dijkstra's algorithm",
        "C: Clear display",
        "SPACE: Execute the program",
        "I: Show/Hide instructions",
        "Q: Quit"
    ]

    for i, line in enumerate(instructions):
        text = font.render(line, True, BLACK)
        win.blit(text, (30, 30 + i * 70))

#Builds the grid by creating 2D list of Node objects, each node represensts a cube
def make_grid(rows, width):
    grid = []
    size = width //rows
    for i in range(rows):
        grid.append([])
        for j in range(rows):
            node = Node(i, j, size, rows)
            grid[i].append(node)
    return grid

#Draw gridlines 
def draw_grid(win, rows, width):
    size = width // rows
    for i in range(rows):
        pygame.draw.line(win, GRAY, (0, i*size), (width, i*size))
        for j in range(rows):
            pygame.draw.line(win, GRAY, (j*size, 0), (j*size, width))

#Main draw function
def draw(win, grid, rows, width, show_instructions=False):
    win.fill(WHITE)

    for row in grid:
        for node in row:
            node.draw(win)
    draw_grid(win, rows, width)

    if show_instructions:
        draw_instructions(win, width)
    
    pygame.display.update()

#To determine what cube is clicked
def get_clicked_position(pos, rows, width):
    size = width // rows
    y, x = pos

    row = y//size
    col = x//size

    return row, col

#Main loop
def main(win, width):
    ROWS = 50
    grid = make_grid(ROWS, width)

    #To keep track of the start and end positions
    start = None
    end = None
    run = True

    mode = "" #Variable for algorithm mode
    show_instructions = True #To be able to show instructions if needed

    #This loop will be running when the algorithm is running
    while run:
        draw(win, grid, ROWS, width, show_instructions)
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                run = False
            if pygame.mouse.get_pressed()[0]: #If the left mouse button was pressed
                position = pygame.mouse.get_pos()
                row, col = get_clicked_position(position, ROWS, width) #What node in the 2D list was pressed
                node = grid[row][col]
                if not start:
                    start = node
                    start.make_start()
                elif not end and node != start:
                    end = node
                    end.make_end()
                elif node != end and node !=start:
                    node.make_barrier()
            elif pygame.mouse.get_pressed()[2]: #Erase cubes by clicking right mouse button
                position = pygame.mouse.get_pos()
                row, col = get_clicked_position(position, ROWS, width)
                node = grid[row][col]
                node.reset()
                if node == start:
                    start=None
                if node == end:
                    end = None
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_i: #Press I to show/hide instructions
                    pygame.display.set_caption("Instructions")
                    show_instructions = not show_instructions #Assigns the opposite value
                
                if event.key ==pygame.K_q: #Quit by pressing Q
                    pygame.quit()

                if event.key == pygame.K_d: #By pressing D, set the mode to Dijkstra's algorithm
                    mode = "dijkstra"
                    pygame.display.set_caption("Dijkstra's Algorithm Pathfinding Visualizer")

                if event.key == pygame.K_a: #By pressing A, set the mode to A* algorithm
                    mode = "astar"
                    pygame.display.set_caption("A* Algorithm Pathfinding Visualizer")

                if event.key == pygame.K_SPACE and start and end: #Start the algorithm execution by pressing SPACE
                    for row in grid:
                        for node in row:
                            node.update_neighbors(grid)
                    
                    #Execute in selected algorithm mode
                    if mode == "astar":
                        a_star_algorithm(lambda: draw(win, grid, ROWS, width), grid, start, end) #Lambda to pass the draw function as an argument
                    elif mode == "dijkstra":
                        dijkstra_algorithm(lambda: draw(win, grid, ROWS, width), grid, start, end)
            
                if event.key == pygame.K_c: #By pressing C, clear the display
                    pygame.display.set_caption("Clear display, select the algorithm mode (A/D) or check instructions (I)")
                    mode = ""
                    start = None
                    end = None
                    grid = make_grid(ROWS, width)
    pygame.quit()

main(WIN, WIDTH)

