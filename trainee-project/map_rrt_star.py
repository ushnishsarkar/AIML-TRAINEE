import numpy as np
from PIL import Image
import matplotlib.pyplot as plt
import random
import math

# Load map as binary grid (1=free, 0=obstacle)
def load_image_to_grid(image_path, threshold=128):
    img = Image.open(image_path).convert('L')
    img_array = np.array(img)
    grid = (img_array > threshold).astype(int)  # white=free, black=obstacle
    return grid

# Node for RRT*
class Node:
    def __init__(self, point):
        self.point = point
        self.parent = None
        self.cost = 0

# RRT* implementation
class RRTStar:
    def __init__(self, grid, start, goal, max_iter=5000, step_size=5, goal_radius=5, neighbor_radius=10):
        self.grid = grid
        self.rows, self.cols = grid.shape
        self.start = Node(start)
        self.goal = Node(goal)
        self.max_iter = max_iter
        self.step_size = step_size
        self.goal_radius = goal_radius
        self.neighbor_radius = neighbor_radius
        self.nodes = [self.start]

    def sample_point(self):
        return (random.randint(0, self.rows-1), random.randint(0, self.cols-1))

    def nearest_node(self, point):
        return min(self.nodes, key=lambda node: np.linalg.norm(np.array(node.point)-np.array(point)))

    def steer(self, from_node, to_point):
        from_pt = np.array(from_node.point)
        to_pt = np.array(to_point)
        vec = to_pt - from_pt
        dist = np.linalg.norm(vec)
        if dist < self.step_size:
            new_point = to_point
        else:
            vec = vec / dist * self.step_size
            new_point = tuple((from_pt + vec).astype(int))
        return new_point

    def collision_free(self, p1, p2):
        """Check line between p1 and p2 for collision."""
        p1 = np.array(p1)
        p2 = np.array(p2)
        dist = np.linalg.norm(p2 - p1)
        if dist == 0:
            return True
        steps = int(dist)
        for i in range(steps+1):
            pt = (p1 + (p2-p1)*i/steps).astype(int)
            r, c = pt
            if r < 0 or r >= self.rows or c < 0 or c >= self.cols or self.grid[r, c] == 0:
                return False
        return True

    def neighbors(self, new_node):
        neigh = []
        for node in self.nodes:
            if np.linalg.norm(np.array(node.point) - np.array(new_node.point)) <= self.neighbor_radius:
                neigh.append(node)
        return neigh

    def rewire(self, new_node, neighbors):
        for node in neighbors:
            if self.collision_free(new_node.point, node.point):
                new_cost = new_node.cost + np.linalg.norm(np.array(new_node.point) - np.array(node.point))
                if new_cost < node.cost:
                    node.parent = new_node
                    node.cost = new_cost

    def run(self):
        for i in range(self.max_iter):
            rand_pt = self.sample_point()
            nearest = self.nearest_node(rand_pt)
            new_pt = self.steer(nearest, rand_pt)
            if self.collision_free(nearest.point, new_pt):
                new_node = Node(new_pt)
                new_node.parent = nearest
                new_node.cost = nearest.cost + np.linalg.norm(np.array(new_node.point)-np.array(nearest.point))
                neighbors = self.neighbors(new_node)
                min_cost_node = nearest
                min_cost = new_node.cost
                for n in neighbors:
                    if self.collision_free(n.point, new_node.point):
                        c = n.cost + np.linalg.norm(np.array(n.point)-np.array(new_node.point))
                        if c < min_cost:
                            min_cost = c
                            min_cost_node = n
                new_node.parent = min_cost_node
                new_node.cost = min_cost
                self.nodes.append(new_node)
                self.rewire(new_node, neighbors)

                # Check if goal reached
                if np.linalg.norm(np.array(new_node.point)-np.array(self.goal.point)) < self.goal_radius:
                    self.goal.parent = new_node
                    self.goal.cost = new_node.cost + np.linalg.norm(np.array(new_node.point)-np.array(self.goal.point))
                    self.nodes.append(self.goal)
                    return self.get_path()
        return None

    def get_path(self):
        path = []
        node = self.goal
        while node is not None:
            path.append(node.point)
            node = node.parent
        path.reverse()
        return path

# Interactive point selection and RRT* visualization
class PointSelector:
    def __init__(self, grid):
        self.grid = grid
        self.start = None
        self.end = None
        self.path = None
        
        self.img_rgb = np.zeros((grid.shape[0], grid.shape[1], 3), dtype=np.uint8)
        self.img_rgb[grid == 1] = [255, 255, 255]  # free=white
        self.img_rgb[grid == 0] = [0, 0, 0]        # obstacle=black

        self.fig, self.ax = plt.subplots(figsize=(8,8))
        self.ax.imshow(self.img_rgb)
        self.cid = self.fig.canvas.mpl_connect('button_press_event', self.onclick)
        plt.title("Click START (green) then END (red)")
        plt.show()
    
    def onclick(self, event):
        if event.xdata is None or event.ydata is None:
            return
        r, c = int(event.ydata), int(event.xdata)
        if self.grid[r, c] == 0:
            print(f"Point ({r},{c}) is an obstacle! Choose another.")
            return
        if self.start is None:
            self.start = (r, c)
            self.img_rgb[r, c] = [0, 255, 0]  # green
            self.ax.imshow(self.img_rgb)
            self.fig.canvas.draw()
            print(f"Start selected at {self.start}")
        elif self.end is None:
            self.end = (r, c)
            self.img_rgb[r, c] = [255, 0, 0]  # red
            self.ax.imshow(self.img_rgb)
            self.fig.canvas.draw()
            print(f"End selected at {self.end}")
            self.fig.canvas.mpl_disconnect(self.cid)
            print("Running RRT* to find path...")
            self.find_path()
    
    def find_path(self):
        rrt_star = RRTStar(self.grid, self.start, self.end, max_iter=10000, step_size=5, goal_radius=5)
        path = rrt_star.run()
        if path:
            print(f"Path found! Length: {len(path)}")
            # Draw path as connected line (magenta)
            path_y = [p[0] for p in path]  # rows
            path_x = [p[1] for p in path]  # cols
            self.ax.plot(path_x, path_y, color='magenta', linewidth=2)
            # Keep start/end dots visible
            self.ax.plot(self.start[1], self.start[0], 'go', markersize=1)
            self.ax.plot(self.end[1], self.end[0], 'ro', markersize=1)
            plt.title("RRT* Path (magenta), Start=green, End=red")
            plt.show()
        else:
            print("No path found!")


if __name__ == "__main__":
    image_path = "map2v2.png"
    grid = load_image_to_grid(image_path)
    selector = PointSelector(grid)





