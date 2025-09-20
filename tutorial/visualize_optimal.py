import matplotlib.pyplot as plt
import matplotlib.patches as patches
import sys

# INSTRUCTION: ./main_optimal | python ../visualize_optimal.py
# INSTRUCTION: ./main_optimalobjectives | python ../visualize_optimal.py

def parse_output():
    path_data = []
    obstacle = None
    path_started = False
    for line in sys.stdin:
        line = line.strip()
        if line.startswith("OBSTACLE"):
            parts = line.split()
            obstacle = (float(parts[1]), float(parts[2]), float(parts[3]))
        elif line == "PATH_START":
            path_started = True
        elif line == "PATH_END":
            path_started = False
        elif path_started and line:
            coords = list(map(float, line.split()))
            path_data.append((coords[0], coords[1]))
    return path_data, obstacle

def plot_path(path_data, obstacle):
    if not path_data:
        print("No path data to plot.")
        return

    x_coords, y_coords = zip(*path_data)
    
    plt.figure(figsize=(8, 8))
    
    # Plot the path
    plt.plot(x_coords, y_coords, '-o', color='blue', linewidth=2, markersize=4, label='Optimal Path')
    
    # Plot the circular obstacle
    if obstacle:
        circle = patches.Circle((obstacle[0], obstacle[1]), obstacle[2], color='red', alpha=0.6, label='Obstacle')
        plt.gca().add_patch(circle)

    # Plot start and goal points
    start = path_data[0]
    goal = path_data[-1]
    plt.plot(start[0], start[1], 'go', markersize=10, label='Start')
    plt.plot(goal[0], goal[1], 'ro', markersize=10, label='Goal')

    plt.title('Optimal Path Planning in 2D')
    plt.xlabel('X Coordinate')
    plt.ylabel('Y Coordinate')
    plt.grid(True)
    plt.legend()
    plt.xlim(0, 1)
    plt.ylim(0, 1)
    plt.gca().set_aspect('equal', adjustable='box')
    plt.show()

if __name__ == "__main__":
    path_data, obstacle = parse_output()
    plot_path(path_data, obstacle)
