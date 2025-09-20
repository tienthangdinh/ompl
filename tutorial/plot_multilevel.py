import matplotlib.pyplot as plt
import numpy as np
import sys
import math

#INSTRUCTION: ./main_multilevel | python ../plot_multilevel.py

def parse_output():
    """Parses the path and obstacle data from standard input."""
    data = {
        'r2_path': [],
        'se2_path': [],
        'obstacle_radius': None,
        'obstacle_center': None
    }
    current_path = None
    for line in sys.stdin:
        line = line.strip()
        if "OBSTACLE_RADIUS" in line:
            data['obstacle_radius'] = float(line.split()[1])
        elif "OBSTACLE_CENTER" in line:
            coords = line.split()[1:]
            data['obstacle_center'] = (float(coords[0]), float(coords[1]))
        elif line == "R2_PATH_START":
            current_path = 'r2_path'
        elif line == "SE2_PATH_START":
            current_path = 'se2_path'
        elif line.endswith("_END"):
            current_path = None
        elif current_path and line:
            coords = list(map(float, line.split()))
            data[current_path].append(coords)
    return data

def plot_paths(data):
    """
    Plots both the R^2 and SE(2) paths with the obstacle.
    """
    if not data['r2_path'] or not data['se2_path']:
        print("No path data to plot.")
        return

    r2_path = np.array(data['r2_path'])
    se2_path = np.array(data['se2_path'])
    
    # Create a figure with two subplots side by side
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 7))
    fig.suptitle('Multilevel Planning Visualization')

    # --- Plot 1: Base Space Path (R^2) ---
    ax1.set_title('Base Space Path ($R^2$)')
    ax1.set_xlabel('X')
    ax1.set_ylabel('Y')
    ax1.set_aspect('equal', adjustable='box')
    ax1.set_xlim(0, 1)
    ax1.set_ylim(0, 1)
    ax1.grid(True)
    

    # Plot the obstacle
    if data['obstacle_center'] and data['obstacle_radius']:
        circle = plt.Circle(data['obstacle_center'], data['obstacle_radius'], color='red', alpha=0.5)
        ax1.add_patch(circle)
    
    # Plot the path
    ax1.plot(r2_path[:, 0], r2_path[:, 1], 'b-o', markersize=3, linewidth=2, label='Simplified Path')
    
    # Plot start and goal
    ax1.plot(r2_path[0, 0], r2_path[0, 1], 'go', markersize=8, label='Start')
    ax1.plot(r2_path[-1, 0], r2_path[-1, 1], 'ro', markersize=8, label='Goal')
    ax1.legend()

    # --- Plot 2: Bundle Space Path (SE(2)) ---
    ax2.set_title('Bundle Space Path ($SE(2)$)')
    ax2.set_xlabel('X')
    ax2.set_ylabel('Y')
    ax2.set_aspect('equal', adjustable='box')
    ax2.set_xlim(0, 1)
    ax2.set_ylim(0, 1)
    ax2.grid(True)
    

    # Plot the obstacle
    if data['obstacle_center'] and data['obstacle_radius']:
        circle = plt.Circle(data['obstacle_center'], data['obstacle_radius'], color='red', alpha=0.5)
        ax2.add_patch(circle)

    # Plot the path with orientation markers
    ax2.plot(se2_path[:, 0], se2_path[:, 1], 'b-o', markersize=3, linewidth=2, label='Full Path')
    
    # Add arrows to indicate yaw angle
    for i in range(0, len(se2_path), max(1, len(se2_path)//15)):
        x, y, yaw = se2_path[i]
        # Calculate arrow direction and size
        dx = 0.05 * math.cos(yaw)
        dy = 0.05 * math.sin(yaw)
        ax2.arrow(x, y, dx, dy, head_width=0.02, head_length=0.03, fc='black', ec='black', alpha=0.7)

    # Plot start and goal
    ax2.plot(se2_path[0, 0], se2_path[0, 1], 'go', markersize=8, label='Start')
    ax2.plot(se2_path[-1, 0], se2_path[-1, 1], 'ro', markersize=8, label='Goal')
    ax2.legend()
    
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    plt.show()

if __name__ == "__main__":
    path_data = parse_output()
    plot_paths(path_data)
