import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np
import sys

def parse_output():
    """Parses the path data from standard input."""
    path_data = []
    path_started = False
    for line in sys.stdin:
        line = line.strip()
        if line == "PATH_START":
            path_started = True
        elif line == "PATH_END":
            path_started = False
        elif path_started and line:
            coords = list(map(float, line.split()))
            if len(coords) == 3:
                path_data.append(coords)
    return np.array(path_data)

def plot_path_on_sphere(path_data):
    """
    Plots the path on a 3D sphere.
    """
    if not path_data.any():
        print("No path data to plot.")
        return

    fig = plt.figure(figsize=(10, 10))
    ax = fig.add_subplot(111, projection='3d')

    # Plot the unit sphere for context
    u = np.linspace(0, 2 * np.pi, 100)
    v = np.linspace(0, np.pi, 100)
    x = 1 * np.outer(np.cos(u), np.sin(v))
    y = 1 * np.outer(np.sin(u), np.sin(v))
    z = 1 * np.outer(np.ones(np.size(u)), np.cos(v))
    ax.plot_surface(x, y, z, color='cyan', alpha=0.3, label='Unit Sphere')
    

    # Corrected: Plot the obstacle as a thin band with a hole
    # First, define a fine mesh of points on the sphere
    u_fine = np.linspace(0, 2 * np.pi, 200)
    v_fine = np.linspace(0, np.pi, 200)
    x_obs, y_obs = np.meshgrid(u_fine, v_fine)
    x_obs = np.cos(x_obs) * np.sin(y_obs)
    y_obs = np.sin(x_obs) * np.sin(y_obs)
    z_obs = np.cos(y_obs)

    # Now, filter these points to match the obstacle's conditions
    # This creates a boolean mask for the obstacle's shape
    # Condition 1: Narrow band around the equator (-0.1 < z < 0.1)
    # Condition 2: The hole where x is close to 0 and y is negative
    obstacle_mask = (np.abs(z_obs) < 0.1) & ((np.abs(x_obs) > 0.05) | (y_obs < 0))

    # Apply the mask to the coordinates. We use a copy to avoid modifying the original mesh.
    x_filtered = np.where(obstacle_mask, x_obs, np.nan)
    y_filtered = np.where(obstacle_mask, y_obs, np.nan)
    z_filtered = np.where(obstacle_mask, z_obs, np.nan)
    
    # Use the filtered coordinates to plot a partial surface, which is the correct way
    ax.plot_surface(x_filtered, y_filtered, z_filtered, color='red', alpha=0.8, label='Obstacle')
    

    # Plot the path from the parsed data
    ax.plot(path_data[:, 0], path_data[:, 1], path_data[:, 2], 'b-o', markersize=3, linewidth=2, label='Solution Path')

    # Plot start and goal points
    ax.plot([0], [0], [-1], 'go', markersize=10, label='Start (South Pole)')
    ax.plot([0], [0], [1], 'ro', markersize=10, label='Goal (North Pole)')

    ax.set_title('Constrained Path on a Sphere')
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.legend()
    ax.set_box_aspect([1,1,1]) # Equal aspect ratio
    plt.show()

if __name__ == "__main__":
    path_data = parse_output()
    plot_path_on_sphere(path_data)
