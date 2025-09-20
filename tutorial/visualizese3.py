import subprocess
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def plot_ompl_3d_path():
    """
    Runs the C++ OMPL executable and plots the resulting 3D path and obstacles.
    """
    try:
        # Run the C++ executable and capture its output
        result = subprocess.run(
            ["./se3"], 
            capture_output=True, 
            text=True, 
            check=True
        )
        output = result.stdout
        print("C++ Program Output:")
        print(output)
    except FileNotFoundError:
        print("Error: Executable './main4' not found. Please compile the C++ code first.")
        return
    except subprocess.CalledProcessError as e:
        print(f"Error running the C++ program: {e}")
        return

    # Parse the output to find the path and obstacle data
    lines = output.strip().split('\n')
    path_data = []
    obstacle_data = [] # Changed to a list to hold multiple obstacles
    parsing_path = False

    for line in lines:
        if line == "PATH_START":
            parsing_path = True
            continue
        if line == "PATH_END":
            parsing_path = False
            continue
        if line.startswith("OBSTACLE"):
            parts = line.split()
            obstacle_data.append([float(p) for p in parts[1:]]) # Append each obstacle
        elif parsing_path:
            parts = line.split()
            # SE(3) states have 7 components (x, y, z, qx, qy, qz, qw)
            if len(parts) == 7:
                try:
                    # We only need the first 3 for plotting
                    path_data.append([float(parts[0]), float(parts[1]), float(parts[2])])
                except ValueError:
                    continue
            else:
                continue
    
    if not path_data:
        print("Could not find a valid path in the C++ program's output.")
        return

    # Convert the list of waypoints to a NumPy array for easier plotting
    path_array = np.array(path_data)
    
    # Extract x, y, and z coordinates
    x = path_array[:, 0]
    y = path_array[:, 1]
    z = path_array[:, 2]

    # Create the 3D plot
    fig = plt.figure(figsize=(10, 10))
    ax = fig.add_subplot(111, projection='3d')

    # Plot the path as a blue line
    ax.plot(x, y, z, 'b-', label='Path')
    ax.scatter(x, y, z, c='b', s=20, label='Waypoints')

    # Plot start and goal points
    ax.scatter(x[0], y[0], z[0], c='g', s=100, label='Start')
    ax.scatter(x[-1], y[-1], z[-1], c='r', s=100, label='Goal')

    # Plot the obstacles as wireframe cubes
    if obstacle_data:
        for obs_coords in obstacle_data:
            x_min, x_max, y_min, y_max, z_min, z_max = obs_coords
            
            # Define the vertices of the cube
            vertices = np.array([
                [x_min, y_min, z_min], [x_max, y_min, z_min], 
                [x_max, y_max, z_min], [x_min, y_max, z_min],
                [x_min, y_min, z_max], [x_max, y_min, z_max], 
                [x_max, y_max, z_max], [x_min, y_max, z_max]
            ])
            
            # Define the 12 edges of the cube
            edges = [
                (0, 1), (1, 2), (2, 3), (3, 0),  # Bottom face
                (4, 5), (5, 6), (6, 7), (7, 4),  # Top face
                (0, 4), (1, 5), (2, 6), (3, 7)   # Vertical edges
            ]

            # Plot each edge
            for edge in edges:
                ax.plot(
                    vertices[[edge[0], edge[1]], 0],
                    vertices[[edge[0], edge[1]], 1],
                    vertices[[edge[0], edge[1]], 2],
                    color='gray',
                    alpha=0.5
                )

    # Set plot labels and title
    ax.set_xlabel("X-coordinate")
    ax.set_ylabel("Y-coordinate")
    ax.set_zlabel("Z-coordinate")
    ax.set_title("OMPL 3D Path Planning Solution with Multiple Obstacles")
    ax.set_aspect('auto', adjustable='box')
    ax.grid(True)
    ax.legend()
    plt.show()

if __name__ == "__main__":
    plot_ompl_3d_path()
