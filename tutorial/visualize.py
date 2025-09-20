import subprocess
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

def plot_ompl_path():
    """
    Runs the C++ OMPL executable and plots the resulting path and obstacle.
    """
    try:
        # Run the C++ executable and capture its output
        result = subprocess.run(
            ["./odesolver"], #/main3 /odesolver
            capture_output=True, 
            text=True, 
            check=True
        )
        output = result.stdout
        print("C++ Program Output:")
        print(output)
    except FileNotFoundError:
        print("Error: Executable './main3' not found. Please compile the C++ code first.")
        return
    except subprocess.CalledProcessError as e:
        print(f"Error running the C++ program: {e}")
        return

    # Parse the output to find the path and obstacle data
    lines = output.strip().split('\n')
    path_data = []
    obstacle_data = None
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
            obstacle_data = [float(p) for p in parts[1:]]
        elif parsing_path:
            parts = line.split()
            # This is the fix: check that the line contains exactly 3 parts
            if len(parts) == 3:
                try:
                    # Convert the string of three numbers into a list of floats
                    path_data.append([float(p) for p in parts])
                except ValueError:
                    # Ignore lines with non-numeric data
                    continue
            else:
                # Ignore lines with an unexpected number of parts (e.g., blank lines)
                continue
    
    if not path_data:
        print("Could not find a valid path in the C++ program's output.")
        return

    # Convert the list of waypoints to a NumPy array for easier plotting
    path_array = np.array(path_data)
    
    # Extract x, y, and yaw coordinates
    x = path_array[:, 0]
    y = path_array[:, 1]
    yaw = path_array[:, 2]

    # Create the plot
    fig, ax = plt.subplots(figsize=(8, 8))

    # Plot the path as a blue line
    ax.plot(x, y, 'b-', label='Path')
    ax.scatter(x, y, c='b', s=20, label='Waypoints')

    # Plot start and goal points
    ax.scatter(x[0], y[0], c='g', s=100, label='Start')
    ax.scatter(x[-1], y[-1], c='r', s=100, label='Goal')

    # Plot the obstacle
    if obstacle_data:
        rect = patches.Rectangle(
            (obstacle_data[0], obstacle_data[2]), 
            obstacle_data[1] - obstacle_data[0], 
            obstacle_data[3] - obstacle_data[2], 
            linewidth=1, 
            edgecolor='k', 
            facecolor='gray', 
            alpha=0.5
        )
        ax.add_patch(rect)
        ax.text(
            (obstacle_data[0] + obstacle_data[1]) / 2, 
            (obstacle_data[2] + obstacle_data[3]) / 2, 
            "Obstacle", 
            ha='center', 
            va='center', 
            color='white'
        )

    # Add direction arrows based on yaw
    for i in range(len(x) - 1):
        ax.arrow(x[i], y[i], 0.05 * np.cos(yaw[i]), 0.05 * np.sin(yaw[i]), 
                 head_width=0.02, head_length=0.02, fc='blue', ec='blue')

    # Set plot labels and title
    ax.set_xlabel("X-coordinate")
    ax.set_ylabel("Y-coordinate")
    ax.set_title("OMPL Path Planning Solution")
    ax.set_aspect('equal', adjustable='box')
    ax.grid(True)
    ax.legend()
    plt.show()

if __name__ == "__main__":
    plot_ompl_path()
