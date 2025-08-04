import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.patches import FancyArrowPatch
from mpl_toolkits.mplot3d import proj3d

class Arrow3D(FancyArrowPatch):
    def __init__(self, xs, ys, zs, *args, **kwargs):
        FancyArrowPatch.__init__(self, (0,0), (0,0), *args, **kwargs)
        self._verts3d = xs, ys, zs

    def do_3d_projection(self, renderer=None):
        xs3d, ys3d, zs3d = self._verts3d
        xs, ys, zs = proj3d.proj_transform(xs3d, ys3d, zs3d, self.axes.M)
        self.set_positions((xs[0],ys[0]),(xs[1],ys[1]))
        return np.min(zs)

def create_coordinate_frame(ax, origin, x_vec, y_vec, z_vec, label, scale=1.0):
    """Create a coordinate frame with RGB colored axes"""
    origin = np.array(origin)
    
    # X-axis (Red)
    arrow_x = Arrow3D([origin[0], origin[0] + x_vec[0]*scale],
                      [origin[1], origin[1] + x_vec[1]*scale],
                      [origin[2], origin[2] + x_vec[2]*scale],
                      mutation_scale=20, lw=3, arrowstyle="-|>", color="red")
    ax.add_artist(arrow_x)
    ax.text(origin[0] + x_vec[0]*scale*1.1, 
            origin[1] + x_vec[1]*scale*1.1, 
            origin[2] + x_vec[2]*scale*1.1, 
            f'{label}_X', fontsize=8, color='red')
    
    # Y-axis (Green)
    arrow_y = Arrow3D([origin[0], origin[0] + y_vec[0]*scale],
                      [origin[1], origin[1] + y_vec[1]*scale],
                      [origin[2], origin[2] + y_vec[2]*scale],
                      mutation_scale=20, lw=3, arrowstyle="-|>", color="green")
    ax.add_artist(arrow_y)
    ax.text(origin[0] + y_vec[0]*scale*1.1, 
            origin[1] + y_vec[1]*scale*1.1, 
            origin[2] + y_vec[2]*scale*1.1, 
            f'{label}_Y', fontsize=8, color='green')
    
    # Z-axis (Blue)
    arrow_z = Arrow3D([origin[0], origin[0] + z_vec[0]*scale],
                      [origin[1], origin[1] + z_vec[1]*scale],
                      [origin[2], origin[2] + z_vec[2]*scale],
                      mutation_scale=20, lw=3, arrowstyle="-|>", color="blue")
    ax.add_artist(arrow_z)
    ax.text(origin[0] + z_vec[0]*scale*1.1, 
            origin[1] + z_vec[1]*scale*1.1, 
            origin[2] + z_vec[2]*scale*1.1, 
            f'{label}_Z', fontsize=8, color='blue')
    
    # Origin label
    ax.text(origin[0], origin[1], origin[2]-0.3, label, fontsize=10, weight='bold')

def create_triangle_drone(ax, position, scale=0.4):
    """Create a thin triangle drone with nose pointing in +X direction"""
    # Define triangle vertices in local coordinates (nose pointing in +X)
    vertices = np.array([
        [0.5, 0.0, 0.0],    # Nose (front)
        [-0.3, 0.3, 0.0],   # Left wing
        [-0.3, -0.3, 0.0],  # Right wing
        [0.5, 0.0, 0.0]     # Close triangle
    ]) * scale
    
    # Translate to position
    vertices += position
    
    # Plot the drone triangle
    ax.plot(vertices[:, 0], vertices[:, 1], vertices[:, 2], 
            'k-', linewidth=4, label='Drone Body')
    ax.scatter(vertices[0, 0], vertices[0, 1], vertices[0, 2], 
               color='red', s=80, label='Drone Nose', marker='^')

def main():
    fig = plt.figure(figsize=(16, 12))
    ax = fig.add_subplot(111, projection='3d')
    
    # Define coordinate system properties
    scale = 1.2
    
    # 1. Gazebo ENU Coordinate System (at origin)
    # East(X), North(Y), Up(Z)
    gazebo_origin = np.array([0, 0, 0])  # At origin
    gazebo_x = np.array([1, 0, 0])   # East 
    gazebo_y = np.array([0, 1, 0])   # North
    gazebo_z = np.array([0, 0, 1])   # Up
    create_coordinate_frame(ax, gazebo_origin, gazebo_x, gazebo_y, gazebo_z, "Gazebo_ENU", scale)
    
    # 2. PX4 NED Coordinate System
    # Origin coincides with Gazebo ENU, East and North align, but Z is opposite
    # North(X), East(Y), Down(Z)
    ned_origin = gazebo_origin.copy()  # Same origin as Gazebo ENU
    ned_x = np.array([0, 1, 0])   # North (same as Gazebo North/Y)
    ned_y = np.array([1, 0, 0])   # East (same as Gazebo East/X)
    ned_z = np.array([0, 0, -1])  # Down (opposite to Gazebo Up/Z)
    create_coordinate_frame(ax, ned_origin, ned_x, ned_y, ned_z, "PX4_NED", scale)
    
    # 3. FLU Coordinate System (in front of ENU/NED frames)
    # Forward(X), Left(Y), Up(Z) - Aircraft body frame
    flu_origin = np.array([3, 0, 0])  # Positioned in front (positive X direction)
    flu_x = np.array([1, 0, 0])  # Forward (Red) - facing East direction
    flu_y = np.array([0, 1, 0])  # Left (Green)
    flu_z = np.array([0, 0, 1])  # Up (Blue)
    create_coordinate_frame(ax, flu_origin, flu_x, flu_y, flu_z, "FLU", scale)
    
    # Create drone at FLU origin, aligned with FLU axes
    create_triangle_drone(ax, flu_origin, scale=0.5)
    
    # 4. ROS ENU Coordinate System
    # Distance away, East and North same direction as Gazebo ENU
    # East(X), North(Y), Up(Z)
    ros_origin = np.array([0, 3.5, 0])  # Offset along Y-axis
    ros_x = np.array([1, 0, 0])  # East (same direction as Gazebo East)
    ros_y = np.array([0, 1, 0])  # North (same direction as Gazebo North)
    ros_z = np.array([0, 0, 1])  # Up (same direction as Gazebo Up)
    create_coordinate_frame(ax, ros_origin, ros_x, ros_y, ros_z, "ROS_ENU", scale)
    
    # Add connection lines to show relationships
    # Connection from Gazebo/NED to FLU (showing copter facing East)
    ax.plot([gazebo_origin[0], flu_origin[0]], [gazebo_origin[1], flu_origin[1]], 
            [gazebo_origin[2], flu_origin[2]], 'r--', alpha=0.7, linewidth=2, 
            label='Copter facing Gazebo East')
    
    # Connection showing PX4 NED coinciding with Gazebo ENU origin
    ax.scatter(ned_origin[0], ned_origin[1], ned_origin[2], 
              color='purple', s=100, marker='o', alpha=0.7, label='Coincident Origins')
    
    # Connection from Gazebo to ROS (showing same orientation)
    ax.plot([gazebo_origin[0], ros_origin[0]], [gazebo_origin[1], ros_origin[1]], 
            [gazebo_origin[2], ros_origin[2]], 'g--', alpha=0.7, linewidth=2,
            label='Same ENU Orientation')
    
    # Set axis properties
    ax.set_xlabel('World X', fontsize=12)
    ax.set_ylabel('World Y', fontsize=12)
    ax.set_zlabel('World Z', fontsize=12)
    ax.set_title('Multi-Coordinate System Visualization\n'
                'Gazebo ENU/PX4 NED (Origin) → FLU (Copter) → ROS ENU', fontsize=14, pad=20)
    
    # Set equal aspect ratio and limits
    max_range = 4.5
    ax.set_xlim([-1, max_range])
    ax.set_ylim([-1, max_range])
    ax.set_zlim([-2, 3])
    
    # Add legend
    ax.legend(loc='upper left')
    
    # Add text box with coordinate system explanations
    textstr = '''Coordinate Systems Layout:

1. Gazebo ENU (at origin):
   • East(X-Red), North(Y-Green), Up(Z-Blue)  
   • Reference frame at world origin

2. PX4 NED (coincident):
   • North(X-Red), East(Y-Green), Down(Z-Blue)
   • Origin coincides with Gazebo ENU
   • East & North align, Z-axis opposite

3. FLU (Aircraft Body Frame):
   • Forward(X-Red), Left(Y-Green), Up(Z-Blue)
   • Copter positioned in front of ENU/NED
   • Copter nose faces Gazebo East direction

4. ROS ENU (separate):
   • East(X-Red), North(Y-Green), Up(Z-Blue)
   • Distance away from others
   • Same orientation as Gazebo ENU'''
    
    props = dict(boxstyle='round', facecolor='lightblue', alpha=0.8)
    ax.text2D(0.02, 0.98, textstr, transform=ax.transAxes, fontsize=9,
              verticalalignment='top', bbox=props)
    
    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    main()
