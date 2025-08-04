#!/usr/bin/env python3
"""
Omnicopter Coordinate Systems Visualization
Displays omnicopter as lean triangle with FLU body frame and all coordinate transformations
to RViz ENU coordinates with RGB color coding (X=Red, Y=Green, Z=Blue)
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.patches import FancyArrowPatch
from mpl_toolkits.mplot3d import proj3d
import matplotlib.patches as patches

class Arrow3D(FancyArrowPatch):
    """3D Arrow for matplotlib"""
    def __init__(self, xs, ys, zs, *args, **kwargs):
        FancyArrowPatch.__init__(self, (0,0), (0,0), *args, **kwargs)
        self._verts3d = xs, ys, zs

    def do_3d_projection(self, renderer=None):
        xs3d, ys3d, zs3d = self._verts3d
        xs, ys, zs = proj3d.proj_transform(xs3d, ys3d, zs3d, self.axes.M)
        self.set_positions((xs[0],ys[0]),(xs[1],ys[1]))
        return np.min(zs)

def draw_coordinate_frame(ax, origin, rotation_matrix, scale=1.0, label="", alpha=1.0):
    """Draw RGB coordinate frame at given origin with rotation"""
    # Standard RGB coloring: X=Red, Y=Green, Z=Blue
    colors = ['red', 'green', 'blue']
    labels = ['X', 'Y', 'Z']
    
    for i in range(3):
        # Calculate endpoint of axis
        axis_vector = rotation_matrix[:, i] * scale
        end_point = origin + axis_vector
        
        # Draw arrow
        arrow = Arrow3D([origin[0], end_point[0]], 
                       [origin[1], end_point[1]], 
                       [origin[2], end_point[2]], 
                       mutation_scale=20, 
                       lw=2, 
                       arrowstyle="-|>", 
                       color=colors[i],
                       alpha=alpha)
        ax.add_artist(arrow)
        
        # Add label
        ax.text(end_point[0], end_point[1], end_point[2], 
               f'{label}{labels[i]}' if label else labels[i], 
               color=colors[i], fontsize=10, weight='bold')

def create_omnicopter_triangle():
    """Create lean triangle representing omnicopter with nose pointing in +X direction"""
    # Triangle vertices in FLU body frame
    # Nose at front (+X), base at back, lean triangle shape
    vertices = np.array([
        [1.0, 0.0, 0.0],    # Nose (front, +X direction)
        [-0.5, -0.3, 0.0],  # Left rear
        [-0.5, 0.3, 0.0],   # Right rear
        [1.0, 0.0, 0.0]     # Close triangle
    ])
    return vertices

def rotation_matrix_x(angle):
    """Rotation matrix around X-axis"""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

def rotation_matrix_y(angle):
    """Rotation matrix around Y-axis"""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

def rotation_matrix_z(angle):
    """Rotation matrix around Z-axis"""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def main():
    # Create figure with subplots for different coordinate systems
    fig = plt.figure(figsize=(20, 15))
    
    # Omnicopter pose (example: slight rotation for visualization)
    copter_position = np.array([2.0, 1.0, 1.5])
    copter_yaw = np.pi/6    # 30 degrees
    copter_pitch = np.pi/12  # 15 degrees
    copter_roll = np.pi/24   # 7.5 degrees
    
    # Calculate omnicopter rotation matrix (ZYX Euler sequence)
    R_copter = rotation_matrix_z(copter_yaw) @ rotation_matrix_y(copter_pitch) @ rotation_matrix_x(copter_roll)
    
    # Coordinate system transformations
    # 1. FLU (body frame) - Identity
    R_flu = np.eye(3)
    
    # 2. PX4 NED - 180° rotation about X from FLU, then 90° about Z
    R_flu_to_ned = rotation_matrix_x(np.pi) @ rotation_matrix_z(np.pi/2)
    
    # 3. Gazebo ENU - 90° rotation about Z from NED, then 180° about X
    R_ned_to_enu = rotation_matrix_z(np.pi/2) @ rotation_matrix_x(np.pi)
    
    # 4. RViz ENU (same as Gazebo ENU for this example)
    R_enu_to_rviz = np.eye(3)
    
    # Combined transformations
    R_flu_to_rviz = R_enu_to_rviz @ R_ned_to_enu @ R_flu_to_ned
    
    # Create omnicopter triangle
    triangle_vertices = create_omnicopter_triangle()
    
    # Subplot 1: FLU Body Frame
    ax1 = fig.add_subplot(221, projection='3d')
    ax1.set_title('1. FLU Body Frame\n(Forward-Left-Up)', fontsize=14, weight='bold')
    
    # Draw omnicopter triangle in body frame
    rotated_triangle = (R_copter @ triangle_vertices.T).T + copter_position
    ax1.plot(rotated_triangle[:, 0], rotated_triangle[:, 1], rotated_triangle[:, 2], 
             'k-', linewidth=3, label='Omnicopter')
    ax1.fill(rotated_triangle[:-1, 0], rotated_triangle[:-1, 1], rotated_triangle[:-1, 2], 
             alpha=0.3, color='gray')
    
    # Draw FLU coordinate frame at omnicopter center
    draw_coordinate_frame(ax1, copter_position, R_copter @ R_flu, scale=0.8, label='FLU_')
    
    # Draw world reference frame
    draw_coordinate_frame(ax1, np.array([0, 0, 0]), np.eye(3), scale=1.5, label='World_', alpha=0.5)
    
    ax1.set_xlabel('X (Forward)')
    ax1.set_ylabel('Y (Left)')
    ax1.set_zlabel('Z (Up)')
    ax1.legend()
    
    # Subplot 2: PX4 NED Frame
    ax2 = fig.add_subplot(222, projection='3d')
    ax2.set_title('2. PX4 NED Frame\n(North-East-Down)', fontsize=14, weight='bold')
    
    # Transform triangle to NED representation
    ned_triangle = (R_copter @ R_flu_to_ned @ triangle_vertices.T).T + copter_position
    ax2.plot(ned_triangle[:, 0], ned_triangle[:, 1], ned_triangle[:, 2], 
             'k-', linewidth=3, label='Omnicopter (NED)')
    ax2.fill(ned_triangle[:-1, 0], ned_triangle[:-1, 1], ned_triangle[:-1, 2], 
             alpha=0.3, color='blue')
    
    # Draw NED coordinate frame
    draw_coordinate_frame(ax2, copter_position, R_copter @ R_flu_to_ned, scale=0.8, label='NED_')
    
    # Draw world reference
    draw_coordinate_frame(ax2, np.array([0, 0, 0]), np.eye(3), scale=1.5, label='World_', alpha=0.5)
    
    ax2.set_xlabel('X (North)')
    ax2.set_ylabel('Y (East)')
    ax2.set_zlabel('Z (Down)')
    ax2.legend()
    
    # Subplot 3: Gazebo ENU Frame
    ax3 = fig.add_subplot(223, projection='3d')
    ax3.set_title('3. Gazebo ENU Frame\n(East-North-Up)', fontsize=14, weight='bold')
    
    # Transform triangle to ENU representation
    R_flu_to_enu = R_ned_to_enu @ R_flu_to_ned
    enu_triangle = (R_copter @ R_flu_to_enu @ triangle_vertices.T).T + copter_position
    ax3.plot(enu_triangle[:, 0], enu_triangle[:, 1], enu_triangle[:, 2], 
             'k-', linewidth=3, label='Omnicopter (ENU)')
    ax3.fill(enu_triangle[:-1, 0], enu_triangle[:-1, 1], enu_triangle[:-1, 2], 
             alpha=0.3, color='green')
    
    # Draw ENU coordinate frame
    draw_coordinate_frame(ax3, copter_position, R_copter @ R_flu_to_enu, scale=0.8, label='ENU_')
    
    # Draw world reference
    draw_coordinate_frame(ax3, np.array([0, 0, 0]), np.eye(3), scale=1.5, label='World_', alpha=0.5)
    
    ax3.set_xlabel('X (East)')
    ax3.set_ylabel('Y (North)')
    ax3.set_zlabel('Z (Up)')
    ax3.legend()
    
    # Subplot 4: RViz ENU Frame (Final)
    ax4 = fig.add_subplot(224, projection='3d')
    ax4.set_title('4. RViz ENU Frame\n(East-North-Up) - Final', fontsize=14, weight='bold')
    
    # Transform triangle to final RViz representation
    rviz_triangle = (R_copter @ R_flu_to_rviz @ triangle_vertices.T).T + copter_position
    ax4.plot(rviz_triangle[:, 0], rviz_triangle[:, 1], rviz_triangle[:, 2], 
             'k-', linewidth=3, label='Omnicopter (RViz)')
    ax4.fill(rviz_triangle[:-1, 0], rviz_triangle[:-1, 1], rviz_triangle[:-1, 2], 
             alpha=0.3, color='red')
    
    # Draw RViz coordinate frame
    draw_coordinate_frame(ax4, copter_position, R_copter @ R_flu_to_rviz, scale=0.8, label='RViz_')
    
    # Draw world reference
    draw_coordinate_frame(ax4, np.array([0, 0, 0]), np.eye(3), scale=1.5, label='World_', alpha=0.5)
    
    ax4.set_xlabel('X (East)')
    ax4.set_ylabel('Y (North)')
    ax4.set_zlabel('Z (Up)')
    ax4.legend()
    
    # Set equal aspect ratio and limits for all subplots
    for ax in [ax1, ax2, ax3, ax4]:
        ax.set_xlim([-2, 4])
        ax.set_ylim([-2, 4])
        ax.set_zlim([-1, 3])
        ax.grid(True, alpha=0.3)
    
    # Add overall title and information
    fig.suptitle('Omnicopter Coordinate System Transformations\n' + 
                'FLU → PX4 NED → Gazebo ENU → RViz ENU\n' +
                'RGB Coding: X=Red, Y=Green, Z=Blue', 
                fontsize=16, weight='bold')
    
    # Add transformation matrix information as text
    transform_info = """
Transformation Matrices:
• FLU → NED: 180° about X, then 90° about Z
• NED → ENU: 90° about Z, then 180° about X  
• ENU → RViz: Identity (same frame)

Triangle represents omnicopter:
• Nose points in +X direction (FLU body frame)
• Lean triangle shape for visibility
• Color changes show frame transformations
    """
    
    fig.text(0.02, 0.02, transform_info, fontsize=10, verticalalignment='bottom',
             bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
    
    plt.tight_layout()
    plt.subplots_adjust(top=0.85, bottom=0.15)
    plt.show()
    
    # Print transformation matrices
    print("Coordinate System Transformation Matrices:")
    print("="*50)
    print(f"FLU to NED:\n{R_flu_to_ned}")
    print(f"\nNED to ENU:\n{R_ned_to_enu}")
    print(f"\nFLU to RViz (combined):\n{R_flu_to_rviz}")
    print("\nRGB Color Coding:")
    print("X-axis: Red")
    print("Y-axis: Green") 
    print("Z-axis: Blue")

if __name__ == "__main__":
    main()
