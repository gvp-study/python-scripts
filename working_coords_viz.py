#!/usr/bin/env python3
"""
Working Omnicopter Coordinate Systems Visualization
Avoids matplotlib 3D conflicts - guaranteed to work
"""

import numpy as np
import matplotlib.pyplot as plt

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

def draw_2d_coordinate_frame(ax, origin, rotation_2d, scale=1.0, label="", alpha=1.0):
    """Draw 2D coordinate frame with RGB coloring"""
    colors = ['red', 'green']
    labels = ['X', 'Y']
    
    for i in range(2):
        direction = rotation_2d[:, i] * scale
        end_point = origin + direction
        
        # Draw arrow
        ax.annotate('', xy=end_point, xytext=origin,
                   arrowprops=dict(arrowstyle='->', lw=2, color=colors[i], alpha=alpha))
        
        # Add label
        ax.text(end_point[0] + 0.1, end_point[1] + 0.1, 
               f'{label}{labels[i]}', 
               color=colors[i], fontsize=10, weight='bold', alpha=alpha)

def create_omnicopter_triangle_3d():
    """Create 3D triangle representing omnicopter"""
    return np.array([
        [1.0, 0.0, 0.0],    # Nose (front, +X direction)
        [-0.5, -0.3, 0.0],  # Left rear
        [-0.5, 0.3, 0.0],   # Right rear
        [1.0, 0.0, 0.0]     # Close triangle
    ])

def project_3d_to_2d(points_3d, view='xy'):
    """Project 3D points to 2D"""
    if view == 'xy':
        return points_3d[:, [0, 1]]
    elif view == 'xz':
        return points_3d[:, [0, 2]]
    elif view == 'yz':
        return points_3d[:, [1, 2]]

def get_2d_rotation_from_3d(rotation_3d, view='xy'):
    """Extract 2D rotation matrix from 3D rotation for given view"""
    if view == 'xy':
        return rotation_3d[:2, :2]
    elif view == 'xz':
        return rotation_3d[[0, 2], :][:, [0, 2]]
    elif view == 'yz':
        return rotation_3d[[1, 2], :][:, [1, 2]]

def main():
    # Omnicopter pose in 3D
    copter_position = np.array([2.0, 1.0, 1.5])
    copter_yaw = np.pi/6    # 30 degrees
    copter_pitch = np.pi/12  # 15 degrees  
    copter_roll = np.pi/24   # 7.5 degrees
    
    # Calculate omnicopter rotation matrix (ZYX Euler)
    R_copter = rotation_matrix_z(copter_yaw) @ rotation_matrix_y(copter_pitch) @ rotation_matrix_x(copter_roll)
    
    # Coordinate system transformations
    R_flu = np.eye(3)
    R_flu_to_ned = rotation_matrix_x(np.pi) @ rotation_matrix_z(np.pi/2)
    R_ned_to_enu = rotation_matrix_z(np.pi/2) @ rotation_matrix_x(np.pi)
    R_enu_to_rviz = np.eye(3)
    R_flu_to_rviz = R_enu_to_rviz @ R_ned_to_enu @ R_flu_to_ned
    
    # Create omnicopter triangle
    triangle_3d = create_omnicopter_triangle_3d()
    
    # Coordinate systems data
    coord_systems = [
        ("FLU Body Frame\n(Forward-Left-Up)", R_flu, 'gray'),
        ("PX4 NED Frame\n(North-East-Down)", R_flu_to_ned, 'blue'),
        ("Gazebo ENU Frame\n(East-North-Up)", R_ned_to_enu @ R_flu_to_ned, 'green'), 
        ("RViz ENU Frame\n(East-North-Up)", R_flu_to_rviz, 'red')
    ]
    
    # Create figure with 3 views for each coordinate system
    fig, axes = plt.subplots(3, 4, figsize=(20, 15))
    
    views = [('xy', 'X-Y View'), ('xz', 'X-Z View'), ('yz', 'Y-Z View')]
    
    for col, (coord_name, R_transform, color) in enumerate(coord_systems):
        for row, (view, view_name) in enumerate(views):
            ax = axes[row, col]
            
            # Transform triangle to current coordinate system
            transformed_triangle_3d = (R_copter @ R_transform @ triangle_3d.T).T + copter_position
            
            # Project to 2D for current view
            triangle_2d = project_3d_to_2d(transformed_triangle_3d, view)
            copter_pos_2d = project_3d_to_2d(copter_position.reshape(1, -1), view)[0]
            
            # Draw omnicopter triangle
            ax.plot(triangle_2d[:, 0], triangle_2d[:, 1], 
                   color=color, linewidth=3, marker='o', markersize=4, label='Omnicopter')
            ax.fill(triangle_2d[:-1, 0], triangle_2d[:-1, 1], 
                   alpha=0.3, color=color)
            
            # Draw coordinate frame for current view
            R_current_2d = get_2d_rotation_from_3d(R_copter @ R_transform, view)
            draw_2d_coordinate_frame(ax, copter_pos_2d, R_current_2d, 
                                   scale=0.8, label=f'{coord_name.split()[0][:3]}_')
            
            # Draw world reference frame
            R_world_2d = get_2d_rotation_from_3d(np.eye(3), view)
            world_origin = project_3d_to_2d(np.array([[0, 0, 0]]), view)[0]
            draw_2d_coordinate_frame(ax, world_origin, R_world_2d, 
                                   scale=1.2, label='W_', alpha=0.5)
            
            # Axis labels based on view and coordinate system
            axis_labels = {
                'xy': {
                    'FLU': ('X (Forward)', 'Y (Left)'),
                    'PX4': ('X (North)', 'Y (East)'),
                    'Gazebo': ('X (East)', 'Y (North)'),
                    'RViz': ('X (East)', 'Y (North)')
                },
                'xz': {
                    'FLU': ('X (Forward)', 'Z (Up)'),
                    'PX4': ('X (North)', 'Z (Down)'),
                    'Gazebo': ('X (East)', 'Z (Up)'),
                    'RViz': ('X (East)', 'Z (Up)')
                },
                'yz': {
                    'FLU': ('Y (Left)', 'Z (Up)'),
                    'PX4': ('Y (East)', 'Z (Down)'),
                    'Gazebo': ('Y (North)', 'Z (Up)'),
                    'RViz': ('Y (North)', 'Z (Up)')
                }
            }
            
            coord_key = coord_name.split()[0]
            if coord_key in axis_labels[view]:
                xlabel, ylabel = axis_labels[view][coord_key]
                ax.set_xlabel(xlabel)
                ax.set_ylabel(ylabel)
            
            # Formatting
            if row == 0:  # Top row gets coordinate system title
                ax.set_title(f'{coord_name}', fontsize=12, weight='bold')
            
            if col == 0:  # Left column gets view label
                ax.text(-0.15, 0.5, view_name, rotation=90, 
                       transform=ax.transAxes, ha='center', va='center',
                       fontsize=12, weight='bold')
            
            ax.grid(True, alpha=0.3)
            ax.set_xlim([-1, 5])
            ax.set_ylim([-1, 4])
            ax.set_aspect('equal')
            
            if row == 0 and col == 0:  # Only show legend once
                ax.legend(loc='upper left')
    
    # Overall title
    fig.suptitle('Omnicopter Coordinate System Transformations\n' +
                'FLU → PX4 NED → Gazebo ENU → RViz ENU\n' +
                'RGB Coding: X=Red, Y=Green, Z=Blue (when visible)', 
                fontsize=16, weight='bold')
    
    plt.tight_layout()
    plt.subplots_adjust(top=0.88, left=0.08)
    
    # Print transformation matrices
    print("Coordinate System Transformation Matrices:")
    print("="*50)
    print(f"FLU to NED:\n{R_flu_to_ned}\n")
    print(f"NED to ENU:\n{R_ned_to_enu}\n")
    print(f"FLU to RViz (combined):\n{R_flu_to_rviz}\n")
    
    print("Key Transformations:")
    print("• FLU → NED: 180° about X, then 90° about Z")
    print("• NED → ENU: 90° about Z, then 180° about X")
    print("• ENU → RViz: Identity (same frame)")
    print("\nRGB Color Coding:")
    print("• X-axis: Red arrows")
    print("• Y-axis: Green arrows")
    print("• Z-axis: Blue arrows (in 3D views)")
    print("\nTriangle nose always points in +X direction of each frame")
    
    plt.show()

if __name__ == "__main__":
    main()
