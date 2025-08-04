#!/usr/bin/env python3
"""
Simple 2D Omnicopter Coordinate Systems Visualization
Works with any matplotlib installation
"""

import numpy as np
import matplotlib.pyplot as plt

def rotation_matrix_z(angle):
    """Rotation matrix around Z-axis"""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])

def draw_coordinate_frame(ax, origin, rotation, scale=1.0, label=""):
    """Draw 2D coordinate frame with RGB coloring"""
    colors = ['red', 'green']
    labels = ['X', 'Y']
    
    for i in range(2):
        direction = rotation[:, i] * scale
        ax.arrow(origin[0], origin[1], direction[0], direction[1],
                head_width=0.15, head_length=0.15, 
                fc=colors[i], ec=colors[i], linewidth=2)
        
        end_point = origin + direction
        ax.text(end_point[0] + 0.1, end_point[1] + 0.1, 
               f'{label}{labels[i]}', 
               color=colors[i], fontsize=12, weight='bold')

def create_omnicopter_triangle():
    """Create 2D triangle for omnicopter (X-Y projection)"""
    return np.array([
        [1.0, 0.0],     # Nose
        [-0.5, -0.3],   # Left rear
        [-0.5, 0.3],    # Right rear
        [1.0, 0.0]      # Close triangle
    ])

def main():
    # Setup
    fig, axes = plt.subplots(2, 2, figsize=(15, 12))
    
    # Omnicopter pose (2D - just rotation for simplicity)
    copter_position = np.array([3.0, 2.0])
    copter_angle = np.pi/6  # 30 degrees
    R_copter = rotation_matrix_z(copter_angle)
    
    # Coordinate transformations (simplified 2D versions)
    transformations = [
        ("FLU Body Frame\n(Forward-Left)", np.eye(2), 'gray'),
        ("PX4 NED Frame\n(North-East)", rotation_matrix_z(np.pi), 'blue'),
        ("Gazebo ENU Frame\n(East-North)", rotation_matrix_z(np.pi/2), 'green'),
        ("RViz ENU Frame\n(East-North)", rotation_matrix_z(np.pi/2), 'red')
    ]
    
    triangle = create_omnicopter_triangle()
    
    for idx, (title, R_transform, color) in enumerate(transformations):
        ax = axes[idx//2, idx%2]
        
        # Transform triangle
        transformed_triangle = (R_copter @ R_transform @ triangle.T).T + copter_position
        
        # Draw omnicopter
        ax.plot(transformed_triangle[:, 0], transformed_triangle[:, 1], 
               color=color, linewidth=4, label='Omnicopter')
        ax.fill(transformed_triangle[:-1, 0], transformed_triangle[:-1, 1], 
               alpha=0.3, color=color)
        
        # Draw coordinate frames
        draw_coordinate_frame(ax, copter_position, R_copter @ R_transform, 
                            scale=1.2, label=f'{title.split()[0]}_')
        draw_coordinate_frame(ax, np.array([0, 0]), np.eye(2), 
                            scale=1.8, label='World_')
        
        # Formatting
        ax.set_title(title, fontsize=14, weight='bold')
        ax.grid(True, alpha=0.3)
        ax.set_xlim([-2, 6])
        ax.set_ylim([-2, 5])
        ax.set_aspect('equal')
        ax.legend()
        
        # Add axis labels based on coordinate system
        if 'FLU' in title:
            ax.set_xlabel('X (Forward)')
            ax.set_ylabel('Y (Left)')
        elif 'NED' in title:
            ax.set_xlabel('X (North)')
            ax.set_ylabel('Y (East)')
        else:  # ENU systems
            ax.set_xlabel('X (East)')
            ax.set_ylabel('Y (North)')
    
    plt.suptitle('Omnicopter Coordinate System Transformations (2D View)\n' +
                'RGB Coding: X=Red, Y=Green | Triangle nose shows +X direction', 
                fontsize=16, weight='bold')
    plt.tight_layout()
    plt.subplots_adjust(top=0.9)
    
    # Print transformation info
    print("Coordinate System Transformations:")
    print("="*40)
    print("1. FLU → NED: 180° rotation")
    print("2. NED → ENU: 90° rotation") 
    print("3. ENU → RViz: Same frame")
    print("\nColor coding:")
    print("X-axis: Red arrows")
    print("Y-axis: Green arrows")
    print("\nTriangle nose points in +X direction of each frame")
    
    plt.show()

if __name__ == "__main__":
    main()
