#!/usr/bin/env python3
"""
Final Omnicopter 3D Coordinate Systems Visualization
Correctly aligned with PX4-Gazebo documentation:
- PX4 NED East aligns with Gazebo ENU East
- Omnicopter positioned on East axis with nose pointing East
"""

import numpy as np
import matplotlib.pyplot as plt

# Force a working backend and import 3D after setting backend
import matplotlib
matplotlib.use('Qt5Agg')  # Try Qt5Agg first, fallback to TkAgg if needed

try:
    from mpl_toolkits.mplot3d import Axes3D
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    HAS_3D = True
    print("3D plotting available")
except ImportError as e:
    print(f"3D plotting not available: {e}")
    HAS_3D = False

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

def draw_3d_arrow(ax, start, end, color='red', alpha=1.0, arrow_length_ratio=0.1):
    """Draw a 3D arrow using line plots (safer than FancyArrowPatch)"""
    # Main line
    ax.plot([start[0], end[0]], [start[1], end[1]], [start[2], end[2]], 
           color=color, linewidth=3, alpha=alpha)
    
    # Arrow head (simple approach using scatter)
    ax.scatter(end[0], end[1], end[2], color=color, s=100, marker='>', alpha=alpha)

def draw_3d_coordinate_frame(ax, origin, rotation_matrix, scale=1.0, label="", alpha=1.0):
    """Draw 3D coordinate frame with RGB coloring"""
    colors = ['red', 'green', 'blue']
    labels = ['X', 'Y', 'Z']
    
    for i in range(3):
        # Calculate end point
        axis_vector = rotation_matrix[:, i] * scale
        end_point = origin + axis_vector
        
        # Draw arrow
        draw_3d_arrow(ax, origin, end_point, colors[i], alpha)
        
        # Add label
        ax.text(end_point[0], end_point[1], end_point[2], 
               f'{label}{labels[i]}', 
               color=colors[i], fontsize=10, weight='bold')

def create_omnicopter_triangle():
    """Create lean triangle representing omnicopter"""
    vertices = np.array([
        [1.0, 0.0, 0.0],    # Nose (front, +X direction)
        [-0.5, -0.3, 0.0],  # Left rear
        [-0.5, 0.3, 0.0],   # Right rear
        [1.0, 0.0, 0.0]     # Close triangle
    ])
    return vertices

def draw_omnicopter_safe(ax, vertices, color='black', alpha=0.7, linewidth=3):
    """Draw omnicopter triangle using safe 3D methods"""
    # Draw triangle outline
    ax.plot(vertices[:, 0], vertices[:, 1], vertices[:, 2], 
           color=color, linewidth=linewidth, alpha=alpha, marker='o', markersize=6)
    
    # Draw triangle surface using plot_trisurf (safer than fill)
    try:
        # Create triangle surface
        triangle_vertices = vertices[:-1]  # Remove duplicate point
        ax.plot_trisurf(triangle_vertices[:, 0], 
                       triangle_vertices[:, 1], 
                       triangle_vertices[:, 2], 
                       alpha=0.3, color=color)
    except:
        # Fallback: just draw the outline
        print("Triangle fill not available, using outline only")

def main():
    if not HAS_3D:
        print("3D plotting not available. Please fix matplotlib installation.")
        return
    
    # Create figure with larger size and better layout
    fig = plt.figure(figsize=(24, 18))
    
    # Omnicopter pose - positioned ON the ENU X-axis (East axis) with nose pointing East
    copter_position = np.array([2.0, 0.0, 0.0])  # ON the X-axis: Y=0, Z=0
    
    # In both PX4 NED and Gazebo ENU coordinates, North and East directions align
    # We want the copter nose pointing East (+X in ENU, +Y in NED)
    # So in world coordinates (treating as ENU), the copter should be:
    # - Positioned right on the X-axis (East axis)
    # - Nose pointing East (+X direction)
    # - Flat (no pitch/roll)
    copter_yaw = 0.0      # No yaw - nose points East (+X in ENU)
    copter_pitch = 0.0    # Flat - no pitch
    copter_roll = 0.0     # Flat - no roll
    
    # Calculate omnicopter rotation matrix (identity for this flat, aligned pose)
    R_copter = rotation_matrix_z(copter_yaw) @ rotation_matrix_y(copter_pitch) @ rotation_matrix_x(copter_roll)
    
    # Coordinate system transformations
    # Based on PX4-Gazebo documentation: NED East aligns with ENU East
    R_flu = np.eye(3)
    
    # FLU to NED: Standard aircraft to navigation transformation
    R_flu_to_ned = rotation_matrix_x(np.pi) @ rotation_matrix_z(np.pi/2)
    
    # NED to ENU: Per PX4-Gazebo docs, East directions align
    # NED: X=North, Y=East, Z=Down
    # ENU: X=East, Y=North, Z=Up  
    # So: NED_Y → ENU_X, NED_X → ENU_Y, NED_Z → -ENU_Z
    R_ned_to_enu = np.array([
        [0, 1, 0],   # ENU_X (East) = NED_Y (East) 
        [1, 0, 0],   # ENU_Y (North) = NED_X (North)
        [0, 0, -1]   # ENU_Z (Up) = -NED_Z (Down)
    ])
    
    R_enu_to_rviz = np.eye(3)  # Same frame
    R_flu_to_rviz = R_enu_to_rviz @ R_ned_to_enu @ R_flu_to_ned
    
    # Create omnicopter triangle
    triangle = create_omnicopter_triangle()
    
    # Coordinate systems
    coord_systems = [
        ("FLU Body Frame\n(Forward-Left-Up)", R_flu, 'gray'),
        ("PX4 NED Frame\n(North-East-Down)", R_flu_to_ned, 'blue'),
        ("Gazebo ENU Frame\n(East-North-Up)", R_ned_to_enu @ R_flu_to_ned, 'green'),
        ("RViz ENU Frame\n(East-North-Up)", R_flu_to_rviz, 'red')
    ]
    
    for i, (title, R_transform, color) in enumerate(coord_systems):
        # Create 3D subplot
        ax = fig.add_subplot(2, 2, i+1, projection='3d')
        
        # Keep omnicopter at SAME physical pose in world coordinates
        # Only the coordinate axes change, not the omnicopter position/orientation
        world_triangle = (R_copter @ triangle.T).T + copter_position
        
        # Draw omnicopter (always same world pose)
        draw_omnicopter_safe(ax, world_triangle, color='black', alpha=0.8)
        
        # Draw the COORDINATE FRAME for this system at the omnicopter location
        # This shows how THIS coordinate system would represent the omnicopter's orientation
        draw_3d_coordinate_frame(ax, copter_position, R_transform, 
                               scale=0.8, label=f'{title.split()[0][:3]}_', alpha=0.9)
        
        # Draw world reference frame (always the same)
        draw_3d_coordinate_frame(ax, np.array([0, 0, 0]), np.eye(3), 
                               scale=1.5, label='World_', alpha=0.5)
        
        # Set labels based on coordinate system
        if 'FLU' in title:
            ax.set_xlabel('X (Forward)', fontsize=10)
            ax.set_ylabel('Y (Left)', fontsize=10)
            ax.set_zlabel('Z (Up)', fontsize=10)
        elif 'NED' in title:
            ax.set_xlabel('X (North)', fontsize=10)
            ax.set_ylabel('Y (East)', fontsize=10)
            ax.set_zlabel('Z (Down)', fontsize=10)
        else:  # ENU systems
            ax.set_xlabel('X (East)', fontsize=10)
            ax.set_ylabel('Y (North)', fontsize=10)
            ax.set_zlabel('Z (Up)', fontsize=10)
        
        # Set title
        ax.set_title(title, fontsize=14, weight='bold', pad=20)
        
        # Set equal aspect ratio and limits - centered on X-axis
        ax.set_xlim([-1, 4])
        ax.set_ylim([-2, 2])  # Centered around Y=0 where copter sits
        ax.set_zlim([-1, 2])  # Centered around Z=0 where copter sits
        
        # Grid
        ax.grid(True, alpha=0.3)
        
        # Set viewing angle for better visualization
        ax.view_init(elev=20, azim=45)
    
    # Overall title
    fig.suptitle('Omnicopter 3D Coordinate System Transformations\n' +
                'FLU → PX4 NED → Gazebo ENU → RViz ENU\n' +
                'RGB Coding: X=Red, Y=Green, Z=Blue', 
                fontsize=20, weight='bold', y=0.97)
    
    # Move info text to middle-right area instead of bottom
    info_text = """
Key Concept: Omnicopter stays in SAME world pose!
Only coordinate frame representations change.

PX4-Gazebo Alignment:
• NED East = ENU East (Y-axis aligns with X-axis)
• NED North = ENU North (X-axis aligns with Y-axis)
• NED Down = -ENU Up (Z-axis flips)

Transformations:
• FLU → NED: 180° about X, then 90° about Z
• NED → ENU: Axis permutation per PX4 docs
• ENU → RViz: Identity (same frame)

RGB Axes: X=Red, Y=Green, Z=Blue
    """
    
    # Position info text on the right side, middle
    fig.text(0.72, 0.5, info_text, fontsize=12, verticalalignment='center',
             bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.9),
             transform=fig.transFigure)
    
    # Adjust layout to make room for side info and larger plots
    plt.subplots_adjust(left=0.05, right=0.70, bottom=0.05, top=0.90, 
                       wspace=0.1, hspace=0.2)
    
    # Print transformation matrices
    print("\n" + "="*60)
    print("COORDINATE SYSTEM TRANSFORMATION MATRICES")
    print("="*60)
    print(f"\n1. FLU to NED transformation:")
    print(f"{R_flu_to_ned}\n")
    print(f"2. NED to ENU transformation (per PX4-Gazebo docs):")
    print(f"{R_ned_to_enu}")
    print("   • NED East (Y) → ENU East (X)")
    print("   • NED North (X) → ENU North (Y)") 
    print("   • NED Down (Z) → -ENU Up (Z)")
    print(f"\n3. Combined FLU to RViz transformation:")
    print(f"{R_flu_to_rviz}\n")
    
    print("Physical Interpretation:")
    print("• FLU uses aircraft convention: Forward-Left-Up")
    print("• NED uses navigation convention: North-East-Down") 
    print("• ENU uses robotics convention: East-North-Up")
    print("• PX4-Gazebo: NED East direction = ENU East direction")
    
    print(f"\nOmnicopter pose (ON the ENU X-axis, nose pointing East):")
    print(f"Position: {copter_position} - Right on the X-axis (East axis)")
    print(f"Orientation: Flat and nose pointing East (Yaw=0°, Pitch=0°, Roll=0°)")
    print(f"\nCoordinate alignment (per PX4 documentation):")
    print(f"  • PX4 NED East (+Y) aligns with Gazebo ENU East (+X)")
    print(f"  • PX4 NED North (+X) aligns with Gazebo ENU North (+Y)") 
    print(f"  • PX4 NED Down (+Z) aligns with Gazebo ENU Down (-Z)")
    print(f"  • Omnicopter sits at (2,0,0) on the East axis")
    print(f"  • Omnicopter nose points East in both NED and ENU systems")
    
    print(f"\nNose direction in each system (with PX4-Gazebo alignment):")
    print(f"  • FLU: +X (Forward) - nose aligned with red axis")
    print(f"  • NED: +Y (East) - nose aligned with green axis")  
    print(f"  • ENU: +X (East) - nose aligned with red axis")
    print(f"  • RViz: +X (East) - nose aligned with red axis")
    print(f"\nKey insight: NED +Y (green) and ENU +X (red) both point East!")
    
    plt.show()

if __name__ == "__main__":
    main()
