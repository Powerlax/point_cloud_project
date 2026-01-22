"""
View line set PLY files (centerlines) with Open3D.

Prompts for an ID or filename, loads the corresponding line set from centerlines/,
and displays it in the Open3D visualizer.
"""

import os
import open3d as o3d


def view_line(path):
    """Load and visualize a line set PLY file."""
    if not os.path.exists(path):
        print(f"File not found: {path}")
        return False
    
    try:
        line_set = o3d.io.read_line_set(path)
        if len(line_set.points) == 0:
            print(f"No points in line set: {path}")
            return False
        
        print(f"Loaded {len(line_set.points)} points, {len(line_set.lines)} line segments")
        o3d.visualization.draw_geometries([line_set], window_name=f"Line: {os.path.basename(path)}")
        return True
    except Exception as e:
        print(f"Error loading line set: {e}")
        return False


def main():
    user_input = input("Enter centerline ID (e.g., um_000012) or full path: ").strip()
    
    if os.path.exists(user_input):
        path = user_input
    elif user_input.endswith('.ply'):
        path = os.path.join('centerlines', user_input)
    else:
        # Try with _centerline.ply suffix
        path = os.path.join('centerlines', f"{user_input}_centerline.ply")
    
    view_line(path)


if __name__ == '__main__':
    main()
