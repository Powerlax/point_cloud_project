"""
Generate a ground-plane centerline from filtered point clouds in `mod_clouds/`.

Flow per file:
1) Load PLY from `mod_clouds/`.
2) Fit a ground plane via RANSAC.
3) Rotate points so the plane is horizontal (normal -> +Y).
4) Bin along forward axis (X after rotation), find left/right extrema in each bin, take midpoint.
5) Transform centerline points back to original frame and write `centerlines/<name>_centerline.ply`.

No arguments required; uses fixed folders for simplicity.
"""

import os
from glob import glob

import numpy as np
import open3d as o3d


def fit_plane(pcd, distance_threshold=0.05, ransac_n=3, num_iterations=500):
    """Fit a plane to the point cloud; return (normal, point_on_plane)."""
    model, inliers = pcd.segment_plane(distance_threshold=distance_threshold,
                                       ransac_n=ransac_n,
                                       num_iterations=num_iterations)
    if model is None or len(inliers) == 0:
        return None, None
    a, b, c, d = model
    normal = np.array([a, b, c], dtype=np.float64)
    norm = np.linalg.norm(normal)
    if norm == 0:
        return None, None
    normal /= norm
    # Point on plane: solve n·p + d = 0 => p = -d * n
    point = -d * normal
    return normal, point


def rotation_to_align(v_from, v_to=np.array([0.0, 1.0, 0.0])):
    """Compute rotation matrix that maps v_from to v_to (both 3D unit vectors)."""
    v_from = v_from / np.linalg.norm(v_from)
    v_to = v_to / np.linalg.norm(v_to)
    cross = np.cross(v_from, v_to)
    dot = np.dot(v_from, v_to)
    if np.isclose(dot, 1.0):
        return np.eye(3)
    if np.isclose(dot, -1.0):
        # 180 deg rotation around any orthogonal axis
        axis = np.array([1.0, 0.0, 0.0])
        if np.allclose(v_from, axis):
            axis = np.array([0.0, 1.0, 0.0])
        axis -= axis.dot(v_from) * v_from
        axis /= np.linalg.norm(axis)
        angle = np.pi
        return axis_angle_to_matrix(axis, angle)
    s = np.linalg.norm(cross)
    vx = np.array([[0, -cross[2], cross[1]],
                   [cross[2], 0, -cross[0]],
                   [-cross[1], cross[0], 0]])
    R = np.eye(3) + vx + vx.dot(vx) * ((1 - dot) / (s ** 2))
    return R


def axis_angle_to_matrix(axis, angle):
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    C = 1 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def build_centerline(points, bin_size=0.5, min_points=10):
    """Given flattened points (plane horizontal), compute centerline midpoints per forward bin.

    Forward axis: X
    Lateral axis: Z
    """
    x = points[:, 0]
    z = points[:, 2]
    x_min, x_max = x.min(), x.max()
    bins = np.arange(x_min, x_max + bin_size, bin_size)
    mids = []
    for i in range(len(bins) - 1):
        lo, hi = bins[i], bins[i + 1]
        mask = (x >= lo) & (x < hi)
        if mask.sum() < min_points:
            continue
        z_slice = z[mask]
        x_slice = x[mask]
        z_left = z_slice.min()
        z_right = z_slice.max()
        x_mid = x_slice.mean()
        z_mid = 0.5 * (z_left + z_right)
        mids.append([x_mid, 0.0, z_mid])
    if len(mids) == 0:
        return None
    return np.array(mids)


def process_file(path, dst_dir, combined_dir=None):
    name = os.path.splitext(os.path.basename(path))[0]
    pcd = o3d.io.read_point_cloud(path)
    pts = np.asarray(pcd.points)
    if pts.size == 0:
        return None

    # Fit plane (assumes ground plane dominant after filtering)
    pcd_ds = pcd.voxel_down_sample(voxel_size=0.05)
    normal, point_on_plane = fit_plane(pcd_ds, distance_threshold=0.05, ransac_n=3, num_iterations=500)
    if normal is None:
        print(f"[WARN] Plane fit failed for {name}, skipping")
        return None

    R = rotation_to_align(normal, np.array([0.0, 1.0, 0.0]))
    pts_centered = pts - point_on_plane
    pts_flat = (R @ pts_centered.T).T

    mids_flat = build_centerline(pts_flat, bin_size=0.5, min_points=10)
    if mids_flat is None:
        print(f"[WARN] No centerline bins for {name}, skipping")
        return None

    # Map back to original frame
    R_inv = R.T
    mids_world = (R_inv @ mids_flat.T).T + point_on_plane

    # Save centerline as line set (red color)
    line_set = o3d.geometry.LineSet()
    line_set.points = o3d.utility.Vector3dVector(mids_world)
    
    # Create line connections between consecutive points
    lines = [[i, i+1] for i in range(len(mids_world)-1)]
    line_set.lines = o3d.utility.Vector2iVector(lines)
    
    # Set red color for all lines
    colors = [[1.0, 0.0, 0.0] for _ in range(len(lines))]
    line_set.colors = o3d.utility.Vector3dVector(colors)

    os.makedirs(dst_dir, exist_ok=True)
    out_path = os.path.join(dst_dir, f"{name}.ply")
    o3d.io.write_line_set(out_path, line_set)
    
    # Save combined point cloud (ground plane + centerline) if combined_dir is provided
    combined_path = None
    if combined_dir is not None:
        # Create centerline point cloud (red)
        centerline_pcd = o3d.geometry.PointCloud()
        centerline_pcd.points = o3d.utility.Vector3dVector(mids_world)
        centerline_colors = np.tile(np.array([[1.0, 0.0, 0.0]], dtype=np.float32), (mids_world.shape[0], 1))
        centerline_pcd.colors = o3d.utility.Vector3dVector(centerline_colors)
        
        # Combine with original ground plane points
        combined_pcd = pcd + centerline_pcd
        
        os.makedirs(combined_dir, exist_ok=True)
        combined_path = os.path.join(combined_dir, f"{name}.ply")
        o3d.io.write_point_cloud(combined_path, combined_pcd)

    return {
        'name': name,
        'in_points': int(pts.shape[0]),
        'center_pts': int(mids_world.shape[0]),
        'output': out_path,
        'combined_output': combined_path,
    }


def main():
    src_dir = 'mod_clouds'
    dst_dir = 'centerlines'
    combined_dir = 'line_with_cloud'
    paths = sorted(glob(os.path.join(src_dir, '*.ply')))
    if not paths:
        print(f"No files found in {src_dir}")
        return

    processed = 0
    for p in paths:
        try:
            res = process_file(p, dst_dir, combined_dir=combined_dir)
            if res is None:
                continue
            print(f"{res['name']}: {res['in_points']} pts -> centerline {res['center_pts']} pts -> {res['output']}")
            if res['combined_output']:
                print(f"  Combined output: {res['combined_output']}")
            processed += 1
        except Exception as e:
            print(f"Error processing {p}: {e}")
    print(f"Done. Processed {processed} file(s). Output dir: {dst_dir}")
    print(f"Combined visualizations saved to: {combined_dir}")


if __name__ == '__main__':
    main()
