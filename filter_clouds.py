import os
from glob import glob

import numpy as np
import open3d as o3d


def process_ply(in_path, out_dir, mode='plane', plane_distance_threshold=0.02, ransac_n=3, ransac_iter=1000, normal_y_thresh=0.7, percentile=50, keep_above=False, obstacle_dir=None):
    pcd = o3d.io.read_point_cloud(in_path)
    pts = np.asarray(pcd.points)
    if pts.size == 0:
        return None

    y_level = None
    mask = None

    if mode in ('mean', 'median'):
        if mode == 'mean':
            y_level = float(np.mean(pts[:, 1]))
        else:
            y_level = float(np.median(pts[:, 1]))
        mask = pts[:, 1] <= y_level

    elif mode == 'percentile':
        y_level = float(np.percentile(pts[:, 1], percentile))
        mask = pts[:, 1] <= y_level

    elif mode == 'plane':
        pcd_small = pcd.voxel_down_sample(voxel_size=0.02)
        best_model = None
        best_inliers = None
        for attempt in range(2):
            try:
                dist_thresh = plane_distance_threshold * (1.0 + 0.5 * attempt)
                model, inliers = pcd_small.segment_plane(distance_threshold=dist_thresh, ransac_n=ransac_n, num_iterations=ransac_iter)
            except Exception:
                model, inliers = None, None
            if model is None or len(inliers) == 0:
                continue
            a, b, c, d = model
            norm = np.linalg.norm([a, b, c])
            if norm == 0:
                continue
            normal_unit = np.array([a, b, c]) / norm
            if abs(normal_unit[1]) >= normal_y_thresh or attempt == 1:
                best_model = (a, b, c, d)
                best_inliers = inliers
                break

        if best_model is None:
            y_level = float(np.percentile(pts[:, 1], 50))
            mask = pts[:, 1] <= y_level
        else:
            a, b, c, d = best_model
            denom = np.linalg.norm([a, b, c])
            distances = (pts.dot(np.array([a, b, c])) + d) / denom
            tol = plane_distance_threshold * 1.5
            if keep_above:
                mask = distances >= -tol
            else:
                mask = distances <= tol
            inlier_idx = np.asarray(best_inliers)
            try:
                pcd_small_pts = np.asarray(pcd_small.points)
                y_level = float(np.mean(pcd_small_pts[inlier_idx, 1]))
            except Exception:
                y_level = None

    else:
        raise ValueError(f"unknown mode: {mode}")

    new_pts = pts[mask]
    colors = np.asarray(pcd.colors) if len(pcd.colors) > 0 else None
    if colors is not None and colors.shape[0] == pts.shape[0]:
        new_colors = colors[mask]
    else:
        new_colors = None

    out_path = os.path.join(out_dir, os.path.basename(in_path))
    new_pcd = o3d.geometry.PointCloud()
    new_pcd.points = o3d.utility.Vector3dVector(new_pts)
    if new_colors is not None and new_colors.shape[0] > 0:
        new_pcd.colors = o3d.utility.Vector3dVector(new_colors)

    o3d.io.write_point_cloud(out_path, new_pcd)
    
    # Save obstacle points (inverse mask) if obstacle_dir is provided
    if obstacle_dir is not None:
        obstacle_pts = pts[~mask]
        if obstacle_pts.shape[0] > 0:
            if colors is not None and colors.shape[0] == pts.shape[0]:
                obstacle_colors = colors[~mask]
            else:
                obstacle_colors = None
            
            os.makedirs(obstacle_dir, exist_ok=True)
            obstacle_path = os.path.join(obstacle_dir, os.path.basename(in_path))
            obstacle_pcd = o3d.geometry.PointCloud()
            obstacle_pcd.points = o3d.utility.Vector3dVector(obstacle_pts)
            if obstacle_colors is not None and obstacle_colors.shape[0] > 0:
                obstacle_pcd.colors = o3d.utility.Vector3dVector(obstacle_colors)
            o3d.io.write_point_cloud(obstacle_path, obstacle_pcd)
    
    return {
        'in': in_path,
        'out': out_path,
        'n_in': int(pts.shape[0]),
        'n_out': int(new_pts.shape[0]),
        'y_level': float(y_level) if y_level is not None else None,
    }


def main():
    src = 'clouds'
    dst = 'mod_clouds'
    obstacle_dst = 'obstacle_clouds'
    pattern = '*.ply'
    os.makedirs(dst, exist_ok=True)
    os.makedirs(obstacle_dst, exist_ok=True)
    paths = sorted(glob(os.path.join(src, pattern)))
    if len(paths) == 0:
        print(f"No files found in {src} matching {pattern}")
        return
    plane_distance_threshold = 0.05
    ransac_n = 3
    ransac_iter = 500
    normal_y_thresh = 0.6
    processed = 0
    for p in paths:
        try:
            res = process_ply(p, dst, mode='plane', plane_distance_threshold=plane_distance_threshold,
                              ransac_n=ransac_n, ransac_iter=ransac_iter,
                              normal_y_thresh=normal_y_thresh, obstacle_dir=obstacle_dst)
            if res is None:
                print(f"Skipped empty cloud: {p}")
                continue
            yl = res['y_level']
            yl_str = f"y_level={yl:.4f}" if yl is not None else "y_level=N/A"
            print(f"{os.path.basename(p)}: {res['n_in']} -> {res['n_out']} points ({yl_str})")
            processed += 1
        except Exception as e:
            print(f"Error processing {p}: {e}")
    print(f"Done. Processed {processed} file(s). Output folder: {dst}")
    print(f"Obstacle points saved to: {obstacle_dst}")

if __name__ == '__main__':
    main()
