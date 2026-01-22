import os
import sys
from generate_clouds import compute_pointcloud_from_stereo
from filter_clouds import process_ply
from lane_center import process_file

os.makedirs('clouds', exist_ok=True)
os.makedirs('mod_clouds', exist_ok=True)
os.makedirs('obstacle_clouds', exist_ok=True)
os.makedirs('centerlines', exist_ok=True)
os.makedirs('line_with_cloud', exist_ok=True)

def run_on_one_frame(left_img_path, right_img_path, calib_path):
    if not os.path.exists(left_img_path):
        raise FileNotFoundError(f"Left image not found: {left_img_path}")
    if not os.path.exists(right_img_path):
        raise FileNotFoundError(f"Right image not found: {right_img_path}")
    if not os.path.exists(calib_path):
        raise FileNotFoundError(f"Calibration file not found: {calib_path}")
    
    output_name = os.path.splitext(os.path.basename(left_img_path))[0]
    
    print(f"Processing frame: {output_name}")
    print("=" * 60)
    print("Stage 1: Generating point cloud from stereo...")
    cloud_path = os.path.join('clouds', f'{output_name}.ply')
    compute_pointcloud_from_stereo(left_img_path, right_img_path, calib_path, cloud_path)
    print("\nStage 2: Filtering to ground plane...")
    mod_cloud_path = os.path.join('mod_clouds', f'{output_name}.ply')
    obstacle_cloud_path = os.path.join('obstacle_clouds', f'{output_name}.ply')
    filter_result = process_ply(
        cloud_path, 
        'mod_clouds',
        mode='plane',
        plane_distance_threshold=0.05,
        ransac_n=3,
        ransac_iter=500,
        normal_y_thresh=0.6,
        obstacle_dir='obstacle_clouds'
    )
    
    if filter_result is None:
        print("Warning: Filtering returned no points")
        return None
    
    print(f"  Filtered: {filter_result['n_in']} -> {filter_result['n_out']} points")
    if filter_result['y_level'] is not None:
        print(f"  Ground plane Y level: {filter_result['y_level']:.4f}")
    
    print("\nStage 3: Extracting lane centerline...")
    centerline_result = process_file(
        mod_cloud_path,
        'centerlines',
        combined_dir='line_with_cloud'
    )
    
    if centerline_result is None:
        print("Warning: Centerline extraction failed")
        return None
    
    print(f"  Centerline: {centerline_result['center_pts']} points")
    print(f"  Output: {centerline_result['output']}")
    if centerline_result['combined_output']:
        print(f"  Combined: {centerline_result['combined_output']}")
    
    print("\n" + "=" * 60)
    print("Pipeline complete!")
    
    return {
        'cloud': cloud_path,
        'filtered_cloud': mod_cloud_path,
        'obstacle_cloud': obstacle_cloud_path,
        'centerline': centerline_result['output'],
        'combined': centerline_result['combined_output']
    }


if __name__ == '__main__':
    if len(sys.argv) != 4:
        print("Usage: python run.py <left_image> <right_image> <calib_file>")
        print("Example: python run.py left_images/um_000012_10.png right_images/um_000012_10.png calib/um_000012.txt")
        sys.exit(1)
    
    left_img = sys.argv[1]
    right_img = sys.argv[2]
    calib = sys.argv[3]
    
    try:
        results = run_on_one_frame(left_img, right_img, calib)
        if results:
            print("\nGenerated files:")
            for key, path in results.items():
                print(f"  {key}: {path}")
    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)