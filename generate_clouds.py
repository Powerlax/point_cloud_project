import numpy as np
import cv2
import open3d as o3d
import os

def write_ply(fn, verts, colors):
    ply_header = '''ply
    format ascii 1.0
    element vertex %(vert_num)d
    property float x
    property float y
    property float z
    property uchar red
    property uchar green
    property uchar blue
    end_header
    '''
    out_colors = colors.copy()
    verts = verts.reshape(-1, 3)
    verts = np.hstack([verts, out_colors])
    with open(fn, 'wb') as f:
        f.write((ply_header % dict(vert_num=len(verts))).encode('utf-8'))
        np.savetxt(f, verts, fmt='%f %f %f %d %d %d ')

def compute_pointcloud_from_stereo(left_img, right_img, calib_file, output_ply):
    img_left_color = cv2.imread(left_img)
    img_right_color = cv2.imread(right_img)
    img_left_bw = cv2.blur(cv2.cvtColor(img_left_color, cv2.COLOR_RGB2GRAY),(5,5))
    img_right_bw = cv2.blur(cv2.cvtColor(img_right_color, cv2.COLOR_RGB2GRAY),(5,5))
    stereo = cv2.StereoBM_create(numDisparities=96, blockSize=11)
    disparity = stereo.compute(img_left_bw,img_right_bw)
    img = disparity.copy() 
    matrix_type_1 = 'P2'
    matrix_type_2 = 'P3'
    with open(calib_file, 'r') as f:
        fin = f.readlines()
        for line in fin:
            if line[:2] == matrix_type_1:
                calib_matrix_1 = np.array(line[4:].strip().split(" ")).astype('float32').reshape(3,-1)
            elif line[:2] == matrix_type_2:
                calib_matrix_2 = np.array(line[4:].strip().split(" ")).astype('float32').reshape(3,-1)
    cam1 = calib_matrix_1[:,:3]
    cam2 = calib_matrix_2[:,:3] 
    Tmat = np.array([0.54, 0., 0.])
    rev_proj_matrix = np.zeros((4,4))
    cv2.stereoRectify(cameraMatrix1 = cam1,cameraMatrix2 = cam2, \
                    distCoeffs1 = 0, distCoeffs2 = 0, \
                    imageSize = img_left_color.shape[:2], \
                    R = np.identity(3), T = Tmat, \
                    R1 = None, R2 = None, \
                    P1 =  None, P2 =  None, Q = rev_proj_matrix)
    points = cv2.reprojectImageTo3D(img, rev_proj_matrix)
    reflect_matrix = np.identity(3)
    reflect_matrix[0] *= -1
    points = np.matmul(points,reflect_matrix)
    colors = cv2.cvtColor(img_left_color, cv2.COLOR_BGR2RGB)
    mask = img > img.min()
    out_points = points[mask]
    out_colors = colors[mask]
    idx = np.fabs(out_points[:,0]) < 4.5
    out_points = out_points[idx]
    out_colors = out_colors.reshape(-1, 3)
    out_colors = out_colors[idx]
    write_ply(output_ply, out_points, out_colors)
    print('%s saved' % output_ply)


def calc_clouds(id_number):
    left_img_path = f"left_images/{id_number}.png"
    right_img_path = f"right_images/{id_number}.png"
    calib_path = f"calib/{id_number}.txt"
    output_ply = f"clouds/{id_number}.ply"

    assert os.path.exists(left_img_path), f"Left image not found: {left_img_path}"
    assert os.path.exists(right_img_path), f"Right image not found: {right_img_path}"
    assert os.path.exists(calib_path), f"Calib file not found: {calib_path}"
    os.makedirs("clouds", exist_ok=True)

    compute_pointcloud_from_stereo(left_img_path, right_img_path, calib_path, output_ply)


if __name__ == "__main__":
    types = ['uu', 'umm', 'um']
    count = [97,95,94]
    for i in range(1, len(types)):
        for j in range(0, count[i]+1):
            id_str = f"{types[i]}_{str(j).zfill(6)}"
            calc_clouds(id_str)
