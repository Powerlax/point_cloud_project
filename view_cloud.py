import open3d as o3d

folder = input("Folder:")
id_number = input("Point Cloud Id:")
pcd = o3d.io.read_point_cloud(f"{folder}/{id_number}.ply")

print(pcd)
print("Number of points:", len(pcd.points))

o3d.visualization.draw_geometries([pcd])
