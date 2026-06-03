import sys
import os
import cv2
import numpy as np
import math
import open3d as o3d

# ==========================================
# STEP 1: IMAGE PROCESSING
# ==========================================
class LaserExtractor:
    def __init__(self, threshold=50, image_width=3280, image_height=2464):
        self.threshold = threshold
        
        # ==========================================
        # NEW: Lens Distortion Calibration
        # ==========================================
        focal_length = 2714.0
        cx = image_width / 2.0
        cy = image_height / 2.0
        
        # Camera Matrix (Focal length and optical center)
        self.camera_matrix = np.array([
            [focal_length, 0, cx],
            [0, focal_length, cy],
            [0, 0, 1]
        ], dtype=np.float32)
        
        # Distortion Coefficients (k1, k2, p1, p2, k3)
        # k1 (the first number) controls the barrel distortion. 
        # -0.25 is a standard starting point for the PiCam V2.
        self.dist_coeffs = np.array([-0.85, 0.12, 0.0, 0.0, 0.0], dtype=np.float32)

    def extract_laser_profile(self, image_path):
        img = cv2.imread(image_path)
        if img is None:
            return []

        # ==========================================
        # NEW: Mathematically flatten the image
        # ==========================================
        img = cv2.undistort(img, self.camera_matrix, self.dist_coeffs)

        b, g, r = cv2.split(img)
        # Subtract background ambient light
        red_isolated = r.astype(np.int16) - b.astype(np.int16) - g.astype(np.int16)
        red_isolated = np.clip(red_isolated, 0, 255).astype(np.uint8)

        height, width = red_isolated.shape
        laser_points = []

        # Define the safe zone (ignore top 20% and bottom 20%)
        start_y = int(height * 0.15)
        end_y = int(height * 0.70)

        # Only scan the middle section of the image
        for y in range(start_y, end_y):
            row = red_isolated[y, :]
            max_brightness = np.max(row)
            
            if max_brightness > self.threshold:
                best_x = np.argmax(row)
                laser_points.append((y, best_x))

        return laser_points

# ==========================================
# STEP 2: 3D MATH
# ==========================================
class Triangulator:
    def __init__(self, total_frames=400, image_width=3280, image_height=2464):
        self.total_frames = total_frames
        
        # Principal point (center of the image)
        self.cx = image_width / 2.0
        self.cy = image_height / 2.0
        
        # Real-world calibration measurements (in cm)
        self.baseline = 9.0  # Distance between camera and LED
        self.d_obj = 17.5    # Distance from camera to turntable center
        
        # PiCamera V2 approximate focal length in pixels
        self.focal_length = 2714.0 
        
        # Calculate the fixed angle of the laser hitting the turntable center
        self.theta = math.atan2(self.baseline, self.d_obj)
        self.tan_theta = math.tan(self.theta)
        
        # ==========================================
        # NEW: Camera Tilt Compensation
        # ==========================================
        # How many degrees is the camera pointing DOWN at the object?
        # You will need to tweak this number until the cylinder walls are straight!
        self.camera_tilt_deg = 15.0 
        self.tilt_rad = math.radians(self.camera_tilt_deg)

    def map_to_3d(self, frame_index, pixel_y, pixel_x):
        # 1. Turntable rotation angle
        angle_deg = frame_index * (360.0 / self.total_frames)
        phi = math.radians(-angle_deg)
        
        # 2. Pixel offsets from the optical center
        u = pixel_x - self.cx
        v = pixel_y - self.cy
        
        # 3. Calculate true Depth (Z) from the camera lens
        denom = u + (self.focal_length * self.tan_theta)
        if denom <= 0:
            return None
            
        Z_cam = (self.baseline * self.focal_length) / denom
        
        # 4. Calculate X and Y relative to the camera lens
        X_cam = u * Z_cam / self.focal_length
        Y_cam = v * Z_cam / self.focal_length
        
        # ==========================================
        # 5. NEW: Apply Pitch Rotation to "Level" the Camera
        # ==========================================
        # This math rotates the points UP around the X-axis to compensate
        # for the camera looking DOWN.
        Y_level = Y_cam * math.cos(self.tilt_rad) - Z_cam * math.sin(self.tilt_rad)
        Z_level = Y_cam * math.sin(self.tilt_rad) + Z_cam * math.cos(self.tilt_rad)
        X_level = X_cam # X doesn't change when pitching up/down
        
        # 6. Move coordinates from Camera Space to Turntable Space
        # We now use Z_level instead of Z_cam
        dz = Z_level - self.d_obj
        
        # 7. Apply turntable rotation to build the full 360 model
        X_world = X_level * math.cos(phi) + dz * math.sin(phi)
        Z_world = -X_level * math.sin(phi) + dz * math.cos(phi)
        
        # Invert Y so the model stands upright in 3D software
        Y_world = -Y_level
        
        return (X_world, Y_world, Z_world)# ==========================================
# STEP 3 & 4: POINT CLOUD AND MESH GENERATION
# ==========================================
def main():
    # Catch the arguments passed by main.py
    if len(sys.argv) < 3:
        print("Usage: python3 scan_processor.py <session_dir> <output_model_name>")
        sys.exit(1)

    session_dir = sys.argv[1]
    output_base = sys.argv[2]
    total_frames = 400

    print("--- Starting 3D Processing Pipeline ---")
    extractor = LaserExtractor(threshold=50)
    triangulator = Triangulator(total_frames=total_frames)
    
    raw_points = []

    # 1. Extract and Triangulate
    for frame_idx in range(total_frames):
        filename = f"scan_frame_{frame_idx:03d}.jpg"
        filepath = os.path.join(session_dir, filename)
        
        if not os.path.exists(filepath):
            continue
            
        laser_points = extractor.extract_laser_profile(filepath)
        
        for (pixel_y, pixel_x) in laser_points:
            pt = triangulator.map_to_3d(frame_idx, pixel_y, pixel_x)
            
            # Only add the point if the math returned a valid 3D coordinate
            if pt is not None:
                x, y, z = pt
                raw_points.append([x, y, z])
            
        if (frame_idx + 1) % 50 == 0:
            print(f"  Mapped {frame_idx + 1}/{total_frames} images to 3D...")

    point_cloud_np = np.array(raw_points)
    print(f"Raw point cloud generated with {len(point_cloud_np)} vertices.")

    # 2. Open3D Point Cloud Creation
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(point_cloud_np)

    # 3. Noise Filtering (Statistical Outlier Removal)
    # This removes floating dust points caused by reflections or camera noise
    print("Filtering noise...")
    cl, ind = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
    pcd = pcd.select_by_index(ind)

    # 4. Estimate Normals
    # Essential for Mesh generation and proper lighting
    print("Estimating surface normals...")
    pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.5, max_nn=30))
    pcd.orient_normals_towards_camera_location(camera_location=np.array([0., 0., 0.]))

    # Save the highly accurate .ply Point Cloud
    ply_path = f"{output_base}.ply"
    o3d.io.write_point_cloud(ply_path, pcd)
    print(f"Saved Point Cloud: {ply_path}")

    # 5. Poisson Surface Reconstruction (The "Skin")
    # Wraps the points in a solid triangular mesh
    print("Reconstructing solid mesh (Poisson)...")
    try:
        # depth=9 is a good balance of detail and processing speed for a Raspberry Pi
        mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd, depth=9)
        
        # Save the .obj file
        obj_path = f"{output_base}.obj"
        o3d.io.write_triangle_mesh(obj_path, mesh)
        print(f"Saved Solid Mesh: {obj_path}")
    except Exception as e:
        print(f"Mesh reconstruction failed (Point cloud might be too sparse): {e}")

    print("--- 3D Processing Complete! ---")

if __name__ == "__main__":
    main()