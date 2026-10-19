# Presentation Guide 04: Slide-by-Slide Script & Viva Q&A

This file gives you a ready-to-present **8-Slide Presentation Outline** plus a complete **Viva Question & Answer Bank** covering the exact conceptual and technical questions asked during evaluation.

---

## Part A: 8-Slide Presentation Outline

### Slide 1: Title & Objective
- **Title:** Active RGB-D Scene Perception and Tabletop Manipulation with a Franka Panda Arm
- **Goal:** Estimate unknown object positions and classes on a tabletop using only an eye-in-hand RGB-D camera and execute a sequential task plan to clear all fruits onto a plate.
- **Key Constraint:** Zero privileged simulator state (`no getBasePositionAndOrientation`, `no simulator segmentation masks`).

### Slide 2: System Pipeline Overview
- **Part I — Perception (`perception.py`):**
  1. Multi-view active exploration (`generate_exploration_poses`, `exlpore_scene`)
  2. Pinhole back-projection & world transform (`rgbd_to_pointcloud`, `transform_pointcloud`)
  3. Multi-view ICP fusion & voxel downsampling (`register_pointclouds`)
  4. RANSAC plane removal (`remove_planes`) & DBSCAN clustering (`cluster_objects`)
  5. Top-down active YOLOv8 recognition & 3D-to-2D projection (`identify_objects`)
- **Part II — Planning & Control (`planning.py`, `control.py`):**
  1. 6D pick & place pose estimation (`get_object_pick_pose`, `get_obj_place_pose`)
  2. Sequential task plan generation (`get_clear_task_plan`)
  3. Inverse kinematics & crane grasping (`pick_object_from`, `place_object_at`)

### Slide 3: Active Exploration & 3D Point Cloud Formation
- **Exploration Strategy:** 7 joint-space poses sweeping base yaw ($q_0 \in [-0.45, +1.25]\text{ rad}$) and pitch/reach to cover the right, center, and left (shelf/plate) regions of the table.
- **Back-Projection Formula:**
  $$X_C = \frac{(u - c_x) Z}{f_x}, \quad Y_C = \frac{(v - c_y) Z}{f_y}, \quad Z_C = Z$$
- **World Frame Transform:** $\mathbf{p}_W = T_{cb} \mathbf{p}_C$, where $T_{cb} = V_{GL}^{-1} \text{diag}(1, -1, -1, 1)$.

### Slide 4: ICP Registration & RANSAC Plane Segmentation
- **Point-to-Point ICP (`register_pointclouds`):** Aligns partial clouds with `threshold = 0.02 m` and downsamples with a `4 mm` voxel grid (~115k points).
- **Two-Stage RANSAC (`remove_planes`):** Iteratively fits $Ax + By + Cz + D = 0$ (`distance_threshold = 0.012 m`) twice to remove the ground floor ($z = -0.58\text{ m}$) and tabletop ($z \approx 0.045\text{ m}$).

### Slide 5: 3D Clustering (DBSCAN) & Active YOLOv8 Identification
- **DBSCAN (`cluster_objects`):** Groups dense object points (`eps = 0.032 m`, `min_points = 25`) without needing the number of objects in advance, and filters out the robot base cluster near $(0, 0)$.
- **Active Top-Down Detection (`identify_objects`):** Moves camera $0.35\text{ m}$ above each cluster, converts RGB $\to$ BGR, runs YOLOv8 (`best.pt`), and projects the 3D cluster center to 2D pixel $(u, v)$ to match the exact bounding box.

### Slide 6: Task Planning & Crane Grasping
- **Pose Estimation:**
  - Fruit pick pose: median XY + bounding-box center Z.
  - Plate place pose: top surface ($z_{\max}$) of `plateId` cluster + small $\pm 1.5\text{ cm}$ XY offsets per fruit.
- **Crane Grasp Sequence:** Pre-grasp hover $\to$ vertical descent $\to$ close gripper $\to$ vertical lift $\to$ home transit $\to$ pre-place hover $\to$ gentle release on plate.

---

## Part B: Comprehensive Viva Q&A Bank

### Q1: Why do we convert `rgbImage` to `bgrImage` before calling YOLOv8 in `detect_objects`?
- **Answer:** PyBullet's `getCameraImage` returns color channels in **RGB** order, whereas OpenCV (`cv2`) uses **BGR** order by default. The pre-trained YOLOv8 model (`best.pt`) was trained on images saved/loaded via OpenCV without converting BGR back to RGB (so red/orange/yellow hues in training had swapped R and B channels). Converting `rgbImage` to BGR via `cv2.cvtColor(rgbImage, cv2.COLOR_RGB2BGR)` matches the exact channel ordering used during model training.

### Q2: How does `RGBDSensor` convert PyBullet's `depthImg` buffer into metric depth $Z$?
- **Answer:** OpenGL stores normalized perspective depth $d \in [0, 1]$, which is non-linear in $1/Z$ so more precision is allocated near the camera. Using the near clipping plane $n = 0.047\text{ m}$ and far clipping plane $f = 2.0\text{ m}$, metric depth along the optical axis is recovered via:
  $$Z = \frac{f \cdot n}{f - (f - n) \cdot d}$$

### Q3: Why does `T_cb` multiply by `Tc = diag(1, -1, -1, 1)` in `base.py`?
- **Answer:** In the standard Computer Vision pinhole camera frame, $+X$ points right, $+Y$ points down (increasing row index $v$), and $+Z$ points forward into the scene. However, OpenGL's `view_matrix` uses $+X$ right, $+Y$ up, and $-Z$ forward. Multiplying by $\text{diag}(1, -1, -1, 1)$ negates $Y$ and $Z$ to convert from the CV camera frame to the OpenGL eye frame before multiplying by the inverse view matrix $V_{GL}^{-1}$.

### Q4: Why do we need `remove_planes` (plural) instead of calling `remove_plane` only once?
- **Answer:** The camera sees **two** large planar surfaces in the scene: the ground plane ($z = -0.58\text{ m}$) and the tabletop surface ($z \approx 0.045\text{ m}$). A single RANSAC call only removes the single plane with the most points (either the floor or the table). Calling `remove_plane` twice removes both the floor and the tabletop so only the 3D objects remain.

### Q5: Why did we use DBSCAN instead of K-Means for `cluster_objects`?
- **Answer:**
  1. K-Means requires knowing the exact number of clusters $K$ beforehand, whereas in general tabletop scenes the number of objects is unknown and noise points may exist.
  2. DBSCAN groups points based on local density (`eps`, `min_points`), automatically discovers arbitrary cluster shapes, and labels isolated outlier points as noise ($-1$).

### Q6: When the robot hovers over one fruit in `identify_objects`, multiple fruits are visible in the image. How does your code know which YOLO label belongs to the 3D cluster under the arm?
- **Answer:** We take the 3D cluster's top center $\mathbf{p}_W = [c_x, c_y, z_{\max}]^T$ in the world frame and project it into the 2D image using `project_world_to_image(point_world, intrinsics, T_cb)` to get pixel coordinates $(u, v)$. We then check which YOLO 2D bounding box $[x_1, y_1, x_2, y_2]$ contains $(u, v)$ and has its center closest to $(u, v)$.

### Q7: Why do we use `max_z` for the plate's place pose instead of the cluster's average $Z$ centroid?
- **Answer:** The red plate sits on top of the `small_shelf`. Because the plate touches the shelf, DBSCAN groups the shelf and plate together into one 3D cluster whose vertical range spans from the table ($z \approx 0.05\text{ m}$) up to the plate rim ($z \approx 0.318\text{ m}$). The centroid $Z$ is around $0.18\text{ m}$ (underneath the plate!), whereas `max_z` ($0.318\text{ m}$) is the actual top surface of the plate where fruits must be placed.
