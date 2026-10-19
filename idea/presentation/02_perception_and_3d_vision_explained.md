# Presentation Guide 02: Perception & 3D Vision Pipeline Explained

This document provides the complete mathematical and algorithmic explanation of **Part I (`src/perception.py`)** for your presentation and viva.

---

## 1. How the Eye-in-Hand RGB-D Sensor Works (`base.py`)

In `RGBDSensor.get_observation(p, pandaId)`:
1. PyBullet queries Forward Kinematics of Link 11 (`panda_grasptarget`): position $\mathbf{p}_{hand}$ and orientation quaternion $\mathbf{q}_{hand}$ (rotation matrix $R_{hand}$).
2. The camera eye is placed at $\mathbf{e} = \mathbf{p}_{hand} + [0.04, 0, -0.02]^T$, looking along the hand's local $+z$ axis ($\mathbf{f} = R_{hand}[0, 0, 1]^T$) with up vector along the hand's local $+y$ axis ($\mathbf{u} = R_{hand}[0, 1, 0]^T$).
3. PyBullet renders a $640 \times 480$ RGBA image and a normalized OpenGL depth buffer $d \in [0, 1]$ with $\text{FOV} = 70^\circ$, $n = 0.047\text{ m}$, and $f = 2.0\text{ m}$.
4. The non-linear OpenGL depth buffer $d$ is converted into metric optical depth $Z$ (in meters):
   $$Z = \frac{f \cdot n}{f - (f - n) \cdot d}$$
5. The camera intrinsics $(f_x, f_y, c_x, c_y)$ are extracted from the projection matrix:
   $$f_x \approx 457.01\text{ px}, \quad f_y \approx 342.76\text{ px}, \quad c_x = 320.0\text{ px}, \quad c_y = 240.0\text{ px}$$

---

## 2. RGB-D to 3D Point Cloud Back-Projection (`rgbd_to_pointcloud`)

Given a pixel at column $u \in [0, 639]$ and row $v \in [0, 479]$ with metric depth $Z$:
- Using the pinhole camera model (similar triangles), its 3D coordinates $(X_C, Y_C, Z_C)$ in the **Computer Vision (CV) camera frame** are:
  $$X_C = \frac{(u - c_x) \cdot Z}{f_x}, \qquad Y_C = \frac{(v - c_y) \cdot Z}{f_y}, \qquad Z_C = Z$$
- **Why we filter $0.05 < Z < 1.95\text{ m}$:**
  Pixels that do not hit any object in the scene hit the far clipping plane ($Z = 2.0\text{ m}$). If we did not filter out $Z \ge 1.95\text{ m}$, those background rays would form a giant artificial wall in 3D space.

---

## 3. Transforming Camera Frame to Robot Base / World Frame (`transform_pointcloud`)

Why does `T_cb` in `base.py` have the formula `np.linalg.inv(np.array(view_matrix).reshape(4,4)).T @ Tc`?
- In our CV camera frame, $+X$ is right, $+Y$ is down, and $+Z$ is forward (depth).
- In OpenGL's eye frame (`view_matrix`), $+X$ is right, $+Y$ is **up**, and $-Z$ is **forward**.
- Therefore, multiplying by $T_c = \text{diag}(1, -1, -1, 1)$ flips the $Y$ and $Z$ axes to convert a CV camera point into an OpenGL eye-frame point.
- Multiplying by $V_{GL}^{-1}$ then transforms the OpenGL eye-frame point into the **World / Robot Base frame**:
  $$\begin{bmatrix} X_W \\ Y_W \\ Z_W \\ 1 \end{bmatrix} = T_{cb} \begin{bmatrix} X_C \\ Y_C \\ Z_C \\ 1 \end{bmatrix}$$

---

## 4. Multi-View Point Cloud Fusion via ICP (`register_pointclouds`)

A single camera viewpoint only sees the top/front surface of objects and suffers from self-occlusion. By capturing 7 viewpoints across the table and fusing them:
1. All 7 clouds are already transformed into the world frame via $T_{cb}$, so their initial relative transformation is close to the identity matrix $I_4$.
2. We use **Iterative Closest Point (Point-to-Point ICP)** in Open3D:
   $$\min_{R, \mathbf{t}} \sum_{i} \| R \mathbf{p}_i + \mathbf{t} - \mathbf{q}_i \|^2$$
   with `max_correspondence_distance = 0.02 m` ($2\text{ cm}$) and `init = np.eye(4)`.
3. After accumulating all aligned clouds, we run **Voxel Downsampling** (`voxel_size = 0.004 m`) which averages points inside each $4\text{ mm} \times 4\text{ mm} \times 4\text{ mm}$ cube. This keeps the point density uniform and reduces ~2.1 million raw points down to ~115,000 clean points.

---

## 5. Plane Removal with RANSAC (`remove_plane` & `remove_planes`)

To isolate the tabletop objects, we must remove the ground floor ($z \approx -0.58\text{ m}$) and the tabletop surface ($z \approx 0.045\text{ m}$):
- **How RANSAC (`segment_plane`) works:**
  1. Randomly samples `ransac_n = 3` non-collinear points and fits a candidate plane $Ax + By + Cz + D = 0$.
  2. Counts how many points in the cloud have perpendicular distance $\frac{|Ax_i + By_i + Cz_i + D|}{\sqrt{A^2+B^2+C^2}} < \text{distance\_threshold}$ ($0.012\text{ m}$).
  3. Repeats for `num_iterations = 1000` and selects the plane with the maximum number of inliers.
  4. Removes all inlier points (`select_by_index(inliers, invert=True)`).
- Running this **twice** removes both the floor and the tabletop. A final height check ($z > 0.052\text{ m}$) strips any remaining table-edge splinters.

---

## 6. 3D Object Proposals with DBSCAN (`cluster_objects`)

Once planes are removed, the remaining ~15,900 points belong to the physical objects on the table.
- **Why DBSCAN instead of K-Means?**
  - We do **not** want to hardcode the number of objects $K$ (since evaluation scenes can vary the number of objects), and objects like the shelf+plate have non-spherical shapes.
  - **DBSCAN** (`cluster_dbscan(eps=0.028, min_points=15)`) groups points that have at least 15 neighbors within a $2.8\text{ cm}$ radius and automatically labels isolated stray points as noise ($-1$).
- **Filtering the Robot Base:**
  - The camera occasionally glimpses the Panda robot's own base link near $(0, 0, z)$. We check each cluster's XY distance from $(0, 0)$ and discard any cluster with $\sqrt{c_x^2 + c_y^2} < 0.22\text{ m}$.

---

## 7. Active Object Recognition & 3D-to-2D Projection (`identify_objects`)

To assign semantic labels (`lemonId`, `orangeId`, `peachId`, `plumId`, `plateId`, `wood_blockId`) to each 3D cluster:
1. **Hover Above Cluster:** Compute `top_pos = [center_x, center_y, max_z + 0.25]` and move the end-effector there using `move_in_task_space(top_pos, [np.pi, 0, 0])`.
2. **Capture & Detect:** Capture an RGB image, convert RGB $\to$ BGR (`cv2.cvtColor`), and run `YOLOv8` (`best.pt`) to obtain 2D bounding boxes $[x_1, y_1, x_2, y_2]$ and class labels.
3. **Why 3D-to-2D Projection is Critical:**
   When hovering over one fruit (e.g., the orange), the camera's field of view is wide enough that all 4 fruits may appear in the same image! To know which bounding box corresponds to the specific 3D cluster we are currently inspecting, we project the 3D cluster's top center $\mathbf{p}_W = [c_x, c_y, z_{\max}]^T$ into the 2D image using `project_world_to_image`:
   $$\mathbf{p}_C = \begin{bmatrix} X_C \\ Y_C \\ Z_C \\ 1 \end{bmatrix} = T_{cb}^{-1} \begin{bmatrix} c_x \\ c_y \\ z_{\max} \\ 1 \end{bmatrix}, \qquad u = f_x \frac{X_C}{Z_C} + c_x, \qquad v = f_y \frac{Y_C}{Z_C} + c_y$$
4. We then match $(u, v)$ to the YOLO bounding box that contains $(u, v)$ and has the closest center $((x_1+x_2)/2, (y_1+y_2)/2)$.
