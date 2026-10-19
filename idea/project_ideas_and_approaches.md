# Project Ideas, Brainstorming & Pipeline Approaches

**Course:** AI for Autonomous Agents — Final Lab Assignment  
**Goal:** Active 3D Scene Perception and Sequential Tabletop Object Manipulation using an Eye-in-Hand RGB-D Camera on a Franka Emika Panda Manipulator.

---

## 1. Core Problem Understanding

In a realistic robotics scenario, a robot manipulator does **not** have access to simulator ground-truth (`p.getBasePositionAndOrientation` or ground-truth segmentation masks). Instead, it only knows:
1. **Its own proprioceptive state:** Joint angles $q \in \mathbb{R}^7$, joint velocities $\dot{q} \in \mathbb{R}^7$, and forward kinematics of its hand/camera (`T_cb`).
2. **Visual-depth observations:** $640 \times 480$ RGB and Depth images captured from an **eye-in-hand camera** mounted near link 11 (`panda_grasptarget`).
3. **Prior knowledge of object categories:** A pre-trained YOLOv8 object detector (`weights/best.pt`) capable of recognizing 6 classes in 2D RGB images:
   - `0: plateId`
   - `1: orangeId`
   - `2: plumId`
   - `3: lemonId`
   - `4: peachId`
   - `5: wood_blockId`

Our objective is to:
- **Part I (Perception):** Actively move the arm to scan the tabletop from multiple viewpoints, reconstruct and fuse a 3D point cloud of the scene, remove the floor and tabletop planes, cluster the remaining points into individual 3D object proposals, and hover above each cluster to classify it with YOLOv8.
- **Part II (Planning & Manipulation):** Plan and execute a sequence of crane pick-and-place operations to clear all manipulable fruits (`lemonId`, `orangeId`, `peachId`, `plumId`) from the table and place them into the target container (`plateId`), while ignoring non-manipulable obstacles (`wood_blockId`).

---

## 2. Ideas Explored for Each Pipeline Stage

### Stage 1(a): Active Scene Exploration (`generate_exploration_poses` & `exlpore_scene`)

- **Idea 1 — Random Joint Sampling:**
  - *Concept:* Sample random joint angles within `JOINT_LOWER_LIMITS` and `JOINT_UPPER_LIMITS`.
  - *Why rejected:* The camera often looks at the ceiling, floor, or empty space, and random poses risk colliding with the table or shelf.
- **Idea 2 — Task-Space Grid over the Table:**
  - *Concept:* Define a $3 \times 3$ XY grid at $z = 0.50\text{ m}$ looking straight down and solve Inverse Kinematics (IK) for each point.
  - *Pros/Cons:* Works well directly beneath the arm, but pure top-down views miss side surfaces and have a narrower field of view per scan.
- **Idea 3 — Structured Yaw + Pitch Sweep in Joint Space (Selected Approach):**
  - *Concept:* Start from `PANDA_HOME_POSITION` and sweep Joint 0 (base yaw) from $-0.45\text{ rad}$ (right side of table where fruits are) through $0.0\text{ rad}$ (center) to $+1.25\text{ rad}$ (left side of table where the wooden shelf and plate sit), while slightly adjusting Joint 1 and Joint 3 (reach/elevation) and Joint 5 (wrist pitch).
  - *Why chosen:* Directly follows the assignment hint (*"change yaw for left-right turning... change pitch for different heights/angles"*), guarantees smooth collision-free motion above the table, and covers 100% of the tabletop in 7 viewpoints.

---

### Stage 1(b): Point Cloud Back-Projection & Multi-View Registration (`rgbd_to_pointcloud`, `transform_pointcloud`, `register_pointclouds`)

- **Idea 1 — Naive Concatenation of Point Clouds:**
  - *Concept:* Just add all world-frame point clouds together (`merged += pcd`).
  - *Issue:* Accumulates ratusan of thousands of redundant points in overlapping regions (slowing down RANSAC and DBSCAN) and does not refine small alignment discrepancies.
- **Idea 2 — Pairwise Point-to-Point ICP + Voxel Downsampling (Selected Approach):**
  - *Concept:*
    1. Filter out far-plane background points (`depth < 1.95 m`) during back-projection so the empty sky/horizon is never added to the cloud.
    2. Transform each partial cloud from the CV camera frame to the robot base (world) frame using `T_cb`.
    3. Register each subsequent viewpoint cloud against the accumulated cloud using Open3D's `registration_icp` (`TransformationEstimationPointToPoint()`, `max_correspondence_distance = 0.02 m`) initialized with `I_4`.
    4. Apply `voxel_down_sample(voxel_size = 0.004 m)` so point density is uniform ($4\text{ mm}$ grid) across the entire table.

---

### Stage 1(c): Plane Removal & Object Clustering (`remove_planes` & `cluster_objects`)

- **Idea 1 — Single RANSAC Plane Removal:**
  - *Issue:* The scene has **two** large horizontal planes: the ground plane ($z = -0.58\text{ m}$) and the tabletop surface ($z \approx 0.045\text{ m}$). Removing only one plane leaves the other plane intact!
- **Idea 2 — Iterative Two-Pass RANSAC + Height Thresholding (Selected Approach):**
  - *Concept:* Call `remove_plane` (Open3D `segment_plane` with `distance_threshold = 0.012 m`, `ransac_n = 3`, `num_iterations = 1000`) iteratively twice to strip both the ground floor and the tabletop. Then apply a clean height filter (`z > 0.052 m`) to remove any residual table edge splinters.
- **Handling the Robot Base & Shelf during DBSCAN (`cluster_objects`):**
  - *Observation:* During exploration, the camera occasionally sees the Panda arm's own base link near $(0, 0, z)$ (visible as the gray blob in Figure 5 of the assignment handout).
  - *Solution:* In `cluster_objects`, after running `cluster_dbscan(eps=0.028, min_points=15)`, we check each cluster's XY distance from the robot base origin $(0,0)$. Any cluster with $\sqrt{x^2 + y^2} < 0.22\text{ m}$ is part of the robot base and is automatically filtered out (matching Figure 6 of the handout!).

---

### Stage 1(d): Active Top-Down Identification (`identify_objects` & `project_world_to_image`)

- **How 2D Detections Connect to 3D Clusters:**
  - When the arm moves to `get_cluster_top_position(cluster)` ($25\text{ cm}$ directly above the cluster's top surface `[center_x, center_y, max_z + 0.25]`), the camera image often sees **multiple nearby fruits** at once (for example, the lemon, orange, peach, and plum sitting close together).
  - If we simply took the highest-confidence YOLO box, we might assign the wrong label to the cluster underneath!
  - **Solution:** Project the 3D cluster's top center $\mathbf{p}_W = [c_x, c_y, z_{\max}]^T$ into the 2D image using `project_world_to_image(point_world, intrinsics, T_cb)` to get pixel $(u, v)$. Then match $(u, v)$ against all detected YOLO bounding boxes $[x_1, y_1, x_2, y_2]$ by checking containment ($x_1 \le u \le x_2, y_1 \le v \le y_2$) and minimum Euclidean distance to the bounding box center.

---

### Stage 2: Task Planning & Crane Grasping (`pick_object_from`, `place_object_at`, `get_clear_task_plan`)

- **Why "Crane Grasping" Works Best for Tabletop Fruits:**
  - Approaching an object diagonally can knock over adjacent fruits or collide with the wooden shelf.
  - A vertical crane grasp moves to a safe **pre-grasp waypoint** ($z + 0.20\text{ m}$), descends straight down with top-down gripper orientation $[\pi, 0, 0]$, closes the fingers, lifts straight up to $z + 0.28\text{ m}$, and returns to `PANDA_HOME_POSITION` before moving to the plate.
- **Smart Multi-Fruit Placement on the Plate:**
  - Look at the plate on the shelf: its top surface is at $z_{\max}$ of the `plateId` cluster.
  - Because `plateId` sits on top of `small_shelf`, the DBSCAN cluster for `plateId` may include upper parts of the shelf. Using the **top slice** of the cluster ($z \ge z_{\max} - 0.05\text{ m}$) to compute $(c_x, c_y)$ and $z_{\max}$ ensures we target the exact center and height of the red plate!
  - Furthermore, we apply a small $\pm 1.5\text{ cm}$ XY offset for each subsequent fruit placed on the plate so that the 4 fruits sit next to each other instead of dropping onto the exact same point and rolling off.

---

## 3. Ideas for Report / Extra Credit ("Innovations & Insights")

In `report.pdf` (max 2 pages) and during the Viva, you can highlight these practical student-level improvements we built into the pipeline:
1. **Top-Surface Filtering for Composite Structures (Shelf + Plate):** Rather than taking the naive 3D centroid of the `plateId` cluster (which is pulled downward by the wooden stand legs), extracting the top $5\text{ cm}$ slice ($z \ge z_{\max} - 0.05$) accurately isolates the rim/surface of the plate for reliable placement.
2. **2D-to-3D Projection Disambiguation in Crowded Scenes:** When multiple fruits appear in the same top-down camera frame, projecting the 3D cluster centroid into pixel coordinates $(u, v)$ via $T_{cb}^{-1}$ and $K$ guarantees each 3D cluster receives the exact semantic label of the bounding box covering it.
3. **Multi-Slot Plate Placement Offsets:** Adding a small deterministic 2D offset pattern $(\pm 1.5\text{ cm})$ on the plate prevents spherical fruits (orange, plum, peach, lemon) from colliding and rolling off the plate during sequential manipulation.
4. **Increased Finger Friction & Two-Stage Vertical Retraction:** Increasing finger lateral friction and lifting vertically before transiting through the home configuration eliminates mid-air slip and collisions with the elevated shelf.
