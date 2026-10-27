# Source Code Documentation (`src/`)

This folder contains the core Python modules, YOLOv8 weights, initial scene configuration, and 3D URDF assets for the **Active Perception and Object Manipulation Pipeline**.

---

## 1. Quick Start

Run `main.py` from inside this `src/` directory:

```bash
cd "/run/media/rtx/Files/Study/Semester 5/AI for Autonomous Agents/LAB/LABFINAL/src"
/home/rtx/miniconda3/envs/robotics_env/bin/python main.py
```

_(Or run `conda activate robotics_env && python main.py`.)_

---

## 2. File Breakdown & Modification Rules

| File              | Status          | Description                                                                                                                                         |
| ----------------- | --------------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| `main.py`         | **Unmodified**  | Entry point executing Part I (Steps 1.1–1.6) and Part II (Steps 2.1–2.2).                                                                           |
| `base.py`         | **Unmodified**  | Defines `PandaArm`, `RGBDSensor`, and `Environment`.                                                                                                |
| `init_state.json` | **Unmodified**  | Defines `shelf_position` and initial `objects` coordinates (`lemon`, `orange`, `peach`, `plum`, `wood_block`).                                      |
| `control.py`      | **Implemented** | `Manipulator(PandaArm)` class for joint control, task-space IK control, gripper control, crane picking/placing, and plan execution.                 |
| `perception.py`   | **Implemented** | `ObjectDetector`, `Perception`, and `DepthProcessor` classes for active exploration, 3D point cloud processing, and 2D-to-3D object identification. |
| `planning.py`     | **Implemented** | `Planner` class for generating sequential pick-and-place plans.                                                                                     |

---

## 3. Detailed Module & Function Reference

### 3.1 `base.py` (Starter Infrastructure)

- **`PandaArm`**:
  - `REVOLUTE_JOINTS = [0, 1, 2, 3, 4, 5, 6]`
  - `PANDA_PRISMATIC_JOINTS = [9, 10]` (coupled via `p.JOINT_GEAR` with `gearRatio = -1`)
  - `PANDA_END_EFFECTOR_INDEX = 11` (`panda_grasptarget`)
  - `PANDA_HOME_POSITION = [0.002434, -0.781122, 0.009773, -2.062868, -0.007282, 1.487977, 0.804955]`
  - `PANDA_FINGER_OPEN = 0.04`, `PANDA_FINGER_CLOSED = 0`
- **`RGBDSensor.get_observation(p, pandaId)`**:
  - Captures a $640 \times 480$ RGB-D image from the eye-in-hand camera located at `hand_position + [0.04, 0, -0.02]`.
  - Converts the OpenGL depth buffer $d \in [0, 1]$ (`NEAR_VAL = 0.047 m`, `FAR_VAL = 2.0 m`) to metric depth $Z$: $Z = \frac{f \cdot n}{f - (f - n) \cdot d}$
  - Returns `(rgbImage, depthImage, T_cb, intrinsics)` where `intrinsics = [fx, fy, cx, cy] = [457.007, 342.755, 320.0, 240.0]` and `T_cb` maps 3D points from the CV camera frame to the robot base (world) frame.

---

### 3.2 `control.py` (`Manipulator`)

- **`__init__(self, p, pandaId)`**:
  - Initializes `PandaArm`, configures high finger friction (`lateralFriction = 5.0`, `spinningFriction = 1.0`, `rollingFriction = 0.1`, `frictionAnchor = 1`) on finger joints `[9, 10]`, moves the robot to `PANDA_HOME_POSITION`, and opens the gripper.
- **`is_moving(self) -> bool`**:
  - Checks joint velocities `p.getJointState(pandaId, j)[1]` across `REVOLUTE_JOINTS`; returns `True` if any $|\dot{q}_j| > 0.01\text{ rad/s}$.
- **`move_joints(self, target_joints: list)`**:
  - Commands `p.POSITION_CONTROL` on joints `0..6` (`force = 240.0`, `maxVelocity = 0.8`) and waits until $\max_j |q_j - q_{\text{target}, j}| < 0.015\text{ rad}$ and `not self.is_moving()` (with a `3.5 s` safety timeout).
- **`move_home(self)`**:
  - Moves the arm to `self.PANDA_HOME_POSITION`.
- **`move_in_task_space(self, target_position, target_orientation=None)`**:
  - Defaults `target_orientation` to top-down Euler `[np.pi, 0, 0]`.
  - Solves 7-DOF Inverse Kinematics using `p.calculateInverseKinematics` with `JOINT_LOWER_LIMITS`, `JOINT_UPPER_LIMITS`, `jointRanges`, and `restPoses = PANDA_HOME_POSITION`, then calls `move_joints`.
- **`command_gripper(self, open: bool) -> bool`**:
  - Commands finger joints `[9, 10]` to `0.04 m` (`force = 50 N` when opening) or `0.0 m` (`force = 250 N` when closing) and waits `0.6 s`.
- **`pick_object_from(self, obj_location: list, obj_orientation: list = None)`**:
  - Opens the gripper, steps vertically down above the fruit (`z + 0.18` $\to$ `z + 0.06` $\to$ `max(z + 0.004, 0.075)`) so the fingers descend straight down without arcing sideways, closes the gripper firmly, and lifts vertically in steps (`z + 0.08` $\to$ `z + 0.20` $\to$ `0.38 m`).
- **`place_object_at(self, target_location: list, target_orientation: list = None)`**:
  - Smoothly interpolates 4 Cartesian waypoints at safe height (`z = 0.38 m` $\to$ `tz + 0.18 m`) keeping the gripper vertical (`[np.pi, 0, 0]`), lowers to `tz + 0.05 m` just above the plate, opens the gripper to release the fruit, retracts to `tz + 0.18 m`, and returns to `PANDA_HOME_POSITION`.
- **`execute_task_plan(self, plan: list)`**:
  - Executes each `(callable_method, args_tuple)` step generated by `Planner`.

---

### 3.3 `perception.py` (`ObjectDetector`, `Perception`, `DepthProcessor`)

#### `ObjectDetector`

- **`detect_objects(self, rgbImage)`**:
  - Converts `rgbImage` from RGB to BGR via `cv2.cvtColor(rgbImage, cv2.COLOR_RGB2BGR)`.
  - Runs YOLOv8 inference (`./weights/best.pt`) and returns `[(label_str, bbox_xyxy_float32), ...]`.

#### `DepthProcessor`

- **`rgbd_to_pointcloud(self, rgb, depth, intrinsics, width=640, height=480)`**:
  - Filters valid depth pixels ($0.05 < Z < 1.95\text{ m}$) and back-projects pixels $(u, v)$ into the CV camera frame: $X = \frac{(u - c_x) Z}{f_x}, \quad Y = \frac{(v - c_y) Z}{f_y}, \quad Z = \text{depth}$
- **`transform_pointcloud(self, pointcloud, transform)`**:
  - Transforms the point cloud from the camera frame to the robot base (world) frame via `pcd.transform(T_cb)`.
- **`register_pointclouds(self, pcds: list)`**:
  - Aligns and merges multiple partial world-frame point clouds using Open3D Point-to-Point ICP (`o3d.pipelines.registration.registration_icp`, `threshold = 0.02 m`, `init = np.eye(4)`) and applies `voxel_down_sample(voxel_size = 0.004)`.
- **`remove_plane(self, scene_pcd)` & `remove_planes(self, scene_pcd)`**:
  - Iteratively runs RANSAC (`segment_plane(distance_threshold=0.012, ransac_n=3, num_iterations=1000)`) twice to remove the ground floor ($z = -0.58\text{ m}$) and tabletop ($z \approx 0.045\text{ m}$), then filters residual points with $z \le 0.052\text{ m}$.
- **`cluster_objects(self, scene_pcd, robot_base=None)`**:
  - Clusters dense object points via `cluster_dbscan(eps=0.032, min_points=25)` and discards any cluster within `0.22 m` XY distance of the robot base $(0, 0)$.
- **`get_cluster_top_position(self, cluster)`**:
  - Computes the XY center of the top surface of the cluster ($z \ge z_{\max} - 0.04\text{ m}$) and returns `[cx - 0.04, cy, max_z + 0.35]` so the eye-in-hand camera hovers `0.35 m` directly above the cluster center.
- **`project_world_to_image(self, point_world, intrinsics, T_cb)`**:
  - Transforms $\mathbf{p}_W$ into the camera frame via $\mathbf{p}_C = T_{cb}^{-1} [x_W, y_W, z_W, 1]^T$ and projects to pixel coordinates $(u, v)$: $u = \text{round}\left(f_x \frac{X_C}{Z_C} + c_x\right), \quad v = \text{round}\left(f_y \frac{Y_C}{Z_C} + c_y\right)$

#### `Perception`

- **`generate_exploration_poses(self)`**:
  - Returns 7 joint-space poses sweeping across the right, center, and left (shelf/plate) areas of the table.
- **`exlpore_scene(self, exlporation_poses)`**:
  - Moves to each pose, captures RGB-D observations, builds world-frame point clouds, returns home, and returns the list of point clouds.
- **`identify_objects(self, pointcloud_clusters)`**:
  - Moves the camera above each cluster (`get_cluster_top_position`), captures an RGB-D frame, returns home, runs YOLOv8 (`detect_objects`), projects the cluster's top center $[c_x, c_y, z_{\max}]$ into the image (`project_world_to_image`), and assigns the matching bounding box label to build `objs = {obj_label: cluster_pcd}`.
- **`get_object_pick_pose(self, obj_label, objs)`**:
  - Returns `([cx, cy, cz], [np.pi, 0, 0])` from the object cluster's axis-aligned bounding box center.
- **`get_obj_place_pose(self, obj_label, target_obj_label, objs)`**:
  - Computes the top-surface center `[cx, cy, max_z]` of `plateId` with a small $\pm 1.5\text{ cm}$ XY offset per fruit so placed fruits sit neatly on the plate without colliding.

---

### 3.4 `planning.py` (`Planner`)

- **`pick_place_object_plan(self, obj_label, place_location_label, objs)`**:
  - Queries `get_object_pick_pose` and `get_obj_place_pose` and returns `[(manipulator.pick_object_from, (pick_pos, pick_orn)), (manipulator.place_object_at, (place_pos, place_orn))]`.
- **`get_clear_task_plan(self, objs)`**:
  - Iterates over all detected fruit labels in `objs` (skipping `'plateId'` and `'wood_blockId'`) and concatenates their `pick_place_object_plan` steps.

---

## 4. Expected Console Output

When running `python main.py`, you will see output similar to:

```
Found 6 object clusters via DBSCAN.
YOLO detections: [('wood_blockId', array([177.52, 179.25, 402.75, 346.57], dtype=float32))]
YOLO detections: [('plateId', array([195.91, 187.66, 554.61, 454.21], dtype=float32))]
YOLO detections: [('orangeId', array([447.03, 230.15, 548.11, 300.98], dtype=float32)), ('plumId', array([381.09, 144.04, 453.37, 195.71], dtype=float32)), ('lemonId', array([203.78, 297.16, 279.97, 352.65], dtype=float32)), ('peachId', array([277.83, 204.56, 356.92, 263.47], dtype=float32))]
...
Identified scene objects: ['wood_blockId', 'plateId', 'peachId', 'orangeId', 'plumId', 'lemonId']
Object pose (world): [np.float64(0.5204473822028293), np.float64(-0.18956210776606172), np.float64(0.08378184915126202)]
Object pose (world): [np.float64(0.3852773102607789), np.float64(-0.1572903215813598), np.float64(0.08845714574152694)]
Object pose (world): [np.float64(0.44223478657557064), np.float64(-0.25681001346959237), np.float64(0.07883754486221627)]
Object pose (world): [np.float64(0.5812030561340111), np.float64(-0.09435811527820254), np.float64(0.07803957710285711)]
```
