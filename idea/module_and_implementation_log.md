# Module & Implementation Log

This document maintains a complete, detailed log of every module, class, function, coordinate frame, and parameter in the project (`src/`).

---

## 1. Repository & Module Overview

| File | Modifiable? | Role in System |
| :--- | :---: | :--- |
| `src/base.py` | **No** (Starter) | Defines `PandaArm` (joint indices/limits, gear finger constraint), `RGBDSensor` (eye-in-hand camera rendering, depth conversion, `T_cb`, `intrinsics`), and `Environment` (loads plane, table, Panda arm, shelf, plate, and objects from `init_state.json`). |
| `src/main.py` | **No** (Starter) | Main execution script that runs the 6-step Part I perception pipeline and 2-step Part II planning & execution pipeline. |
| `src/init_state.json` | **No** (Reset before submit) | Configures `shelf_position` and initial `objects` positions (`lemon`, `orange`, `peach`, `plum`, `wood_block`). |
| `src/control.py` | **Yes** | Implements `Manipulator(PandaArm)`: joint/task-space motion control, inverse kinematics, gripper actuation, crane picking/placing, and plan execution. |
| `src/perception.py` | **Yes** | Implements `ObjectDetector` (YOLOv8 wrapper), `Perception` (active exploration, top-down object identification, 6D pick/place pose estimation), and `DepthProcessor` (RGB-D back-projection, frame transform, ICP registration, RANSAC plane removal, DBSCAN clustering, 3D-to-2D projection). |
| `src/planning.py` | **Yes** | Implements `Planner`: generates sequential pick-and-place plans for clearing all fruits into the plate. |

---

## 2. Detailed Module Log

### Module A: `src/base.py` (Reference Log)

- **`PandaArm` Constants:**
  - `REVOLUTE_JOINTS = [0, 1, 2, 3, 4, 5, 6]` (7-DOF arm actuators)
  - `PANDA_PRISMATIC_JOINTS = [9, 10]` (2 gripper finger joints coupled with a gear constraint `gearRatio = -1`)
  - `PANDA_END_EFFECTOR_INDEX = 11` (`panda_grasptarget` link)
  - `PANDA_HOME_POSITION = [0.002434, -0.781122, 0.009773, -2.062868, -0.007282, 1.487977, 0.804955]`
  - `PANDA_FINGER_OPEN = 0.04`, `PANDA_FINGER_CLOSED = 0`
- **`RGBDSensor.get_observation(p, pandaId)`:**
  - Camera resolution: `IMG_WIDTH = 640`, `IMG_HEIGHT = 480`
  - Depth range: `NEAR_VAL = 0.047 m`, `FAR_VAL = 2.0 m`
  - Camera mount offset from link 11 (`hand_position`): `[0.04, 0, -0.02]` in world coordinates, looking along link 11's $+z$ axis (`init_camera_vector = [0, 0, 1]`), with up vector along link 11's $+y$ axis (`init_up_vector = [0, 1, 0]`).
  - Returns `(rgbImage, depthImage, T_cb, intrinsics)` where:
    - `T_cb`: $4 \times 4$ homogeneous matrix transforming 3D points from the **Computer Vision (CV) camera frame** ($+X$ right, $+Y$ down, $+Z$ forward) to the **robot base / world frame**.
    - `intrinsics`: `[fx, fy, cx, cy] = [457.007, 342.755, 320.0, 240.0]`.

---

### Module B: `src/control.py` (`Manipulator`)

| Method | Inputs | Outputs | Implementation Details |
| :--- | :--- | :--- | :--- |
| `__init__(p, pandaId)` | PyBullet client `p`, `pandaId` | `Manipulator` instance | Calls `super().__init__(p, pandaId)`, sets finger lateral friction to `2.0`, moves robot to `PANDA_HOME_POSITION`, and opens gripper. |
| `is_moving()` | `None` | `bool` | Checks `p.getJointState(pandaId, j)[1]` for all 7 revolute joints; returns `True` if any $|\dot{q}_j| > 0.01\text{ rad/s}$. |
| `move_joints(target_joints)` | `target_joints` (7D list) | `None` | Commands `p.POSITION_CONTROL` on joints `0..6` (`force=240`, `maxVelocity=1.0`) and waits until $\max_j |q_j - q_{target,j}| < 0.015\text{ rad}$ and `not is_moving()` (timeout `3.5 s`). |
| `move_home()` | `None` | `None` | Calls `self.move_joints(self.PANDA_HOME_POSITION)`. |
| `move_in_task_space(target_position, target_orientation=None)` | 3D position `[x,y,z]`, optional 3D Euler or 4D quaternion | `None` | Defaults orientation to top-down `[np.pi, 0, 0]`. Solves IK via `p.calculateInverseKinematics` with joint limits and `restPoses=PANDA_HOME_POSITION`, then calls `move_joints`. |
| `command_gripper(open)` | `open: bool` | `bool` (`True`) | Commands joints `[9, 10]` to `0.04` (open, `force=50`) or `0.0` (closed, `force=120`), waits `0.6 s`. |
| `pick_object_from(obj_location, obj_orientation=None)` | 3D pick position, 3D Euler orientation | `None` | 1. Open gripper.<br>2. Move to `[x, y, z + 0.20]`.<br>3. Descend to `[x, y, max(z - 0.015, 0.065)]`.<br>4. Close gripper.<br>5. Lift to `[x, y, z + 0.28]` and return to home. |
| `place_object_at(target_location, target_orientation=None)` | 3D place position, 3D Euler orientation | `None` | 1. Move to `[tx, ty, tz + 0.22]`.<br>2. Lower to `[tx, ty, tz + 0.05]`.<br>3. Open gripper.<br>4. Lift to `[tx, ty, tz + 0.22]` and return to home. |
| `execute_task_plan(plan)` | `plan: list` | `None` | Executes each `(callable_method, args_tuple)` step sequentially. |

---

### Module C: `src/perception.py` (`ObjectDetector`, `Perception`, `DepthProcessor`)

#### 1. `ObjectDetector`
- Loads YOLOv8 weights from `./weights/best.pt`.
- `detect_objects(rgbImage)`:
  - Converts RGB $\to$ BGR via `cv2.cvtColor(rgbImage, cv2.COLOR_RGB2BGR)`.
  - Runs inference `self.detector(bgrImage, verbose=False)`.
  - Returns list of `(label_str, bbox_xyxy_float32)` tuples and prints `YOLO detections: [...]`.

#### 2. `DepthProcessor`
- `rgbd_to_pointcloud(rgb, depth, intrinsics, width, height)`:
  - Filters valid depth pixels: $0.05 < Z < 1.95\text{ m}$.
  - Back-projects pixels $(u, v)$ using:
    $$X = \frac{(u - c_x) Z}{f_x}, \quad Y = \frac{(v - c_y) Z}{f_y}, \quad Z = \text{depth}$$
  - Normalizes colors to $[0, 1]$ and returns `o3d.geometry.PointCloud`.
- `transform_pointcloud(pointcloud, transform)`:
  - Clones and applies `pcd.transform(T_cb)` to map camera-frame points to the robot base (world) frame.
- `register_pointclouds(pcds)`:
  - Aligns and merges multiple partial world-frame clouds using Open3D Point-to-Point ICP (`registration_icp`, threshold `0.02 m`, initialized with `np.eye(4)`) followed by `voxel_down_sample(0.004)`.
- `remove_plane(scene_pcd)` & `remove_planes(scene_pcd)`:
  - Uses RANSAC (`segment_plane`, `distance_threshold=0.012`, `ransac_n=3`, `num_iterations=1000`) twice to remove the ground floor and tabletop planes, then filters residual points with $z \le 0.052\text{ m}$.
- `cluster_objects(scene_pcd)`:
  - Runs `cluster_dbscan(eps=0.028, min_points=15)`.
  - Removes any cluster within $0.22\text{ m}$ XY radius of the robot base $(0,0)$.
- `get_cluster_top_position(cluster)`:
  - Computes axis-aligned bounding box (`cluster.get_axis_aligned_bounding_box()`) and returns `[center_x, center_y, max_z + 0.25]`.
- `project_world_to_image(point_world, intrinsics, T_cb)`:
  - Transforms $\mathbf{p}_W$ to camera frame via $\mathbf{p}_C = T_{cb}^{-1} [x_W, y_W, z_W, 1]^T$ and computes pixel coordinates:
    $$u = \text{round}\left(f_x \frac{X_C}{Z_C} + c_x\right), \quad v = \text{round}\left(f_y \frac{Y_C}{Z_C} + c_y\right)$$

#### 3. `Perception`
- `generate_exploration_poses()`: Returns 7 joint-space configurations sweeping yaw from $-0.45\text{ rad}$ to $+1.25\text{ rad}$ and adjusting pitch/reach.
- `exlpore_scene(exploration_poses)`: Moves arm to each pose, captures RGB-D, forms world-frame point clouds, returns arm home, and returns `pcds`.
- `identify_objects(pointcloud_clusters)`: Moves arm above each cluster, captures top-down RGB-D, runs YOLO, projects cluster top-center to $(u, v)$, matches to the corresponding 2D bounding box, and returns `objs = {label: cluster_pcd}`.
- `get_object_pick_pose(obj_label, objs)`: Returns `([med_x, med_y, center_z], [np.pi, 0, 0])`.
- `get_obj_place_pose(obj_label, target_obj_label, objs)`: Computes the top surface center `[cx, cy, max_z]` of `plateId` with a small per-fruit XY offset and returns `(place_pos, [np.pi, 0, 0])`.

---

### Module D: `src/planning.py` (`Planner`)

- `pick_place_object_plan(obj_label, place_location_label, objs)`:
  - Queries `get_object_pick_pose` and `get_obj_place_pose`.
  - Returns `[(manipulator.pick_object_from, (pick_pos, pick_orn)), (manipulator.place_object_at, (place_pos, place_orn))]`.
- `get_clear_task_plan(objs)`:
  - Finds `'plateId'` in `objs`, iterates over all detected fruit labels (skipping `'plateId'` and `'wood_blockId'`), and concatenates their `pick_place_object_plan` steps.

---

## 3. Key Tuned Parameters Log

| Parameter | Value | Module | Rationale |
| :--- | :---: | :--- | :--- |
| Valid depth range | $[0.05, 1.95]\text{ m}$ | `DepthProcessor.rgbd_to_pointcloud` | Excludes far clipping plane (`FAR_VAL = 2.0 m`) background rays. |
| Voxel downsample size | `0.004 m` ($4\text{ mm}$) | `DepthProcessor.register_pointclouds` | Preserves small fruit geometry ($4\text{--}6\text{ cm}$ diameter) while keeping point count fast for RANSAC/DBSCAN. |
| ICP distance threshold | `0.02 m` ($2\text{ cm}$) | `DepthProcessor.register_pointclouds` | Tight enough to refine multi-view alignment without drifting on flat surfaces. |
| RANSAC `distance_threshold` | `0.012 m` ($1.2\text{ cm}$) | `DepthProcessor.remove_plane` | Cleanly removes the flat floor and table without slicing off the bottom of small fruits. |
| DBSCAN `eps` & `min_points` | `eps=0.028 m`, `min_points=15` | `DepthProcessor.cluster_objects` | Separates closely placed fruits ($\sim 6\text{--}10\text{ cm}$ apart) into distinct clusters while rejecting sparse noise. |
| Robot base filter radius | `0.22 m` in XY | `DepthProcessor.cluster_objects` | Strips out the Panda base link near $(0, 0)$ (matches Figure 6 of handout). |
| Top-down camera hover offset | `max_z + 0.25 m` | `DepthProcessor.get_cluster_top_position` | Keeps objects well within the camera's $70^\circ$ FOV and above `NEAR_VAL` ($0.047\text{ m}$). |
