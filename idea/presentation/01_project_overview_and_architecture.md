# Presentation Guide 01: Project Overview & System Architecture

This document explains the overall problem statement, physical simulation setup, coordinate transformations, and end-to-end architecture of our Final Lab Project so you can present and explain every part clearly.

---

## 1. Problem Statement & Motivation

In classical robot simulation demos, a robot is often given "privileged" simulator information (such as calling `p.getBasePositionAndOrientation(object_id)` to immediately know the exact $(x, y, z)$ coordinates of an apple or plate). **In the real world, no such function exists.**

In this project, our **Franka Emika Panda** 7-DOF manipulator operates in a realistic **tabletop setting**:
1. **No Privileged Simulator State:** We only use PyBullet to read the robot's own joint states (`getJointState`), compute inverse kinematics (`calculateInverseKinematics`), and send joint motor commands (`setJointMotorControl2`).
2. **Eye-in-Hand RGB-D Sensing:** An RGB-D camera is mounted near the robot's hand (`link 11`). As the robot moves its arm, the camera moves with it.
3. **Goal:**
   - **Part I (Perception):** Actively scan the table from multiple viewpoints, build a unified 3D point cloud of the workspace, segment out the ground and tabletop planes, cluster the remaining 3D points into individual objects, move the camera above each cluster to classify it using a trained **YOLOv8** detector (`best.pt`), and estimate each object's 3D pick/place pose.
   - **Part II (Manipulation & Planning):** Generate and execute a sequential action plan that picks up every fruit on the table (`lemonId`, `orangeId`, `peachId`, `plumId`) using a **crane grasp** and places them onto the plate (`plateId`) resting on the wooden shelf, while ignoring non-manipulable obstacles (`wood_blockId`).

---

## 2. Scene Geometry & Coordinate Frames

Understanding the four coordinate frames in the workspace is essential for explaining how pixels become robot actions:

```mermaid
flowchart LR
    P["2D Image Pixel\n(u, v) + Depth Z"] -->|"Intrinsic K⁻¹\n(Pinhole Model)"| C["CV Camera Frame\n+X right, +Y down, +Z forward"]
    C -->|"T_c = diag(1, -1, -1, 1)"| GL["OpenGL Camera Frame\n+X right, +Y up, -Z forward"]
    GL -->|"View Matrix Inverse\nV_GL⁻¹"| W["Robot Base / World Frame\nPanda Base at (0, 0, 0)"]
```

### Key Scene Heights in World / Robot Base Frame (`base.py`):
- **Robot Base (`panda.urdf`):** Fixed at origin $(0, 0, 0)$.
- **Ground Plane (`plane.urdf`):** Loaded at $z = -0.58\text{ m}$.
- **Table (`table/table.urdf`):** Loaded at base $(0.3, 0.1, -0.58)$ with height $0.625\text{ m}$, so the **tabletop surface lies at $z \approx 0.045\text{ m}$**.
- **Fruits (`lemon`, `orange`, `peach`, `plum`):** Resting on the table with centers around $z \approx 0.07\text{--}0.09\text{ m}$ and tops around $z \approx 0.10\text{--}0.12\text{ m}$.
- **Wood Block (`wood_block.urdf`):** $16\text{ cm} \times 16\text{ cm} \times 12\text{ cm}$ block resting on the table (too wide for the $8\text{ cm}$ gripper, acts as a non-target object).
- **Small Shelf (`small_shelf.urdf`) & Plate (`plate.urdf`):** The shelf sits on the table, and the red plate rests on top of the shelf at **$z \approx 0.31\text{ m}$**.

---

## 3. End-to-End Execution Flow (`src/main.py`)

When `python main.py` runs, the following 8 steps execute in sequence:

1. **Step 0 — Environment Initialization:**
   - Reads `init_state.json` and spawns the plane, table, Panda robot, shelf, plate, fruits, and wood block.
   - Initializes `Manipulator`, `Planner`, `Perception`, and `DepthProcessor`.
   - `Manipulator.__init__` moves the Panda arm to `PANDA_HOME_POSITION` and opens the gripper fingers.
2. **Step 1.1 — Exploration Pose Generation (`perceptor.generate_exploration_poses()`):**
   - Proposes 7 joint-space configurations that sweep the arm's yaw (left-to-right across the table) and pitch/reach.
3. **Step 1.2 — Scene Exploration (`perceptor.exlpore_scene(exploration_poses)`):**
   - Moves the arm to each of the 7 poses, captures $(RGB, Depth, T_{cb}, K)$, back-projects each view to a 3D point cloud in the camera frame, and transforms it to the world frame using $T_{cb}$.
4. **Step 1.3 — Multi-View Registration (`depth_processor.register_pointclouds(pcds)`):**
   - Aligns and merges the 7 partial world-frame point clouds using **Open3D Point-to-Point ICP** (`registration_icp`) and downsamples with a $4\text{ mm}$ voxel grid.
5. **Step 1.4 — Plane Segmentation (`depth_processor.remove_planes(merged_pcd)`):**
   - Runs **RANSAC** plane segmentation (`segment_plane`) twice to remove the ground floor and tabletop surface, leaving only the objects protruding above the table.
6. **Step 1.5 — 3D Object Clustering (`depth_processor.cluster_objects(extracted_objects_scene)`):**
   - Runs **DBSCAN** (`cluster_dbscan`) to group dense points into individual object clusters and filters out the robot's own base link near $(0, 0)$.
7. **Step 1.6 — Active Semantic Identification (`perceptor.identify_objects(objs_clusters)`):**
   - For each 3D cluster, moves the arm $25\text{ cm}$ directly above the cluster (`get_cluster_top_position`), captures a top-down RGB image, runs **YOLOv8** (`detect_objects`), projects the 3D cluster center into 2D pixel coordinates $(u, v)$ (`project_world_to_image`), and assigns the matching bounding box label (`lemonId`, `orangeId`, `peachId`, `plumId`, `plateId`, `wood_blockId`).
8. **Steps 2.1 & 2.2 — Task Planning & Execution (`planner.get_clear_task_plan(objs)` & `manipulator.execute_task_plan(plan)`):**
   - Computes 6D pick poses for each fruit and 6D place poses on the plate (`plateId`), builds a sequential plan, and executes crane grasping and placing until all 4 fruits are inside the plate.
