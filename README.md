# AI for Autonomous Agents — Final Lab Assignment

**Active RGB-D Scene Perception & Tabletop Object Manipulation with a Franka Emika Panda Arm in PyBullet**

---

## 1. Overview

This repository contains the complete implementation, study notes, module logs, and presentation guides for the **Final Lab Assignment (A4)**.

In this project, a 7-DOF **Franka Emika Panda** manipulator equipped with an **eye-in-hand RGB-D camera** operates in a tabletop environment without access to privileged simulator ground truth (`p.getBasePositionAndOrientation` or ground-truth segmentation masks are never used). Instead, the robot:
1. **Explores the scene (`Part I`):** Moves through 7 scanning poses across the tabletop, captures RGB-D images, back-projects them into 3D point clouds, fuses them in the world frame via **Open3D Point-to-Point ICP**, removes the floor and tabletop planes using **RANSAC**, clusters the remaining 3D object points via **DBSCAN**, and moves directly above each cluster to classify it with a pre-trained **YOLOv8** detector (`weights/best.pt`) and 3D-to-2D projection.
2. **Plans and manipulates objects (`Part II`):** Computes 6D pick poses for all manipulable fruits (`lemonId`, `orangeId`, `peachId`, `plumId`) and 6D place poses on the elevated plate (`plateId`), builds a sequential task plan, and executes vertical crane grasping and placing until all fruits are cleared into the plate.

---

## 2. Repository Structure

```text
LABFINAL/
├── README.md                          # Workspace root guide (this file)
├── a4_2026.yml                        # Provided Conda environment specification
├── assignment/                        # Assignment instructions and reference figures
│   └── auto assign.md                 # Full assignment handout
├── idea/                              # Project ideas, module logs, and viva/presentation notes
│   ├── project_ideas_and_approaches.md
│   ├── module_and_implementation_log.md
│   └── presentation/
│       ├── 01_project_overview_and_architecture.md
│       ├── 02_perception_and_3d_vision_explained.md
│       ├── 03_control_and_planning_explained.md
│       └── 04_slides_and_viva_qa.md
└── src/                               # Source code directory (run main.py from here)
    ├── README.md                      # Detailed technical documentation of src/ modules
    ├── main.py                        # Main pipeline script (DO NOT MODIFY)
    ├── base.py                        # PandaArm, RGBDSensor, Environment (DO NOT MODIFY)
    ├── init_state.json                # Initial scene configuration (reset before submission)
    ├── control.py                     # Manipulator control, IK, gripper, pick & place
    ├── perception.py                  # ObjectDetector, Perception, DepthProcessor
    ├── planning.py                    # Sequential task planner (Planner)
    ├── weights/
    │   └── best.pt                    # Pre-trained YOLOv8 weights (6 classes)
    └── assets/
        └── Collection/                # URDFs and textured meshes (fruits, plate, shelf, wood_block)
```

---

## 3. How to Run

> **Important:** Always run `main.py` from inside the `src/` directory because `main.py`, `base.py`, and `perception.py` use relative paths (`./init_state.json`, `./weights/best.pt`, `./assets/Collection/...`).

### Option A: Using Your Configured `robotics_env` Conda Environment (Recommended)

```bash
cd "/run/media/rtx/Files/Study/Semester 5/AI for Autonomous Agents/LAB/LABFINAL/src"
conda activate robotics_env
python main.py
```

Or run directly with the full Python binary path (no `conda activate` required):

```bash
cd "/run/media/rtx/Files/Study/Semester 5/AI for Autonomous Agents/LAB/LABFINAL/src"
/home/rtx/miniconda3/envs/robotics_env/bin/python main.py
```

### Option B: Creating a Fresh `a4_2026` Environment from `a4_2026.yml`

```bash
cd "/run/media/rtx/Files/Study/Semester 5/AI for Autonomous Agents/LAB/LABFINAL"
conda env create -f a4_2026.yml
conda activate a4_2026
cd src
python main.py
```

---

## 4. Pipeline Walkthrough (What Happens When You Run `main.py`)

```mermaid
flowchart LR
    S0["0. Init Environment\n(init_state.json)"] --> S1["1.1 & 1.2 Explore Scene\n(7 Joint Poses + RGB-D)"]
    S1 --> S2["1.3 Register Point Clouds\n(Open3D ICP + Voxel Grid)"]
    S2 --> S3["1.4 Remove Planes\n(2-Pass RANSAC + Z-Filter)"]
    S3 --> S4["1.5 Cluster Objects\n(Open3D DBSCAN)"]
    S4 --> S5["1.6 Identify Objects\n(Hover Top-Down + YOLOv8)"]
    S5 --> S6["2.1 Generate Plan\n(Fruits -> Plate)"]
    S6 --> S7["2.2 Execute Plan\n(Crane Pick & Place)"]
```

| Step in `main.py` | Function Called | What It Does |
| :--- | :--- | :--- |
| **Step 0** | `Environment(p, init_state)` & `Manipulator(p, pandaId)` | Spawns ground plane ($z = -0.58\text{ m}$), table ($z_{\text{top}} \approx 0.045\text{ m}$), Panda arm at $(0,0,0)$, wooden shelf, plate ($z \approx 0.31\text{ m}$), 4 fruits, and wood block. Moves arm to `PANDA_HOME_POSITION` and opens fingers. |
| **Step 1.1** | `perceptor.generate_exploration_poses()` | Generates 7 joint-space configurations sweeping yaw ($q_0 \in [-0.45, +1.25]\text{ rad}$) and pitch/reach to cover the right, center, and left regions of the table. |
| **Step 1.2** | `perceptor.exlpore_scene(exploration_poses)` | Moves the arm to each pose, captures RGB-D images, back-projects pixels to 3D camera-frame point clouds, and transforms them to the world frame via $T_{cb}$. |
| **Step 1.3** | `depth_processor.register_pointclouds(pcds)` | Aligns and fuses the 7 partial world-frame point clouds using Point-to-Point ICP (`threshold = 0.02 m`) and voxel-downsamples at $4\text{ mm}$. |
| **Step 1.4** | `depth_processor.remove_planes(merged_pcd)` | Iteratively removes the 2 largest horizontal planes (floor and tabletop) via RANSAC (`distance_threshold = 0.012 m`) and filters points with $z \le 0.052\text{ m}$. |
| **Step 1.5** | `depth_processor.cluster_objects(extracted_objects_scene)` | Clusters remaining object points with DBSCAN (`eps = 0.032 m`, `min_points = 25`) and filters out the robot base cluster near $(0, 0)$. |
| **Step 1.6** | `perceptor.identify_objects(objs_clusters)` | Moves the arm $0.35\text{ m}$ above each cluster, captures a top-down image, runs YOLOv8 (`best.pt`), projects the 3D cluster center to 2D pixel $(u, v)$, and matches it to the enclosing bounding box (`lemonId`, `orangeId`, `peachId`, `plumId`, `plateId`, `wood_blockId`). |
| **Step 2.1** | `planner.get_clear_task_plan(objs)` | Computes 6D pick poses for each fruit and 6D place poses on the plate (`plateId`), returning an 8-step pick-and-place action sequence. |
| **Step 2.2** | `manipulator.execute_task_plan(plan)` | Executes crane grasping and placing for all 4 fruits until every fruit rests inside the plate. |

---

## 5. Documentation & Presentation Guide Map

- **Source Code Technical Details:** [src/README.md](src/README.md)
- **Brainstorming & Design Ideas:** [idea/project_ideas_and_approaches.md](idea/project_ideas_and_approaches.md)
- **Module-by-Module Implementation Log:** [idea/module_and_implementation_log.md](idea/module_and_implementation_log.md)
- **Presentation & Viva Guides:**
  1. [01 — Project Overview & System Architecture](idea/presentation/01_project_overview_and_architecture.md)
  2. [02 — Perception & 3D Vision Pipeline Explained](idea/presentation/02_perception_and_3d_vision_explained.md)
  3. [03 — Robot Control & Task Planning Explained](idea/presentation/03_control_and_planning_explained.md)
  4. [04 — Slide-by-Slide Script & Viva Q&A Bank](idea/presentation/04_slides_and_viva_qa.md)

---

## 6. Submission Checklist

Before creating your final submission zip (`<A4-EntryNumber>.zip`):
1. Ensure `src/init_state.json`, `src/base.py`, and `src/main.py` match the original starter code.
2. Only include the required starter structure (`src/` with `control.py`, `perception.py`, `planning.py`, `base.py`, `main.py`, `init_state.json`, `weights/`, `assets/`, `a4_2026.yml`, and your 2-page `report.pdf`).
