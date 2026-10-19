# Presentation Guide 03: Robot Control & Task Planning Explained

This document explains **Part II (`src/control.py` and `src/planning.py`)** in detail, covering how the Franka Emika Panda arm moves in joint space and task space, how the gear-constrained gripper works, and how crane grasping and sequential planning clear the table.

---

## 1. Franka Emika Panda Kinematics & Joint Structure (`base.py` & `control.py`)

In `franka_panda/panda.urdf`, PyBullet loads 12 links/joints:
- **Revolute Arm Joints (`REVOLUTE_JOINTS = [0, 1, 2, 3, 4, 5, 6]`):**
  - 7-DOF redundant manipulator arm with lower limits `JOINT_LOWER_LIMITS` and upper limits `JOINT_UPPER_LIMITS`.
  - Redundancy ($7 > 6$) allows the arm to reach a 6D end-effector pose $(x, y, z, \text{roll}, \text{pitch}, \text{yaw})$ while staying close to a comfortable nominal posture (`restPoses = PANDA_HOME_POSITION`).
- **End-Effector Link (`PANDA_END_EFFECTOR_INDEX = 11`):**
  - Link 11 (`panda_grasptarget`) lies right between the two gripper fingers.
  - When Link 11 is commanded to Euler orientation $[\pi, 0, 0]$ ($\text{roll} = 180^\circ, \text{pitch} = 0^\circ, \text{yaw} = 0^\circ$), the gripper points **straight down** toward the tabletop ($-Z_W$).
- **Prismatic Gripper Finger Joints (`PANDA_PRISMATIC_JOINTS = [9, 10]`):**
  - Coupled via a PyBullet gear constraint (`p.JOINT_GEAR` with `gearRatio = -1`) in `PandaArm.create_finger_constraint` so both fingers open (`0.04 m` each = $8\text{ cm}$ total opening) and close (`0.0 m`) symmetrically.

---

## 2. Joint-Space Control (`move_joints` & `is_moving`)

1. **Commanding Motors:**
   For each revolute joint $j \in \{0, \dots, 6\}$, we call:
   ```python
   p.setJointMotorControl2(
       bodyIndex=self.pandaId,
       jointIndex=j,
       controlMode=p.POSITION_CONTROL,
       targetPosition=float(target_joints[i]),
       force=240.0,
       maxVelocity=1.0
   )
   ```
   - `POSITION_CONTROL` runs an internal PD controller in Bullet Physics driving joint $j$ toward `targetPosition` with maximum torque $240\text{ N}\cdot\text{m}$ and maximum speed $1.0\text{ rad/s}$.
2. **Checking Settling (`is_moving`):**
   - Queries `p.getJointState(self.pandaId, j)` for each of the 7 joints.
   - Checks both:
     - **Position convergence:** $\max_j |q_j - q_{\text{target}, j}| < 0.015\text{ rad}$
     - **Velocity convergence (`is_moving`):** $|\dot{q}_j| \le 0.01\text{ rad/s}$ for all $j$.

---

## 3. Task-Space Control via Inverse Kinematics (`move_in_task_space`)

When perception tells us an object is at world coordinates $\mathbf{p}_{\text{target}} = [x, y, z]^T$, the robot must convert this 3D Cartesian goal into 7 joint angles $q_0, \dots, q_6$:
1. Convert Euler orientation $[\pi, 0, 0]$ to a unit quaternion $\mathbf{q}_{\text{orn}} = \text{getQuaternionFromEuler}([\pi, 0, 0])$.
2. Call damped least-squares / null-space Inverse Kinematics:
   ```python
   joint_poses = p.calculateInverseKinematics(
       self.pandaId,
       self.PANDA_END_EFFECTOR_INDEX, # Link 11
       target_position,
       target_quat,
       lowerLimits=self.JOINT_LOWER_LIMITS,
       upperLimits=self.JOINT_UPPER_LIMITS,
       jointRanges=joint_ranges,
       restPoses=self.PANDA_HOME_POSITION
   )
   ```
3. Pass `joint_poses[:7]` to `self.move_joints(...)`.

---

## 4. Crane Grasping & Placing (`pick_object_from` & `place_object_at`)

```mermaid
sequenceDiagram
    participant P as Planner
    participant M as Manipulator
    participant G as Gripper (Joints 9, 10)
    P->>M: pick_object_from([x, y, z], [π, 0, 0])
    M->>G: command_gripper(open=True) -> 0.04m
    M->>M: move_in_task_space([x, y, z + 0.20]) (Pre-grasp hover)
    M->>M: move_in_task_space([x, y, max(z - 0.015, 0.065)]) (Descend to fruit)
    M->>G: command_gripper(open=False) -> 0.0m (Force=120N)
    M->>M: move_in_task_space([x, y, z + 0.28]) (Vertical lift)
    M->>M: move_home() (Safe transit posture)
    P->>M: place_object_at([tx, ty, tz], [π, 0, 0])
    M->>M: move_in_task_space([tx, ty, tz + 0.22]) (Pre-place hover over plate)
    M->>M: move_in_task_space([tx, ty, tz + 0.05]) (Lower gently onto plate)
    M->>G: command_gripper(open=True) -> Release fruit
    M->>M: move_in_task_space([tx, ty, tz + 0.22]) (Retract up)
    M->>M: move_home()
```

### Why Every Waypoint Matters:
- **Pre-Grasp Hover (`z + 0.20 m`):** Aligns the open gripper directly over the fruit *before* descending, so the fingers never sweep sideways into nearby fruits.
- **Grasp Height (`max(z - 0.015, 0.065)`):** Positions the finger pads around the equator of the fruit while staying safely above the tabletop surface ($z_{\text{table}} \approx 0.045\text{ m}$).
- **Vertical Lift (`z + 0.28 m`) + Home Transit:** The plate sits on a shelf at $z \approx 0.31\text{ m}$. Lifting straight up and returning to `PANDA_HOME_POSITION` ensures the robot arm clears the wooden shelf and wood block during transit.
- **Gentle Release on Plate (`tz + 0.05 m`):** Lowers the fruit just above the plate surface ($z_{\max} \approx 0.318\text{ m}$) so it drops gently without bouncing out of the plate.

---

## 5. Sequential Task Planning (`src/planning.py`)

In `Planner.get_clear_task_plan(objs)`:
1. Looks up the target container `'plateId'` in `objs`.
2. Filters out non-manipulable entries in `objs`:
   - `'plateId'` (the goal container itself)
   - `'wood_blockId'` ($16\text{ cm}$ wide wooden block that is wider than the $8\text{ cm}$ gripper opening)
3. For each detected fruit (`lemonId`, `orangeId`, `peachId`, `plumId`), calls `pick_place_object_plan(fruit_label, 'plateId', objs)`:
   - Calls `perceptor.get_object_pick_pose(fruit_label, objs)`
   - Calls `perceptor.get_obj_place_pose(fruit_label, 'plateId', objs)`
   - Appends `(manipulator.pick_object_from, (pick_pos, pick_orn))` and `(manipulator.place_object_at, (place_pos, place_orn))` to the plan list.
4. `manipulator.execute_task_plan(plan)` iterates through the plan and executes each action step in order.
