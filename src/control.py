import numpy as np
from base import PandaArm
import time


class Manipulator(PandaArm):
    def __init__(self, p, pandaId):
        super().__init__(p, pandaId)
        # Increase finger friction for stable fruit grasping
        for finger_idx in self.PANDA_PRISMATIC_JOINTS:
            self.pybullet_client.changeDynamics(
                self.pandaId,
                finger_idx,
                lateralFriction=5.0,
                spinningFriction=1.0,
                rollingFriction=0.1,
                frictionAnchor=1
            )
        self.move_home()
        self.command_gripper(open=True)

    def _step_wait(self, duration: float):
        '''
        helper to wait in GUI real-time mode or step simulation in DIRECT mode
        '''
        conn_info = self.pybullet_client.getConnectionInfo()
        if conn_info.get('connectionMethod', 1) == self.pybullet_client.DIRECT:
            steps = max(1, int(duration * 240))
            for _ in range(steps):
                self.pybullet_client.stepSimulation()
        else:
            time.sleep(duration)

    def is_moving(self,):
        '''
        checks if the manipulator is steady or still in motion
        returns
            moving : bool - ?(manipulator_moving)
        '''
        vel_threshold = 0.01
        for joint_idx in self.REVOLUTE_JOINTS:
            joint_state = self.pybullet_client.getJointState(self.pandaId, joint_idx)
            joint_vel = joint_state[1]
            if abs(joint_vel) > vel_threshold:
                return True
        return False

    def move_joints(self, target_joints:list):
        '''
        moves manipulator joints to target joint poses
        args
            target_joints : 7D list of target joint angles
        '''
        for i, joint_idx in enumerate(self.REVOLUTE_JOINTS):
            self.pybullet_client.setJointMotorControl2(
                bodyIndex=self.pandaId,
                jointIndex=joint_idx,
                controlMode=self.pybullet_client.POSITION_CONTROL,
                targetPosition=float(target_joints[i]),
                force=240.0,
                maxVelocity=0.8
            )

        # Wait until joints reach target and manipulator stops moving
        max_wait_time = 3.5
        step_dt = 0.02
        elapsed = 0.0
        self._step_wait(0.05)

        while elapsed < max_wait_time:
            curr_joints = [
                self.pybullet_client.getJointState(self.pandaId, j)[0]
                for j in self.REVOLUTE_JOINTS
            ]
            pos_error = np.max(np.abs(np.array(curr_joints) - np.array(target_joints[:7])))
            if pos_error < 0.015 and not self.is_moving():
                break
            self._step_wait(step_dt)
            elapsed += step_dt

    def move_home(self,):
        '''
        moves robot to home position
        '''
        self.move_joints(self.PANDA_HOME_POSITION)

    def move_in_task_space(self, target_position, target_orientation=None):
        '''
        moves robot end effector to target pose
        args
            target_position : 3D spatial location
            target_orientation : 3D orientation (Euler angles) or 4D quaternion
        '''
        if target_orientation is None:
            target_orientation = [np.pi, 0, 0]

        if len(target_orientation) == 3:
            target_quat = self.pybullet_client.getQuaternionFromEuler(target_orientation)
        else:
            target_quat = target_orientation

        joint_ranges = [
            u - l for l, u in zip(self.JOINT_LOWER_LIMITS, self.JOINT_UPPER_LIMITS)
        ]

        joint_poses = self.pybullet_client.calculateInverseKinematics(
            self.pandaId,
            self.PANDA_END_EFFECTOR_INDEX,
            target_position,
            target_quat,
            lowerLimits=self.JOINT_LOWER_LIMITS,
            upperLimits=self.JOINT_UPPER_LIMITS,
            jointRanges=joint_ranges,
            restPoses=self.PANDA_HOME_POSITION,
            maxNumIterations=200,
            residualThreshold=1e-4
        )
        self.move_joints(list(joint_poses[:7]))

    def command_gripper(self, open:bool):
        '''
        args
            open: do we want the robot to open its fingers, otherwise close them
        returns
            bool (success/failure)

        This function will simply close or open robots gripper, so to grasp or release the object
        '''
        target_pos = self.PANDA_FINGER_OPEN if open else self.PANDA_FINGER_CLOSED
        force = 50.0 if open else 250.0

        for finger_idx in self.PANDA_PRISMATIC_JOINTS:
            self.pybullet_client.setJointMotorControl2(
                bodyIndex=self.pandaId,
                jointIndex=finger_idx,
                controlMode=self.pybullet_client.POSITION_CONTROL,
                targetPosition=target_pos,
                force=force,
                maxVelocity=0.1
            )

        self._step_wait(0.6)
        return True

    def pick_object_from(self, obj_location:list, obj_orientation:list=None):
        '''
        perform pick operation for object placed at obj_location, obj_orientation
        args
            obj_location : object location
            obj_orientation : object orienation in euler notation
        '''
        if obj_orientation is None:
            obj_orientation = [np.pi, 0, 0]

        x, y, z = float(obj_location[0]), float(obj_location[1]), float(obj_location[2])

        # 1. Open gripper before approaching
        self.command_gripper(open=True)

        # 2. Move above the object and descend vertically in small steps (crane grasp)
        grasp_z = max(z + 0.004, 0.075)
        for wz in [z + 0.18, z + 0.06, grasp_z]:
            self.move_in_task_space([x, y, wz], obj_orientation)

        # 3. Close gripper to grasp the fruit
        self.command_gripper(open=False)

        # 4. Lift vertically in smooth steps to clear the table and other objects
        for wz in [z + 0.08, z + 0.20, 0.38]:
            self.move_in_task_space([x, y, wz], obj_orientation)
        self._last_pick_xy = [x, y]

    def place_object_at(self, target_location:list, target_orientation:list=None):
        '''
        places the grasped object at target location in target orientation
        '''
        if target_orientation is None:
            target_orientation = [np.pi, 0, 0]

        tx, ty, tz = float(target_location[0]), float(target_location[1]), float(target_location[2])

        # 1. Smoothly transit at safe height keeping the gripper vertical
        start_xy = getattr(self, "_last_pick_xy", [0.35, 0.0])
        start_pt = np.array([start_xy[0], start_xy[1], 0.38])
        end_pt = np.array([tx, ty, tz + 0.18])
        for alpha in np.linspace(0.25, 1.0, 4):
            wp = (1.0 - alpha) * start_pt + alpha * end_pt
            self.move_in_task_space(wp.tolist(), target_orientation)

        # 2. Lower gently to just above the plate surface
        place_pos = [tx, ty, tz + 0.05]
        self.move_in_task_space(place_pos, target_orientation)

        # 3. Open gripper to release object onto the plate
        self.command_gripper(open=True)

        # 4. Retract vertically and return to home position
        self.move_in_task_space([tx, ty, tz + 0.18], target_orientation)
        self.move_home()

    def execute_task_plan(self, plan:list):
        '''
        executes a task plan generated by the planner
        args
            plan : list of manipulator executable action steps
        '''
        if not plan:
            print("Task plan is empty, nothing to execute.")
            return

        for step in plan:
            if callable(step):
                step()
            elif isinstance(step, tuple) and callable(step[0]):
                func, args = step[0], step[1]
                func(*args)
            elif isinstance(step, dict):
                action = step.get("action")
                if action == "pick":
                    self.pick_object_from(step["location"], step.get("orientation", [np.pi, 0, 0]))
                elif action == "place":
                    self.place_object_at(step["location"], step.get("orientation", [np.pi, 0, 0]))
                elif action == "home":
                    self.move_home()